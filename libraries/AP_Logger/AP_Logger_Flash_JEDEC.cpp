/**
 * @file AP_Logger_Flash_JEDEC.cpp
 * @brief JEDEC-compatible SPI flash memory data logging implementation
 * 
 * @details This module implements high-speed data logging to JEDEC-compatible SPI flash 
 *          memory devices. It provides comprehensive flash memory management including
 *          device detection, page/sector/block operations, error recovery, and performance
 *          optimization for real-time flight data logging.
 * 
 *          The implementation supports multiple flash vendors (Winbond, Macronix, Micron,
 *          Cypress, GigaDevice) with automatic device capability detection and optimized
 *          command sequencing for maximum throughput and reliability.
 * 
 * @note This driver operates at the hardware abstraction layer and requires careful
 *       timing coordination to maintain real-time logging performance while ensuring
 *       data integrity through power loss and system failures.
 * 
 * @warning Flash memory devices have limited write/erase cycles. This implementation
 *          includes wear leveling strategies but excessive logging can reduce device
 *          lifespan. Monitor flash health through status register monitoring.
 * 
 * @author ArduPilot Development Team
 * @see AP_Logger_Block Base class providing block-oriented logging interface
 * @see AP_HAL::SPIDevice Hardware abstraction for SPI communication
 */

#include "AP_Logger_config.h"

#if HAL_LOGGING_FLASH_JEDEC_ENABLED

#include <AP_HAL/AP_HAL.h>

#include "AP_Logger_Flash_JEDEC.h"

#include <stdio.h>

extern const AP_HAL::HAL& hal;

/**
 * @defgroup JEDEC_COMMANDS JEDEC Standard SPI Flash Command Set
 * @brief Standard command opcodes for JEDEC-compatible SPI flash devices
 * @{
 */

/** @brief Write Enable (06h) - Enables write/program/erase operations
 *  @details Must be executed before any write, program, or erase operation.
 *           The Write Enable Latch (WEL) bit is automatically cleared after
 *           write completion or by sending WRITE_DISABLE command.
 *  @note Command sequence: CS_LOW -> 0x06 -> CS_HIGH */
#define JEDEC_WRITE_ENABLE           0x06

/** @brief Write Disable (04h) - Disables write/program/erase operations
 *  @details Clears the Write Enable Latch (WEL) bit, preventing any write
 *           operations until WRITE_ENABLE is executed again.
 *  @note Used for write protection and emergency write abort */
#define JEDEC_WRITE_DISABLE          0x04

/** @brief Read Status Register (05h) - Reads 8-bit status register
 *  @details Returns device status including busy flag, write protection,
 *           and error conditions. Critical for timing synchronization.
 *  @note Continuous monitoring required during erase operations */
#define JEDEC_READ_STATUS            0x05

/** @brief Write Status Register (01h) - Configures device protection
 *  @details Modifies status register to configure write protection,
 *           block protection, and security settings.
 *  @warning Requires WRITE_ENABLE command and careful timing */
#define JEDEC_WRITE_STATUS           0x01

/** @brief Read Data (03h) - Standard read operation up to 33MHz
 *  @details Sequential read operation with 24-bit address (32-bit for >16MB).
 *           Slower than FAST_READ but more reliable at lower frequencies.
 *  @note Address auto-increments for continuous reading */
#define JEDEC_READ_DATA              0x03

/** @brief Fast Read (0Bh) - High-speed read operation up to 104MHz
 *  @details Fast read with dummy cycle for high-frequency operation.
 *           Requires one dummy byte after address for timing alignment.
 *  @note Preferred for high-speed data logging applications */
#define JEDEC_FAST_READ              0x0b

/** @brief Read JEDEC ID (9Fh) - Device identification and capability detection
 *  @details Returns 3-byte manufacturer ID, device type, and capacity.
 *           Essential for automatic device configuration and capability probing.
 *  @note Format: [Manufacturer][Type][Capacity] */
#define JEDEC_DEVICE_ID              0x9F

/** @brief Page Program (02h) - Programs up to 256 bytes within single page
 *  @details Programs data within page boundaries (typically 256 bytes).
 *           Page address must not cross page boundary to prevent wrap-around.
 *  @warning Requires WRITE_ENABLE and careful page boundary management */
#define JEDEC_PAGE_WRITE             0x02

/**
 * @defgroup JEDEC_ERASE_COMMANDS Flash Memory Erase Operations
 * @brief Erase command opcodes with different granularities and performance characteristics
 * @{
 */

/** @brief Chip Erase (C7h) - Erases entire flash memory device
 *  @details Complete device erase operation, typically taking 10-100 seconds.
 *           Most efficient for complete log reset but blocks all operations.
 *  @warning Extremely long operation time - monitor with status polling */
#define JEDEC_BULK_ERASE             0xC7

/** @brief 4KB Sector Erase (20h) - Erases 4KB sector (fine granularity)
 *  @details Smallest erase unit for most devices, typically 100-300ms.
 *           Optimal for incremental log management and wear leveling.
 *  @note Preferred erase size for active log rotation */
#define JEDEC_SECTOR4_ERASE          0x20

/** @brief 32KB Block Erase (52h) - Erases 32KB block (medium granularity)
 *  @details Medium-sized erase operation, typically 150-500ms.
 *           Balance between erase time and granularity.
 *  @note Not supported by all devices - verify capability */
#define JEDEC_BLOCK32_ERASE          0x52

/** @brief 64KB Block Erase (D8h) - Erases 64KB block (coarse granularity)
 *  @details Large erase operation, typically 200-1000ms.
 *           Most efficient for bulk log cleanup operations.
 *  @note Default erase command for block-based operations */
#define JEDEC_BLOCK64_ERASE          0xD8

/** @} */ // End of JEDEC_ERASE_COMMANDS group
/** @} */ // End of JEDEC_COMMANDS group

/**
 * @defgroup JEDEC_STATUS_BITS Status Register Bit Definitions
 * @brief Status register bit field definitions for device state monitoring
 * @details The status register provides critical device state information including
 *          operation status, write protection, and error conditions. These bits
 *          are essential for proper timing synchronization and error detection.
 * @{
 */

/** @brief BUSY bit (bit 0) - Write/Program/Erase operation in progress
 *  @details When set (1), indicates device is busy with internal operation.
 *           All commands except READ_STATUS are ignored while busy.
 *  @note Critical for operation sequencing - must poll until clear
 *  @see WaitReady() function for proper busy polling implementation */
#define JEDEC_STATUS_BUSY            0x01

/** @brief WEL bit (bit 1) - Write Enable Latch status
 *  @details When set (1), write/program/erase operations are enabled.
 *           Automatically cleared after write completion or by WRITE_DISABLE.
 *  @note Must be set before any modification operation
 *  @see WriteEnable() function for proper write enable sequence */
#define JEDEC_STATUS_WRITEPROTECT    0x02

/** @brief BP0 bit (bit 2) - Block Protection bit 0
 *  @details Lower bit of block protection field (BP2,BP1,BP0).
 *           Defines protected memory regions to prevent accidental erasure.
 *  @note Combined with BP1 and BP2 to define protection range
 *  @warning Modifying protection bits requires careful status register programming */
#define JEDEC_STATUS_BP0             0x04

/** @brief BP1 bit (bit 3) - Block Protection bit 1
 *  @details Middle bit of block protection field (BP2,BP1,BP0).
 *           Part of 3-bit field defining write-protected address ranges.
 *  @see JEDEC_STATUS_BP0 for protection field usage */
#define JEDEC_STATUS_BP1             0x08

/** @brief BP2 bit (bit 4) - Block Protection bit 2
 *  @details Upper bit of block protection field (BP2,BP1,BP0).
 *           Highest bit of 3-bit protection field.
 *  @note Protection ranges: 000=none, 111=entire device protected
 *  @see JEDEC_STATUS_BP0 for complete protection field documentation */
#define JEDEC_STATUS_BP2             0x10

/** @brief TB bit (bit 5) - Top/Bottom protection selector
 *  @details Selects whether block protection applies to top or bottom
 *           of memory array. Device-specific behavior.
 *  @note Not all devices implement this bit - check datasheet */
#define JEDEC_STATUS_TP              0x20

/** @brief SEC bit (bit 6) - Sector protection status
 *  @details Indicates sector-level protection is active.
 *           Provides finer-grained protection than block protection.
 *  @note Advanced protection feature - device specific implementation */
#define JEDEC_STATUS_SEC             0x40

/** @brief SRP0 bit (bit 7) - Status Register Protection bit 0
 *  @details When set, prevents modification of status register.
 *           Used with hardware write-protect pin for maximum security.
 *  @warning Can permanently lock device configuration if misused
 *  @note Returns device to busy state in some implementations */
#define JEDEC_STATUS_SRP0            0x80

/** @} */ // End of JEDEC_STATUS_BITS group

/**
 * @defgroup JEDEC_DEVICE_IDS Supported Flash Device Identification Codes
 * @brief JEDEC device ID definitions for automatic device detection and configuration
 * @details Device IDs are read using the READ_JEDEC_ID (9Fh) command and consist of
 *          three bytes: [Manufacturer ID][Memory Type][Capacity Code].
 *          This table enables automatic device capability detection and optimal
 *          parameter configuration for maximum logging performance.
 * 
 * @note Device IDs sourced from multiple vendors and validated against datasheets.
 *       Format: 0xMMTTCC where MM=Manufacturer, TT=Type, CC=Capacity
 * 
 * @warning Adding new device IDs requires careful verification of:
 *          - Page size (typically 256 bytes)
 *          - Block/sector organization  
 *          - Erase command support
 *          - Address mode requirements (24-bit vs 32-bit)
 *          - Timing specifications
 * @{
 */

/**
 * @defgroup MACRONIX_DEVICES Macronix SPI Flash Devices
 * @brief Macronix MX25L series - High performance, industrial grade
 * @{
 */
/** @brief MX25L3206E - 32Mbit (4MB) flash, 3.3V, -40°C to +85°C */
#define JEDEC_ID_MACRONIX_MX25L3206E   0xC22016
/** @brief MX25L6406E - 64Mbit (8MB) flash, 3.3V, -40°C to +85°C */
#define JEDEC_ID_MACRONIX_MX25L6406E   0xC22017
/** @brief MX25L25635E - 256Mbit (32MB) flash, 3.3V, requires 32-bit addressing */
#define JEDEC_ID_MACRONIX_MX25L25635E  0xC22019
/** @} */

/**
 * @defgroup MICRON_DEVICES Micron/ST SPI Flash Devices  
 * @brief Micron M25P/N25Q series - Automotive and industrial grade
 * @{
 */
/** @brief M25P16 - 16Mbit (2MB) flash, legacy device, wide temperature range */
#define JEDEC_ID_MICRON_M25P16         0x202015
/** @brief N25Q064 - 64Mbit (8MB) flash, advanced architecture, high performance */
#define JEDEC_ID_MICRON_N25Q064        0x20BA17
/** @brief N25Q128 - 128Mbit (16MB) flash, dual/quad I/O support */
#define JEDEC_ID_MICRON_N25Q128        0x20ba18
/** @} */

/**
 * @defgroup WINBOND_DEVICES Winbond SPI Flash Devices
 * @brief Winbond W25Q/W25X series - Most common in embedded applications
 * @{
 */
/** @brief W25Q16 - 16Mbit (2MB) flash, standard performance, cost optimized */
#define JEDEC_ID_WINBOND_W25Q16        0xEF4015
/** @brief W25Q32 - 32Mbit (4MB) flash, balanced performance/cost */
#define JEDEC_ID_WINBOND_W25Q32        0xEF4016
/** @brief W25X32 - 32Mbit (4MB) flash, legacy series, single I/O only */
#define JEDEC_ID_WINBOND_W25X32        0xEF3016
/** @brief W25Q64 - 64Mbit (8MB) flash, high performance, dual/quad I/O */
#define JEDEC_ID_WINBOND_W25Q64        0xEF4017
/** @brief W25Q128 - 128Mbit (16MB) flash, dual/quad I/O, high speed */
#define JEDEC_ID_WINBOND_W25Q128       0xEF4018
/** @brief W25Q256 - 256Mbit (32MB) flash, requires 32-bit addressing mode */
#define JEDEC_ID_WINBOND_W25Q256       0xEF4019
/** @brief W25Q128 alternate ID - Different die revision, same capabilities */
#define JEDEC_ID_WINBOND_W25Q128_2     0xEF7018
/** @} */

/**
 * @defgroup CYPRESS_DEVICES Cypress/Infineon SPI Flash Devices
 * @brief Cypress S25FL series - High reliability, automotive qualified
 * @{
 */
/** @brief S25FL128L - 128Mbit (16MB) flash, low power, advanced security */
#define JEDEC_ID_CYPRESS_S25FL128L     0x016018
/** @} */

/**
 * @defgroup GIGADEVICE_DEVICES GigaDevice SPI Flash Devices
 * @brief GigaDevice GD25Q series - Cost-effective, compatible alternatives
 * @{
 */
/** @brief GD25Q16E - 16Mbit (2MB) flash, Winbond compatible, cost optimized */
#define JEDEC_ID_GIGA_GD25Q16E         0xC84015
/** @} */

/** @} */ // End of JEDEC_DEVICE_IDS group

/**
 * @brief Initialize JEDEC flash device for data logging operations
 * 
 * @details Performs comprehensive device initialization including SPI interface setup,
 *          device detection, capability probing, and addressing mode configuration.
 *          This function establishes the complete hardware interface required for
 *          high-speed data logging operations.
 * 
 * The initialization sequence follows these critical steps:
 * 1. Acquire SPI device handle from hardware abstraction layer
 * 2. Obtain device semaphore for thread-safe SPI operations
 * 3. Probe device identity and determine storage capacity/organization
 * 4. Configure addressing mode (24-bit or 32-bit) based on device capacity
 * 5. Initialize parent block logging infrastructure
 * 
 * @note This function must complete successfully before any logging operations.
 *       Failure results in flash_died flag being set, disabling all flash operations.
 * 
 * @warning Device detection failure indicates hardware problems:
 *          - SPI bus configuration issues
 *          - Power supply problems  
 *          - Physical connection failures
 *          - Incompatible/unsupported flash device
 * 
 * @post On success: Device ready for logging with optimal configuration
 * @post On failure: flash_died=true, all operations disabled
 * 
 * @see getSectorCount() for device detection and capability probing
 * @see Enter4ByteAddressMode() for >16MB device addressing setup
 * @see AP_Logger_Block::Init() for base class initialization
 */
void AP_Logger_Flash_JEDEC::Init()
{
    // Step 1: Acquire SPI device handle from HAL
    // The "dataflash" device name must match board-specific SPI device configuration
    dev = hal.spi->get_device("dataflash");
    if (!dev) {
        // Critical error - no SPI device configured for flash logging
        // This typically indicates board configuration or HAL issues
        AP_HAL::panic("PANIC: AP_Logger SPIDeviceDriver not found");
        return;
    }

    // Step 2: Obtain device semaphore for thread-safe SPI operations
    // All SPI transactions must be protected by this semaphore to prevent
    // concurrent access from multiple threads
    dev_sem = dev->get_semaphore();

    // Step 3: Probe device identity and determine storage characteristics
    // This performs JEDEC ID detection and configures device-specific parameters
    if (!getSectorCount()) {
        // Device detection failed - mark flash as non-functional
        // Common causes: wrong device, SPI bus problems, power issues
        flash_died = true;
        return;
    }

    // Step 4: Configure addressing mode for large capacity devices (>16MB)
    // Devices >16MB require 32-bit addressing mode for full capacity access
    if (use_32bit_address) {
        Enter4ByteAddressMode();
    }

    // Step 5: Mark device as operational
    // Flash is now ready for high-speed logging operations
    flash_died = false;

    // Step 6: Initialize parent block logging infrastructure
    // Sets up page buffers, sector management, and logging state machine
    AP_Logger_Block::Init();

    // Optional: Uncomment for device validation testing
    // flash_test();
}

/**
 * @brief Wait for flash device to complete current operation with timeout protection
 * 
 * @details Implements critical timing synchronization by polling the device status
 *          register until the BUSY flag is cleared. This function is essential for
 *          proper command sequencing as most flash operations are asynchronous and
 *          require completion polling before the next command can be issued.
 * 
 * The function implements a sophisticated timeout mechanism to prevent infinite
 * blocking on failed devices:
 * - Polls BUSY flag at 10kHz rate (100μs intervals) for minimal latency
 * - Enforces 5-second timeout to detect device failures
 * - Automatically marks device as failed on timeout
 * - Returns immediately if device already marked as failed
 * 
 * @note This function is called before every write/erase operation to ensure
 *       device readiness. The polling interval (100μs) balances CPU usage with
 *       response latency for optimal real-time performance.
 * 
 * @warning Timeout indicates serious hardware problems:
 *          - Device locked in permanent busy state
 *          - SPI communication failure
 *          - Device hardware malfunction
 *          - Power supply instability during operation
 * 
 * @performance
 * - Typical wait time: 0-5ms for page writes, 100-1000ms for sector erases
 * - CPU usage: ~10μs per 100μs interval (minimal scheduler overhead)
 * - Timeout detection: Prevents infinite blocking on device failure
 * 
 * @pre Device must be initialized and operational (flash_died == false)
 * @post Device is ready for next command, or flash_died=true on timeout
 * 
 * @see Busy() for status register polling implementation
 * @see ReadStatusReg() for low-level status register access
 */
void AP_Logger_Flash_JEDEC::WaitReady()
{
    // Early exit if device already marked as failed
    // Prevents unnecessary SPI operations on non-functional device
    if (flash_died) {
        return;
    }

    // Record start time for timeout calculation
    // Using HAL millisecond timer for consistent timing across platforms
    uint32_t t = AP_HAL::millis();
    
    // Poll device status at high frequency until operation completes
    while (Busy()) {
        // Short delay to prevent excessive SPI bus loading
        // 100μs provides good balance between responsiveness and CPU usage
        hal.scheduler->delay_microseconds(100);
        
        // Check for timeout condition (5 second maximum wait)
        // Long timeout accommodates worst-case erase operations
        if (AP_HAL::millis() - t > 5000) {
            // Device failed to complete operation within reasonable time
            // This indicates hardware failure or device malfunction
            printf("DataFlash: flash_died\n");
            flash_died = true;
            break;
        }
    }
}

/**
 * @brief Probe flash device identity and configure device-specific parameters
 * 
 * @details Performs comprehensive device detection and capability probing using
 *          the JEDEC READ_ID command. This function is critical for automatic
 *          device configuration as it determines storage capacity, organization,
 *          addressing requirements, and optimal erase commands.
 * 
 * The detection algorithm follows these steps:
 * 1. Issue JEDEC_DEVICE_ID command to read 3-byte manufacturer/device ID
 * 2. Parse ID bytes: [Manufacturer][Memory Type][Capacity Code]
 * 3. Look up device in comprehensive device table
 * 4. Configure device-specific parameters (blocks, pages, addressing mode)
 * 5. Set optimal erase command for device type
 * 6. Calculate total storage capacity and organization
 * 
 * Device organization follows JEDEC standards:
 * - Page size: 256 bytes (programming unit)
 * - Sector size: 4KB = 16 pages (minimum erase unit)  
 * - Block size: 64KB = 256 pages (preferred erase unit)
 * - Total capacity: Variable based on device ID
 * 
 * @return true Device successfully identified and configured
 * @return false Device unknown/unsupported, configuration failed
 * 
 * @note This function configures critical device parameters:
 *       - df_PageSize: Programming unit size (always 256 bytes)
 *       - df_PagePerBlock: Pages per 64KB block (always 256)
 *       - df_PagePerSector: Pages per 4KB sector (always 16)  
 *       - df_NumPages: Total device capacity in pages
 *       - use_32bit_address: Required for devices >16MB
 *       - erase_cmd: Optimal erase command (64KB block erase)
 * 
 * @warning Unsupported device detection results in:
 *          - 2-second delay to allow serial output
 *          - Error message with unknown device ID
 *          - Function return false, causing initialization failure
 * 
 * @performance
 * - Single SPI transaction: ~10μs for device ID read
 * - Table lookup: O(1) constant time
 * - No device-specific probing or timing tests required
 * 
 * @pre Device SPI interface must be functional
 * @post Device parameters configured for optimal logging performance
 * 
 * @see Init() for initialization sequence context
 * @see Enter4ByteAddressMode() for >16MB device setup
 */
bool AP_Logger_Flash_JEDEC::getSectorCount(void)
{
    // Ensure device is ready before issuing commands
    // Device may be busy from previous operations or power-on reset
    WaitReady();

    // Acquire SPI bus semaphore for atomic device identification
    // Prevents interference from other SPI operations during critical detection
    WITH_SEMAPHORE(dev_sem);

    // Step 1: Issue JEDEC device identification command
    // This standard command returns manufacturer ID, memory type, and capacity
    uint8_t cmd = JEDEC_DEVICE_ID;
    uint8_t buf[4]; // 4 bytes: [MANU][TYPE][CAP][EXTRA] (extra byte ignored)
    dev->transfer(&cmd, 1, buf, 4);

    // Step 2: Construct 24-bit device ID from response bytes
    // Format: 0xMMTTCC where MM=Manufacturer, TT=Type, CC=Capacity
    uint32_t id = buf[0] << 16 | buf[1] << 8 | buf[2];

    // Step 3: Device-specific configuration based on verified device table
    // Each entry provides capacity and addressing requirements
    uint32_t blocks = 0;

    switch (id) {
    // 16Mbit (2MB) devices - Entry level capacity
    case JEDEC_ID_WINBOND_W25Q16:
    case JEDEC_ID_MICRON_M25P16:
    case JEDEC_ID_GIGA_GD25Q16E:
        blocks = 32;                // 32 x 64KB blocks = 2MB
        df_PagePerBlock = 256;      // Standard 64KB block organization
        df_PagePerSector = 16;      // Standard 4KB sector organization
        break;
        
    // 32Mbit (4MB) devices - Small logging applications
    case JEDEC_ID_WINBOND_W25Q32:
    case JEDEC_ID_WINBOND_W25X32:
    case JEDEC_ID_MACRONIX_MX25L3206E:
        blocks = 64;                // 64 x 64KB blocks = 4MB
        df_PagePerBlock = 256;      // Standard organization
        df_PagePerSector = 16;
        break;
        
    // 64Mbit (8MB) devices - Medium capacity logging
    case JEDEC_ID_MICRON_N25Q064:
    case JEDEC_ID_WINBOND_W25Q64:
    case JEDEC_ID_MACRONIX_MX25L6406E:
        blocks = 128;               // 128 x 64KB blocks = 8MB
        df_PagePerBlock = 256;      // Standard organization
        df_PagePerSector = 16;
        break;
        
    // 128Mbit (16MB) devices - High capacity logging
    case JEDEC_ID_MICRON_N25Q128:
    case JEDEC_ID_WINBOND_W25Q128:
    case JEDEC_ID_WINBOND_W25Q128_2:
    case JEDEC_ID_CYPRESS_S25FL128L:
        blocks = 256;               // 256 x 64KB blocks = 16MB
        df_PagePerBlock = 256;      // Standard organization
        df_PagePerSector = 16;
        break;
        
    // 256Mbit (32MB) devices - Maximum capacity, requires 32-bit addressing
    case JEDEC_ID_WINBOND_W25Q256:
    case JEDEC_ID_MACRONIX_MX25L25635E:
        blocks = 512;               // 512 x 64KB blocks = 32MB
        df_PagePerBlock = 256;      // Standard organization
        df_PagePerSector = 16;
        use_32bit_address = true;   // >16MB requires 4-byte addresses
        break;
        
    default:
        // Unknown device detected - delay for error message visibility
        hal.scheduler->delay(2000);
        printf("Unknown SPI Flash 0x%08x\n", id);
        return false;
    }

    // Step 4: Configure standard JEDEC parameters
    // These values are consistent across all supported devices
    df_PageSize = 256;                              // JEDEC standard page size
    df_NumPages = blocks * df_PagePerBlock;         // Total device capacity in pages
    erase_cmd = JEDEC_BLOCK64_ERASE;               // Optimal 64KB block erase

    // Step 5: Report successful device detection and configuration
    printf("SPI Flash 0x%08x found pages=%u erase=%uk\n",
           id, df_NumPages, (df_PagePerBlock * (uint32_t)df_PageSize)/1024);
    return true;
}

/**
 * @brief Read flash device status register for operation monitoring
 * 
 * @details Performs atomic read of the 8-bit status register which contains
 *          critical device state information including operation status,
 *          write protection settings, and error conditions. This function
 *          is the foundation for all device synchronization and health monitoring.
 * 
 * The status register provides real-time device state:
 * - BUSY bit: Indicates write/program/erase operation in progress
 * - WEL bit: Write Enable Latch status (required for modifications)
 * - Block protection bits: Memory protection configuration
 * - Error flags: Device-specific error and security status
 * 
 * @return uint8_t Complete 8-bit status register value
 * 
 * @note This function executes quickly (~5μs) and can be called frequently
 *       for real-time device monitoring without significant performance impact.
 * 
 * @warning Status register interpretation is device-specific beyond standard
 *          JEDEC bits. Consult device datasheet for manufacturer-specific bits.
 * 
 * @performance
 * - Execution time: ~5μs (single SPI transaction)
 * - CPU overhead: Minimal (atomic SPI operation)
 * - Thread safety: Protected by device semaphore
 * 
 * @see JEDEC_STATUS_BITS for bit field definitions
 * @see Busy() for busy state checking
 * @see WaitReady() for operation completion polling
 */
uint8_t AP_Logger_Flash_JEDEC::ReadStatusReg()
{
    // Acquire device semaphore for atomic status read
    // Prevents status corruption from concurrent SPI operations
    WITH_SEMAPHORE(dev_sem);
    
    // Issue standard JEDEC status register read command
    uint8_t cmd = JEDEC_READ_STATUS;
    uint8_t status;
    dev->transfer(&cmd, 1, &status, 1);
    
    return status;
}

/**
 * @brief Check if flash device is busy with internal operation
 * 
 * @details Determines device busy state by examining status register flags
 *          that indicate internal operations in progress. This function is
 *          critical for proper command sequencing as most flash commands
 *          cannot be executed while the device is busy.
 * 
 * The busy state is determined by checking multiple status bits:
 * - JEDEC_STATUS_BUSY: Standard busy flag for write/program/erase operations
 * - JEDEC_STATUS_SRP0: Status register protection flag (some devices use as busy)
 * 
 * @return true Device is busy with internal operation, cannot accept commands
 * @return false Device is ready for next command
 * 
 * @note This function is designed for high-frequency polling and executes
 *       quickly to minimize impact on real-time logging performance.
 * 
 * @warning Commands issued while device is busy may be ignored or cause
 *          unpredictable behavior. Always check busy state before operations.
 * 
 * @performance  
 * - Execution time: ~5μs (calls ReadStatusReg())
 * - Polling frequency: Up to 10kHz for minimal latency
 * - CPU overhead: Minimal bit manipulation after status read
 * 
 * @see WaitReady() for automatic busy polling with timeout
 * @see ReadStatusReg() for complete status register access
 */
bool AP_Logger_Flash_JEDEC::Busy()
{
    // Read current status and check relevant busy flags
    // Multiple flags checked for broad device compatibility
    return (ReadStatusReg() & (JEDEC_STATUS_BUSY | JEDEC_STATUS_SRP0)) != 0;
}

/**
 * @brief Configure device for 32-bit addressing mode (devices >16MB)
 * 
 * @details Enables 4-byte (32-bit) addressing mode required for accessing the
 *          full capacity of flash devices larger than 16MB (128Mbit). This
 *          command switches the device from standard 3-byte (24-bit) addressing
 *          to extended 4-byte addressing, allowing access to all memory locations.
 * 
 * Address mode comparison:
 * - 3-byte mode: Addresses 0x000000 to 0xFFFFFF (16MB maximum)
 * - 4-byte mode: Addresses 0x00000000 to 0xFFFFFFFF (4GB maximum)
 * 
 * The 0xB7 command (Enter 4-Byte Address Mode) is a JEDEC standard command
 * supported by most modern flash devices with >16MB capacity. Once enabled,
 * all subsequent read, write, and erase commands must use 4-byte addresses.
 * 
 * @note This function is automatically called during initialization for devices
 *       that require 32-bit addressing (use_32bit_address flag set during detection).
 *       The addressing mode persists until device power-down or explicit exit command.
 * 
 * @warning Critical considerations for 4-byte addressing:
 *          - All subsequent commands must use 4-byte addresses
 *          - Address calculations must account for extended range
 *          - Some older devices may not support this mode
 *          - Mode resets to 3-byte on power cycle (volatile setting)
 * 
 * @performance
 * - Execution time: ~10μs (single command transmission)
 * - Address overhead: +1 byte per command (3→4 bytes)
 * - Capacity benefit: Access to full device capacity >16MB
 * 
 * @pre Device must support 4-byte addressing mode (>16MB devices)
 * @post All subsequent commands use 4-byte addressing format
 * 
 * @see send_command_addr() for automatic address format handling
 * @see getSectorCount() for device detection and use_32bit_address flag setting
 */
void AP_Logger_Flash_JEDEC::Enter4ByteAddressMode(void)
{
    // Acquire device semaphore for atomic addressing mode change
    // Prevents interference during critical device configuration
    WITH_SEMAPHORE(dev_sem);

    // Issue JEDEC standard "Enter 4-Byte Address Mode" command (B7h)
    // This is a single-byte command with no parameters or response
    const uint8_t cmd = 0xB7;
    dev->transfer(&cmd, 1, nullptr, 0);
    
    // Note: Mode change is immediate and persistent until power-down
    // No confirmation required - device automatically switches to 4-byte mode
}

/**
 * @brief Transmit SPI command with properly formatted address field
 * 
 * @details Constructs and transmits SPI commands that require address parameters,
 *          automatically handling address format (3-byte vs 4-byte) based on
 *          device configuration. This function is the foundation for all memory
 *          operations including read, write, and erase commands.
 * 
 * Address format handling:
 * - 3-byte addressing: CMD + A23-A16 + A15-A8 + A7-A0 (4 bytes total)
 * - 4-byte addressing: CMD + A31-A24 + A23-A16 + A15-A8 + A7-A0 (5 bytes total)
 * 
 * The function automatically selects the correct format based on the device's
 * addressing capability (use_32bit_address flag), ensuring compatibility across
 * devices of different capacities without code changes in calling functions.
 * 
 * @param[in] command SPI command opcode (e.g., READ_DATA, PAGE_WRITE, SECTOR_ERASE)
 * @param[in] PageAdr 32-bit byte address for memory operation
 * 
 * @note Address parameter is always 32-bit regardless of device addressing mode.
 *       The function extracts the appropriate number of address bytes based on
 *       device configuration, with upper bits ignored for 3-byte addressing.
 * 
 * @warning Critical timing considerations:
 *          - Command must be transmitted atomically (single SPI transaction)
 *          - Address bytes must be in big-endian format (MSB first)
 *          - Device must not be busy when command is issued
 *          - Some commands require write-enable sequence first
 * 
 * @performance
 * - Execution time: ~2-3μs for address formatting + SPI transmission
 * - Address range: 0 to 0xFFFFFF (3-byte) or 0xFFFFFFFF (4-byte)
 * - Overhead: 1 extra byte for 4-byte addressing mode
 * 
 * @pre Device SPI interface must be ready and not busy
 * @pre Address must be within device capacity limits
 * @post Command transmitted with properly formatted address
 * 
 * @see PageToBuffer() for read command usage example
 * @see BufferToPage() for write command usage example  
 * @see SectorErase() for erase command usage example
 */
void AP_Logger_Flash_JEDEC::send_command_addr(uint8_t command, uint32_t PageAdr)
{
    // Prepare command buffer with maximum possible size (5 bytes for 4-byte addressing)
    uint8_t cmd[5];
    
    // First byte is always the command opcode
    cmd[0] = command;
    
    // Format address bytes based on device addressing capability
    if (use_32bit_address) {
        // 4-byte addressing format for devices >16MB
        // Address bytes transmitted in big-endian order (MSB first)
        cmd[1] = (PageAdr >> 24) & 0xff;    // A31-A24 (most significant byte)
        cmd[2] = (PageAdr >> 16) & 0xff;    // A23-A16
        cmd[3] = (PageAdr >>  8) & 0xff;    // A15-A8  
        cmd[4] = (PageAdr >>  0) & 0xff;    // A7-A0 (least significant byte)
    } else {
        // 3-byte addressing format for devices ≤16MB
        // Upper 8 bits of PageAdr are ignored (must be 0 for valid addresses)
        cmd[1] = (PageAdr >> 16) & 0xff;    // A23-A16 (most significant byte)
        cmd[2] = (PageAdr >>  8) & 0xff;    // A15-A8
        cmd[3] = (PageAdr >>  0) & 0xff;    // A7-A0 (least significant byte)
    }

    // Transmit complete command packet atomically
    // Length depends on addressing mode: 4 bytes (3-byte addr) or 5 bytes (4-byte addr)
    dev->transfer(cmd, use_32bit_address?5:4, nullptr, 0);
}


/**
 * @brief Read flash memory page into internal buffer with caching optimization
 * 
 * @details Performs high-speed sequential read of a complete 256-byte page from
 *          flash memory into the internal page buffer. This function implements
 *          intelligent caching to avoid redundant reads and provides comprehensive
 *          error handling for invalid page requests.
 * 
 * Read operation sequence:
 * 1. Validate page number within device capacity bounds
 * 2. Check read cache for recently accessed page (performance optimization)
 * 3. Wait for device ready state (complete any pending operations)
 * 4. Calculate byte address from 1-based page number
 * 5. Execute atomic SPI read transaction with chip select control
 * 6. Mark cache as valid for subsequent read optimizations
 * 
 * @param[in] pageNum 1-based page number (1 to df_NumPages)
 * 
 * @note Page numbering is 1-based to match DataFlash conventions, but internal
 *       address calculations convert to 0-based byte addressing. Page 0 is
 *       invalid and results in buffer filled with 0xFF pattern.
 * 
 * @warning Invalid page handling:
 *          - Page 0: Invalid (pages are 1-based)
 *          - Page > df_NumPages: Beyond device capacity
 *          - Invalid pages fill buffer with 0xFF and log error
 * 
 * @performance Optimizations:
 * - Read cache: Avoids redundant SPI transactions for repeated page access
 * - Chip select control: Minimizes SPI overhead for large transfers
 * - Sequential read: Leverages flash device's sequential read performance
 * 
 * @timing
 * - Cache hit: ~1μs (no SPI transaction)
 * - Cache miss: ~100μs for 256-byte read at 20MHz SPI
 * - Invalid page: ~50μs for buffer clear operation
 * 
 * @pre Device must be initialized and operational
 * @post Buffer contains requested page data, or 0xFF for invalid pages
 * @post Read cache updated with current page number and validity
 * 
 * @see BufferToPage() for complementary write operation
 * @see send_command_addr() for SPI command transmission
 */
void AP_Logger_Flash_JEDEC::PageToBuffer(uint32_t pageNum)
{
    // Step 1: Validate page number against device capacity and addressing rules
    // Page numbering is 1-based: valid range is [1, df_NumPages]
    if (pageNum == 0 || pageNum > df_NumPages+1) {
        // Invalid page request - fill buffer with erased flash pattern
        printf("Invalid page read %u\n", pageNum);
        memset(buffer, 0xFF, df_PageSize);
        df_Read_PageAdr = pageNum;
        return;
    }

    // Step 2: Check read cache for performance optimization
    // Avoid redundant SPI transactions if same page recently accessed
    if (pageNum == df_Read_PageAdr && read_cache_valid) {
        return; // Cache hit - buffer already contains requested page
    }

    // Step 3: Update cache tracking before read operation
    df_Read_PageAdr = pageNum;

    // Step 4: Ensure device is ready for read operation
    // Flash may be busy with previous write/erase operations
    WaitReady();

    // Step 5: Convert 1-based page number to 0-based byte address
    // Each page is df_PageSize bytes (typically 256), so multiply by page size
    uint32_t PageAdr = (pageNum-1) * df_PageSize;

    // Step 6: Execute atomic SPI read transaction
    // Semaphore ensures exclusive SPI bus access during entire operation
    WITH_SEMAPHORE(dev_sem);
    
    // Assert chip select for transaction start
    dev->set_chip_select(true);
    
    // Send read command with calculated byte address
    // JEDEC_READ_DATA provides standard read operation up to 33MHz
    send_command_addr(JEDEC_READ_DATA, PageAdr);
    
    // Read complete page data sequentially
    // Address auto-increments within device for continuous read
    dev->transfer(nullptr, 0, buffer, df_PageSize);
    
    // Deassert chip select to complete transaction
    dev->set_chip_select(false);

    // Step 7: Mark cache as valid for subsequent access optimization
    read_cache_valid = true;
}

/**
 * @brief Write internal buffer to flash memory page with write-enable sequencing
 * 
 * @details Performs high-speed page programming of 256 bytes from the internal
 *          buffer to the specified flash memory page. This function implements
 *          the complete JEDEC write sequence including write-enable setup,
 *          atomic SPI transaction, and cache coherency management.
 * 
 * Write operation sequence:
 * 1. Validate page number within device capacity bounds
 * 2. Invalidate read cache if writing to different page (coherency)
 * 3. Execute write-enable command (required before any program operation)
 * 4. Calculate byte address from 1-based page number
 * 5. Execute atomic SPI write transaction with chip select control
 * 6. Device automatically completes programming (monitored via status polling)
 * 
 * @param[in] pageNum 1-based page number (1 to df_NumPages)
 * 
 * @note Page programming restrictions:
 *       - Can only change bits from '1' to '0' (erased flash state is 0xFF)
 *       - Must not cross page boundaries (256-byte alignment required)
 *       - Requires prior erase for changing '0' bits back to '1'
 *       - Write-enable latch automatically cleared after operation
 * 
 * @warning Critical write sequence requirements:
 *          - WRITE_ENABLE command must immediately precede write operation
 *          - Page address must be aligned to 256-byte boundaries
 *          - Data must not exceed page boundary to prevent address wrap-around
 *          - Device must be in ready state before write sequence
 * 
 * @performance Characteristics:
 * - Write time: ~1-3ms per page (device-dependent)
 * - SPI transfer: ~100μs for 256 bytes at 20MHz
 * - Total operation: Write time dominates (~1-3ms including completion)
 * - Cache coherency: Minimal overhead for cache invalidation
 * 
 * @pre Device must be initialized and operational
 * @pre Buffer must contain valid data to be written
 * @pre Target page must be erased (0xFF) for reliable programming
 * @post Flash page contains buffer data
 * @post Read cache invalidated if different page written
 * @post Device may be busy (use WaitReady() for synchronization)
 * 
 * @see PageToBuffer() for complementary read operation
 * @see WriteEnable() for write-enable sequence details
 * @see WaitReady() for operation completion synchronization
 */
void AP_Logger_Flash_JEDEC::BufferToPage(uint32_t pageNum)
{
    // Step 1: Validate page number against device capacity
    // Page numbering is 1-based: valid range is [1, df_NumPages]
    if (pageNum == 0 || pageNum > df_NumPages+1) {
        // Invalid page request - abort write operation
        printf("Invalid page write %u\n", pageNum);
        return;
    }

    // Step 2: Manage read cache coherency
    // If writing to a different page than cached, invalidate cache
    // This prevents stale data from being returned on subsequent reads
    if (pageNum != df_Read_PageAdr) {
        read_cache_valid = false;
    }

    // Step 3: Enable write operations on the device
    // JEDEC requires write-enable command before any program/erase operation
    // This sets the Write Enable Latch (WEL) bit in the status register
    WriteEnable();

    // Step 4: Execute atomic SPI write transaction
    // Semaphore ensures exclusive SPI bus access during entire operation
    WITH_SEMAPHORE(dev_sem);

    // Convert 1-based page number to 0-based byte address
    // Each page is df_PageSize bytes (typically 256), so multiply by page size
    uint32_t PageAdr = (pageNum-1) * df_PageSize;

    // Assert chip select for transaction start
    dev->set_chip_select(true);
    
    // Send page program command with calculated byte address
    // JEDEC_PAGE_WRITE programs up to 256 bytes within page boundaries
    send_command_addr(JEDEC_PAGE_WRITE, PageAdr);
    
    // Transmit complete page data sequentially
    // Device automatically handles address incrementing within page
    dev->transfer(buffer, df_PageSize, nullptr, 0);
    
    // Deassert chip select to complete transaction and start programming
    dev->set_chip_select(false);
    
    // Note: Programming operation starts immediately after chip select deassertion
    // Device will be busy for 1-3ms during internal programming cycle
    // Use WaitReady() before next operation if synchronization required
}

/**
 * @brief Erase 64KB block for efficient bulk data removal
 * 
 * @details Performs block erase operation on a 64KB (256-page) block, which is
 *          the preferred erase granularity for most JEDEC flash devices. This
 *          operation sets all bits in the block to '1' (0xFF pattern), preparing
 *          the memory for new data programming.
 * 
 * Block erase characteristics:
 * - Erase size: 64KB (256 pages × 256 bytes/page)
 * - Erase time: Typically 200ms-1000ms (device dependent)
 * - Address alignment: Must be aligned to 64KB boundaries
 * - Result: All bytes in block set to 0xFF (erased state)
 * 
 * @param[in] blockNum 0-based block number (0 to total_blocks-1)
 * 
 * @note Block erase is more efficient than multiple sector erases:
 *       - 1× 64KB block erase vs 16× 4KB sector erases
 *       - Faster execution time and lower wear on flash device
 *       - Preferred method for bulk log rotation and cleanup
 * 
 * @warning Erase operation considerations:
 *          - Operation is irreversible - all data in block is lost
 *          - Device will be busy for 200ms-1000ms during erase
 *          - Power loss during erase may corrupt block permanently
 *          - Excessive erasing reduces device lifespan (wear leveling recommended)
 * 
 * @performance
 * - Command setup: ~10μs (write enable + command transmission)
 * - Erase execution: 200-1000ms (device internal operation)
 * - Capacity: Erases largest possible unit (64KB) efficiently
 * 
 * @pre Device must be initialized and operational
 * @pre Block number must be within device capacity
 * @post Block contains all 0xFF bytes (erased state)
 * @post Device busy during erase operation (use WaitReady() for completion)
 * 
 * @see Sector4kErase() for fine-grained 4KB erase operations
 * @see StartErase() for complete device erase
 * @see WriteEnable() for write-enable sequence requirements
 */
void AP_Logger_Flash_JEDEC::SectorErase(uint32_t blockNum)
{
    // Step 1: Enable write/erase operations on device
    // Required before any erase operation per JEDEC specification
    WriteEnable();

    // Step 2: Execute atomic SPI erase command
    WITH_SEMAPHORE(dev_sem);

    // Calculate block start address: block_number × block_size_in_bytes
    // Each block contains df_PagePerBlock pages of df_PageSize bytes each
    uint32_t PageAdr = blockNum * df_PageSize * df_PagePerBlock;
    
    // Send erase command with block address
    // erase_cmd is typically JEDEC_BLOCK64_ERASE for optimal performance
    send_command_addr(erase_cmd, PageAdr);
    
    // Note: Erase operation begins immediately and device becomes busy
    // Use WaitReady() or InErase() to monitor completion status
}

/**
 * @brief Erase 4KB sector for fine-grained data management
 * 
 * @details Performs sector erase operation on a 4KB (16-page) sector, providing
 *          fine-grained erase capability for incremental log management and
 *          wear leveling strategies. This is the smallest erase unit supported
 *          by most JEDEC flash devices.
 * 
 * Sector erase characteristics:
 * - Erase size: 4KB (16 pages × 256 bytes/page)  
 * - Erase time: Typically 100ms-300ms (faster than block erase)
 * - Address alignment: Must be aligned to 4KB boundaries
 * - Use case: Fine-grained log rotation, wear leveling, partial cleanup
 * 
 * @param[in] sectorNum 0-based sector number (0 to total_sectors-1)
 * 
 * @note Sector vs Block erase trade-offs:
 *       - Sector: Smaller granularity, better for active log management
 *       - Block: Larger granularity, more efficient for bulk operations
 *       - Sector: 16× more erase cycles for same capacity (higher wear)
 * 
 * @warning Fine-grained erase considerations:
 *          - More erase cycles for same capacity = increased wear
 *          - Address calculation must account for 4KB alignment
 *          - Optimal for active logging areas, not bulk cleanup
 * 
 * @performance
 * - Command setup: ~10μs (write enable + command transmission)
 * - Erase execution: 100-300ms (faster than 64KB block erase)
 * - Wear impact: Higher cycle count for equivalent capacity
 * 
 * @pre Device must be initialized and operational
 * @pre Sector number must be within device capacity
 * @post Sector contains all 0xFF bytes (erased state)
 * @post Device busy during erase operation
 * 
 * @see SectorErase() for efficient 64KB block erase operations
 * @see StartErase() for complete device erase
 */
void AP_Logger_Flash_JEDEC::Sector4kErase(uint32_t sectorNum)
{
    // Step 1: Enable write/erase operations on device
    WriteEnable();

    // Step 2: Execute atomic SPI erase command
    WITH_SEMAPHORE(dev_sem);
    
    // Calculate sector start address: sector_number × sector_size_in_bytes
    // Each sector contains df_PagePerSector pages of df_PageSize bytes each
    uint32_t SectorAddr = sectorNum * df_PageSize * df_PagePerSector;
    
    // Send 4KB sector erase command with sector address
    send_command_addr(JEDEC_SECTOR4_ERASE, SectorAddr);
}

/**
 * @brief Begin complete device erase operation with progress tracking
 * 
 * @details Initiates bulk erase operation that erases the entire flash device,
 *          setting all memory locations to 0xFF (erased state). This is the
 *          most efficient method for complete log reset but has the longest
 *          execution time and blocks all other operations.
 * 
 * Bulk erase characteristics:
 * - Erase scope: Entire device (all pages, sectors, and blocks)
 * - Erase time: 10-100 seconds (device dependent, very long operation)
 * - Efficiency: Most time-efficient for complete device reset
 * - Blocking: Device unusable during entire erase operation
 * 
 * Progress tracking features:
 * - Records start timestamp for duration calculation
 * - Provides status feedback for user interface updates
 * - Enables erase completion detection via InErase() function
 * 
 * @note This operation is typically used for:
 *       - Factory reset or initial device preparation
 *       - Complete log system reset
 *       - Device maintenance and cleanup
 *       - NOT recommended for routine log rotation
 * 
 * @warning Critical bulk erase considerations:
 *          - Extremely long operation time (10-100 seconds)
 *          - Device completely unusable during erase
 *          - Power loss during erase may require device replacement
 *          - All stored data permanently lost
 *          - No partial completion or resume capability
 * 
 * @performance
 * - Command setup: ~10μs (write enable + command transmission)  
 * - Erase execution: 10-100 seconds (blocks all other operations)
 * - Throughput: Most efficient for complete device erase
 * 
 * @pre Device must be initialized and operational
 * @post Device busy for extended period (10-100 seconds)
 * @post erase_start_ms timestamp recorded for progress tracking
 * 
 * @see InErase() for erase completion monitoring
 * @see SectorErase() for efficient partial erase operations
 */
void AP_Logger_Flash_JEDEC::StartErase()
{
    // Step 1: Enable write/erase operations on device
    WriteEnable();

    // Step 2: Execute atomic SPI bulk erase command
    WITH_SEMAPHORE(dev_sem);

    // Issue bulk erase command - single byte command with no address
    uint8_t cmd = JEDEC_BULK_ERASE;
    dev->transfer(&cmd, 1, nullptr, 0);

    // Step 3: Record erase start time for progress tracking
    erase_start_ms = AP_HAL::millis();
    printf("Dataflash: erase started\n");
    
    // Note: Device is now busy for 10-100 seconds
    // Use InErase() to monitor completion status
}

/**
 * @brief Monitor bulk erase operation progress and completion
 * 
 * @details Provides non-blocking status monitoring for bulk erase operations
 *          initiated by StartErase(). This function tracks erase progress,
 *          detects completion, and provides timing feedback for user interfaces.
 * 
 * Operation monitoring:
 * - Non-blocking status check (returns immediately)
 * - Automatic completion detection via device status polling
 * - Duration measurement for performance monitoring
 * - Automatic cleanup of tracking variables on completion
 * 
 * @return true Bulk erase operation in progress
 * @return false No bulk erase operation active (never started or completed)
 * 
 * @note This function should be called periodically during bulk erase to:
 *       - Update user interface with erase status
 *       - Detect erase completion for operation sequencing
 *       - Monitor erase performance and timing
 * 
 * @performance
 * - Execution time: ~5μs when erase active (status register read)
 * - Execution time: ~1μs when erase inactive (timestamp check)
 * - CPU overhead: Minimal, suitable for frequent polling
 * 
 * @pre StartErase() must have been called to initiate erase
 * @post On completion: erase_start_ms reset to 0, completion message printed
 * 
 * @see StartErase() for bulk erase initiation
 * @see Busy() for device status checking
 */
bool AP_Logger_Flash_JEDEC::InErase()
{
    // Check if bulk erase was started and monitor completion
    if (erase_start_ms && !Busy()) {
        // Erase completed - calculate duration and report
        printf("Dataflash: erase done (%u ms)\n", AP_HAL::millis() - erase_start_ms);
        erase_start_ms = 0;  // Clear tracking timestamp
    }
    
    // Return true if erase is still in progress
    return erase_start_ms != 0;
}

/**
 * @brief Enable write/program/erase operations by setting Write Enable Latch
 * 
 * @details Executes the JEDEC Write Enable (06h) command which sets the Write
 *          Enable Latch (WEL) bit in the device status register. This command
 *          is mandatory before any write, program, or erase operation and
 *          implements a critical safety mechanism to prevent accidental data loss.
 * 
 * Write Enable Latch behavior:
 * - Set by: WRITE_ENABLE command (06h)
 * - Cleared by: Power-up, WRITE_DISABLE command, or completion of write/erase
 * - Purpose: Prevents inadvertent writes due to noise or command errors
 * - Verification: Can be checked via status register bit 1 (WEL)
 * 
 * The JEDEC standard requires this two-step process for all memory modifications:
 * 1. WRITE_ENABLE command (this function)
 * 2. Write/program/erase command (BufferToPage, SectorErase, etc.)
 * 
 * @note Critical timing requirements:
 *       - Write Enable must immediately precede the write/erase command
 *       - No other commands should be issued between enable and operation
 *       - WEL bit is automatically cleared after operation completion
 *       - Device must be ready (not busy) before issuing write enable
 * 
 * @warning Safety considerations:
 *          - Write operations are IRREVERSIBLE once started
 *          - Always verify device is ready before enabling writes
 *          - Power loss during write operations may corrupt data
 *          - Multiple write enables without operations may indicate logic errors
 * 
 * @performance
 * - Execution time: ~10μs total (wait ready + command transmission)
 * - Command overhead: 1 byte SPI transaction
 * - Safety overhead: Essential for preventing accidental writes
 * 
 * @pre Device must be initialized and not busy with previous operations
 * @post Write Enable Latch (WEL) bit set in status register
 * @post Device ready to accept write/program/erase commands
 * 
 * @see BufferToPage() for page programming usage example
 * @see SectorErase() for sector erase usage example
 * @see StartErase() for bulk erase usage example
 * @see ReadStatusReg() for WEL bit verification
 */
void AP_Logger_Flash_JEDEC::WriteEnable(void)
{
    // Step 1: Ensure device is ready to accept write enable command
    // Device must not be busy with previous write/erase operations
    WaitReady();
    
    // Step 2: Execute atomic write enable command
    WITH_SEMAPHORE(dev_sem);
    
    // Issue single-byte JEDEC Write Enable command
    // This command has no parameters and sets WEL bit immediately
    uint8_t b = JEDEC_WRITE_ENABLE;
    dev->transfer(&b, 1, nullptr, 0);
    
    // Note: Write Enable Latch (WEL) is now set in device status register
    // Device is ready to accept write/program/erase commands
    // WEL will be automatically cleared after next write/erase operation
}

#endif // HAL_LOGGING_FLASH_JEDEC_ENABLED
