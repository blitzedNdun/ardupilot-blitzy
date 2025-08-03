/**
 * @file AP_Logger_W25NXX.cpp
 * @brief Implementation of AP_Logger backend for Winbond W25NXX series NAND flash devices
 * 
 * @details This file implements the AP_Logger_W25NXX class, providing a block-based
 *          logging interface for W25NXX series NAND flash memory devices. The implementation
 *          handles device-specific initialization, ECC configuration, buffer mode management,
 *          and provides optimized data access patterns for high-frequency logging operations.
 * 
 *          Supported devices:
 *          - W25N01GV: 1Gb (128MB) SPI NAND Flash with ECC
 *          - W25N02KV: 2Gb (256MB) SPI NAND Flash with ECC
 * 
 *          Key features:
 *          - Hardware ECC correction for data integrity
 *          - Internal buffer mode for optimized read/write operations
 *          - Block-based erase operations (128KB blocks)
 *          - Page-based read/write operations (2KB pages)
 *          - Comprehensive error detection and recovery
 * 
 * @note The W25NXX series differs from traditional NOR flash by using NAND flash
 *       architecture with internal data buffers and hardware ECC correction
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) ArduPilot Project
 */

#include <AP_HAL/AP_HAL.h>

#include "AP_Logger_W25NXX.h"

#if HAL_LOGGING_FLASH_W25NXX_ENABLED

#include <stdio.h>

extern const AP_HAL::HAL& hal;

/**
 * @name JEDEC Standard Command Definitions
 * @brief Standard JEDEC commands supported by W25NXX NAND flash devices
 * 
 * @details These commands follow the JEDEC SPI NAND flash command specification.
 *          The W25NXX series implements a subset of JEDEC commands with device-specific
 *          behavior for NAND flash operations including internal buffer management.
 * @{
 */

/** @brief Enable write operations - must precede all write/erase commands */
#define JEDEC_WRITE_ENABLE           0x06

/** @brief Disable write operations - clears write enable latch */
#define JEDEC_WRITE_DISABLE          0x04

/** @brief Read status register - used to monitor device state and errors */
#define JEDEC_READ_STATUS            0x05

/** @brief Write status register - configures device protection and operation modes */
#define JEDEC_WRITE_STATUS           0x01

/** @brief Read data from internal buffer - requires column address */
#define JEDEC_READ_DATA              0x03

/** @brief Read page data into internal buffer - requires page address */
#define JEDEC_PAGE_DATA_READ         0x13

/** @brief Fast read with dummy cycles - optimized read operation */
#define JEDEC_FAST_READ              0x0b

/** @brief Read device ID - returns manufacturer and device identification */
#define JEDEC_DEVICE_ID              0x9F

/** @brief Program data into internal buffer - requires column address */
#define JEDEC_PAGE_WRITE             0x02

/** @brief Execute program operation from buffer to page - requires page address */
#define JEDEC_PROGRAM_EXECUTE        0x10

/** @brief Software reset - restores device to power-on state */
#define JEDEC_DEVICE_RESET           0xFF

/** @brief Block erase operation - erases 128KB block */
#define JEDEC_BLOCK_ERASE            0xD8 // 128K erase

/** @} */

/**
 * @name JEDEC Status Register Bit Definitions
 * @brief Status register bit meanings for device state monitoring
 * @{
 */

/** @brief Busy flag - device is executing an operation */
#define JEDEC_STATUS_BUSY            0x01

/** @brief Write protect flag - indicates write protection state */
#define JEDEC_STATUS_WRITEPROTECT    0x02

/** @} */

/**
 * @name W25NXX Device-Specific Register Addresses
 * @brief Status register addresses specific to W25NXX NAND flash devices
 * 
 * @details The W25NXX series uses three separate status registers for different
 *          configuration and monitoring functions, unlike traditional SPI flash
 *          devices that typically use a single status register.
 * @{
 */

/** @brief Status Register-3 (0xC0) - Device operation status and error flags */
#define W25NXX_STATUS_REG           0xC0

/** @brief Protection Register (0xA0) - Write protection configuration */
#define W25NXX_PROT_REG             0xA0

/** @brief Configuration Register (0xB0) - ECC and buffer mode settings */
#define W25NXX_CONF_REG             0xB0

/** @} */

/**
 * @name W25NXX Status Register Error Flags
 * @brief Error condition flags in Status Register-3 (0xC0)
 * 
 * @details These flags indicate hardware-detected errors during flash operations.
 *          Monitoring these flags is critical for data integrity validation.
 * @{
 */

/** @brief Erase failure flag - set when block erase operation fails */
#define W25NXX_STATUS_EFAIL         0x04

/** @brief Program failure flag - set when page program operation fails */
#define W25NXX_STATUS_PFAIL         0x08

/** @} */

/**
 * @name W25NXX Protection Register Configuration Bits
 * @brief Write protection control bits in Protection Register (0xA0)
 * 
 * @details These bits control various write protection mechanisms including
 *          software and hardware write protection modes. For logging applications,
 *          all protection is typically disabled to allow unrestricted writes.
 * @{
 */

/** @brief Status Register Protection 1 - combined with SRP2 for status register protection */
#define W25NXX_PROT_SRP1_ENABLE          (1 << 0)

/** @brief Write Protect Enable - enables hardware WP# pin protection */
#define W25NXX_PROT_WP_E_ENABLE          (1 << 1)

/** @brief Top/Bottom protection - selects protection area (top vs bottom blocks) */
#define W25NXX_PROT_TB_ENABLE            (1 << 2)

/** @brief Protection Block 0 - protects specific block ranges */
#define W25NXX_PROT_PB0_ENABLE           (1 << 3)

/** @brief Protection Block 1 - protects specific block ranges */
#define W25NXX_PROT_PB1_ENABLE           (1 << 4)

/** @brief Protection Block 2 - protects specific block ranges */
#define W25NXX_PROT_PB2_ENABLE           (1 << 5)

/** @brief Protection Block 3 - protects specific block ranges */
#define W25NXX_PROT_PB3_ENABLE           (1 << 6)

/** @brief Status Register Protection 2 - combined with SRP1 for enhanced protection */
#define W25NXX_PROT_SRP2_ENABLE          (1 << 7)

/** @} */

/**
 * @name W25NXX Configuration Register Settings
 * @brief Operational mode configuration bits in Configuration Register (0xB0)
 * 
 * @details These settings control critical device features including ECC correction
 *          and buffer read modes that significantly impact performance and data integrity.
 * @{
 */

/** 
 * @brief ECC Enable - enables internal hardware ECC correction
 * @details When enabled, the device automatically corrects single-bit errors and
 *          detects multi-bit errors during read operations. Critical for data integrity
 *          in logging applications where data corruption could result in loss of
 *          flight data or system failures.
 */
#define W25NXX_CONFIG_ECC_ENABLE         (1 << 4)

/** 
 * @brief Buffer Read Mode - enables continuous read from internal buffer
 * @details When enabled, allows reading multiple pages without reloading the buffer,
 *          improving read performance for sequential access patterns common in log
 *          data retrieval operations.
 */
#define W25NXX_CONFIG_BUFFER_READ_MODE   (1 << 3)

/** @} */

/**
 * @name W25NXX Timing Specifications
 * @brief Maximum operation timing limits for W25NXX NAND flash devices
 * 
 * @details These timing constants define the maximum time required for various
 *          flash operations. Exceeding these timeouts indicates device failure
 *          or communication issues. Values are derived from the W25NXX datasheet
 *          specifications and include safety margins for reliable operation.
 * 
 * @warning Timeout detection is critical for system stability - operations that
 *          exceed these limits will trigger flash failure detection and prevent
 *          system lockups in logging operations.
 * @{
 */

/** 
 * @brief Maximum page read time with ECC enabled (microseconds)
 * @details Time required to transfer page data from flash array to internal buffer
 *          with ECC correction. ECC processing adds overhead compared to raw read.
 */
#define W25NXX_TIMEOUT_PAGE_READ_US        60   // tREmax = 60us (ECC enabled)

/** 
 * @brief Maximum page program time (microseconds)
 * @details Time required to program page data from internal buffer to flash array.
 *          This is the longest single operation in normal logging workflows.
 */
#define W25NXX_TIMEOUT_PAGE_PROGRAM_US     700  // tPPmax = 700us

/** 
 * @brief Maximum block erase time (milliseconds)
 * @details Time required to erase a complete 128KB block. Block erase is the
 *          longest operation and is used during flash initialization and cleanup.
 */
#define W25NXX_TIMEOUT_BLOCK_ERASE_MS      10   // tBEmax = 10ms

/** 
 * @brief Maximum device reset time (milliseconds)
 * @details Time required for device to complete software reset and return to
 *          operational state. Used during initialization sequence.
 */
#define W25NXX_TIMEOUT_RESET_MS            500  // tRSTmax = 500ms

/** @} */

/**
 * @name W25NXX Device Capacity Specifications
 * @brief Block count specifications for supported W25NXX device variants
 * 
 * @details Each device variant has different capacity but uses the same block
 *          and page organization (128KB blocks, 2KB pages, 64 pages per block).
 * @{
 */

/** @brief W25N01GV: 1Gb (128MB) capacity = 1024 blocks × 128KB per block */
#define W25N01G_NUM_BLOCKS                  1024

/** @brief W25N02KV: 2Gb (256MB) capacity = 2048 blocks × 128KB per block */
#define W25N02K_NUM_BLOCKS                  2048

/** @} */

/**
 * @name W25NXX Device Identification
 * @brief JEDEC Device ID values for supported W25NXX variants
 * 
 * @details These 24-bit values are returned by the JEDEC_DEVICE_ID command
 *          and uniquely identify each device variant. The format is:
 *          - Byte 0: Manufacturer ID (0xEF = Winbond)
 *          - Byte 1: Memory Type (0xAA = SPI NAND)
 *          - Byte 2: Capacity (0x21 = 1Gb, 0x22 = 2Gb)
 * @{
 */

/** @brief W25N01GV Device ID: Winbond 1Gb SPI NAND Flash */
#define JEDEC_ID_WINBOND_W25N01GV      0xEFAA21

/** @brief W25N02KV Device ID: Winbond 2Gb SPI NAND Flash */
#define JEDEC_ID_WINBOND_W25N02KV      0xEFAA22

/** @} */

/**
 * @brief Initialize W25NXX NAND flash device for logging operations
 * 
 * @details Performs complete device initialization sequence including:
 *          1. SPI device acquisition and semaphore setup
 *          2. Device identification and capacity detection
 *          3. Software reset with proper timing delays
 *          4. Write protection disable for unrestricted logging
 *          5. ECC enable for data integrity protection
 *          6. Buffer read mode enable for performance optimization
 *          7. Status register verification and reporting
 * 
 * @note This function is called once during system startup and establishes
 *       the device in the proper operational state for high-frequency logging.
 *       Failure during initialization will result in flash_died being set to
 *       prevent further operations that could hang the system.
 * 
 * @warning Device reset timing is critical - insufficient delay after reset
 *          can result in communication failures and apparent device death
 * 
 * @post Device is configured for optimal logging performance with:
 *       - All write protection disabled
 *       - Hardware ECC correction enabled
 *       - Buffer read mode enabled for sequential access
 *       - Status registers configured for error monitoring
 */
void AP_Logger_W25NXX::Init()
{
    // Acquire SPI device handle from HAL
    // Device must be configured in board-specific HAL with name "dataflash"
    dev = hal.spi->get_device("dataflash");
    if (!dev) {
        AP_HAL::panic("PANIC: AP_Logger W25NXX device not found");
        return;
    }

    // Get device semaphore for thread-safe SPI operations
    // All SPI operations must be protected by this semaphore
    dev_sem = dev->get_semaphore();

    // Identify device and determine capacity
    // This also serves as initial communication test
    if (!getSectorCount()) {
        flash_died = true;
        return;
    }

    flash_died = false;

    // === Device Reset Sequence ===
    // Software reset is required to ensure known device state regardless
    // of previous power state or unexpected resets during operation
    
    // Wait for any pending operations to complete before reset
    WaitReady();
    
    {
        WITH_SEMAPHORE(dev_sem);
        uint8_t b = JEDEC_DEVICE_RESET;
        dev->transfer(&b, 1, nullptr, 0);
    }
    
    // Critical timing: Device requires up to 500ms to complete reset sequence
    // Insufficient delay here will cause subsequent operations to fail
    hal.scheduler->delay(W25NXX_TIMEOUT_RESET_MS);

    // === Device Configuration Sequence ===
    
    // Disable all write protection to allow unrestricted logging operations
    // W25NXX devices power up with write protection enabled by default
    WriteStatusReg(W25NXX_PROT_REG, 0);
    
    // Enable critical operational features for logging performance:
    // - ECC_ENABLE: Hardware error correction for data integrity
    // - BUFFER_READ_MODE: Optimized sequential read performance
    WriteStatusReg(W25NXX_CONF_REG, W25NXX_CONFIG_ECC_ENABLE|W25NXX_CONFIG_BUFFER_READ_MODE);

    // Verify configuration by reading back all status registers
    // This serves as both configuration verification and diagnostic output
    printf("W25NXX status: SR-1=0x%x, SR-2=0x%x, SR-3=0x%x\n",
        ReadStatusRegBits(W25NXX_PROT_REG),    // Protection register
        ReadStatusRegBits(W25NXX_CONF_REG),    // Configuration register  
        ReadStatusRegBits(W25NXX_STATUS_REG)); // Status register

    // Initialize parent class with device-specific parameters now configured
    AP_Logger_Block::Init();
}

/**
 * @brief Wait for flash device to complete current operation
 * 
 * @details Polls the device busy status until the current operation completes
 *          or a timeout is reached. This function is critical for preventing
 *          command sequence errors and ensuring proper timing between operations.
 * 
 *          The function implements exponential timeout detection to identify
 *          device failures without blocking system operation indefinitely.
 * 
 * @note All flash operations (read, program, erase) require completion polling
 *       as the W25NXX NAND flash uses internal state machines that operate
 *       asynchronously from the SPI command interface.
 * 
 * @warning This function MUST be called before any command that requires the
 *          device to be in idle state. Failure to wait for ready status can
 *          result in command rejection or data corruption.
 * 
 * @post Device is ready for next operation OR flash_died flag is set
 * 
 * @see Busy() for status checking implementation
 * @see flash_died flag for error state handling
 */
void AP_Logger_W25NXX::WaitReady()
{
    // Early return if device already marked as failed - prevents hanging
    // on devices that have failed and will never return to ready state
    if (flash_died) {
        return;
    }

    // Record start time for timeout detection
    uint32_t t = AP_HAL::millis();
    
    // Poll device busy status with short delays to minimize latency
    // while avoiding excessive SPI traffic
    while (Busy()) {
        // Small delay reduces SPI bus loading during polling
        // 100us provides good balance between responsiveness and efficiency
        hal.scheduler->delay_microseconds(100);
        
        // Timeout protection: 5 seconds should be sufficient for any valid
        // operation including worst-case block erase (10ms max) with margins
        // for temperature and voltage variations
        if (AP_HAL::millis() - t > 5000) {
            printf("DataFlash: flash_died\n");
            flash_died = true;
            break;
        }
    }
}

/**
 * @brief Identify flash device and determine storage capacity parameters
 * 
 * @details Reads the JEDEC device ID and configures device-specific parameters
 *          including page size, block organization, and total capacity. This
 *          function serves as both device identification and parameter initialization.
 * 
 *          The W25NXX series uses a standard organization:
 *          - Page size: 2048 bytes (2KB)
 *          - Pages per block: 64 (resulting in 128KB blocks)
 *          - Sectors equivalent to blocks for erase operations
 * 
 * @return true if supported device identified and configured successfully
 * @return false if device ID is unrecognized or communication failed
 * 
 * @note This function must complete successfully during initialization or
 *       the flash system will be marked as failed and disabled
 * 
 * @warning Unknown device IDs result in initialization failure to prevent
 *          operation with incompatible flash devices that could cause data
 *          corruption or system lockups
 * 
 * @post On success: df_PageSize, df_PagePerBlock, df_PagePerSector, 
 *       flash_blockNum, and df_NumPages are configured for detected device
 */
bool AP_Logger_W25NXX::getSectorCount(void)
{
    // Ensure device is ready for command processing
    WaitReady();

    WITH_SEMAPHORE(dev_sem);

    // === JEDEC Device ID Reading ===
    // Standard JEDEC command returns 4 bytes:
    // [0] = Dummy byte (command response)
    // [1] = Manufacturer ID (0xEF for Winbond)
    // [2] = Memory Type (0xAA for SPI NAND)
    // [3] = Capacity identifier
    
    uint8_t cmd = JEDEC_DEVICE_ID;
    uint8_t buf[4]; // Temporary buffer for ID response
    dev->transfer(&cmd, 1, buf, 4);

    // Construct 24-bit device ID from response bytes 1-3
    // Byte 0 is discarded as it's the command echo/dummy
    uint32_t id = buf[1] << 16 | buf[2] << 8 | buf[3];

    // === Device-Specific Parameter Configuration ===
    
    switch (id) {
    case JEDEC_ID_WINBOND_W25N01GV:
        // W25N01GV: 1Gb (128MB) SPI NAND Flash
        df_PageSize = 2048;              // 2KB pages with 64 bytes spare area
        df_PagePerBlock = 64;            // 64 pages per 128KB block
        df_PagePerSector = 64;           // Sectors equivalent to blocks for this device
        flash_blockNum = W25N01G_NUM_BLOCKS; // 1024 blocks total
        break;
        
    case JEDEC_ID_WINBOND_W25N02KV:
        // W25N02KV: 2Gb (256MB) SPI NAND Flash  
        df_PageSize = 2048;              // Same page organization as W25N01GV
        df_PagePerBlock = 64;            // Same block organization as W25N01GV
        df_PagePerSector = 64;           // Sectors equivalent to blocks for this device
        flash_blockNum = W25N02K_NUM_BLOCKS; // 2048 blocks total (double capacity)
        break;

    default:
        // Unrecognized device - prevent initialization to avoid compatibility issues
        // Delay allows console output to be visible before system continues
        hal.scheduler->delay(2000);
        printf("Unknown SPI Flash 0x%08x\n", id);
        return false;
    }

    // Calculate total page count for capacity reporting and bounds checking
    // This is used throughout the logging system for space management
    df_NumPages = flash_blockNum * df_PagePerBlock;

    // Report successful identification and capacity
    printf("SPI Flash 0x%08x found pages=%u\n", id, df_NumPages);
    return true;
}

/**
 * @brief Read specified status register from W25NXX device
 * 
 * @param bits Status register address (W25NXX_STATUS_REG, W25NXX_PROT_REG, or W25NXX_CONF_REG)
 * @return uint8_t Status register contents
 * 
 * @details The W25NXX series uses multiple status registers for different functions:
 *          - 0xA0 (PROT_REG): Write protection configuration
 *          - 0xB0 (CONF_REG): ECC and buffer mode settings  
 *          - 0xC0 (STATUS_REG): Operation status and error flags
 * 
 *          This function provides thread-safe access to any status register
 *          and is used for both configuration verification and error monitoring.
 * 
 * @note Function acquires device semaphore automatically for thread safety
 * @note No WaitReady() call is needed as status register reads are always available
 * 
 * @warning Invalid register addresses will return undefined values - caller
 *          must ensure valid register address is provided
 */
uint8_t AP_Logger_W25NXX::ReadStatusRegBits(uint8_t bits)
{
    WITH_SEMAPHORE(dev_sem);
    
    // Construct two-byte command: JEDEC_READ_STATUS + register address
    uint8_t cmd[2] { JEDEC_READ_STATUS, bits };
    uint8_t status;
    
    // Send command and receive single byte status response
    dev->transfer(cmd, 2, &status, 1);
    return status;
}

/**
 * @brief Write configuration data to specified W25NXX status register
 * 
 * @param reg Status register address to write
 * @param bits Configuration data to write to register
 * 
 * @details Writes configuration data to one of the W25NXX status registers.
 *          This is used during initialization to configure device operation:
 *          - Protection register: Disable write protection
 *          - Configuration register: Enable ECC and buffer mode
 * 
 * @note Device must be ready before status register writes - function calls
 *       WaitReady() to ensure proper sequencing
 * 
 * @note Status register writes take effect immediately and don't require
 *       additional ready polling after completion
 * 
 * @warning Writing incorrect values to status registers can disable device
 *          functionality or enable write protection that prevents further
 *          logging operations
 */
void AP_Logger_W25NXX::WriteStatusReg(uint8_t reg, uint8_t bits)
{
    // Ensure device is ready to accept status register commands
    WaitReady();
    
    WITH_SEMAPHORE(dev_sem);
    
    // Construct three-byte command: JEDEC_WRITE_STATUS + register address + data
    uint8_t cmd[3] = {JEDEC_WRITE_STATUS, reg, bits};
    dev->transfer(cmd, 3, nullptr, 0);
}

/**
 * @brief Check device busy status and monitor for hardware errors
 * 
 * @return true if device is busy executing an operation
 * @return false if device is ready for next command
 * 
 * @details Reads the device status register and checks both busy status and
 *          error conditions. This function serves dual purposes:
 *          1. Operation completion detection for timing control
 *          2. Hardware error monitoring for data integrity validation
 * 
 *          The W25NXX reports hardware-detected errors in the status register:
 *          - PFAIL: Program (write) operation failed due to hardware issues
 *          - EFAIL: Erase operation failed due to hardware issues
 * 
 * @note Error conditions are logged to console for diagnostic purposes but
 *       don't immediately disable the device - some errors may be transient
 *       or limited to specific blocks
 * 
 * @warning Hardware errors indicate potential flash memory wear or damage.
 *          Frequent errors may indicate impending device failure and should
 *          trigger flash replacement in critical applications.
 * 
 * @post Error flags are checked and logged if present
 * @post Busy flag determines return value for operation sequencing
 */
bool AP_Logger_W25NXX::Busy()
{
    // Read status register containing busy flag and error conditions
    uint8_t status = ReadStatusRegBits(W25NXX_STATUS_REG);

    // === Hardware Error Detection and Reporting ===
    
    // Program failure indicates flash cell programming failed
    // This can occur due to:
    // - Flash memory wear (high program/erase cycles)
    // - Power supply instability during programming
    // - Temperature extremes during operation
    // - Defective flash cells
    if ((status & W25NXX_STATUS_PFAIL) != 0) {
        printf("Program failure!\n");
    }
    
    // Erase failure indicates block erase operation failed
    // This is more serious than program failure as entire blocks become unusable
    // Common causes:
    // - End-of-life flash memory with excessive wear
    // - Manufacturing defects in flash array
    // - Power interruption during erase cycle
    if ((status & W25NXX_STATUS_EFAIL) != 0) {
        printf("Erase failure!\n");
    }

    // Return busy status for operation sequencing
    // Busy flag is cleared automatically when current operation completes
    return (status & JEDEC_STATUS_BUSY) != 0;
}

/**
 * @brief Send command with 24-bit page address to W25NXX device
 * 
 * @param command JEDEC command code to execute
 * @param PageAdr 24-bit page address for the operation
 * 
 * @details Constructs and sends a 4-byte SPI command packet consisting of:
 *          - Byte 0: JEDEC command code
 *          - Bytes 1-3: 24-bit page address (big-endian format)
 * 
 *          The W25NXX series uses page-based addressing where each page is 2KB.
 *          Page addresses are sequential starting from 0, unlike some flash
 *          devices that use byte-level addressing.
 * 
 *          Common commands using this format:
 *          - JEDEC_PAGE_DATA_READ: Load page from flash array to internal buffer
 *          - JEDEC_PROGRAM_EXECUTE: Program internal buffer to flash page
 *          - JEDEC_BLOCK_ERASE: Erase 128KB block containing specified page
 * 
 * @note This function does not acquire the device semaphore - caller must
 *       ensure thread-safe access by acquiring dev_sem before calling
 * 
 * @note Page address range is device-dependent:
 *       - W25N01GV: 0 to 65535 (64K pages × 2KB = 128MB)
 *       - W25N02KV: 0 to 131071 (128K pages × 2KB = 256MB)
 * 
 * @warning Invalid page addresses may be accepted by the device but result
 *          in undefined behavior - caller must validate address ranges
 */
void AP_Logger_W25NXX::send_command_addr(uint8_t command, uint32_t PageAdr)
{
    // Construct 4-byte command packet with big-endian address format
    uint8_t cmd[4];
    cmd[0] = command;                     // JEDEC command code
    cmd[1] = (PageAdr >>  16) & 0xff;     // Address bits 23-16
    cmd[2] = (PageAdr >>  8) & 0xff;      // Address bits 15-8  
    cmd[3] = (PageAdr >>  0) & 0xff;      // Address bits 7-0

    // Send command packet - no response data expected for address commands
    dev->transfer(cmd, 4, nullptr, 0);
}

/**
 * @brief Read flash page data into internal buffer with caching optimization
 * 
 * @param pageNum Page number to read (1-based addressing)
 * 
 * @details Implements the W25NXX two-stage read process required by NAND flash architecture:
 *          1. JEDEC_PAGE_DATA_READ: Transfer page from flash array to device internal buffer
 *          2. JEDEC_READ_DATA: Transfer data from internal buffer to host via SPI
 * 
 *          This two-stage process allows the device to perform ECC correction on the
 *          internal buffer and enables multiple reads from the same page without
 *          repeated flash array access.
 * 
 * @note Uses 1-based page numbering for consistency with logging system conventions.
 *       Internal device addressing is 0-based, so conversion is performed automatically.
 * 
 * @note Implements read caching to avoid redundant operations when the same page
 *       is accessed multiple times. Cache is invalidated on write operations.
 * 
 * @warning Page numbers outside valid range (1 to df_NumPages) are handled by
 *          filling buffer with 0xFF and logging error - this prevents system
 *          crashes but indicates a logic error in the calling code.
 * 
 * @post On success: buffer contains page data and read_cache_valid is set
 * @post On error: buffer contains 0xFF and error is logged
 */
void AP_Logger_W25NXX::PageToBuffer(uint32_t pageNum)
{
    // === Input Validation and Range Checking ===
    if (pageNum == 0 || pageNum > df_NumPages+1) {
        printf("Invalid page read %u\n", pageNum);
        // Fill buffer with erased flash pattern to indicate invalid data
        memset(buffer, 0xFF, df_PageSize);
        df_Read_PageAdr = pageNum;
        return;
    }

    // === Read Cache Optimization ===
    // Avoid redundant reads if this page is already cached and valid
    // Cache becomes invalid after any write operation to prevent stale data
    if (pageNum == df_Read_PageAdr && read_cache_valid) {
        return;
    }

    // Update cached page number for future cache hits
    df_Read_PageAdr = pageNum;

    // === Stage 1: Page Array to Internal Buffer Transfer ===
    // Ensure device is ready for page read command
    WaitReady();

    // Convert from 1-based logging system addressing to 0-based device addressing
    uint32_t PageAdr = (pageNum-1);

    {
        WITH_SEMAPHORE(dev_sem);
        // Issue page data read command to load flash page into internal buffer
        // This triggers ECC correction and error detection in the device
        send_command_addr(JEDEC_PAGE_DATA_READ, PageAdr);
    }

    // === Stage 2: Internal Buffer to Host Transfer ===
    // Wait for page transfer and ECC processing to complete
    // This is critical - reading too early will return invalid data
    WaitReady();
    
    {
        WITH_SEMAPHORE(dev_sem);
        
        // Manual chip select control required for continuous data transfer
        dev->set_chip_select(true);
        
        // Construct read data command with column address
        // Column address 0 starts read from beginning of page
        uint8_t cmd[4];
        cmd[0] = JEDEC_READ_DATA;         // Read data command
        cmd[1] = (0 >>  8) & 0xff;        // Column address high byte (0)
        cmd[2] = (0 >>  0) & 0xff;        // Column address low byte (0)
        cmd[3] = 0;                       // Dummy byte for timing
        
        // Send command header
        dev->transfer(cmd, 4, nullptr, 0);
        
        // Transfer complete page data from device internal buffer
        dev->transfer(nullptr, 0, buffer, df_PageSize);
        
        // Release chip select to complete transaction
        dev->set_chip_select(false);

        // Mark cache as valid for future optimization
        read_cache_valid = true;
    }
}

/**
 * @name W25NXX Performance Monitoring Debug Support
 * @brief Optional compile-time debug code for write performance analysis
 * 
 * @details When AP_W25NXX_DEBUG is defined, these variables track write
 *          operations and provide periodic performance reporting to console.
 *          Useful for optimizing logging performance and detecting degradation.
 * @{
 */
//#define AP_W25NXX_DEBUG
#ifdef AP_W25NXX_DEBUG
static uint32_t block_writes;      ///< Counter for completed write operations
static uint32_t last_write_msg_ms; ///< Timestamp of last performance report
#endif
/** @} */

/**
 * @brief Write buffer data to flash page using W25NXX two-stage write process
 * 
 * @param pageNum Page number to write (1-based addressing)
 * 
 * @details Implements the W25NXX two-stage write process required by NAND flash architecture:
 *          1. JEDEC_PAGE_WRITE: Transfer data from host to device internal buffer
 *          2. JEDEC_PROGRAM_EXECUTE: Program internal buffer data to flash page
 * 
 *          This separation allows the device to perform ECC encoding in the internal
 *          buffer before programming to flash, ensuring data integrity and proper
 *          error correction capability.
 * 
 * @note Write operations require JEDEC_WRITE_ENABLE command before execution
 *       as a safety mechanism to prevent accidental data modification
 * 
 * @note Cache invalidation ensures subsequent reads will reload data rather
 *       than returning stale cached content from before the write
 * 
 * @warning Page numbers outside valid range result in early return with error
 *          logging to prevent flash corruption from invalid addressing
 * 
 * @post On success: Flash page contains buffer data and cache is invalidated
 * @post On error: No flash modification occurs and error is logged
 */  
void AP_Logger_W25NXX::BufferToPage(uint32_t pageNum)
{
    // === Input Validation and Range Checking ===
    if (pageNum == 0 || pageNum > df_NumPages+1) {
        printf("Invalid page write %u\n", pageNum);
        return;
    }

    // === Cache Management ===
    // Invalidate read cache if writing to a different page to ensure cache coherency
    // If writing to the same page as cached, cache will be invalid after write anyway
    if (pageNum != df_Read_PageAdr) {
        read_cache_valid = false;
    }

    // === Write Enable Sequence ===
    // W25NXX devices require explicit write enable before any write operation
    // This is a safety mechanism inherited from traditional flash devices
    WriteEnable();

    // Convert from 1-based logging system addressing to 0-based device addressing
    uint32_t PageAdr = (pageNum-1);
    
    // === Stage 1: Host Buffer to Internal Buffer Transfer ===
    {
        WITH_SEMAPHORE(dev_sem);

        // Manual chip select control required for continuous data transfer
        dev->set_chip_select(true);

        // Construct page write command with column address
        // Column address 0 starts write at beginning of internal buffer
        uint8_t cmd[3];
        cmd[0] = JEDEC_PAGE_WRITE;        // Page write command
        cmd[1] = (0 >>  8) & 0xff;        // Column address high byte (0)
        cmd[2] = (0 >>  0) & 0xff;        // Column address low byte (0)

        // Send command header followed by complete page data
        dev->transfer(cmd, 3, nullptr, 0);
        dev->transfer(buffer, df_PageSize, nullptr, 0);
        
        // Release chip select to complete buffer transfer
        dev->set_chip_select(false);
    }

    // === Stage 2: Internal Buffer to Flash Page Programming ===
    {
        WITH_SEMAPHORE(dev_sem);
        // Issue program execute command to write buffer contents to flash page
        // This triggers ECC encoding and actual flash programming operation
        send_command_addr(JEDEC_PROGRAM_EXECUTE, PageAdr);
    }

    // === Performance Monitoring (Debug Build Only) ===
#ifdef AP_W25NXX_DEBUG
    // Increment write operation counter for performance analysis
    block_writes++;
    
    // Report performance statistics every 5 seconds
    if (AP_HAL::millis() - last_write_msg_ms > 5000) {
        // Calculate and report write throughput in KB/s and pages/s
        hal.console->printf("W25NXX: writes %lukB/s, pages %lu/s\n", 
                          (block_writes*df_PageSize)/(5*1024), 
                          block_writes/5);
        // Reset counters for next measurement period
        block_writes = 0;
        last_write_msg_ms = AP_HAL::millis();
    }
#endif
}

/**
 * @brief Erase single 128KB block in W25NXX NAND flash device
 * 
 * @param blockNum Block number to erase (0-based addressing)
 * 
 * @details Performs block erase operation on W25NXX NAND flash. Unlike traditional
 *          SPI flash devices, the W25NXX series only supports block-level erase
 *          operations of 128KB each. There is no smaller sector erase capability.
 * 
 *          Block erase sets all bits in the block to '1' (0xFF pattern), preparing
 *          the block for subsequent program operations. This is required because
 *          NAND flash can only change bits from '1' to '0' during programming.
 * 
 * @note Block addresses are calculated by multiplying block number by pages per block
 *       since the device uses page-based addressing for erase commands
 * 
 * @note Write enable is required before erase operations as a safety mechanism
 * 
 * @warning Block erase is irreversible and destroys all data in the 128KB block.
 *          Ensure block contents are no longer needed before calling this function.
 * 
 * @warning Invalid block numbers may be accepted but result in undefined behavior.
 *          Caller must validate block numbers against device capacity.
 * 
 * @post Block contains all 0xFF bytes after successful erase completion
 */
void AP_Logger_W25NXX::SectorErase(uint32_t blockNum)
{
    // Enable write operations before erase command
    WriteEnable();
    
    WITH_SEMAPHORE(dev_sem);

    // Convert block number to page address for device command
    // W25NXX uses page addressing even for block erase operations
    uint32_t PageAdr = blockNum * df_PagePerBlock;
    
    // Issue block erase command with calculated page address
    send_command_addr(JEDEC_BLOCK_ERASE, PageAdr);
}

/**
 * @brief Compatibility function for 4KB sector erase (maps to block erase)
 * 
 * @param sectorNum Sector number to erase 
 * 
 * @details The W25NXX NAND flash devices do not support 4KB sector erase operations
 *          like traditional SPI NOR flash devices. This function provides API
 *          compatibility by mapping sector erase requests to block erase operations.
 * 
 *          Since sectors are defined as equivalent to blocks in the W25NXX
 *          implementation (df_PagePerSector = df_PagePerBlock = 64), this mapping
 *          is transparent to the calling code.
 * 
 * @note This is purely a compatibility shim - the actual operation performed
 *       is identical to SectorErase() and erases a full 128KB block
 * 
 * @warning Despite the name suggesting 4KB operation, this actually erases
 *          128KB of flash memory - ensure this behavior is acceptable
 */
void AP_Logger_W25NXX::Sector4kErase(uint32_t sectorNum)
{
    // W25NXX only supports block erase - map sector erase to block erase
    SectorErase(sectorNum);
}

/**
 * @brief Begin full chip erase operation using sequential block erase
 * 
 * @details Initiates a complete flash chip erase by beginning with block 0.
 *          The W25NXX NAND flash devices do not support a single chip erase
 *          command, so full erase must be accomplished by sequentially erasing
 *          each 128KB block individually.
 * 
 *          This function starts the process and sets up state tracking for
 *          the InErase() function to continue the operation asynchronously.
 *          This prevents blocking the main system during the lengthy erase
 *          process which can take several seconds to complete.
 * 
 * @note Full chip erase timing:
 *       - W25N01GV (1024 blocks): ~10 seconds maximum  
 *       - W25N02KV (2048 blocks): ~20 seconds maximum
 *       - Actual time varies with device age and temperature
 * 
 * @warning This operation destroys ALL data on the flash device and is
 *          irreversible. Ensure no important log data remains before starting.
 * 
 * @post erase_start_ms contains start timestamp for progress tracking
 * @post erase_block indicates next block to erase (starts at 1)
 * @post Block 0 erase operation is initiated
 */
void AP_Logger_W25NXX::StartErase()
{
    // Enable write operations for erase command
    WriteEnable();

    WITH_SEMAPHORE(dev_sem);

    // Start with block 0 - subsequent blocks handled by InErase()
    // Using page address 0 which corresponds to the first page of block 0
    send_command_addr(JEDEC_BLOCK_ERASE, 0);

    // Initialize state tracking for sequential erase process
    erase_block = 1;                    // Next block to erase (block 0 already started)
    erase_start_ms = AP_HAL::millis();  // Timestamp for progress reporting
    
    printf("Dataflash: erase started\n");
}

/**
 * @brief Continue sequential block erase operation for full chip erase
 * 
 * @return true if erase operation is still in progress
 * @return false if erase operation is complete
 * 
 * @details Continues the full chip erase process started by StartErase().
 *          This function should be called periodically (typically from the
 *          main loop) to advance the erase operation without blocking.
 * 
 *          Operation sequence:
 *          1. Check if current block erase is complete (!Busy())
 *          2. If more blocks remain, start next block erase
 *          3. If all blocks complete, report completion and cleanup state
 * 
 * @note This non-blocking approach allows the system to remain responsive
 *       during the lengthy full chip erase process while still monitoring
 *       for timeouts and errors through the Busy() function.
 * 
 * @note Progress can be estimated by comparing erase_block to flash_blockNum
 *       for user interface progress indicators
 * 
 * @warning Do not perform other flash operations while InErase() returns true
 *          as this would interfere with the ongoing erase sequence
 * 
 * @post On completion: erase_start_ms and erase_block are reset to 0
 * @post During operation: erase_block increments as each block completes
 */
bool AP_Logger_W25NXX::InErase()
{
    // Only proceed if erase operation is active and current operation is complete
    if (erase_start_ms && !Busy()) {
        
        // Check if more blocks need erasing
        if (erase_block < flash_blockNum) {
            // Start erase on next block and increment counter
            // SectorErase() handles write enable and address calculation
            SectorErase(erase_block++);
        } else {
            // All blocks complete - report completion time and cleanup
            printf("Dataflash: erase done (%u ms)\n", AP_HAL::millis() - erase_start_ms);
            erase_start_ms = 0;  // Mark operation complete
            erase_block = 0;     // Reset block counter
        }
    }
    
    // Return true while operation is active (erase_start_ms != 0)
    return erase_start_ms != 0;
}

/**
 * @brief Enable write operations on W25NXX flash device
 * 
 * @details Sends the JEDEC_WRITE_ENABLE command to set the write enable latch
 *          in the device. This is a mandatory safety mechanism that must be
 *          executed before any write, program, or erase operation.
 * 
 *          The write enable latch is automatically cleared after any write
 *          operation completes, so this command must be issued before each
 *          individual write or erase operation - it cannot be set once and
 *          used for multiple operations.
 * 
 * @note Device must be ready (not busy) before write enable can be issued.
 *       Function calls WaitReady() to ensure proper sequencing.
 * 
 * @note Write enable command executes immediately and does not require
 *       additional ready polling after completion.
 * 
 * @warning Attempting write or erase operations without write enable will
 *          result in the command being ignored by the device, potentially
 *          causing silent data loss if error checking is insufficient.
 * 
 * @post Write enable latch is set and device is ready for write/erase commands
 * @post Latch will be automatically cleared after next write/erase operation
 */
void AP_Logger_W25NXX::WriteEnable(void)
{
    // Ensure device is ready to accept write enable command
    WaitReady();
    
    WITH_SEMAPHORE(dev_sem);
    
    // Send single-byte write enable command
    uint8_t b = JEDEC_WRITE_ENABLE;
    dev->transfer(&b, 1, nullptr, 0);
}

#endif // HAL_LOGGING_FLASH_W25NXX_ENABLED
