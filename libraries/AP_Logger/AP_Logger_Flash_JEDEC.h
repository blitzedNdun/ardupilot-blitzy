/**
 * @file AP_Logger_Flash_JEDEC.h
 * @brief JEDEC-compatible SPI DataFlash logging backend interface
 * 
 * @details This header defines the AP_Logger_Flash_JEDEC class, which provides
 *          high-performance data logging capabilities for JEDEC-compatible SPI
 *          flash memory devices. The implementation supports industry-standard
 *          JEDEC flash commands and protocols, enabling reliable data storage
 *          for flight logging at rates up to 1000Hz.
 * 
 *          The JEDEC flash backend is optimized for real-time autonomous vehicle
 *          control systems, providing deterministic write performance while
 *          managing flash device characteristics such as erase block boundaries,
 *          page programming constraints, and device-specific timing requirements.
 * 
 * @note This implementation requires SPI flash devices that comply with JEDEC
 *       specification JESD216 for Serial Flash Discoverable Parameters (SFDP)
 *       and support standard JEDEC command protocols including:
 *       - Device identification commands (0x9F, 0xAB, 0x90)
 *       - Read operations (0x03, 0x0B, 0x6B, 0xEB)
 *       - Program operations (0x02, 0x32, 0x12)
 *       - Erase operations (0x20, 0x52, 0xD8, 0xC7)
 *       - Status register access (0x05, 0x35, 0x15)
 *       - 4-byte addressing mode (0xB7, 0xE9)
 * 
 * @warning This class operates in real-time context with microsecond timing
 *          constraints. SPI bus sharing with other devices must be carefully
 *          coordinated to prevent timing violations that could affect flight
 *          control performance. Flash operations must complete within strict
 *          deadlines to maintain logging data integrity.
 * 
 * @warning Flash memory has limited write/erase cycles (typically 10,000-100,000
 *          cycles per block). The implementation includes wear leveling through
 *          the base AP_Logger_Block class, but excessive logging rates or improper
 *          configuration can reduce device lifespan.
 * 
 * @see AP_Logger_Block for base class block-oriented logging implementation
 * @see JEDEC Standard JESD216 for Serial Flash Discoverable Parameters
 * @see SPI flash device datasheets for device-specific timing requirements
 * 
 * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h
 */
#pragma once

#include <AP_HAL/AP_HAL.h>

#include "AP_Logger_Block.h"

#if HAL_LOGGING_FLASH_JEDEC_ENABLED

/**
 * @class AP_Logger_Flash_JEDEC
 * @brief JEDEC-compatible SPI DataFlash logging backend implementation
 * 
 * @details This class provides a complete logging backend for JEDEC-compatible SPI
 *          flash memory devices, implementing high-performance data storage for
 *          ArduPilot's flight logging system. The implementation handles device
 *          detection, initialization, and all flash memory operations required
 *          for reliable data logging in autonomous vehicle applications.
 * 
 *          Key features include:
 *          - Automatic JEDEC device detection and configuration
 *          - Support for both 3-byte and 4-byte addressing modes
 *          - Optimized SPI communication with DMA where available
 *          - Hardware-specific timing optimization for various flash devices
 *          - Robust error handling and device failure detection
 *          - Real-time performance optimized for control loop integration
 * 
 * @note Device Compatibility: Supports JEDEC-compatible SPI flash devices including:
 *       - Winbond W25Q series (W25Q16, W25Q32, W25Q64, W25Q128, W25Q256)
 *       - Macronix MX25L series (MX25L1606E, MX25L3206E, MX25L6406E, MX25L12806E)
 *       - Micron M25P series (M25P16, M25P32, M25P64, M25P128)
 *       - Spansion S25FL series (S25FL032, S25FL064, S25FL128, S25FL256)
 *       - ISSI IS25LP/IS25WP series with JEDEC parameter support
 * 
 * @note Performance Characteristics:
 *       - Page program time: 0.4-3ms (device dependent)
 *       - Sector erase time: 30-300ms (4KB sectors)
 *       - Block erase time: 150ms-2s (64KB blocks)
 *       - SPI clock rates: Up to 133MHz (device and board dependent)
 *       - Sustained write rate: Up to 1000Hz logging frequency
 * 
 * @warning Real-time Constraints: This implementation operates within ArduPilot's
 *          real-time control loops with strict timing requirements. Flash operations
 *          are performed asynchronously where possible, but device initialization
 *          and status checking occur in real-time context and must complete within
 *          microsecond deadlines to maintain flight control performance.
 * 
 * @warning SPI Bus Sharing: If multiple devices share the SPI bus, proper
 *          synchronization through HAL semaphores is critical. Unsynchronized
 *          bus access can corrupt flash operations and cause logging failures.
 *          The dev_sem semaphore must be held for all SPI transactions.
 * 
 * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:12-47
 */
class AP_Logger_Flash_JEDEC : public AP_Logger_Block {
public:
    /**
     * @brief Constructor for JEDEC flash logging backend
     * 
     * @details Initializes the JEDEC flash logger instance with references to the
     *          frontend logger and message writer. The constructor performs minimal
     *          initialization; full device setup occurs in Init().
     * 
     * @param[in] front Reference to the main AP_Logger frontend instance
     * @param[in] writer Pointer to the log message writer for startup messages
     * 
     * @note This constructor is typically called by the probe() method during
     *       automatic backend detection and should not be called directly.
     * 
     * @see Init() for complete device initialization procedure
     * @see probe() for automatic backend detection and instantiation
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:14-15
     */
    AP_Logger_Flash_JEDEC(AP_Logger &front, LoggerMessageWriter_DFLogStart *writer) :
        AP_Logger_Block(front, writer) {}

    /**
     * @brief Static factory method for JEDEC flash backend detection
     * 
     * @details Attempts to create and initialize a JEDEC flash logging backend.
     *          This method is called during the automatic backend probing process
     *          to detect available flash devices and create appropriate backend
     *          instances. The method performs basic allocation but full device
     *          detection occurs in the Init() method.
     * 
     * @param[in] front Reference to the main AP_Logger frontend instance
     * @param[in] ls Pointer to the log startup message writer
     * 
     * @return Pointer to newly created AP_Logger_Backend instance, or nullptr
     *         if allocation fails. Device compatibility is determined in Init().
     * 
     * @note Memory Allocation: Uses NEW_NOTHROW to handle low-memory conditions
     *       gracefully. If allocation fails, the logger system will try other
     *       available backends or fall back to memory-only logging.
     * 
     * @note This method only allocates the backend instance; actual device
     *       probing and initialization occur in the Init() method called later
     *       during the logging system startup sequence.
     * 
     * @see Init() for device detection and configuration
     * @see AP_Logger::backend_probe_order for backend detection sequence
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:16-19
     */
    static AP_Logger_Backend  *probe(AP_Logger &front,
                                     LoggerMessageWriter_DFLogStart *ls) {
        return NEW_NOTHROW AP_Logger_Flash_JEDEC(front, ls);
    }

    /**
     * @brief Initialize JEDEC flash device and configure logging backend
     * 
     * @details Performs complete initialization of the JEDEC flash device including:
     *          - SPI device acquisition and configuration
     *          - JEDEC device identification and parameter reading
     *          - Device capability detection (page size, sector count, addressing mode)
     *          - Flash memory layout configuration for logging
     *          - Device-specific optimization based on manufacturer and model
     * 
     *          The initialization process includes reading the JEDEC device ID,
     *          parsing Serial Flash Discoverable Parameters (SFDP) when available,
     *          and configuring the device for optimal logging performance.
     * 
     * @note JEDEC Detection Sequence:
     *       1. Acquire SPI device from HAL with appropriate speed/mode settings
     *       2. Read JEDEC ID using command 0x9F (24-bit manufacturer/device ID)
     *       3. Determine device capacity and addressing mode requirements
     *       4. Configure sector and page parameters for block logging
     *       5. Verify device write/read functionality with test patterns
     *       6. Set up device-specific optimizations and timing parameters
     * 
     * @note Device Configuration: Sets up the following device parameters:
     *       - df_PageSize: Flash page size (typically 256 bytes)
     *       - df_PagePerSector: Pages per 4KB erase sector (typically 16)
     *       - df_PagePerBlock: Pages per 64KB erase block (typically 256)
     *       - df_NumPages: Total device capacity in pages
     *       - use_32bit_address: Whether device requires 4-byte addressing
     * 
     * @warning Initialization Timing: This method may take several milliseconds
     *          to complete due to SPI transactions and device detection. It
     *          should only be called during system startup, not in real-time
     *          control loops.
     * 
     * @warning Device Failure: If initialization fails due to device detection
     *          failure or SPI communication errors, the flash_died flag is set
     *          and the backend becomes inactive. The logging system will attempt
     *          to use alternative backends or memory-only logging.
     * 
     * @see getSectorCount() for device capacity detection implementation
     * @see Enter4ByteAddressMode() for addressing mode configuration
     * @see CardInserted() for device health status checking
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:20
     */
    void              Init(void) override;

    /**
     * @brief Check if flash device is present and functional
     * 
     * @details Determines whether the JEDEC flash device is available for logging
     *          operations. This method provides the logging system with real-time
     *          status information about device availability and health.
     * 
     * @return true if flash device is operational and has valid capacity configuration
     * @return false if device initialization failed or device has become unresponsive
     * 
     * @note Health Monitoring: The return value reflects two critical conditions:
     *       - flash_died flag indicates permanent device failure or SPI communication loss
     *       - df_NumPages > 0 confirms successful device capacity detection and configuration
     * 
     * @note Real-time Performance: This method is called frequently during logging
     *          operations and must execute quickly without SPI transactions. It
     *          relies on cached status information updated during initialization
     *          and error handling rather than polling the device directly.
     * 
     * @warning Device Failure Detection: Once flash_died is set due to communication
     *          errors or device failures, it is not automatically cleared. The
     *          logging system must be restarted to attempt device re-initialization.
     * 
     * @see Init() for device detection and df_NumPages initialization
     * @see flash_died flag documentation for failure condition details
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:21
     */
    bool              CardInserted() const override { return !flash_died && df_NumPages > 0; }

private:
    /**
     * @brief Write data buffer to flash memory page
     * 
     * @details Implements the abstract BufferToPage interface from AP_Logger_Block,
     *          transferring data from the internal write buffer to the specified
     *          flash memory page using JEDEC page program commands. This method
     *          handles the complete page programming sequence including write
     *          enable, address setup, data transmission, and completion polling.
     * 
     * @param[in] PageAdr Target page address for the write operation (page-aligned)
     * 
     * @note JEDEC Page Program Protocol:
     *       1. Send Write Enable command (0x06) to unlock device for programming
     *       2. Send Page Program command (0x02 or 0x12 for quad mode)
     *       3. Transmit 3-byte or 4-byte address depending on device configuration
     *       4. Stream page data (up to df_PageSize bytes, typically 256)
     *       5. Monitor status register until programming completes (WIP bit clear)
     * 
     * @note Addressing Mode: Uses either 3-byte addressing (24-bit) for devices
     *       ≤16MB or 4-byte addressing (32-bit) for larger devices. The addressing
     *       mode is determined during initialization and stored in use_32bit_address.
     * 
     * @warning Page Boundary: Data must not cross page boundaries. The caller
     *          (AP_Logger_Block) ensures data fits within a single page. Writing
     *          across page boundaries can cause data corruption or unpredictable
     *          device behavior.
     * 
     * @warning Programming Time: Page programming typically takes 0.4-3ms depending
     *          on device specifications. This method blocks until programming
     *          completes, which may affect real-time performance if called from
     *          high-frequency loops.
     * 
     * @see WriteEnable() for write unlock procedure
     * @see WaitReady() for programming completion detection
     * @see send_command_addr() for address transmission protocol
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:24
     */
    void              BufferToPage(uint32_t PageAdr) override;

    /**
     * @brief Read flash memory page to data buffer
     * 
     * @details Implements the abstract PageToBuffer interface from AP_Logger_Block,
     *          reading data from the specified flash memory page into the internal
     *          read buffer using JEDEC read commands. Supports both standard read
     *          and fast read modes depending on device capabilities and performance
     *          requirements.
     * 
     * @param[in] PageAdr Source page address for the read operation (page-aligned)
     * 
     * @note JEDEC Read Protocol Options:
     *       - Standard Read (0x03): Lower speed, single SPI mode, no dummy cycles
     *       - Fast Read (0x0B): Higher speed, requires 8 dummy cycles
     *       - Dual/Quad Read (0x6B/0xEB): Multi-lane SPI for maximum throughput
     *       Command selection based on device capabilities and HAL SPI configuration
     * 
     * @note Read Caching: The implementation may cache recently read pages to
     *       improve performance for sequential or repeated access patterns.
     *       The read_cache_valid flag tracks cache state validity.
     * 
     * @note Performance Optimization: Read operations are significantly faster
     *       than write operations (typically <1ms vs 0.4-3ms) and do not require
     *       status polling. However, SPI bus acquisition and address setup still
     *       introduce latency that affects real-time performance.
     * 
     * @warning Addressing Consistency: Must use the same addressing mode (3-byte
     *          vs 4-byte) as established during device initialization. Mixed
     *          addressing modes can cause read failures or data corruption.
     * 
     * @see send_command_addr() for read command and address transmission
     * @see ReadStatusReg() for device status verification
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:25
     */
    void              PageToBuffer(uint32_t PageAdr) override;

    /**
     * @brief Erase 64KB block sector
     * 
     * @details Performs block erase operation on a 64KB sector using JEDEC block
     *          erase commands. This is the most efficient erase operation for
     *          large-scale data deletion, typically used during log rotation or
     *          device formatting operations.
     * 
     * @param[in] SectorAdr Block-aligned address for erase operation (64KB boundary)
     * 
     * @note JEDEC Block Erase Protocol:
     *       1. Send Write Enable command (0x06) to unlock device for erase
     *       2. Send Block Erase command (0xD8 for 64KB blocks)
     *       3. Transmit block address (must be block-aligned)
     *       4. Monitor status register until erase completes (typically 150ms-2s)
     * 
     * @note Erase Granularity: 64KB block erase affects all pages within the
     *       target block (typically 256 pages of 256 bytes each). All data
     *       within the erased block is set to 0xFF (unprogrammed state).
     * 
     * @warning Erase Time: Block erase operations take significant time (150ms-2s)
     *          and block all other flash operations during execution. The method
     *          does not wait for completion; use WaitReady() or Busy() to check
     *          erase progress.
     * 
     * @warning Block Alignment: The sector address must be aligned to 64KB boundaries.
     *          Unaligned addresses may cause unpredictable erase behavior or
     *          device errors. The caller is responsible for proper alignment.
     * 
     * @see Sector4kErase() for smaller 4KB sector erase operations
     * @see WriteEnable() for erase unlock procedure
     * @see InErase() for erase completion checking
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:26
     */
    void              SectorErase(uint32_t SectorAdr) override;

    /**
     * @brief Erase 4KB subsector
     * 
     * @details Performs subsector erase operation on a 4KB sector using JEDEC
     *          subsector erase commands. This provides finer granularity than
     *          64KB block erase, useful for selective data deletion and wear
     *          leveling operations with minimal impact on surrounding data.
     * 
     * @param[in] SectorAdr Subsector-aligned address for erase operation (4KB boundary)
     * 
     * @note JEDEC Subsector Erase Protocol:
     *       1. Send Write Enable command (0x06) to unlock device for erase
     *       2. Send Subsector Erase command (0x20 for 4KB subsectors)
     *       3. Transmit subsector address (must be 4KB-aligned)
     *       4. Monitor status register until erase completes (typically 30-300ms)
     * 
     * @note Erase Granularity: 4KB subsector erase affects fewer pages than block
     *       erase (typically 16 pages of 256 bytes each), providing better
     *       granularity for partial data deletion and wear management.
     * 
     * @note Performance Trade-off: Subsector erase is faster than block erase
     *       but slower per byte erased. Choose based on the required granularity
     *       and performance requirements.
     * 
     * @warning Subsector Alignment: The sector address must be aligned to 4KB
     *          boundaries. Some devices may support smaller subsector sizes
     *          (1KB, 2KB) but 4KB is the JEDEC standard minimum.
     * 
     * @warning Erase Completion: Like block erase, this operation is asynchronous
     *          and requires status polling to determine completion. Use Busy()
     *          or WaitReady() to ensure erase completion before subsequent operations.
     * 
     * @see SectorErase() for larger 64KB block erase operations
     * @see WriteEnable() for erase unlock procedure
     * @see Busy() for erase progress monitoring
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:27
     */
    void              Sector4kErase(uint32_t SectorAdr) override;

    /**
     * @brief Initiate full device erase operation
     * 
     * @details Starts a complete device erase (chip erase) operation that erases
     *          all data on the flash device. This is the most efficient method
     *          for complete device formatting but renders all stored data
     *          unrecoverable. The operation is asynchronous and may take several
     *          seconds to minutes depending on device capacity.
     * 
     * @note JEDEC Chip Erase Protocol:
     *       1. Send Write Enable command (0x06) to unlock device for erase
     *       2. Send Chip Erase command (0xC7 or 0x60, device dependent)
     *       3. No address required for full device erase
     *       4. Monitor status register until erase completes (seconds to minutes)
     * 
     * @note Erase Time Estimates:
     *       - 1MB devices: ~2-10 seconds
     *       - 4MB devices: ~8-40 seconds  
     *       - 16MB devices: ~30-160 seconds
     *       - 32MB+ devices: ~60-320+ seconds
     *       Actual times vary significantly by manufacturer and device model
     * 
     * @warning Data Loss: This operation permanently erases ALL data on the device.
     *          Ensure critical flight logs are downloaded before initiating chip
     *          erase. There is no recovery mechanism for erased data.
     * 
     * @warning Extended Operation Time: Chip erase operations can take many minutes
     *          for large devices. The device is completely unavailable during this
     *          time, preventing all logging operations. Plan erase operations
     *          during maintenance periods, not active flight operations.
     * 
     * @note Erase State Tracking: Sets erase_start_ms timestamp and erase_cmd
     *       to track operation progress and type. Use InErase() to monitor
     *       completion status.
     * 
     * @see InErase() for erase completion monitoring
     * @see WriteEnable() for erase unlock procedure
     * @see Busy() for device status checking during erase
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:28
     */
    void              StartErase() override;

    /**
     * @brief Check if erase operation is in progress
     * 
     * @details Determines whether a previously initiated erase operation (sector,
     *          block, or chip erase) is still in progress. This method provides
     *          non-blocking status checking for asynchronous erase operations,
     *          enabling the logging system to coordinate other operations and
     *          provide progress feedback.
     * 
     * @return true if erase operation is currently active
     * @return false if no erase operation is running or erase has completed
     * 
     * @note Erase Monitoring: Combines multiple indicators to determine erase status:
     *       - erase_start_ms timestamp to track operation duration
     *       - Device status register WIP (Work In Progress) bit
     *       - Device-specific timeout values based on erase type and capacity
     * 
     * @note Performance Optimization: Minimizes SPI transactions by using cached
     *       timing information when possible. Only polls device status register
     *       when erase timeout periods are approached or exceeded.
     * 
     * @note Timeout Handling: If erase operations exceed expected completion times,
     *       the method may declare the operation failed and set error flags to
     *       prevent indefinite waiting.
     * 
     * @warning Real-time Impact: While optimized for minimal SPI traffic, this
     *          method may perform SPI transactions to read device status. Call
     *          frequency should be limited to avoid impacting real-time performance.
     * 
     * @see StartErase() for erase operation initiation
     * @see Busy() for immediate device status checking
     * @see WaitReady() for blocking erase completion
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:29
     */
    bool              InErase() override;

    /**
     * @brief Send JEDEC command with address parameter
     * 
     * @details Transmits a JEDEC flash command followed by address bytes using
     *          the configured SPI interface. Handles both 3-byte and 4-byte
     *          addressing modes automatically based on device configuration,
     *          providing a unified interface for all address-based flash commands.
     * 
     * @param[in] cmd JEDEC command byte to transmit (e.g., 0x02 for page program)
     * @param[in] address Target address for the command (page, sector, or byte address)
     * 
     * @note JEDEC Address Transmission:
     *       - 3-byte mode: Transmits address as [A23:A16][A15:A8][A7:A0]
     *       - 4-byte mode: Transmits address as [A31:A24][A23:A16][A15:A8][A7:A0]
     *       - Address bytes are transmitted MSB first per JEDEC specification
     *       - Address format depends on use_32bit_address device configuration
     * 
     * @note Common JEDEC Commands:
     *       - 0x02: Page Program (3-byte address)
     *       - 0x03: Read Data (3-byte address)
     *       - 0x0B: Fast Read (3-byte address + dummy)
     *       - 0x12: Page Program (4-byte address)
     *       - 0x13: Read Data (4-byte address)
     *       - 0x20: Subsector Erase 4KB (3-byte address)
     *       - 0xD8: Block Erase 64KB (3-byte address)
     * 
     * @note SPI Transaction Management: Assumes SPI device is already selected
     *       and semaphore is held by the caller. Does not manage chip select
     *       or bus arbitration - these are handled by the calling method.
     * 
     * @warning Address Alignment: The address parameter must be appropriate for
     *          the command type (page-aligned for page program, sector-aligned
     *          for erase operations). Incorrect alignment may cause device
     *          errors or data corruption.
     * 
     * @warning Addressing Mode Consistency: Must use the same addressing mode
     *          throughout device operation. Mixing 3-byte and 4-byte addressing
     *          can cause command failures and unpredictable device behavior.
     * 
     * @see Enter4ByteAddressMode() for addressing mode configuration
     * @see BufferToPage() for page program command usage example
     * @see PageToBuffer() for read command usage example
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:30
     */
    void              send_command_addr(uint8_t cmd, uint32_t address);

    /**
     * @brief Wait for flash device to complete current operation
     * 
     * @details Blocks execution until the flash device completes its current
     *          operation by continuously polling the status register Work In
     *          Progress (WIP) bit. This method ensures operation completion
     *          before proceeding with subsequent commands that require the
     *          device to be in a ready state.
     * 
     * @note Status Register Polling:
     *       - Reads status register using 0x05 command (Read Status Register 1)
     *       - Monitors bit 0 (WIP - Work In Progress) until it clears
     *       - Includes timeout protection to prevent infinite loops
     *       - Uses progressive delay to reduce SPI bus traffic
     * 
     * @note Operation Types Monitored:
     *       - Page program operations (0.4-3ms typical)
     *       - Sector erase operations (30-300ms for 4KB, 150ms-2s for 64KB)
     *       - Chip erase operations (seconds to minutes)
     *       - Status register write operations (10ms typical)
     * 
     * @warning Blocking Operation: This method blocks the calling thread until
     *          the device operation completes. For long operations like chip
     *          erase, this can significantly impact system performance. Consider
     *          using Busy() for non-blocking status checking in real-time contexts.
     * 
     * @warning Timeout Protection: Includes timeout mechanisms to prevent
     *          infinite waiting if the device fails to complete operations.
     *          Timeout values are calibrated for worst-case device specifications
     *          but may need adjustment for specific device models.
     * 
     * @note Power Consumption: Continuous status polling increases power
     *          consumption and SPI bus traffic. The implementation uses
     *          progressive delays to balance responsiveness with efficiency.
     * 
     * @see Busy() for non-blocking device status checking
     * @see ReadStatusReg() for direct status register access
     * @see InErase() for erase-specific completion monitoring
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:31
     */
    void              WaitReady();

    /**
     * @brief Check if flash device is currently busy
     * 
     * @details Performs a single non-blocking check of the flash device status
     *          register to determine if an operation is currently in progress.
     *          This provides immediate status information without waiting for
     *          operation completion, suitable for real-time polling loops.
     * 
     * @return true if device is busy (WIP bit set in status register)
     * @return false if device is ready for new commands (WIP bit clear)
     * 
     * @note Status Register Access:
     *       - Sends Read Status Register command (0x05)
     *       - Checks Work In Progress (WIP) bit 0 of returned byte
     *       - Single SPI transaction, minimal performance impact
     *       - No waiting or timeout handling - immediate return
     * 
     * @note Real-time Suitability: Designed for use in real-time control loops
     *       where blocking operations are not acceptable. Provides quick status
     *       check with predictable execution time (typically <10μs including
     *       SPI overhead).
     * 
     * @note Usage Patterns:
     *       - Periodic checking in main control loops
     *       - Pre-operation validation before issuing new commands
     *       - Progress monitoring for long-running operations
     *       - Error detection when device should be ready but reports busy
     * 
     * @warning SPI Bus Access: Requires SPI bus access and dev_sem semaphore.
     *          High-frequency polling can impact SPI bandwidth for other devices
     *          sharing the same bus. Balance polling frequency with bus utilization
     *          requirements.
     * 
     * @see WaitReady() for blocking operation completion waiting
     * @see ReadStatusReg() for complete status register information
     * @see InErase() for erase-specific status monitoring
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:32
     */
    bool              Busy();

    /**
     * @brief Read device status register
     * 
     * @details Reads and returns the complete status register contents from the
     *          flash device using the JEDEC Read Status Register command. The
     *          status register provides comprehensive device state information
     *          including operation progress, protection status, and error flags.
     * 
     * @return 8-bit status register value with device-specific bit meanings
     * 
     * @note JEDEC Status Register Bit Definitions (Standard):
     *       - Bit 0 (WIP): Work In Progress - device busy with internal operation
     *       - Bit 1 (WEL): Write Enable Latch - device enabled for write/erase
     *       - Bits 2-4 (BP0-BP2): Block Protection bits - software protection status
     *       - Bit 5 (TB): Top/Bottom protect - protection area selection
     *       - Bit 6 (SEC): Sector protection - individual sector lock status
     *       - Bit 7 (SRP0): Status Register Protect 0 - register write protection
     * 
     * @note Device-Specific Variations: While JEDEC defines standard bit meanings,
     *       some manufacturers use proprietary bit definitions for enhanced features:
     *       - Quad Enable (QE) bits for quad SPI mode
     *       - Suspend status bits for operation suspend/resume
     *       - Additional protection and security flags
     *       - Temperature and voltage status indicators
     * 
     * @note Multiple Status Registers: Many modern devices have multiple status
     *       registers (SR1, SR2, SR3) accessed with different commands (0x05, 0x35, 0x15).
     *       This method reads the primary status register (SR1) containing the
     *       most critical operational status bits.
     * 
     * @warning Device-Specific Behavior: Status register layouts vary between
     *          manufacturers and device families. Consult specific device datasheets
     *          for accurate bit definitions and behavior. Generic JEDEC interpretation
     *          may not apply to all devices.
     * 
     * @see Busy() for simplified WIP bit checking
     * @see WriteEnable() for WEL bit setting
     * @see Device datasheets for complete status register documentation
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:33
     */
    uint8_t           ReadStatusReg();

    /**
     * @brief Enable 4-byte addressing mode for large flash devices
     * 
     * @details Configures the flash device to use 4-byte (32-bit) addressing mode
     *          instead of the standard 3-byte (24-bit) mode. This is required for
     *          devices larger than 16MB (128Mbit) to access the full device capacity.
     *          The method handles device-specific entry sequences and verifies
     *          successful mode transition.
     * 
     * @note 4-Byte Addressing Requirement:
     *       - 3-byte addressing: 24-bit addresses, max 16MB (2^24 bytes)
     *       - 4-byte addressing: 32-bit addresses, max 4GB (2^32 bytes)
     *       - Required for devices ≥32MB (256Mbit) and beyond
     *       - Some 16MB devices also benefit from 4-byte mode for simplified addressing
     * 
     * @note JEDEC 4-Byte Address Commands:
     *       - 0xB7: Enter 4-Byte Address Mode (most common)
     *       - 0xE9: Exit 4-Byte Address Mode (return to 3-byte)
     *       - Alternative: Use 4-byte command variants (0x12, 0x13, etc.)
     *       - Some devices support both methods simultaneously
     * 
     * @note Device Compatibility:
     *       - Standard JEDEC devices: Use 0xB7 command
     *       - Micron devices: May require different command sequence
     *       - Winbond devices: Support both modes with command variants
     *       - Macronix devices: Full 4-byte mode support
     *       - Legacy devices: May not support 4-byte addressing at all
     * 
     * @warning Mode Persistence: Some devices retain 4-byte mode across power
     *          cycles, others revert to 3-byte mode on reset. The implementation
     *          must handle both behaviors and re-enable 4-byte mode as needed
     *          during initialization.
     * 
     * @warning Command Compatibility: Once in 4-byte mode, all address-based
     *          commands must use 4-byte addresses. Mixing 3-byte and 4-byte
     *          commands can cause address misinterpretation and data corruption.
     * 
     * @note Performance Impact: 4-byte addressing increases command overhead
     *          by 1 byte per transaction but enables access to full device capacity.
     *          For applications requiring >16MB, this is a necessary trade-off.
     * 
     * @see send_command_addr() for address transmission handling
     * @see getSectorCount() for capacity-based addressing mode selection
     * @see Device datasheets for 4-byte addressing support and requirements
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:34
     */
    void              Enter4ByteAddressMode(void);

    /**
     * @brief Enable write operations on flash device
     * 
     * @details Sends the Write Enable command to unlock the flash device for
     *          write and erase operations. JEDEC flash devices require explicit
     *          write enabling before any operation that modifies flash contents,
     *          providing protection against accidental data modification.
     * 
     * @note JEDEC Write Enable Protocol:
     *       - Command: 0x06 (Write Enable)
     *       - No address or data required
     *       - Sets WEL (Write Enable Latch) bit in status register
     *       - Must be sent before each write/erase operation
     *       - Automatically clears when write/erase completes or fails
     * 
     * @note Write Protection Hierarchy:
     *       1. Hardware write protection (WP pin, if connected)
     *       2. Software block protection (BP bits in status register)
     *       3. Sector/page protection (device-specific features)
     *       4. Write enable latch (WEL bit, controlled by this command)
     *       All levels must allow writing for operations to succeed
     * 
     * @note Operation Sequence: Standard write operation flow:
     *       1. WriteEnable() - unlock device for modification
     *       2. Send write/erase command with address and data
     *       3. WaitReady() or monitor WIP bit until completion
     *       4. WEL bit automatically clears on completion
     * 
     * @warning Single-Use Enable: Each write enable command allows only one
     *          subsequent write or erase operation. Multiple operations require
     *          multiple write enable commands. This provides protection against
     *          runaway operations that could corrupt data.
     * 
     * @warning Protection Override: Write enable does not override hardware
     *          write protection or software block protection. If these protections
     *          are active, write enable will appear successful (WEL bit set) but
     *          subsequent write operations will fail silently.
     * 
     * @note Error Handling: If write enable fails (WEL bit remains clear),
     *          it indicates hardware protection is active or device malfunction.
     *          The implementation should check WEL status after issuing write
     *          enable to ensure successful unlocking.
     * 
     * @see ReadStatusReg() for WEL bit verification
     * @see BufferToPage() for write enable usage in page programming
     * @see SectorErase() for write enable usage in erase operations
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:36
     */
    void              WriteEnable();

    /**
     * @brief Detect flash device capacity and configure sector parameters
     * 
     * @details Performs comprehensive device detection to determine flash capacity,
     *          sector organization, and addressing requirements. This method combines
     *          JEDEC ID reading, capacity calculation, and device-specific parameter
     *          configuration to set up the flash device for optimal logging performance.
     * 
     * @return true if device detection and configuration succeeded
     * @return false if device is not responding, unsupported, or configuration failed
     * 
     * @note Device Detection Process:
     *       1. Read JEDEC ID using command 0x9F (manufacturer + device ID)
     *       2. Parse manufacturer ID and device type codes
     *       3. Calculate device capacity from device ID or SFDP parameters
     *       4. Determine optimal sector and page organization
     *       5. Configure addressing mode (3-byte vs 4-byte) based on capacity
     *       6. Set device-specific timing and optimization parameters
     * 
     * @note Supported Device Identification:
     *       - Winbond (0xEF): W25Q series capacity detection
     *       - Macronix (0xC2): MX25L series parameter parsing
     *       - Micron (0x20): M25P series compatibility checking
     *       - ISSI (0x9D): IS25LP/IS25WP series SFDP parsing
     *       - Generic JEDEC: Standard capacity calculation fallback
     * 
     * @note Capacity Calculation Methods:
     *       - JEDEC ID parsing: Extract capacity from device ID byte
     *       - SFDP reading: Parse Serial Flash Discoverable Parameters
     *       - Manufacturer tables: Device-specific capacity lookup
     *       - Verification: Read/write test to confirm calculated capacity
     * 
     * @note Parameter Configuration: Sets the following device parameters:
     *       - df_NumPages: Total device capacity in pages
     *       - df_PageSize: Page size (typically 256 bytes)
     *       - df_PagePerSector: Pages per 4KB sector (typically 16)
     *       - df_PagePerBlock: Pages per 64KB block (typically 256)
     *       - use_32bit_address: 4-byte addressing requirement flag
     * 
     * @warning Device Support: This method includes specific support for common
     *          JEDEC flash devices but may not recognize all variants. Unsupported
     *          devices return false, causing the backend to become inactive.
     *          Add device-specific detection code for new flash devices.
     * 
     * @warning Capacity Verification: The method performs basic capacity validation
     *          but cannot detect all device failures or capacity misreporting.
     *          Subsequent logging operations may reveal additional device issues.
     * 
     * @see Init() for device detection integration
     * @see Enter4ByteAddressMode() for addressing mode configuration
     * @see JEDEC Standard JESD216 for SFDP parameter format specification
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:37
     */
    bool              getSectorCount(void);

    /**
     * @brief SPI device interface for flash communication
     * 
     * @details Smart pointer to the HAL SPI device interface used for all
     *          communication with the JEDEC flash device. This provides
     *          platform-independent SPI access with automatic resource
     *          management and device configuration.
     * 
     * @note Device Configuration: The SPI device is configured during Init()
     *       with parameters optimized for the detected flash device:
     *       - Clock frequency: Up to device maximum (typically 25-133MHz)
     *       - SPI mode: Mode 0 (CPOL=0, CPHA=0) per JEDEC specification
     *       - Bit order: MSB first for all transactions
     *       - Word size: 8 bits for command and data transmission
     * 
     * @note Resource Management: Uses OwnPtr for automatic cleanup when
     *       the backend is destroyed. The pointer is null if device
     *       acquisition fails during initialization.
     * 
     * @warning SPI Bus Sharing: If multiple devices share the SPI bus,
     *          all transactions must be protected by the dev_sem semaphore
     *          to prevent interference and data corruption.
     * 
     * @see AP_HAL::SPIDevice for interface documentation
     * @see Init() for device acquisition and configuration
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:39
     */
    AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev;

    /**
     * @brief SPI device semaphore for bus access coordination
     * 
     * @details Pointer to the semaphore used to coordinate access to the SPI
     *          device when multiple threads or devices share the same SPI bus.
     *          All SPI transactions must acquire this semaphore to ensure
     *          atomic operations and prevent bus conflicts.
     * 
     * @note Semaphore Usage Pattern:
     *       1. Acquire semaphore before any SPI transaction sequence
     *       2. Perform all related SPI operations (command + address + data)
     *       3. Release semaphore to allow other devices/threads access
     *       4. Keep critical sections as short as possible for real-time performance
     * 
     * @note Real-time Considerations: Semaphore acquisition must complete
     *       within bounded time to maintain real-time guarantees. Long-held
     *       semaphores can block other critical operations sharing the SPI bus.
     * 
     * @warning Deadlock Prevention: Always release the semaphore before
     *          calling methods that might acquire other semaphores or perform
     *          blocking operations to prevent deadlock conditions.
     * 
     * @warning Null Pointer: This pointer is null if SPI device acquisition
     *          fails during initialization. All code must check for null
     *          before attempting semaphore operations.
     * 
     * @see AP_HAL::Semaphore for semaphore interface documentation
     * @see SPI bus sharing documentation in AP_HAL implementation
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:40
     */
    AP_HAL::Semaphore *dev_sem;

    /**
     * @brief Flash device failure state flag
     * 
     * @details Boolean flag indicating whether the flash device has experienced
     *          a permanent failure condition that prevents further logging
     *          operations. Once set, this flag remains true until system restart,
     *          causing the backend to become inactive and logging to fall back
     *          to alternative storage methods.
     * 
     * @note Failure Conditions that set flash_died:
     *       - SPI device acquisition failure during initialization
     *       - JEDEC ID read failure (device not responding)
     *       - Device capacity detection failure (unsupported device)
     *       - Repeated SPI communication timeouts or errors
     *       - Device status indicating permanent hardware failure
     *       - Critical device configuration failures
     * 
     * @note Recovery Behavior: This flag is not automatically cleared during
     *       runtime. Recovery requires:
     *       1. System restart to reinitialize the logging backend
     *       2. Hardware reset if the issue is device-related
     *       3. SPI bus troubleshooting if communication is failing
     *       4. Device replacement if hardware has failed
     * 
     * @note Impact on Logging: When flash_died is true:
     *       - CardInserted() returns false, disabling this backend
     *       - No SPI transactions are attempted to the device
     *       - Logging system automatically tries alternative backends
     *       - Error messages are logged to indicate flash failure
     * 
     * @warning Permanent State: Once set during runtime, this flag cannot
     *          be cleared without restarting the system. This prevents
     *          repeated attempts to use a failed device but requires restart
     *          for recovery even if the underlying issue is resolved.
     * 
     * @see CardInserted() for flash_died usage in device health checking
     * @see Init() for flash_died setting during device detection
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:42
     */
    bool flash_died;

    /**
     * @brief Timestamp of erase operation start
     * 
     * @details Millisecond timestamp (from AP_HAL::millis()) recording when
     *          the last erase operation was initiated. Used for timeout
     *          detection, progress monitoring, and erase completion estimation
     *          during long-running erase operations.
     * 
     * @note Erase Operation Types and Typical Durations:
     *       - 4KB subsector erase: 30-300ms typical
     *       - 64KB block erase: 150ms-2s typical  
     *       - Full chip erase: 2s-320s+ depending on capacity
     *       - Actual times vary significantly by manufacturer and device model
     * 
     * @note Timeout Detection: Used in conjunction with operation type
     *       (stored in erase_cmd) to determine if an erase operation has
     *       exceeded reasonable completion time and should be considered failed.
     * 
     * @note Progress Monitoring: Enables calculation of erase progress
     *       percentage and estimated time remaining for user feedback during
     *       long operations like chip erase.
     * 
     * @warning Timestamp Rollover: The timestamp uses 32-bit millisecond
     *          values that roll over approximately every 50 days. The
     *          implementation must handle rollover conditions to prevent
     *          incorrect timeout calculations.
     * 
     * @note Zero Value: A value of 0 indicates no erase operation is currently
     *       active or the operation has completed. Non-zero values indicate
     *       an active erase operation started at the specified time.
     * 
     * @see InErase() for erase progress monitoring using this timestamp
     * @see StartErase() for timestamp initialization
     * @see erase_cmd for operation type information
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:43
     */
    uint32_t erase_start_ms;

    /**
     * @brief JEDEC command code for current erase operation
     * 
     * @details Stores the JEDEC command byte used to initiate the currently
     *          active erase operation. This enables the system to determine
     *          operation type, expected completion time, and appropriate
     *          timeout values for progress monitoring and error detection.
     * 
     * @note Standard JEDEC Erase Commands:
     *       - 0x20: Subsector Erase (4KB) - fastest, finest granularity
     *       - 0x52: Block Erase (32KB) - medium speed and granularity
     *       - 0xD8: Block Erase (64KB) - good speed, large granularity
     *       - 0xC7: Chip Erase - slowest but most efficient for full device
     *       - 0x60: Chip Erase (alternative command) - same as 0xC7
     * 
     * @note Timeout Calculation: Different erase commands have vastly different
     *       expected completion times. The command code determines which timeout
     *       values to apply:
     *       - Subsector (0x20): 30-300ms timeout
     *       - Block (0xD8): 150ms-2s timeout
     *       - Chip (0xC7/0x60): Minutes to hours timeout
     * 
     * @note Progress Estimation: Enables accurate progress reporting for
     *       different operation types, particularly important for chip erase
     *       operations that can take many minutes on large devices.
     * 
     * @warning Command Validity: Only valid when erase_start_ms is non-zero,
     *          indicating an active erase operation. The value is undefined
     *          when no erase is in progress.
     * 
     * @note Error Recovery: If an erase operation times out, the command
     *       code helps determine appropriate recovery actions (retry for
     *       transient failures, device reset for persistent failures).
     * 
     * @see InErase() for command-specific timeout and progress calculations
     * @see StartErase() for command code initialization
     * @see erase_start_ms for operation timing information
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:44
     */
    uint8_t erase_cmd;

    /**
     * @brief 4-byte addressing mode configuration flag
     * 
     * @details Boolean flag indicating whether the flash device is configured
     *          to use 4-byte (32-bit) addressing instead of standard 3-byte
     *          (24-bit) addressing. This configuration affects all address-based
     *          commands and is required for devices larger than 16MB capacity.
     * 
     * @note Addressing Mode Requirements:
     *       - 3-byte addressing: Supports up to 16MB (128Mbit) devices
     *       - 4-byte addressing: Required for devices >16MB, supports up to 4GB
     *       - Mode determined during device detection based on capacity
     *       - Some 16MB devices optionally support 4-byte mode for consistency
     * 
     * @note Command Impact: When use_32bit_address is true:
     *       - All address-based commands transmit 4 address bytes instead of 3
     *       - send_command_addr() automatically adjusts address transmission
     *       - Page, sector, and block addresses use full 32-bit range
     *       - Device must be in 4-byte addressing mode (set by Enter4ByteAddressMode)
     * 
     * @note Device Configuration: This flag reflects the software addressing
     *       configuration, but the device hardware must also be configured:
     *       - Send Enter 4-Byte Address Mode command (0xB7) during initialization
     *       - Some devices remember mode across power cycles, others reset to 3-byte
     *       - Verify device status after mode change to ensure success
     * 
     * @note Performance Impact: 4-byte addressing adds one byte overhead per
     *       address-based command, slightly reducing SPI efficiency but enabling
     *       access to full device capacity for large devices.
     * 
     * @warning Mode Consistency: Once set, all address-based operations must
     *          use the same addressing mode. Mixing 3-byte and 4-byte addressing
     *          causes address misinterpretation and can corrupt data or cause
     *          operations to fail silently.
     * 
     * @see Enter4ByteAddressMode() for device mode configuration
     * @see send_command_addr() for address transmission implementation
     * @see getSectorCount() for addressing mode selection logic
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:45
     */
    bool use_32bit_address;

    /**
     * @brief Read cache validity flag
     * 
     * @details Boolean flag indicating whether the most recently read page data
     *          is still valid and can be reused without additional SPI transactions.
     *          This cache validation flag helps optimize performance for sequential
     *          read operations and repeated access to the same page data.
     * 
     * @note Cache Behavior:
     *       - Set to true when PageToBuffer() successfully reads page data
     *       - Cleared to false when any write operation occurs (page program, erase)
     *       - Cleared when reading a different page than previously cached
     *       - Cleared during device initialization or error recovery
     * 
     * @note Performance Optimization: When read_cache_valid is true and the
     *       requested page matches the cached page, read operations can:
     *       - Skip SPI transactions to re-read the same data
     *       - Return cached data immediately for improved response time
     *       - Reduce SPI bus traffic and power consumption
     *       - Maintain real-time performance for repeated page access
     * 
     * @note Cache Invalidation Triggers:
     *       - Any write operation to flash memory (data may have changed)
     *       - Device reset or power cycle (cache contents lost)
     *       - SPI communication errors (cache reliability questionable)
     *       - Explicit cache flush operations
     *       - Reading different page addresses
     * 
     * @warning Cache Coherency: The cache flag must be strictly maintained
     *          to ensure data consistency. Failing to invalidate the cache
     *          after write operations can cause stale data to be returned,
     *          leading to data corruption or incorrect system behavior.
     * 
     * @note Memory Overhead: The cache flag itself has minimal memory impact,
     *          but the cached page data (stored in base class buffer) uses
     *          df_PageSize bytes (typically 256 bytes) of RAM.
     * 
     * @see PageToBuffer() for cache validation and usage implementation
     * @see BufferToPage() for cache invalidation after write operations
     * 
     * Source: /libraries/AP_Logger/AP_Logger_Flash_JEDEC.h:46
     */
    bool read_cache_valid;
};

#endif // HAL_LOGGING_FLASH_JEDEC_ENABLED
