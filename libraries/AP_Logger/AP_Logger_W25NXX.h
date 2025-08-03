/**
 * @file AP_Logger_W25NXX.h
 * @brief High-performance logging backend for Winbond W25NXX series NAND flash devices
 * 
 * @details This file implements a specialized data logging backend for Winbond W25NXX
 *          series NAND flash memory devices, providing high-speed block-based storage
 *          for flight data logging. The implementation supports advanced features
 *          including ECC (Error Correcting Code), power-safe operations, and
 *          device-specific optimization for autonomous vehicle data recording.
 * 
 * @note Supported devices: W25N01GV (1Gbit), W25N02KV (2Gbit)
 * @warning This backend requires SPI interface and specific timing compliance
 * 
 * Source: libraries/AP_Logger/AP_Logger_W25NXX.h
 * Source: libraries/AP_Logger/AP_Logger_W25NXX.cpp
 */
#pragma once

#include "AP_Logger_config.h"

#if HAL_LOGGING_FLASH_W25NXX_ENABLED

#include <AP_HAL/AP_HAL.h>

#include "AP_Logger_Block.h"

/**
 * @brief Winbond W25NXX NAND Flash Data Logger Backend
 * 
 * @details This class implements a high-performance data logging backend specifically
 *          optimized for Winbond W25NXX series NAND flash memory devices. It provides
 *          block-based storage with advanced features including ECC error correction,
 *          power-safe operations, and device-specific protocol optimizations.
 * 
 * The W25NXX backend supports the following key capabilities:
 * - JEDEC-compliant SPI communication protocol
 * - Hardware ECC for data integrity and error correction
 * - Page-based read/write operations with internal buffering
 * - Block erase operations with wear leveling support
 * - Power-on initialization and device configuration
 * - Status monitoring and failure detection
 * - Protection register management for security
 * 
 * @note Inherits from AP_Logger_Block for standardized logging interface
 * @warning Requires proper SPI timing and device-specific initialization
 * 
 * Supported Device Models:
 * - W25N01GV: 1Gbit (128MB) NAND flash with 1024 blocks
 * - W25N02KV: 2Gbit (256MB) NAND flash with 2048 blocks
 * 
 * Device Specifications:
 * - Page Size: 2048 bytes (2KB) with 64-byte spare area
 * - Block Size: 64 pages (128KB) per block
 * - SPI Interface: Up to 104MHz clock frequency
 * - ECC: Internal ECC engine with error correction capability
 * - Endurance: 100,000 program/erase cycles per block
 * - Data Retention: 10 years at 25°C
 * 
 * Performance Characteristics:
 * - Page Read Time: Maximum 60μs with ECC enabled
 * - Page Program Time: Maximum 700μs
 * - Block Erase Time: Maximum 10ms
 * - Device Reset Time: Maximum 500ms
 * 
 * @warning Device failure detection through status monitoring
 * @note Thread-safe operations through HAL semaphore protection
 */
class AP_Logger_W25NXX : public AP_Logger_Block {
public:
    /**
     * @brief Construct W25NXX logger backend instance
     * 
     * @details Initializes the W25NXX logging backend with the specified frontend
     *          logger and message writer. The constructor delegates to the base
     *          AP_Logger_Block constructor for common initialization.
     * 
     * @param[in] front Reference to the main AP_Logger frontend coordinator
     * @param[in] writer Pointer to the log message writer for format management
     * 
     * @note Constructor does not perform hardware initialization - call Init()
     * @see Init() for complete device initialization and configuration
     */
    AP_Logger_W25NXX(AP_Logger &front, LoggerMessageWriter_DFLogStart *writer) :
        AP_Logger_Block(front, writer) {}

    /**
     * @brief Factory method for W25NXX backend instantiation
     * 
     * @details Creates a new AP_Logger_W25NXX instance using dynamic allocation.
     *          This static factory method is used by the logging system to probe
     *          and instantiate appropriate backend implementations.
     * 
     * @param[in] front Reference to the main AP_Logger frontend coordinator
     * @param[in] ls Pointer to the log start message writer
     * 
     * @return Pointer to new AP_Logger_W25NXX instance, or nullptr on allocation failure
     * 
     * @note Uses NEW_NOTHROW for safe allocation in embedded environment
     * @warning Caller responsible for managing returned instance lifecycle
     */
    static AP_Logger_Backend  *probe(AP_Logger &front,
                                     LoggerMessageWriter_DFLogStart *ls) {
        return NEW_NOTHROW AP_Logger_W25NXX(front, ls);
    }

    /**
     * @brief Initialize W25NXX flash device and configure for logging operations
     * 
     * @details Performs comprehensive device initialization including:
     *          - SPI device acquisition and semaphore setup
     *          - JEDEC device identification and capability detection
     *          - Device reset and power-on initialization sequence
     *          - Protection register configuration (disable write protection)
     *          - Configuration register setup (enable ECC and buffer mode)
     *          - Status register verification and diagnostic output
     *          - Base class initialization for block-based logging
     * 
     * This method implements the complete W25NXX initialization protocol:
     * 1. Acquire SPI device handle with "dataflash" designation
     * 2. Read JEDEC device ID (commands 0x9F) for model identification
     * 3. Configure device parameters based on detected model
     * 4. Execute device reset sequence (command 0xFF, 500ms delay)
     * 5. Configure protection register (0xA0) to disable write protection
     * 6. Enable ECC and buffer read mode in configuration register (0xB0)
     * 7. Verify final device status across all three status registers
     * 
     * @note Overrides AP_Logger_Block::Init() for device-specific initialization
     * @warning Will panic if SPI device cannot be acquired
     * @warning Sets flash_died flag on initialization failure
     * 
     * Timing Requirements:
     * - Reset delay: 500ms maximum (W25NXX_TIMEOUT_RESET_MS)
     * - Status check timeout: 5000ms maximum before declaring device failed
     * 
     * Status Register Configuration:
     * - Protection Register (0xA0): All protection bits cleared (0x00)
     * - Configuration Register (0xB0): ECC enabled (bit 4) + Buffer mode (bit 3)
     * - Status Register (0xC0): Read-only device status and error flags
     */
    void              Init(void) override;

    /**
     * @brief Check if flash device is functional and ready for operations
     * 
     * @details Determines device readiness based on initialization status and
     *          available storage capacity. This method provides a simple boolean
     *          check for the logging system to determine if the backend is
     *          available for write operations.
     * 
     * @return true if device is functional and has available pages
     * @return false if device initialization failed or no storage detected
     * 
     * @note Overrides AP_Logger_Block::CardInserted() for device-specific check
     * @see flash_died for device failure status
     * @see df_NumPages for total device capacity in pages
     * 
     * Device Ready Conditions:
     * - flash_died flag must be false (successful initialization)
     * - df_NumPages must be greater than zero (valid device detected)
     * 
     * @warning Returns false if device reset or configuration failed during Init()
     */
    bool              CardInserted() const override { return !flash_died && df_NumPages > 0; }

private:
    /**
     * @brief Write buffer contents to specified flash page
     * 
     * @details Implements the W25NXX page programming sequence to write data from
     *          the internal buffer to a specific page in flash memory. This method
     *          executes the two-stage write process required by NAND flash devices:
     *          first loading data into the device's internal page buffer, then
     *          programming the buffer contents to the target page.
     * 
     * Programming Sequence:
     * 1. Enable write operations (JEDEC_WRITE_ENABLE = 0x06)
     * 2. Load data into internal buffer (JEDEC_PAGE_WRITE = 0x02)
     * 3. Program buffer to flash page (JEDEC_PROGRAM_EXECUTE = 0x10)
     * 4. Wait for programming completion (up to 700μs)
     * 
     * @param[in] PageAdr Target page address (1-based indexing, 0 = invalid)
     * 
     * @note Overrides AP_Logger_Block::BufferToPage() for W25NXX protocol
     * @warning Invalid page addresses (0 or > df_NumPages+1) are rejected
     * @warning Invalidates read cache if page differs from cached page
     * 
     * Performance Characteristics:
     * - Page Program Time: Maximum 700μs (W25NXX_TIMEOUT_PAGE_PROGRAM_US)
     * - Buffer Size: 2048 bytes (df_PageSize)
     * - Write Enable Required: Must call WriteEnable() before programming
     * 
     * Error Handling:
     * - Range validation prevents invalid page access
     * - Semaphore protection ensures atomic SPI operations
     * - Program failure detection via status register monitoring
     * 
     * @see WriteEnable() for write enable sequence
     * @see send_command_addr() for command formatting
     * @see read_cache_valid for cache invalidation logic
     */
    void              BufferToPage(uint32_t PageAdr) override;

    /**
     * @brief Read flash page contents into internal buffer
     * 
     * @details Implements the W25NXX page reading sequence to transfer data from
     *          a specific flash page into the internal buffer for subsequent access.
     *          This method uses the device's two-stage read process: first loading
     *          the page into the device's internal buffer, then transferring the
     *          buffer contents to the system buffer.
     * 
     * Reading Sequence:
     * 1. Load page into device buffer (JEDEC_PAGE_DATA_READ = 0x13)
     * 2. Wait for load completion (up to 60μs with ECC)
     * 3. Read buffer contents (JEDEC_READ_DATA = 0x03)
     * 4. Transfer full page to system buffer (2048 bytes)
     * 
     * @param[in] PageAdr Target page address (1-based indexing, 0 = invalid)
     * 
     * @note Overrides AP_Logger_Block::PageToBuffer() for W25NXX protocol
     * @warning Invalid page addresses (0 or > df_NumPages+1) return 0xFF data
     * @note Implements read caching to avoid redundant page reads
     * 
     * Performance Optimization:
     * - Read Cache: Avoids re-reading the same page consecutively
     * - Page Read Time: Maximum 60μs with ECC enabled
     * - Buffer Size: 2048 bytes (df_PageSize) per page
     * - Column Address: Always starts at offset 0 (full page read)
     * 
     * Error Handling:
     * - Range validation with safe default data (0xFF) for invalid pages
     * - Cache validation prevents stale data access
     * - Semaphore protection ensures atomic SPI operations
     * 
     * @see WaitReady() for device ready polling
     * @see read_cache_valid for cache management
     * @see df_Read_PageAdr for cached page tracking
     */
    void              PageToBuffer(uint32_t PageAdr) override;

    /**
     * @brief Erase complete flash sector (equivalent to block for W25NXX)
     * 
     * @details Executes block erase operation to clear all pages within the
     *          specified sector. For W25NXX devices, sectors are equivalent
     *          to blocks (64 pages = 128KB), so this method performs a
     *          complete block erase using the JEDEC block erase command.
     * 
     * Erase Sequence:
     * 1. Enable write operations (JEDEC_WRITE_ENABLE = 0x06)
     * 2. Issue block erase command (JEDEC_BLOCK_ERASE = 0xD8)
     * 3. Wait for erase completion (up to 10ms)
     * 
     * @param[in] SectorAdr Sector/block number to erase (0-based indexing)
     * 
     * @note Overrides AP_Logger_Block::SectorErase() for W25NXX protocol
     * @warning Erases entire 128KB block (64 pages × 2KB per page)
     * @warning Write enable required before erase operation
     * 
     * Block Erase Specifications:
     * - Erase Unit: 128KB blocks (64 pages of 2KB each)
     * - Erase Time: Maximum 10ms (W25NXX_TIMEOUT_BLOCK_ERASE_MS)
     * - Address Calculation: SectorAdr × df_PagePerBlock for page address
     * - Command: JEDEC_BLOCK_ERASE (0xD8) with 24-bit address
     * 
     * @see WriteEnable() for write enable sequence
     * @see send_command_addr() for command formatting
     * @see df_PagePerBlock for pages per block calculation
     */
    void              SectorErase(uint32_t SectorAdr) override;

    /**
     * @brief Erase 4KB sector (maps to block erase for W25NXX)
     * 
     * @details Provides 4KB sector erase interface by delegating to the standard
     *          sector erase operation. Since W25NXX devices use 128KB blocks as
     *          the minimum erase unit, this method performs the same operation
     *          as SectorErase() for compatibility with the block logging interface.
     * 
     * @param[in] SectorAdr Sector number to erase (treated as block number)
     * 
     * @note Overrides AP_Logger_Block::Sector4kErase() for W25NXX protocol
     * @warning Actually erases 128KB block, not 4KB sector
     * @note Maintained for interface compatibility with other flash types
     * 
     * Implementation Note:
     * W25NXX NAND flash devices do not support sub-block erase operations.
     * The minimum erase unit is a complete 128KB block (64 pages), so both
     * SectorErase() and Sector4kErase() perform identical block erase operations.
     * 
     * @see SectorErase() for actual erase implementation
     */
    void              Sector4kErase(uint32_t SectorAdr) override;

    /**
     * @brief Initialize complete device erase operation
     * 
     * @details Begins the full-chip erase process by erasing the first block
     *          and initializing state variables for progressive erase continuation.
     *          The complete erase process is managed by the InErase() method
     *          which continues erasing subsequent blocks until the entire
     *          device is cleared.
     * 
     * Erase Initialization Sequence:
     * 1. Enable write operations (JEDEC_WRITE_ENABLE = 0x06)
     * 2. Erase first block (block 0, page address 0)
     * 3. Initialize erase state tracking variables
     * 4. Record erase start timestamp for progress monitoring
     * 
     * @note Overrides AP_Logger_Block::StartErase() for W25NXX protocol
     * @warning Begins destructive operation that will erase all stored data
     * @note Erase progress continues asynchronously via InErase() calls
     * 
     * State Variable Initialization:
     * - erase_block: Set to 1 (next block to erase after block 0)
     * - erase_start_ms: Records start time for duration tracking
     * - Device busy status: Set during block erase operation
     * 
     * Performance Characteristics:
     * - Total Erase Time: Approximately flash_blockNum × 10ms per block
     * - Progress Monitoring: Via erase_start_ms timestamp tracking
     * - Asynchronous Operation: Non-blocking with status checking
     * 
     * @see InErase() for erase continuation and completion
     * @see erase_block for next block tracking
     * @see erase_start_ms for timing information
     */
    void              StartErase() override;

    /**
     * @brief Continue progressive device erase and check completion status
     * 
     * @details Manages the ongoing full-chip erase process by checking device
     *          status and erasing subsequent blocks until the entire flash
     *          memory is cleared. This method is called periodically to advance
     *          the erase operation without blocking system operation.
     * 
     * Erase Continuation Logic:
     * 1. Check if device is busy with current erase operation
     * 2. If ready and more blocks remain, erase next block
     * 3. Increment block counter and update erase state
     * 4. When complete, reset erase state and report completion
     * 
     * @return true if erase operation is still in progress
     * @return false if erase operation is complete or not started
     * 
     * @note Overrides AP_Logger_Block::InErase() for W25NXX protocol
     * @note Non-blocking operation - checks status and advances if ready
     * @warning Must be called periodically to complete full device erase
     * 
     * Progress Tracking:
     * - erase_block: Current block being erased (incremented after each block)
     * - flash_blockNum: Total blocks on device (W25N01G: 1024, W25N02K: 2048)
     * - erase_start_ms: Start timestamp for total duration calculation
     * 
     * Completion Detection:
     * - All blocks erased: erase_block >= flash_blockNum
     * - State reset: erase_start_ms = 0, erase_block = 0
     * - Duration reporting: Total time in milliseconds
     * 
     * @see StartErase() for erase initialization
     * @see Busy() for device status checking
     * @see SectorErase() for individual block erase operations
     */
    bool              InErase() override;

    /**
     * @brief Send SPI command with 24-bit address parameter
     * 
     * @details Formats and transmits SPI commands that require address parameters,
     *          using the standard JEDEC format with command byte followed by
     *          24-bit big-endian address. This utility method handles the common
     *          address-based commands used throughout W25NXX operations.
     * 
     * Command Format (4 bytes total):
     * - Byte 0: Command opcode (e.g., 0x13, 0x10, 0xD8)
     * - Byte 1: Address bits [23:16] (most significant)
     * - Byte 2: Address bits [15:8] (middle)
     * - Byte 3: Address bits [7:0] (least significant)
     * 
     * @param[in] cmd Command opcode byte (JEDEC command identifier)
     * @param[in] address 24-bit address parameter (page or block address)
     * 
     * @note Private utility method for internal command formatting
     * @warning Must be called with dev_sem semaphore held
     * @note Used for page read, page program, and block erase operations
     * 
     * Common Usage Examples:
     * - Page Data Read: send_command_addr(0x13, page_address)
     * - Program Execute: send_command_addr(0x10, page_address)
     * - Block Erase: send_command_addr(0xD8, block_start_page)
     * 
     * Address Interpretation:
     * - Page operations: Direct page address (0 to df_NumPages-1)
     * - Block operations: First page of block (block_num × df_PagePerBlock)
     * 
     * @see BufferToPage() for page program usage
     * @see PageToBuffer() for page read usage
     * @see SectorErase() for block erase usage
     */
    void              send_command_addr(uint8_t cmd, uint32_t address);

    /**
     * @brief Wait for device ready status with timeout protection
     * 
     * @details Polls the device busy status until the operation completes or
     *          a timeout occurs. This method provides essential synchronization
     *          for all flash operations that require completion before proceeding
     *          to the next command. Includes timeout protection to prevent
     *          infinite blocking on failed devices.
     * 
     * Wait Logic:
     * 1. Check if device has already failed (flash_died flag)
     * 2. Poll device status using Busy() method
     * 3. Delay 100μs between status checks to reduce SPI traffic
     * 4. Timeout after 5000ms and mark device as failed
     * 
     * @note Private utility method for operation synchronization
     * @warning Sets flash_died flag if timeout occurs (5 second limit)
     * @note Early return if device already marked as failed
     * 
     * Timeout Protection:
     * - Maximum Wait: 5000ms before declaring device failure
     * - Status Check Interval: 100μs between busy status reads
     * - Failure Recovery: Sets flash_died flag to prevent further operations
     * 
     * Usage Pattern:
     * All operations that modify device state should call WaitReady() before
     * and/or after the operation to ensure proper sequencing and completion.
     * 
     * @see Busy() for status register checking
     * @see flash_died for device failure tracking
     */
    void              WaitReady();

    /**
     * @brief Check device busy status and operation failure flags
     * 
     * @details Reads the W25NXX status register to determine if the device is
     *          currently busy with an operation and checks for program/erase
     *          failure conditions. This method provides comprehensive status
     *          monitoring including error detection and diagnostic reporting.
     * 
     * Status Checking:
     * 1. Read status register (0xC0) using JEDEC_READ_STATUS command
     * 2. Check JEDEC_STATUS_BUSY bit (bit 0) for operation in progress
     * 3. Monitor W25NXX_STATUS_PFAIL bit (bit 3) for program failures
     * 4. Monitor W25NXX_STATUS_EFAIL bit (bit 2) for erase failures
     * 
     * @return true if device is busy with current operation
     * @return false if device is ready for next command
     * 
     * @note Private utility method for status monitoring
     * @warning Prints error messages for program/erase failures
     * @note Does not modify device state - read-only status check
     * 
     * Error Detection:
     * - Program Failure (bit 3): Indicates page program operation failed
     * - Erase Failure (bit 2): Indicates block erase operation failed
     * - Busy Status (bit 0): Indicates operation in progress
     * 
     * Diagnostic Output:
     * Error conditions are reported via printf() for debugging purposes:
     * - "Program failure!" for program operation errors
     * - "Erase failure!" for erase operation errors
     * 
     * @see ReadStatusRegBits() for status register access
     * @see WaitReady() for busy wait implementation
     * @see W25NXX_STATUS_REG for status register address
     */
    bool              Busy();

    /**
     * @brief Read specific bits from W25NXX status registers
     * 
     * @details Executes the JEDEC read status register command to retrieve
     *          the contents of the specified status register. W25NXX devices
     *          have multiple status registers (Protection, Configuration, Status)
     *          that provide device state and configuration information.
     * 
     * Command Sequence:
     * 1. Send JEDEC_READ_STATUS command (0x05)
     * 2. Send register address parameter (0xA0, 0xB0, or 0xC0)
     * 3. Receive 8-bit register contents
     * 
     * @param[in] bits Register address to read (0xA0=Protection, 0xB0=Config, 0xC0=Status)
     * 
     * @return 8-bit register contents
     * 
     * @note Private utility method for register access  
     * @warning Must be called with proper register addresses
     * @note Thread-safe through semaphore protection
     * 
     * Register Address Map:
     * - W25NXX_PROT_REG (0xA0): Protection register - write protection control
     * - W25NXX_CONF_REG (0xB0): Configuration register - ECC and buffer settings
     * - W25NXX_STATUS_REG (0xC0): Status register - busy/ready and error flags
     * 
     * Protection Register Bits:
     * - Bit 0: SRP1 - Status Register Protect 1
     * - Bits 1-6: Block protection bits (PB0-PB3, WP-E, TB)
     * - Bit 7: SRP2 - Status Register Protect 2
     * 
     * Configuration Register Bits:
     * - Bit 3: Buffer Read Mode enable
     * - Bit 4: ECC enable
     * - Other bits: Reserved
     * 
     * Status Register Bits:
     * - Bit 0: BUSY - Operation in progress
     * - Bit 2: EFAIL - Erase failure flag
     * - Bit 3: PFAIL - Program failure flag
     * - Other bits: Device-specific status
     * 
     * @see WriteStatusReg() for register modification
     * @see Busy() for status register usage example
     */
    uint8_t           ReadStatusRegBits(uint8_t bits);

    /**
     * @brief Write configuration data to W25NXX status registers
     * 
     * @details Executes the JEDEC write status register command to modify
     *          device configuration and protection settings. This method
     *          is used during initialization to configure ECC, buffer mode,
     *          and write protection settings.
     * 
     * Write Sequence:
     * 1. Wait for device ready (WaitReady() call)
     * 2. Send JEDEC_WRITE_STATUS command (0x01)
     * 3. Send register address (0xA0, 0xB0, or 0xC0)
     * 4. Send 8-bit configuration data
     * 
     * @param[in] reg Register address to modify (0xA0=Protection, 0xB0=Config)
     * @param[in] bits 8-bit value to write to the register
     * 
     * @note Private utility method for device configuration
     * @warning Modifies device behavior - ensure correct values
     * @note Automatically waits for device ready before writing
     * 
     * Common Configuration Examples:
     * 
     * Protection Register (0xA0):
     * - Value 0x00: Disable all write protection (normal operation)
     * - Used during Init() to ensure write operations are enabled
     * 
     * Configuration Register (0xB0):
     * - W25NXX_CONFIG_ECC_ENABLE (0x10): Enable internal ECC
     * - W25NXX_CONFIG_BUFFER_READ_MODE (0x08): Enable buffer read mode
     * - Combined value 0x18: Enable both ECC and buffer mode
     * 
     * Register Modification Effects:
     * - Protection Register: Controls write/erase protection
     * - Configuration Register: Controls ECC and buffer behavior
     * - Status Register: Read-only, cannot be written
     * 
     * @see ReadStatusRegBits() for register reading
     * @see Init() for initialization usage
     * @see WaitReady() for device ready synchronization
     */
    void              WriteStatusReg(uint8_t reg, uint8_t bits);

    /**
     * @brief Enable write operations on the flash device
     * 
     * @details Sends the JEDEC write enable command to allow subsequent write
     *          or erase operations. W25NXX devices require explicit write enable
     *          before any operation that modifies flash contents. The write
     *          enable state is automatically cleared after each write/erase
     *          operation completes.
     * 
     * Write Enable Sequence:
     * 1. Wait for device ready (WaitReady() call)
     * 2. Send JEDEC_WRITE_ENABLE command (0x06)
     * 3. Write enable latch is set in device
     * 
     * @note Private utility method for write operation preparation
     * @warning Must be called before every write/erase operation
     * @note Write enable state automatically cleared after operation
     * 
     * Write Enable Requirements:
     * All operations that modify flash contents require write enable:
     * - Page program operations (BufferToPage)
     * - Block erase operations (SectorErase, StartErase)
     * - Status register writes (WriteStatusReg)
     * 
     * Safety Mechanism:
     * The write enable requirement provides protection against accidental
     * data modification. Each write/erase operation must be explicitly
     * authorized by calling WriteEnable() immediately before the operation.
     * 
     * @see BufferToPage() for page program usage
     * @see SectorErase() for erase operation usage
     * @see WriteStatusReg() for register write usage
     */
    void              WriteEnable();

    /**
     * @brief Detect device model and configure capacity parameters
     * 
     * @details Reads the JEDEC device ID to identify the specific W25NXX model
     *          and configures the appropriate capacity and geometry parameters.
     *          This method supports automatic detection of supported device
     *          variants and sets up the logging system for the detected capacity.
     * 
     * Device Detection Sequence:
     * 1. Wait for device ready (WaitReady() call)
     * 2. Send JEDEC_DEVICE_ID command (0x9F)
     * 3. Read 4-byte response (manufacturer + device ID)
     * 4. Parse 24-bit device ID from bytes 1-3
     * 5. Configure parameters based on detected device
     * 
     * @return true if supported device detected and configured
     * @return false if unknown device or detection failure
     * 
     * @note Private utility method for device identification
     * @warning Returns false for unsupported device models
     * @note Prints device information for debugging
     * 
     * Supported Device Models:
     * 
     * W25N01GV (JEDEC ID: 0xEFAA21):
     * - Capacity: 1Gbit (128MB) NAND flash
     * - Blocks: 1024 blocks × 128KB = 128MB total
     * - Pages: 65,536 pages × 2KB = 128MB total
     * - Geometry: 64 pages per block, 64 pages per sector
     * 
     * W25N02KV (JEDEC ID: 0xEFAA22):
     * - Capacity: 2Gbit (256MB) NAND flash  
     * - Blocks: 2048 blocks × 128KB = 256MB total
     * - Pages: 131,072 pages × 2KB = 256MB total
     * - Geometry: 64 pages per block, 64 pages per sector
     * 
     * Parameter Configuration:
     * - df_PageSize: Always 2048 bytes for W25NXX series
     * - df_PagePerBlock: Always 64 pages per block
     * - df_PagePerSector: 64 pages (sectors equal blocks)
     * - flash_blockNum: Device-specific block count
     * - df_NumPages: Calculated total page count
     * 
     * Error Handling:
     * - Unknown device IDs result in error message and false return
     * - 2-second delay before failure to allow debugging
     * - Device information printed for successful detection
     * 
     * @see Init() for initialization usage
     * @see flash_blockNum for block count storage
     * @see df_NumPages for total page calculation
     */
    bool              getSectorCount(void);

    /**
     * @brief SPI device interface for W25NXX flash communication
     * 
     * @details Smart pointer to the HAL SPI device instance used for all
     *          communication with the W25NXX flash memory. This device handle
     *          is acquired during initialization using the "dataflash" device
     *          name and provides the SPI interface for command transmission
     *          and data transfer operations.
     * 
     * Device Acquisition:
     * - Obtained via hal.spi->get_device("dataflash") during Init()
     * - Panic condition if device cannot be acquired
     * - Exclusive ownership through OwnPtr smart pointer
     * 
     * SPI Interface Configuration:
     * - Clock Frequency: Up to 104MHz (device-dependent)
     * - Data Format: 8-bit transfers, MSB first
     * - Clock Polarity: CPOL=0 (idle low)
     * - Clock Phase: CPHA=0 (sample on leading edge)
     * - Chip Select: Active low, controlled by HAL
     * 
     * Usage Pattern:
     * All SPI operations must be performed within semaphore protection:
     * ```cpp
     * WITH_SEMAPHORE(dev_sem);
     * dev->transfer(command, cmd_len, response, resp_len);
     * ```
     * 
     * @note Initialized during Init() method
     * @warning Null pointer indicates initialization failure
     * @see dev_sem for synchronization requirements
     * @see Init() for device acquisition
     */
    AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev;

    /**
     * @brief SPI device semaphore for thread-safe operations
     * 
     * @details Pointer to the semaphore associated with the SPI device,
     *          used to ensure atomic SPI transactions and prevent conflicts
     *          between different threads accessing the same SPI bus.
     *          All SPI operations must acquire this semaphore before
     *          communicating with the W25NXX device.
     * 
     * Synchronization Requirements:
     * - Must be held during all SPI command sequences
     * - Acquired via WITH_SEMAPHORE(dev_sem) macro
     * - Prevents bus conflicts with other SPI devices
     * - Ensures atomic multi-byte command sequences
     * 
     * Critical Sections:
     * All methods that perform SPI communication require semaphore protection:
     * - Device ID reading (getSectorCount)
     * - Status register access (ReadStatusRegBits, WriteStatusReg)
     * - Page read operations (PageToBuffer)
     * - Page write operations (BufferToPage)
     * - Erase operations (SectorErase, StartErase)
     * 
     * Usage Example:
     * ```cpp
     * {
     *     WITH_SEMAPHORE(dev_sem);
     *     uint8_t cmd = JEDEC_DEVICE_ID;
     *     dev->transfer(&cmd, 1, response, 4);
     * }
     * ```
     * 
     * @note Obtained from dev->get_semaphore() during Init()
     * @warning All SPI operations must use semaphore protection
     * @see dev for SPI device instance
     * @see WITH_SEMAPHORE macro for usage pattern
     */
    AP_HAL::Semaphore *dev_sem;

    /**
     * @brief Total number of erase blocks on the detected device
     * 
     * @details Stores the device-specific block count determined during
     *          device identification. This value is set based on the
     *          JEDEC device ID and defines the total storage capacity
     *          available for logging operations.
     * 
     * Device-Specific Values:
     * - W25N01GV: 1024 blocks (W25N01G_NUM_BLOCKS)
     * - W25N02KV: 2048 blocks (W25N02K_NUM_BLOCKS)
     * 
     * Block Specifications:
     * - Block Size: 128KB (64 pages × 2KB per page)
     * - Erase Unit: Complete blocks only (minimum erase size)
     * - Total Capacity: flash_blockNum × 128KB
     * 
     * Usage in Operations:
     * - Erase Progress: Tracks completion in InErase() method
     * - Capacity Calculation: Used to compute df_NumPages
     * - Range Validation: Ensures block addresses are valid
     * 
     * Calculation Relationship:
     * ```cpp
     * df_NumPages = flash_blockNum * df_PagePerBlock;
     * total_capacity = flash_blockNum * 128 * 1024; // bytes
     * ```
     * 
     * @note Set during getSectorCount() device identification
     * @warning Zero value indicates device detection failure
     * @see getSectorCount() for device-specific assignment
     * @see df_NumPages for total page calculation
     * @see InErase() for erase progress tracking
     */
    uint32_t flash_blockNum;

    /**
     * @brief Device failure status flag
     * 
     * @details Boolean flag indicating whether the W25NXX device has
     *          experienced a critical failure that prevents normal
     *          operation. When set to true, the device is considered
     *          non-functional and all operations should be avoided.
     * 
     * Failure Conditions:
     * - SPI device acquisition failure during Init()
     * - Device identification failure (unknown JEDEC ID)
     * - Timeout during WaitReady() operations (5 second limit)
     * - Critical initialization errors
     * 
     * Failure Detection Points:
     * - Init(): Set if getSectorCount() fails or SPI device unavailable
     * - WaitReady(): Set if device doesn't respond within timeout
     * - getSectorCount(): Set if unknown device ID detected
     * 
     * Impact on Operations:
     * - CardInserted(): Returns false when flash_died is true
     * - WaitReady(): Early return to prevent infinite blocking
     * - All operations: Should check flash_died before proceeding
     * 
     * Recovery:
     * - No automatic recovery mechanism implemented
     * - Requires system restart and re-initialization
     * - Device replacement may be necessary for hardware failures
     * 
     * @note Initially false, set to true on permanent failures
     * @warning Once set, device is considered permanently disabled
     * @see Init() for initialization failure handling
     * @see WaitReady() for timeout failure detection
     * @see CardInserted() for status reporting
     */
    bool flash_died;

    /**
     * @brief Timestamp when full-device erase operation began
     * 
     * @details Stores the millisecond timestamp (AP_HAL::millis()) when
     *          the complete device erase operation was initiated by
     *          StartErase(). This timestamp is used to track erase
     *          progress and calculate total erase duration.
     * 
     * State Management:
     * - Set to current time during StartErase() initialization
     * - Remains non-zero throughout the erase process
     * - Reset to zero when erase completes in InErase()
     * - Used as boolean indicator (non-zero = erase in progress)
     * 
     * Progress Monitoring:
     * - Duration calculation: AP_HAL::millis() - erase_start_ms
     * - Completion reporting: Final duration printed on completion
     * - Status indication: Non-zero value indicates erase active
     * 
     * Usage in Operations:
     * - StartErase(): Records start timestamp
     * - InErase(): Checks for non-zero to determine if erase active
     * - InErase(): Resets to zero on completion
     * 
     * Typical Erase Duration:
     * - W25N01GV: ~10 seconds (1024 blocks × 10ms per block)
     * - W25N02KV: ~20 seconds (2048 blocks × 10ms per block)
     * 
     * @note Zero value indicates no erase operation in progress
     * @warning Non-zero value indicates destructive operation in progress
     * @see StartErase() for timestamp initialization
     * @see InErase() for progress tracking and completion
     * @see erase_block for current block tracking
     */
    uint32_t erase_start_ms;

    /**
     * @brief Current block number being erased during full-device erase
     * 
     * @details Tracks the progress of the full-device erase operation
     *          by storing the next block number to be erased. This value
     *          is incremented after each block erase completes until
     *          all blocks on the device have been erased.
     * 
     * Erase Progress Tracking:
     * - Initialized to 1 in StartErase() (after block 0 already started)
     * - Incremented in InErase() after each block completes
     * - Compared to flash_blockNum for completion detection
     * - Reset to 0 when erase operation completes
     * 
     * Usage Pattern:
     * ```cpp
     * StartErase():  erase_block = 1        // Block 0 already started
     * InErase():     SectorErase(erase_block++)  // Erase next block
     * Completion:    erase_block >= flash_blockNum
     * ```
     * 
     * Progress Calculation:
     * - Blocks Remaining: flash_blockNum - erase_block
     * - Blocks Completed: erase_block (including block 0)
     * - Percentage: (erase_block / flash_blockNum) * 100
     * 
     * State Values:
     * - 0: No erase operation active
     * - 1: Block 0 erased, starting block 1
     * - N: Blocks 0 through N-1 completed
     * - flash_blockNum: All blocks erased (operation complete)
     * 
     * @note Zero indicates no erase in progress
     * @warning Value >= flash_blockNum indicates erase completion
     * @see StartErase() for initialization to 1
     * @see InErase() for increment and completion checking
     * @see flash_blockNum for total block count comparison
     */
    uint16_t erase_block;

    /**
     * @brief Page read cache validity flag
     * 
     * @details Boolean flag indicating whether the data currently stored
     *          in the internal buffer represents valid, up-to-date contents
     *          from the page address stored in df_Read_PageAdr. This cache
     *          validity tracking prevents unnecessary re-reading of the
     *          same page data.
     * 
     * Cache Management:
     * - Set to true after successful PageToBuffer() operation
     * - Set to false when cache becomes invalid or stale
     * - Checked in PageToBuffer() to avoid redundant reads
     * - Reset during write operations that may affect cached data
     * 
     * Cache Invalidation Conditions:
     * - Buffer contents modified by write operations
     * - Different page requested than currently cached
     * - Device reset or initialization
     * - Write operations to the currently cached page
     * 
     * Performance Optimization:
     * The read cache prevents redundant SPI transactions when the same
     * page is accessed multiple times in succession:
     * ```cpp
     * if (pageNum == df_Read_PageAdr && read_cache_valid) {
     *     return; // Use cached data, skip SPI read
     * }
     * ```
     * 
     * Cache Coherency:
     * - BufferToPage(): Invalidates cache if writing different page
     * - PageToBuffer(): Validates cache after successful read
     * - Init(): Implicitly invalid (no initial cache state)
     * 
     * Usage Pattern:
     * - PageToBuffer(): Check validity before reading
     * - BufferToPage(): Invalidate if page differs from cached
     * - Multiple reads: Benefit from cache when valid
     * 
     * @note Initially false (no valid cache data)
     * @warning Cache invalidation required for data coherency
     * @see PageToBuffer() for cache validation and setting
     * @see BufferToPage() for cache invalidation logic
     * @see df_Read_PageAdr for cached page address tracking
     */
    bool read_cache_valid;
};

/**
 * @section W25NXX Device Command Protocol
 * 
 * @details The W25NXX implementation uses standard JEDEC commands with device-specific
 *          extensions for NAND flash operation. All commands follow SPI protocol
 *          with command byte followed by address and/or data as required.
 * 
 * @subsection Standard JEDEC Commands
 * - JEDEC_DEVICE_ID (0x9F): Read manufacturer and device identification
 * - JEDEC_READ_STATUS (0x05): Read status register with register address parameter
 * - JEDEC_WRITE_STATUS (0x01): Write status register with address and data
 * - JEDEC_WRITE_ENABLE (0x06): Enable write/erase operations
 * - JEDEC_WRITE_DISABLE (0x04): Disable write/erase operations
 * - JEDEC_DEVICE_RESET (0xFF): Reset device to power-on state
 * 
 * @subsection NAND-Specific Commands
 * - JEDEC_PAGE_DATA_READ (0x13): Load page from array to data buffer
 * - JEDEC_READ_DATA (0x03): Read data from internal buffer with column address
 * - JEDEC_PAGE_WRITE (0x02): Load data to internal buffer with column address
 * - JEDEC_PROGRAM_EXECUTE (0x10): Program internal buffer to page array
 * - JEDEC_BLOCK_ERASE (0xD8): Erase complete 128KB block
 * 
 * @subsection W25NXX Register Map
 * - W25NXX_PROT_REG (0xA0): Protection register - write protection control
 * - W25NXX_CONF_REG (0xB0): Configuration register - ECC and buffer settings
 * - W25NXX_STATUS_REG (0xC0): Status register - busy/ready and error flags
 */

/**
 * @section Performance Characteristics and Timing Requirements
 * 
 * @details The W25NXX devices have specific timing requirements that must be
 *          observed for reliable operation. All timing constants are defined
 *          with appropriate safety margins.
 * 
 * @subsection Operation Timing
 * - Page Read Time: Maximum 60μs with ECC enabled (W25NXX_TIMEOUT_PAGE_READ_US)
 * - Page Program Time: Maximum 700μs (W25NXX_TIMEOUT_PAGE_PROGRAM_US)
 * - Block Erase Time: Maximum 10ms (W25NXX_TIMEOUT_BLOCK_ERASE_MS)
 * - Device Reset Time: Maximum 500ms (W25NXX_TIMEOUT_RESET_MS)
 * 
 * @subsection SPI Interface Requirements
 * - Clock Frequency: Up to 104MHz (device-dependent)
 * - Setup/Hold Times: Per JEDEC SPI flash specifications
 * - Command Latency: Immediate response for most commands
 * - Busy Polling: Required between consecutive operations
 * 
 * @subsection Performance Optimization
 * - Page Cache: Reduces redundant reads for consecutive access
 * - Batch Operations: Minimize SPI transaction overhead
 * - ECC Enable: Hardware error correction with minimal performance impact
 * - Buffer Mode: Optimizes read operations for sequential access
 */

/**
 * @section ECC Handling and Error Management
 * 
 * @details The W25NXX devices include built-in ECC (Error Correcting Code)
 *          capability for enhanced data reliability. ECC is enabled during
 *          initialization and operates transparently during all operations.
 * 
 * @subsection ECC Configuration
 * - ECC Engine: Internal hardware implementation
 * - Correction Capability: Single-bit error correction, multi-bit detection
 * - Enable Control: W25NXX_CONFIG_ECC_ENABLE bit in configuration register
 * - Performance Impact: Minimal overhead for read/write operations
 * 
 * @subsection Error Detection
 * - Program Failures: Detected via W25NXX_STATUS_PFAIL flag
 * - Erase Failures: Detected via W25NXX_STATUS_EFAIL flag
 * - ECC Errors: Handled transparently by device (correctable errors)
 * - Timeout Errors: Detected by WaitReady() timeout mechanism
 * 
 * @subsection Error Recovery
 * - Automatic retry not implemented (single-attempt operations)
 * - Device failure flag (flash_died) prevents continued operation
 * - Error reporting via debug output for diagnostic purposes
 * - Block marking for bad block management (future enhancement)
 */

/**
 * @section Power Management and Device Configuration
 * 
 * @details The W25NXX initialization sequence configures the device for
 *          optimal performance and reliability in the ArduPilot logging
 *          environment.
 * 
 * @subsection Power-On Initialization
 * 1. SPI device acquisition and semaphore setup
 * 2. Device identification via JEDEC ID reading
 * 3. Device reset sequence (500ms delay for stabilization)
 * 4. Protection register configuration (disable write protection)
 * 5. Configuration register setup (enable ECC and buffer mode)
 * 6. Status verification and diagnostic output
 * 
 * @subsection Configuration Settings
 * - Protection Register: All protection bits cleared (0x00)
 * - Configuration Register: ECC enabled + Buffer read mode (0x18)
 * - Write Protection: Disabled for normal logging operations
 * - Buffer Mode: Enabled for optimized read performance
 * 
 * @subsection Power Safety
 * - No special power-down sequence required
 * - Data integrity protected by ECC and device design
 * - Incomplete operations detected on next power-up
 * - Device reset clears any inconsistent state
 */

/**
 * @section Safety Warnings and Limitations
 * 
 * @warning Device-Specific Limitations
 * - Only W25N01GV and W25N02KV models are supported
 * - Other W25NXX variants require code modification
 * - SPI clock frequency must not exceed device specifications
 * - Proper power supply regulation required (3.3V ±5%)
 * 
 * @warning Timing Constraints
 * - All timeout values must be observed to prevent device damage
 * - Busy polling required between operations
 * - Reset timing (500ms) must be respected
 * - SPI setup/hold times per JEDEC specifications
 * 
 * @warning Data Integrity
 * - ECC provides protection but is not infallible
 * - Block wear leveling not implemented (application responsibility)
 * - No bad block management (device may develop bad blocks over time)
 * - Power loss during erase operations may corrupt data
 * 
 * @warning Compatibility Considerations
 * - Requires HAL SPI device with "dataflash" name designation
 * - Semaphore protection mandatory for all SPI operations
 * - AP_Logger_Block interface compliance required
 * - ChibiOS/Linux HAL backend dependent
 */

/**
 * @section Integration Requirements
 * 
 * @details Integration of the W25NXX backend requires proper hardware
 *          configuration and software setup.
 * 
 * @subsection Hardware Requirements
 * - SPI interface with CS, CLK, MOSI, MISO connections
 * - 3.3V power supply with adequate current capability
 * - Pull-up resistors on CS line (typically 10kΩ)
 * - Proper PCB layout with short traces and ground plane
 * 
 * @subsection Software Configuration
 * - HAL_LOGGING_FLASH_W25NXX_ENABLED compile-time flag
 * - SPI device registration with "dataflash" name
 * - Appropriate SPI clock frequency configuration
 * - Sufficient stack space for buffer operations
 * 
 * @subsection Performance Considerations
 * - SPI bus sharing with other devices (semaphore coordination)
 * - DMA usage for large transfers (if HAL supports)
 * - Interrupt priority for real-time logging requirements
 * - Memory allocation for 2KB page buffers
 */

#endif // HAL_LOGGING_FLASH_W25NXX_ENABLED
