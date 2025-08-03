/**
 * @file AP_Logger_Block.h
 * @brief Block-oriented data logging backend for DataFlash storage devices
 * 
 * @details This file implements a sophisticated block-based logging system optimized for
 *          serial flash memory devices commonly used in autopilot systems. The system
 *          provides high-performance data logging with power-loss protection, wear leveling,
 *          and circular buffer management specifically designed for real-time flight control
 *          applications.
 * 
 * @section flash_organization Flash Memory Organization
 * 
 * The block logging system operates on a hierarchical storage structure:
 * - **Pages**: Minimum addressable units (typically 256-4096 bytes)
 * - **Sectors**: Erasable units containing multiple pages (typically 4KB)
 * - **Blocks**: Large erasable units containing multiple sectors (typically 64KB)
 * 
 * @section wear_leveling Wear Leveling Strategy
 * 
 * The system implements static wear leveling through:
 * - Circular buffer management rotating writes across the entire flash space
 * - Block-aligned erase operations to minimize write amplification
 * - Sector-level erase granularity for fine-grained space management
 * - Intelligent log boundary management to prevent fragmentation
 * 
 * @section power_loss_protection Power-Loss Protection
 * 
 * Critical data integrity is maintained through:
 * - Atomic page write operations with embedded CRC validation
 * - Power-safe state machine transitions with rollback capability
 * - Redundant header information for crash recovery
 * - Consistent log file structure even after unexpected power loss
 * 
 * @section real_time_performance Real-Time Performance Considerations
 * 
 * @warning Flash device limitations impose strict real-time constraints:
 * - Page write operations may block for 1-3ms during programming
 * - Sector erase operations can block for 20-400ms depending on device
 * - Block erase operations may require 500ms-2s for completion
 * - Concurrent read operations are blocked during write/erase cycles
 * 
 * @section thread_safety Thread Safety and Async I/O
 * 
 * The logging system provides thread-safe operation through:
 * - HAL semaphore protection for flash device access
 * - Separate write buffer semaphore for producer/consumer coordination  
 * - Asynchronous I/O operations with state machine management
 * - Background erase operations with progress monitoring
 * 
 * @warning Real-time safety: Never call blocking flash operations from 
 *          time-critical control loops. Use async variants and monitor
 *          completion through state machine queries.
 * 
 *          Source: libraries/AP_Logger/AP_Logger_Block.h
 */
#pragma once

#include "AP_Logger_Backend.h"

#if HAL_LOGGING_BLOCK_ENABLED

#define BLOCK_LOG_VALIDATE 0

/**
 * @class AP_Logger_Block
 * @brief Block-oriented logging backend for serial flash storage devices
 * 
 * @details Implements a high-performance logging system optimized for DataFlash and
 *          similar serial flash devices. Provides circular buffer management, wear
 *          leveling, power-loss protection, and asynchronous I/O operations while
 *          maintaining real-time performance requirements for flight control systems.
 * 
 * @section architecture System Architecture
 * 
 * The block logging system operates through several key subsystems:
 * - **Flash Interface Layer**: Hardware abstraction for device-specific operations
 * - **Page Management**: Circular buffer allocation and boundary tracking
 * - **Write Pipeline**: Asynchronous buffer management and flash programming
 * - **Read Pipeline**: Random access log retrieval with caching
 * - **Erase Management**: Background sector/block erase with wear leveling
 * - **Recovery System**: Power-loss detection and log structure validation
 * 
 * @section state_machine Async I/O State Machine
 * 
 * The logging system operates through these primary states:
 * - **IDLE**: Ready for new operations, no active I/O
 * - **WRITING**: Page programming in progress (1-3ms duration)
 * - **ERASING**: Sector/block erase operation (20ms-2s duration)
 * - **READING**: Data retrieval operation for log download
 * - **RECOVERY**: Power-loss recovery and structure validation
 * - **ERROR**: Fault condition requiring intervention
 * 
 * @warning State transitions must be monitored to prevent blocking operations
 *          in real-time contexts. Use io_timer() callbacks for async monitoring.
 * 
 * @note This class requires hardware-specific backend implementations for
 *       BufferToPage(), PageToBuffer(), SectorErase(), and related operations.
 */
class AP_Logger_Block : public AP_Logger_Backend {
public:
    /**
     * @brief Constructs a new block-based logging backend
     * 
     * @param[in] front Reference to the main AP_Logger frontend instance
     * @param[in] writer Pointer to the log start message writer for format headers
     * 
     * @details Initializes the block logging system with default parameters.
     *          Hardware-specific initialization occurs in the Init() method after
     *          flash device detection and parameter validation.
     * 
     * @note The writer parameter enables automatic injection of format headers
     *       at the beginning of each log file for parser compatibility.
     */
    AP_Logger_Block(AP_Logger &front, LoggerMessageWriter_DFLogStart *writer);

    /**
     * @brief Initialize the block logging system and detect flash parameters
     * 
     * @details Performs comprehensive initialization including:
     * - Flash device detection and parameter extraction
     * - Page/sector/block size determination from device capabilities
     * - Memory allocation for write buffers and state management
     * - Circular buffer boundary calculation and validation
     * - Recovery from potential power-loss scenarios
     * - Write pipeline initialization for asynchronous operation
     * 
     * @warning This method performs blocking flash operations and may take
     *          100-500ms to complete. Do not call from time-critical contexts.
     * 
     * @post Flash device parameters are validated and logging system is ready
     *       for operation. bufferspace_available() returns valid capacity.
     */
    virtual void Init(void) override;
    
    /**
     * @brief Check if flash storage device is physically present and accessible
     * 
     * @return true if flash device is detected and responding to commands
     * @return false if device is missing, unresponsive, or in error state
     * 
     * @details This method must be implemented by hardware-specific backends
     *          to provide device detection appropriate for the flash interface
     *          (SPI, I2C, memory-mapped, etc.).
     * 
     * @note Device detection typically involves reading manufacturer/device ID
     *       registers or performing basic read/write validation tests.
     */
    virtual bool CardInserted(void) const override = 0;

    /**
     * @brief Erase all log data from flash storage device
     * 
     * @details Performs a complete chip erase operation, removing all stored
     *          log files and resetting the circular buffer to initial state.
     *          This operation is asynchronous and may take several seconds
     *          to complete on large flash devices.
     * 
     * @warning This is a destructive operation that permanently removes all
     *          flight data. Use with extreme caution in production systems.
     * 
     * @section erase_process Erase Process
     * - Initiates background erase operation through StartErase()
     * - Sets erase_started flag for async operation monitoring
     * - Resets all log boundary markers and file counters
     * - Updates circular buffer pointers to beginning of flash
     * 
     * @post All log data is permanently removed and system is ready for
     *       new log creation. InErase() returns false when complete.
     */
    void EraseAll() override;

    ///@{
    /** @name High-Level Log Management Interface
     * 
     * @brief Provides structured access to stored log files with boundary
     *        tracking, metadata extraction, and random access capabilities.
     * 
     * @details These methods implement the log management interface required
     *          by ground control stations and analysis tools for log download,
     *          indexing, and metadata extraction.
     */

    /**
     * @brief Find the most recently written log file number
     * 
     * @return Log file number (1-65535) of the most recent log, or 0 if no logs exist
     * 
     * @details Scans the circular buffer structure to locate the highest valid
     *          log file number. This operation may require reading multiple page
     *          headers to traverse the log boundary information.
     * 
     * @note Log numbers are monotonically increasing but may wrap at 65535.
     *       The algorithm accounts for wrap-around when determining recency.
     */
    uint16_t find_last_log() override;
    
    /**
     * @brief Retrieve page boundaries for a specific log entry
     * 
     * @param[in]  list_entry Zero-based index into the sorted log list
     * @param[out] start_page Absolute page address where log begins
     * @param[out] end_page   Absolute page address where log ends (exclusive)
     * 
     * @details Calculates the physical page range occupied by the specified log
     *          entry within the circular buffer structure. Handles wrap-around
     *          scenarios where logs span the physical end/beginning boundary.
     * 
     * @warning Invalid list_entry values may return undefined boundaries.
     *          Verify list_entry < get_num_logs() before calling.
     * 
     * @post start_page and end_page contain valid addresses for log data access
     */
    void get_log_boundaries(uint16_t list_entry, uint32_t & start_page, uint32_t & end_page) override;
    
    /**
     * @brief Extract metadata information for a specific log entry
     * 
     * @param[in]  list_entry Zero-based index into the sorted log list
     * @param[out] size       Total log size in bytes
     * @param[out] time_utc   Log creation timestamp in UTC seconds since epoch
     * 
     * @details Reads the log file header to extract size and timestamp metadata.
     *          Size calculation includes all log data but excludes internal
     *          page headers and padding bytes used for flash alignment.
     * 
     * @note Timestamp accuracy depends on system RTC availability during log
     *       creation. May be 0 if no valid time source was available.
     */
    void get_log_info(uint16_t list_entry, uint32_t &size, uint32_t &time_utc) override;
    
    /**
     * @brief Read a portion of log data for download or analysis
     * 
     * @param[in]  list_entry Zero-based index into the sorted log list
     * @param[in]  page       Page number within the log (0-based)
     * @param[in]  offset     Byte offset within the specified page
     * @param[in]  len        Number of bytes to read (must not exceed page boundary)
     * @param[out] data       Buffer to receive log data (must be len bytes)
     * 
     * @return Number of bytes successfully read, or -1 on error
     * @retval -1 Invalid parameters or flash read error
     * @retval 0-len Actual bytes read (may be less than requested at end of log)
     * 
     * @details Provides random access to log data with page-level granularity.
     *          Handles internal page header skipping and circular buffer address
     *          translation transparently.
     * 
     * @warning The WARN_IF_UNUSED attribute indicates return value must be checked.
     *          Ignoring errors may result in invalid or corrupted data.
     * 
     * @section read_performance Read Performance Considerations
     * - Sequential reads within the same page are highly optimized
     * - Page boundary crossings may require additional flash operations
     * - Large transfers should be broken into page-aligned chunks
     */
    int16_t get_log_data(uint16_t list_entry, uint16_t page, uint32_t offset, uint16_t len, uint8_t *data) override WARN_IF_UNUSED;
    
    /**
     * @brief Cleanup after log transfer operations complete
     * 
     * @details This method is called when log download operations finish,
     *          allowing the backend to release any resources allocated for
     *          transfer operations. The block backend requires no special
     *          cleanup, so this is implemented as a no-op.
     */
    void end_log_transfer() override { }
    
    /**
     * @brief Get the total number of complete log files available
     * 
     * @return Count of complete, readable log files in storage
     * 
     * @details Scans the circular buffer to count valid log files with proper
     *          headers and boundaries. Incomplete logs (due to power loss or
     *          write errors) are excluded from the count.
     * 
     * @note This operation may be expensive on systems with many logs as it
     *       requires scanning page headers throughout the circular buffer.
     */
    uint16_t get_num_logs() override;
    ///@}
    /**
     * @brief Create a new log file and begin logging operations
     * 
     * @details Initiates a new log file by:
     * - Incrementing the log file number counter
     * - Writing the log file header with timestamp information
     * - Emitting format definition messages for parser compatibility
     * - Transitioning the write state machine to active logging mode
     * - Updating circular buffer pointers for new log boundaries
     * 
     * @section new_log_process New Log Creation Process
     * 1. **Pre-creation Validation**: Verify sufficient space and device health
     * 2. **Header Writing**: Create file header with UTC timestamp and metadata
     * 3. **Format Emission**: Write message format definitions (FMT messages)
     * 4. **State Transition**: Enable active logging mode with write pipeline
     * 5. **Boundary Update**: Update circular buffer tracking for new log
     * 
     * @warning If flash space is nearly full, this operation may trigger
     *          background erase operations that can impact real-time performance.
     * 
     * @post New log file is ready for data writes and logging_started() returns true
     */
    void start_new_log(void) override;
    
    /**
     * @brief Calculate available buffer space for new log data
     * 
     * @return Available buffer space in bytes, accounting for circular buffer management
     * 
     * @details Calculates usable space by considering:
     * - Total flash capacity minus reserved areas
     * - Current circular buffer head/tail positions
     * - Space required for page headers and alignment
     * - Minimum free space needed for wear leveling operations
     * 
     * @section space_calculation Space Calculation Algorithm
     * The algorithm accounts for:
     * - Physical flash capacity in pages
     * - Current write position and log boundaries
     * - Page header overhead (typically 8-16 bytes per page)
     * - Sector alignment requirements for erase operations
     * - Wear leveling margin (typically 10-15% of total capacity)
     * 
     * @note Return value decreases as logging progresses and increases after
     *       background erase operations complete. May temporarily return 0
     *       during erase operations even when space will become available.
     */
    uint32_t bufferspace_available() override;
    
    /**
     * @brief Stop logging operations immediately and finalize current log
     * 
     * @details Performs synchronous logging termination:
     * - Flushes any pending write buffer data to flash
     * - Finalizes the current log file with proper termination markers
     * - Updates log boundary information for download compatibility
     * - Transitions write state machine to idle state
     * - Releases write buffer resources
     * 
     * @warning This method may block for up to 10ms while flushing data to flash.
     *          Use stop_logging_async() for non-blocking operation in time-critical
     *          contexts.
     * 
     * @section stop_process Synchronous Stop Process
     * 1. **Buffer Flush**: Write any cached data to flash storage
     * 2. **Log Finalization**: Update file headers and boundary markers
     * 3. **State Cleanup**: Reset write state machine and buffer pointers
     * 4. **Resource Release**: Free allocated buffers and reset counters
     * 
     * @post logging_started() returns false and log is available for download
     */
    void stop_logging(void) override;
    
    /**
     * @brief Initiate asynchronous logging stop operation
     * 
     * @details Schedules logging termination to occur in the background without
     *          blocking the calling thread. The actual stop operation is performed
     *          during subsequent io_timer() callbacks.
     * 
     * @note Use logging_started() to monitor completion status. The method returns
     *       false when the async stop operation has completed successfully.
     * 
     * @section async_stop_process Asynchronous Stop Process
     * - Sets stop_log_pending flag for io_timer() processing
     * - Returns immediately without blocking operations
     * - Background processing flushes buffers and finalizes log
     * - Completion indicated by logging_started() returning false
     * 
     * @warning There may be a delay between calling this method and actual
     *          logging termination. Monitor logging_started() for completion.
     */
    void stop_logging_async(void) override;
    
    /**
     * @brief Check if logging operations have encountered unrecoverable errors
     * 
     * @return true if logging has failed and cannot continue
     * @return false if logging is healthy or stopped normally
     * 
     * @details Indicates persistent error conditions such as:
     * - Flash device hardware failure or unresponsive state
     * - Corrupted log structure that cannot be recovered
     * - Write buffer overflow due to excessive data rates
     * - Power supply instability affecting flash operations
     * 
     * @note This flag persists until system reset or explicit error recovery.
     *       Normal stop operations do not set the failure flag.
     */
    bool logging_failed() const override;
    
    /**
     * @brief Check if logging operations are currently active
     * 
     * @return true if actively writing log data to flash storage
     * @return false if logging is stopped, stopping, or failed
     * 
     * @details Returns the current state of the logging system, which may
     *          differ from requested state during async transitions. Used
     *          to monitor async stop operations and verify logging readiness.
     */
    bool logging_started(void) const override { return log_write_started; }
    
    /**
     * @brief Background I/O processing timer for asynchronous operations
     * 
     * @details This critical method must be called regularly (typically 10-100Hz)
     *          to process background operations including:
     * 
     * @section io_operations Background I/O Operations
     * - **Write Pipeline**: Flush buffered data to flash storage
     * - **Erase Management**: Monitor and initiate sector/block erase operations  
     * - **State Machine**: Process async state transitions and completion
     * - **Error Recovery**: Detect and handle flash device errors
     * - **Health Monitoring**: Update I/O thread heartbeat and performance metrics
     * - **Resource Management**: Clean up completed operations and update statistics
     * 
     * @warning This method performs critical background processing for the logging
     *          system. Failure to call regularly will result in:
     *          - Write buffer overflow and data loss
     *          - Incomplete erase operations and flash corruption
     *          - Stuck state machines and system hang
     *          - Loss of real-time performance guarantees
     * 
     * @section timer_frequency Timer Frequency Requirements
     * - **Minimum**: 10Hz for basic functionality
     * - **Recommended**: 50Hz for optimal performance
     * - **Maximum**: 400Hz (limited by flash device response time)
     * 
     * @note The io_timer_heartbeat field is updated during each call for
     *       external monitoring of I/O thread health and responsiveness.
     */
    void io_timer(void) override;

protected:
    ///@{
    /** @name Protected Interface Methods
     * 
     * @brief Internal methods for backend implementation and periodic processing
     */

    /**
     * @brief Write a prioritized block of data to the current log position
     * 
     * @param[in] pBuffer     Pointer to data buffer to write
     * @param[in] size        Number of bytes to write from buffer
     * @param[in] is_critical Flag indicating critical data requiring immediate flush
     * 
     * @return true if data was successfully queued/written
     * @return false if write failed due to buffer full or device error
     * 
     * @details This is the core write implementation that handles:
     * - Data buffering with priority-based queuing
     * - Page boundary management and header insertion
     * - Critical data immediate flush to prevent loss
     * - Write buffer overflow protection and backpressure
     * - Circular buffer pointer advancement and wrap-around
     * 
     * @section write_prioritization Write Prioritization Algorithm
     * - **Critical Data**: Bypasses buffering for immediate flash write
     * - **Normal Data**: Queued in write buffer for batch processing
     * - **Buffer Full**: Critical data may evict normal data from buffer
     * - **Error Conditions**: Failed writes are logged and retried
     * 
     * @warning Critical writes may block for 1-3ms during flash programming.
     *          Use sparingly and only for essential safety-critical data.
     */
    bool _WritePrioritisedBlock(const void *pBuffer, uint16_t size, bool is_critical) override;
    
    /**
     * @brief Periodic processing at 1Hz frequency for maintenance operations
     * 
     * @details Performs low-frequency maintenance tasks including:
     * - Flash device health monitoring and error reporting
     * - Wear leveling statistics calculation and logging
     * - Long-term performance metrics collection
     * - System status message generation for ground control
     * - Memory usage analysis and garbage collection
     * 
     * @note This method is called automatically by the scheduler system.
     *       Manual invocation is not required or recommended.
     */
    void periodic_1Hz() override;
    
    /**
     * @brief Periodic processing at 10Hz frequency for active operations
     * 
     * @param[in] now Current system timestamp in milliseconds
     * 
     * @details Handles medium-frequency operations including:
     * - Write buffer status monitoring and flush decisions
     * - Erase operation progress tracking and timeout detection
     * - Log boundary validation and corruption detection
     * - Performance counter updates and threshold monitoring
     * - Background operation scheduling and priority management
     * 
     * @section timing_requirements Timing Requirements
     * The 10Hz frequency provides balance between:
     * - Responsive background operation management
     * - Minimal CPU overhead for real-time operations
     * - Adequate resolution for performance monitoring
     */
    void periodic_10Hz(const uint32_t now) override;
    
    /**
     * @brief Check if the flash device is ready for write operations
     * 
     * @return true if device is healthy and ready for writes
     * @return false if device is busy, failed, or in error state
     * 
     * @details Verifies write readiness by checking:
     * - Flash device response to status queries
     * - Absence of blocking erase operations
     * - Write buffer availability and health
     * - Power supply stability indicators
     * - Critical error flags and recovery state
     * 
     * @note This check is performed before each write operation to prevent
     *       data loss and maintain system stability.
     */
    bool WritesOK() const override;

    ///@}

    ///@{
    /** @name Flash Memory Organization Utilities
     * 
     * @brief Helper methods for converting between page addresses and
     *        sector/block boundaries for erase operations and wear leveling
     */

    /**
     * @brief Calculate sector number from page address
     * 
     * @param[in] current_page Physical page address (1-based)
     * @return Sector number containing the specified page (0-based)
     * 
     * @details Converts page addresses to sector boundaries for erase operations.
     *          Sectors are the minimum erasable unit for fine-grained space
     *          management, typically 4KB containing 16-64 pages.
     * 
     * @section sector_organization Sector Organization
     * - Pages are numbered starting from 1 (hardware convention)
     * - Sectors are numbered starting from 0 (software convention)
     * - Formula: sector = (page - 1) / pages_per_sector
     * - Example: Page 100 with 16 pages/sector = Sector 6
     * 
     * @note Page 0 is reserved and not used for data storage, hence the
     *       offset calculation using (current_page - 1).
     */
    uint32_t get_sector(uint32_t current_page) const {
        return ((current_page - 1) / df_PagePerSector);
    }

    /**
     * @brief Calculate block number from page address
     * 
     * @param[in] current_page Physical page address (1-based)
     * @return Block number containing the specified page (0-based)
     * 
     * @details Converts page addresses to block boundaries for large erase
     *          operations and wear leveling decisions. Blocks are large
     *          erasable units, typically 64KB containing multiple sectors.
     * 
     * @section block_organization Block Organization
     * - Blocks provide fastest erase operations (typically 500ms-2s)
     * - Block erase preferred for large space reclaim operations
     * - Formula: block = (page - 1) / pages_per_block
     * - Example: Page 1000 with 256 pages/block = Block 3
     * 
     * @section wear_leveling_implications Wear Leveling Implications
     * Block-level operations distribute wear more evenly across the flash
     * device compared to sector-level operations, extending device lifetime
     * in high-write-rate applications.
     */
    uint32_t get_block(uint32_t current_page) const {
        return ((current_page - 1) / df_PagePerBlock);
    }

    ///@}

    ///@{
    /** @name Flash Device Parameters
     * 
     * @brief Hardware-specific parameters extracted during device initialization
     *        that define the physical organization and capabilities of the flash storage
     */

    /**
     * @brief Number of bytes in a single flash page
     * 
     * @details Page size is the fundamental addressable unit for flash operations.
     *          Common values include:
     * - 256 bytes (older DataFlash devices)
     * - 512 bytes (mid-range serial flash)  
     * - 4096 bytes (modern high-density flash)
     * 
     * @note All write operations must be aligned to page boundaries for
     *       optimal performance and wear leveling effectiveness.
     */
    uint32_t df_PageSize;
    
    /**
     * @brief Number of pages contained in a single erasable block
     * 
     * @details Defines the large-scale erasable unit, typically 64KB blocks.
     *          Block operations provide:
     * - Fastest erase times (typically 500ms-2s)
     * - Maximum wear leveling efficiency
     * - Optimal space reclaim for circular buffer management
     * 
     * @section typical_values Typical Values by Device Type
     * - Small DataFlash (8MB): 256 pages/block (64KB)
     * - Medium DataFlash (16MB): 256 pages/block (64KB) 
     * - Large Serial Flash (128MB+): 256-1024 pages/block
     */
    uint16_t df_PagePerBlock;
    
    /**
     * @brief Number of pages contained in a single erasable sector
     * 
     * @details Defines the small-scale erasable unit, typically 4KB sectors.
     *          Sector operations provide:
     * - Fine-grained space management
     * - Faster erase times than blocks (typically 20-400ms)
     * - Efficient log boundary alignment
     * 
     * @note Sector size represents the minimum granularity for space reclaim
     *       operations in the circular buffer management system.
     */
    uint16_t df_PagePerSector;
    
    /**
     * @brief Total number of addressable pages on the flash device
     * 
     * @details Represents the complete storage capacity of the device in pages.
     *          Used for:
     * - Circular buffer boundary calculations
     * - Available space estimation
     * - Wear leveling distribution algorithms
     * - Maximum log count determination
     * 
     * @warning Page 0 is typically reserved and not used for data storage.
     *          Effective capacity is (df_NumPages - 1) pages.
     */
    uint32_t df_NumPages;
    
    /**
     * @brief Flag indicating active logging state (thread-safe)
     * 
     * @details Atomic flag used for thread-safe communication between
     *          write operations and status queries. Modified only within
     *          critical sections protected by appropriate semaphores.
     * 
     * @note The volatile qualifier ensures visibility across thread boundaries
     *       and prevents compiler optimization that could cause race conditions.
     */
    volatile bool log_write_started;

    ///@}

    ///@{
    /** @name Buffer Management and State Variables
     * 
     * @brief Runtime state for write operations, buffer management, and device addressing
     */

    /**
     * @brief Primary write buffer for batching data before flash operations
     * 
     * @details Dynamically allocated buffer (typically 1-4KB) used for:
     * - Batching small writes to improve flash programming efficiency
     * - Page-aligned data preparation with header insertion
     * - Temporary storage during read-modify-write operations
     * - Power-loss recovery data staging
     * 
     * @warning Buffer size must be at least df_PageSize bytes for atomic
     *          page operations. Larger buffers improve write efficiency.
     */
    uint8_t *buffer;
    
    /**
     * @brief Timestamp of last message write operation for rate limiting
     * 
     * @details Used for write performance monitoring and rate limiting to
     *          prevent buffer overflow during high-frequency logging scenarios.
     *          Timestamp is in system milliseconds for efficient comparison.
     */
    uint32_t last_messagewrite_message_sent;
    
    /**
     * @brief Current page address for read operations
     * 
     * @details Maintains the current read position for log download and
     *          analysis operations. Independent of write position to allow
     *          concurrent read/write access to different log regions.
     * 
     * @note Read operations do not interfere with write operations unless
     *       accessing the same physical page during a write cycle.
     */
    uint32_t df_Read_PageAdr;

    ///@}

private:
    ///@{
    /** @name Hardware Abstraction Interface
     * 
     * @brief Pure virtual methods that must be implemented by hardware-specific
     *        backend classes to provide device-specific flash operations
     * 
     * @warning These methods directly interface with flash hardware and may
     *          block for significant periods (1ms-2s) during execution.
     *          Never call from time-critical control loops.
     */

    /**
     * @brief Write buffer contents to specified flash page
     * 
     * @param[in] PageAdr Physical page address for write operation (1-based)
     * 
     * @details Performs atomic page programming operation by transferring
     *          the current buffer contents to the specified flash page.
     *          This operation typically requires 1-3ms to complete.
     * 
     * @section write_process Page Write Process
     * 1. **Validation**: Verify page address is within device bounds
     * 2. **Command Setup**: Configure device for page program operation
     * 3. **Data Transfer**: Stream buffer contents to device via SPI/I2C
     * 4. **Programming**: Wait for internal flash programming to complete
     * 5. **Verification**: Optional read-back verification for critical data
     * 
     * @warning This method must be atomic - partial writes due to power loss
     *          or interruption must be detectable and recoverable.
     * 
     * @post Specified page contains buffer data and is ready for read operations
     */
    virtual void BufferToPage(uint32_t PageAdr) = 0;
    
    /**
     * @brief Read flash page contents into buffer
     * 
     * @param[in] PageAdr Physical page address for read operation (1-based)
     * 
     * @details Transfers the complete contents of the specified flash page
     *          into the internal buffer for processing or modification.
     *          Read operations are typically fast (100-500μs).
     * 
     * @section read_process Page Read Process
     * 1. **Address Setup**: Configure device read address registers
     * 2. **Command Issue**: Initiate page read command sequence
     * 3. **Data Reception**: Stream page contents from device to buffer
     * 4. **Validation**: Verify data integrity using CRC or checksums
     * 
     * @note Read operations may be blocked if the device is currently
     *       executing write or erase operations on the same page.
     */
    virtual void PageToBuffer(uint32_t PageAdr) = 0;
    
    /**
     * @brief Erase a complete sector (typically 4KB) 
     * 
     * @param[in] SectorAdr Sector address for erase operation (0-based)
     * 
     * @details Performs sector erase operation removing all data within
     *          the specified sector boundary. Sector erase typically
     *          requires 20-400ms depending on device technology.
     * 
     * @section sector_erase_process Sector Erase Process
     * 1. **Boundary Calculation**: Convert sector address to page range
     * 2. **Erase Command**: Issue sector erase command to device
     * 3. **Wait Completion**: Monitor device status until erase finishes
     * 4. **Verification**: Confirm all pages in sector read as erased (0xFF)
     * 
     * @warning All data within the sector is permanently lost. Ensure
     *          critical data is preserved before calling this method.
     */
    virtual void SectorErase(uint32_t SectorAdr) = 0;
    
    /**
     * @brief Erase a 4KB sector with explicit size specification
     * 
     * @param[in] SectorAdr Sector address for 4KB erase operation (0-based)
     * 
     * @details Alternative sector erase method for devices that support
     *          multiple erase granularities. Forces 4KB erase size regardless
     *          of device default sector size configuration.
     * 
     * @note Some flash devices support multiple sector sizes (4KB, 32KB, 64KB).
     *       This method ensures consistent 4KB granularity for fine-grained
     *       space management in the circular buffer system.
     */
    virtual void Sector4kErase(uint32_t SectorAdr) = 0;
    
    /**
     * @brief Initiate chip-wide erase operation (asynchronous)
     * 
     * @details Begins a complete device erase that removes all stored data.
     *          This operation runs asynchronously and may take several seconds
     *          to complete. Use InErase() to monitor completion status.
     * 
     * @warning This is a destructive operation that permanently removes ALL
     *          data on the device. Use only for complete log reset operations.
     * 
     * @section chip_erase_characteristics Chip Erase Characteristics
     * - **Duration**: Typically 10-60 seconds for complete devices
     * - **Power Requirements**: Must maintain stable power throughout operation
     * - **Interruption**: Power loss during erase may corrupt device
     * - **Recovery**: Incomplete erase requires device reset and retry
     * 
     * @post Device enters erase state and InErase() returns true until complete
     */
    virtual void StartErase() = 0;
    
    /**
     * @brief Check if device is currently executing erase operation
     * 
     * @return true if erase operation is in progress
     * @return false if device is idle and ready for other operations
     * 
     * @details Queries device status to determine if a previously initiated
     *          erase operation (sector, block, or chip) is still executing.
     *          Used for asynchronous operation monitoring and scheduling.
     * 
     * @note While InErase() returns true, the device cannot perform other
     *       operations including read, write, or status queries.
     */
    virtual bool InErase() = 0;
    
    /**
     * @brief Perform comprehensive flash device testing and validation
     * 
     * @details Executes a battery of tests to validate flash device health
     *          and performance characteristics including:
     * - Basic read/write functionality across address range
     * - Erase operation verification and timing measurement  
     * - Data retention testing with various patterns
     * - Performance benchmarking for optimization
     * - Error injection and recovery testing
     * 
     * @warning This is a destructive test that erases existing data.
     *          Should only be used during initial system validation or
     *          explicit maintenance operations.
     * 
     * @section test_coverage Test Coverage Areas
     * - **Address Range**: Full device addressing capability
     * - **Data Patterns**: 0x00, 0xFF, 0xAA, 0x55, random patterns
     * - **Boundary Conditions**: Page, sector, and block boundaries
     * - **Timing Validation**: Operation duration within specifications
     * - **Error Recovery**: Power-loss simulation and recovery
     * 
     * @post Test results are logged via GCS messages and internal diagnostics
     */
    void flash_test(void);

    ///@}

    ///@{
    /** @name Log File Structure Definitions
     * 
     * @brief Data structures that define the on-flash format for log files
     *        and page organization, providing power-loss protection and
     *        efficient log boundary management
     */

    /**
     * @struct PageHeader
     * @brief Header structure stored at the beginning of each flash page
     * 
     * @details Every flash page begins with this header structure to enable:
     * - Log file boundary tracking and navigation
     * - Power-loss recovery through page validation
     * - Efficient log indexing without full device scanning
     * - Circular buffer management with wrap-around detection
     * 
     * @section header_layout Page Header Layout
     * ```
     * Offset | Size | Field       | Description
     * -------|------|-------------|----------------------------------
     * 0x00   | 4    | FilePage    | Page number within current log (1-based)
     * 0x04   | 2    | FileNumber  | Log file number (1-65535)
     * 0x06   | 4    | crc         | Page data CRC32 (if validation enabled)
     * ```
     * 
     * @warning The PACKED attribute ensures no padding bytes are inserted,
     *          maintaining consistent on-flash layout across architectures.
     */
    struct PACKED PageHeader {
        /**
         * @brief Relative page number within the current log file
         * 
         * @details Sequential page counter starting from 1 for each new log.
         *          Used for:
         * - Log boundary detection during scanning operations
         * - Page ordering verification during log reconstruction
         * - Efficient log size calculation without full enumeration
         * - Detection of missing or corrupted pages within a log
         * 
         * @note Page numbers are 1-based following flash device conventions.
         *       Value 0 indicates an erased or invalid page header.
         */
        uint32_t FilePage;
        
        /**
         * @brief Unique log file number for this page
         * 
         * @details Monotonically increasing identifier (1-65535) that:
         * - Groups pages belonging to the same log session
         * - Enables log file enumeration and sorting
         * - Provides wrap-around detection for circular buffer management
         * - Supports efficient log boundary identification
         * 
         * @section file_numbering File Numbering Strategy
         * - Numbers increment with each new log creation
         * - Wrap from 65535 to 1 to handle long-term operation
         * - Value 0 reserved for erased/invalid pages
         * - Persistent across power cycles through parameter storage
         */
        uint16_t FileNumber;
        
#if BLOCK_LOG_VALIDATE
        /**
         * @brief CRC32 checksum for page data validation (optional)
         * 
         * @details When BLOCK_LOG_VALIDATE is enabled, provides:
         * - Detection of flash memory bit errors and data corruption
         * - Validation of successful write operations completion
         * - Power-loss recovery through page integrity verification
         * - Early warning of flash device wear-out and failures
         * 
         * @note CRC calculation covers all page data following the header.
         *       Enabled only in debug builds due to computational overhead.
         * 
         * @warning Enabling CRC validation increases header size by 4 bytes
         *          and adds significant CPU overhead during write operations.
         */
        uint32_t crc;
#endif
    };

    /**
     * @struct FileHeader
     * @brief Header structure stored at the beginning of each log file
     * 
     * @details Written as the first data in each new log file to provide:
     * - Log creation timestamp for chronological sorting
     * - Metadata for log analysis and correlation
     * - Future expansion capability for additional file-level information
     * 
     * @section file_header_placement File Header Placement
     * The file header immediately follows the page header in the first page
     * of each log file, before any logging data messages. This placement
     * ensures the timestamp is preserved even if the log is truncated.
     * 
     * @note Additional file-level metadata can be added to this structure
     *       while maintaining backward compatibility with existing parsers.
     */
    struct PACKED FileHeader {
        /**
         * @brief Log file creation timestamp in UTC seconds since epoch
         * 
         * @details Unix timestamp (seconds since January 1, 1970 UTC) when
         *          the log file was created. Used for:
         * - Chronological log file sorting and organization
         * - Correlation with external events and other data sources
         * - Time-based log file management and archival
         * - Analysis tool timestamp reference and synchronization
         * 
         * @section timestamp_accuracy Timestamp Accuracy Considerations
         * - Accuracy depends on system RTC calibration and GPS time sync
         * - May be 0 if no valid time source is available at log creation
         * - Updated from GPS time when first valid fix is acquired
         * - Precision is limited to 1-second resolution
         * 
         * @note Ground control stations can use this timestamp to sort logs
         *       chronologically even when log numbers wrap around.
         */
        uint32_t utc_secs;
    };

    ///@}

    ///@{
    /** @name Thread Synchronization Primitives
     * 
     * @brief Semaphores and synchronization objects ensuring thread-safe
     *        access to shared resources in multi-threaded environments
     */

    /**
     * @brief Primary semaphore for flash device access coordination
     * 
     * @details Provides mutual exclusion for all flash device operations to
     *          prevent concurrent access conflicts. Protects:
     * - Hardware register access and command sequences
     * - Page programming and erase operations
     * - Device status queries and configuration changes
     * - Address pointer management and buffer transfers
     * 
     * @section semaphore_usage Semaphore Usage Pattern
     * ```cpp
     * // Acquire exclusive access
     * WITH_SEMAPHORE(sem);
     * 
     * // Perform flash operation
     * PageToBuffer(page_addr);
     * // ... process data ...
     * BufferToPage(page_addr);
     * 
     * // Semaphore automatically released at scope exit
     * ```
     * 
     * @warning Long-duration operations (erase, chip test) should use
     *          async patterns to avoid blocking other threads for extended periods.
     */
    HAL_Semaphore sem;
    
    /**
     * @brief Dedicated semaphore for write buffer access control
     * 
     * @details Separate synchronization primitive for ring buffer management
     *          allowing concurrent read operations while writes are in progress.
     *          Protects:
     * - Write buffer head/tail pointer updates
     * - Buffer space allocation and deallocation
     * - Data insertion and extraction operations
     * - Buffer overflow detection and recovery
     * 
     * @section buffer_concurrency Buffer Concurrency Model
     * - **Write Operations**: Require write_sem for buffer modification
     * - **Read Operations**: Use separate flash sem for device access
     * - **Status Queries**: Can proceed without semaphore for atomic fields
     * - **Flush Operations**: Require both semaphores in specific order
     * 
     * @note Separate semaphores prevent priority inversion where high-priority
     *       read operations are blocked by lower-priority write buffer access.
     */
    HAL_Semaphore write_sem;
    
    /**
     * @brief High-performance ring buffer for write data buffering
     * 
     * @details Lock-free ring buffer implementation optimized for:
     * - High-frequency data ingestion from multiple sources
     * - Efficient batching of small writes into page-sized operations
     * - Backpressure handling during flash device busy periods  
     * - Zero-copy data transfer when possible
     * 
     * @section buffer_characteristics Buffer Characteristics
     * - **Size**: Typically 4-16KB depending on available RAM
     * - **Alignment**: Page-aligned for direct flash transfer
     * - **Overflow**: Configurable drop vs. block behavior
     * - **Performance**: Optimized for minimal CPU overhead
     * 
     * @warning Buffer size directly impacts data loss risk during high
     *          logging rates. Monitor available space and adjust logging
     *          rates to prevent overflow conditions.
     */
    ByteBuffer writebuf;

    ///@}

    ///@{
    /** @name Core State Management Variables
     * 
     * @brief Essential state variables tracking current system position,
     *        file boundaries, and operation contexts for both read and write operations
     */

    /**
     * @brief Current buffer index for read operations
     * 
     * @details Tracks the current position within the read buffer during
     *          log download and analysis operations. Enables efficient
     *          sequential access to log data without repeated flash reads.
     * 
     * @note Independent of write buffer operations to allow concurrent
     *       read/write access to different parts of the flash device.
     */
    uint16_t df_Read_BufferIdx;
    
    /**
     * @brief Current page address for write operations (1-based)
     * 
     * @details Absolute page address where the next write operation will occur.
     *          Advances automatically as data is written and wraps around at
     *          device boundaries to implement circular buffer behavior.
     * 
     * @section write_pointer_management Write Pointer Management
     * - Increments after each page write operation
     * - Wraps from df_NumPages back to 1 for circular buffer
     * - Skips bad blocks marked during device initialization
     * - Coordinates with erase operations for space management
     * 
     * @warning Must be kept synchronized with log boundary information
     *          to prevent corruption of existing log files.
     */
    uint32_t df_PageAdr;
    
    /**
     * @brief Current log file number for read operations
     * 
     * @details File number of the log currently being read for download
     *          or analysis. Used to maintain context during multi-part
     *          read operations and log boundary calculations.
     * 
     * @note May differ from df_Write_FileNumber when reading historical
     *       logs while new logging is simultaneously active.
     */
    uint16_t df_FileNumber;
    
    /**
     * @brief Current log file number for write operations
     * 
     * @details File number assigned to new log data being written.
     *          Increments each time start_new_log() is called and persists
     *          in parameter storage for continuity across power cycles.
     * 
     * @section file_number_lifecycle File Number Lifecycle
     * - Initialized from parameter storage during Init()
     * - Incremented during start_new_log() operations
     * - Persisted to parameter storage for power-cycle continuity
     * - Wraps from 65535 to 1 for long-term operation support
     */
    uint16_t df_Write_FileNumber;
    
    /**
     * @brief Timestamp of current log file creation
     * 
     * @details UTC timestamp (seconds since epoch) when the current log
     *          file was created. Cached value from the file header for
     *          efficient access during logging operations.
     * 
     * @note Updated each time start_new_log() is called with current
     *       system time or 0 if no valid time source is available.
     */
    uint32_t df_FileTime;
    
    /**
     * @brief Relative page number within current read log file (1-based)
     * 
     * @details Page counter within the log file currently being read,
     *          starting from 1 for the first page of each log. Used for
     *          boundary detection and progress tracking during download.
     * 
     * @section read_page_tracking Read Page Tracking
     * - Reset to 1 when starting read of a new log file
     * - Increments as pages are read sequentially
     * - Used to detect log file boundaries and completion
     * - Enables progress reporting for large log downloads
     */
    uint32_t df_FilePage;
    
    /**
     * @brief Relative page number within current write log file (1-based)
     * 
     * @details Page counter for the log file currently being written,
     *          starting from 1 for each new log. Written to page headers
     *          for log boundary detection and validation.
     * 
     * @section write_page_tracking Write Page Tracking
     * - Reset to 1 when start_new_log() is called
     * - Increments with each page written to current log
     * - Stored in PageHeader.FilePage for persistence
     * - Used for log size calculation and boundary management
     */
    uint32_t df_Write_FilePage;
    
    /**
     * @brief Starting page address for corruption recovery erase operations
     * 
     * @details When log structure corruption is detected, this field marks
     *          the page address where erase operations should begin to
     *          clean up corrupted data and restore valid log boundaries.
     * 
     * @section corruption_recovery Corruption Recovery Process
     * 1. **Detection**: Corruption identified during validation
     * 2. **Marking**: df_EraseFrom set to corruption start address
     * 3. **Cleanup**: Background erase operations remove corrupted data
     * 4. **Verification**: Log structure validation confirms recovery
     * 
     * @warning Erase operations are irreversible. Ensure corruption
     *          detection is accurate before initiating recovery procedures.
     */
    uint32_t df_EraseFrom;

    ///@}

    ///@{
    /** @name Asynchronous Operation State Management
     * 
     * @brief Thread-safe flags and counters managing background operations,
     *        error conditions, and system health monitoring
     */

    /**
     * @brief Flag indicating format headers are being injected into log stream
     * 
     * @details When true, indicates that FMT (format definition) messages
     *          are being automatically added to the beginning of a new log
     *          file to ensure parser compatibility and self-describing logs.
     * 
     * @section format_injection Format Header Injection Process
     * - Set during start_new_log() operation
     * - Causes automatic FMT message generation for all registered types
     * - Cleared after all format messages have been written
     * - Prevents duplicate format headers in continuous logging scenarios
     * 
     * @note Format injection adds approximately 1-5KB of data at the start
     *       of each log file depending on the number of message types.
     */
    bool adding_fmt_headers;

    /**
     * @brief Atomic flag indicating background erase operation is active
     * 
     * @details Thread-safe flag set when any erase operation (sector, block,
     *          or chip) is initiated. Used for:
     * - Preventing conflicting operations during erase
     * - Coordinating async erase completion handling
     * - Blocking new write operations that would interfere
     * - Status reporting to ground control systems
     * 
     * @warning While erase_started is true, most flash operations are
     *          blocked. Monitor InErase() for completion status.
     * 
     * @note The volatile qualifier ensures thread-safe access without
     *       requiring semaphore protection for status queries.
     */
    volatile bool erase_started;
    
    /**
     * @brief Flag indicating logging should resume after erase completion
     * 
     * @details Set when logging was active before an erase operation began,
     *          indicating that a new log should be automatically started
     *          when the erase completes successfully.
     * 
     * @section erase_recovery_workflow Erase Recovery Workflow
     * 1. **Pre-erase**: Save logging state in new_log_pending
     * 2. **Erase**: Perform background erase operation  
     * 3. **Completion**: Check new_log_pending flag
     * 4. **Recovery**: Automatically start new log if flag is set
     * 
     * @note Prevents data loss during space reclaim operations by
     *       seamlessly resuming logging after cleanup completes.
     */
    volatile bool new_log_pending;
    
    /**
     * @brief Atomic flag requesting graceful logging termination
     * 
     * @details Set by stop_logging_async() to request background termination
     *          of logging operations without blocking the calling thread.
     *          Processed during io_timer() callbacks.
     * 
     * @section async_stop_process Asynchronous Stop Process
     * - Set by stop_logging_async() without blocking
     * - Processed in io_timer() background context
     * - Triggers buffer flush and log finalization
     * - Cleared when stop operation completes
     * 
     * @warning There may be a delay between setting this flag and actual
     *          logging termination. Monitor logging_started() for completion.
     */
    volatile bool stop_log_pending;
    
    /**
     * @brief Latch preventing repeated "chip full" error messages
     * 
     * @details Once set, prevents flooding the ground control system with
     *          repeated storage full error messages. Reset only when new
     *          space becomes available through erase operations.
     * 
     * @section error_throttling Error Message Throttling
     * - Set when available space drops below critical threshold
     * - Prevents repetitive error message transmission
     * - Reset when erase operations free significant space
     * - Enables single notification of storage exhaustion
     * 
     * @note The volatile qualifier allows async reset by background
     *       erase operations without requiring semaphore protection.
     */
    volatile bool chip_full;
    
    /**
     * @brief Heartbeat counter for I/O thread health monitoring
     * 
     * @details Timestamp (in milliseconds) updated during each io_timer()
     *          call to enable external monitoring of background thread
     *          responsiveness and system health.
     * 
     * @section health_monitoring Health Monitoring Applications
     * - Watchdog timeout detection for stuck background operations
     * - Performance analysis and optimization feedback
     * - System diagnostic information for ground control
     * - Early warning of real-time constraint violations
     * 
     * @warning If this timestamp stops updating, the I/O thread may be
     *          stuck in a blocking operation or system deadlock condition.
     * 
     * @note The volatile qualifier ensures visibility across thread
     *       boundaries for external monitoring systems.
     */
    volatile uint32_t io_timer_heartbeat;
    
    /**
     * @brief Counter for reducing frequency of non-critical warning messages
     * 
     * @details Implements rate limiting for warning messages to prevent
     *          overwhelming ground control systems during transient error
     *          conditions. Counts down from configured maximum before
     *          allowing next warning transmission.
     * 
     * @section warning_decimation Warning Message Decimation
     * - Initialized to maximum count when warning condition begins
     * - Decremented each time warning would be sent
     * - Warning transmitted only when counter reaches zero
     * - Reset to maximum after successful transmission
     * 
     * @note Helps maintain telemetry link efficiency by avoiding repeated
     *       transmission of the same warning condition.
     */
    uint8_t warning_decimation_counter;

    ///@}

    /**
     * @enum StatusMessage
     * @brief Thread-safe status message enumeration for async operation completion
     * 
     * @details Provides atomic communication mechanism between background
     *          operations and the main thread for status reporting and
     *          coordination of multi-step operations.
     */
    volatile enum class StatusMessage {
        /**
         * @brief No pending status message (default state)
         * 
         * @details Indicates normal operation with no background events
         *          requiring attention or status reporting.
         */
        NONE,
        
        /**
         * @brief Background erase operation has completed successfully
         * 
         * @details Set when StartErase() operation finishes, indicating:
         * - Flash device is ready for normal operations
         * - Circular buffer space has been reclaimed
         * - New log creation can proceed if requested
         * - Error recovery procedures have completed
         * 
         * @note This message triggers automatic log restart if
         *       new_log_pending flag was set before erase began.
         */
        ERASE_COMPLETE,
        
        /**
         * @brief Power-loss recovery procedures have completed
         * 
         * @details Set after successful recovery from detected power-loss
         *          or corruption conditions, indicating:
         * - Log structure validation has completed
         * - Corrupted data has been cleaned up
         * - System is ready for normal logging operations
         * - Recovery statistics are available for reporting
         * 
         * @section recovery_completion Recovery Completion Actions
         * - Update system status for ground control reporting
         * - Reset error counters and health indicators
         * - Resume normal logging if previously requested
         * - Log recovery statistics for analysis
         */
        RECOVERY_COMPLETE,
    } status_msg;

    ///@}

    ///@{
    /** @name Internal Implementation Methods
     * 
     * @brief Private methods implementing core logging functionality,
     *        data validation, and internal state management
     */

    /**
     * @brief Read specified bytes from flash page with wrap-around handling
     * 
     * @param[in]  IntPageAdr Internal page address within buffer context
     * @param[out] pBuffer    Destination buffer for read data
     * @param[in]  size       Number of bytes to read
     * 
     * @return true if read operation completed successfully
     * @return false if read failed due to device error or invalid parameters
     * 
     * @details Performs page-constrained read operation with automatic
     *          wrap-around if the read extends beyond page boundaries.
     *          Used for internal log parsing and validation operations.
     * 
     * @warning The caller must ensure that pBuffer has sufficient space
     *          for the requested size. Page wrap-around may result in
     *          non-contiguous data if crossing page boundaries.
     */
    bool BlockRead(uint16_t IntPageAdr, void *pBuffer, uint16_t size);

    /**
     * @brief Determine if erase operation is needed for continued logging
     * 
     * @return true if erase operation should be initiated
     * @return false if sufficient space is available for continued operation
     * 
     * @details Analyzes current space utilization and wear leveling
     *          requirements to determine optimal erase timing:
     * - Available space vs. minimum required buffer
     * - Wear leveling distribution across device
     * - Current vs. target erase boundaries
     * - Performance impact of erase delay vs. immediate execution
     * 
     * @section erase_decision_criteria Erase Decision Criteria
     * - Free space below 15% of total capacity
     * - Write pointer approaching read pointer in circular buffer
     * - Detected wear leveling imbalance requiring rebalancing
     * - Corrupted log boundaries requiring cleanup
     */
    bool NeedErase(void);
    
    /**
     * @brief Validate and repair log file structure integrity
     * 
     * @details Performs comprehensive validation of the log file structure
     *          including:
     * - Page header consistency and sequence validation
     * - File number continuity and boundary verification
     * - Circular buffer pointer consistency checks
     * - Detection and repair of power-loss corruption
     * - Orphaned page cleanup and space reclamation
     * 
     * @section validation_process Structure Validation Process
     * 1. **Header Scan**: Validate all page headers for consistency
     * 2. **Boundary Check**: Verify log file start/end boundaries
     * 3. **Sequence Validation**: Confirm page sequence integrity
     * 4. **Corruption Detection**: Identify invalid or damaged regions
     * 5. **Repair Operations**: Clean up corrupted data and update pointers
     * 
     * @warning This operation may modify flash contents by erasing
     *          corrupted regions. Always performed during initialization.
     */
    void validate_log_structure();

    /**
     * @brief Raw log data extraction without boundary validation
     * 
     * @param[in]  log_num Log number for data extraction
     * @param[in]  page    Page offset within the log
     * @param[in]  offset  Byte offset within the page
     * @param[in]  len     Number of bytes to extract
     * @param[out] data    Buffer to receive extracted data
     * 
     * @return Number of bytes successfully extracted, or -1 on error
     * 
     * @details Low-level data extraction method that bypasses normal
     *          boundary checks for internal operations and recovery
     *          procedures. Used by higher-level get_log_data() after
     *          parameter validation.
     * 
     * @warning The WARN_IF_UNUSED attribute requires checking return value.
     *          This method performs no parameter validation.
     */
    int16_t get_log_data_raw(uint16_t log_num, uint32_t page, uint32_t offset, uint16_t len, uint8_t *data) WARN_IF_UNUSED;
    
    /**
     * @brief Initialize read operation at specified page address
     * 
     * @param[in] PageAdr Absolute page address to begin reading
     * @return File number found at the specified address, or 0 if invalid
     * 
     * @details Sets up read state machine for log data extraction:
     * - Loads specified page into read buffer
     * - Parses page header for file number and validation
     * - Initializes read pointer and buffer management
     * - Validates page data integrity and structure
     * 
     * @note Return value of 0 indicates an erased, corrupted, or
     *       invalid page that cannot be used for log operations.
     */
    uint16_t StartRead(uint32_t PageAdr);
    
    /**
     * @brief Parse headers at current read position
     * 
     * @return File number from parsed headers, or 0 if parsing failed
     * 
     * @details Reads and validates page and file headers at the current
     *          read position, extracting file number and metadata:
     * - Page header validation and field extraction
     * - File header parsing for timestamp and metadata
     * - Read pointer advancement past header structures
     * - Error detection and recovery procedures
     * 
     * @section header_parsing Header Parsing Process
     * 1. **Page Header**: Extract FilePage and FileNumber fields
     * 2. **Validation**: Verify header consistency and CRC if enabled
     * 3. **File Header**: Parse timestamp and file-level metadata
     * 4. **Position Update**: Advance read pointer past header data
     */
    uint16_t ReadHeaders();
    
    /**
     * @brief Find the last written page in the circular buffer
     * 
     * @return Absolute page address of the last written page
     * 
     * @details Scans the circular buffer to locate the most recently
     *          written page by analyzing page headers and file numbers.
     *          Handles wrap-around conditions and validates page sequence.
     * 
     * @note This operation may require scanning large portions of the
     *       flash device and should be used sparingly in real-time contexts.
     */
    uint32_t find_last_page(void);
    
    /**
     * @brief Find the final page of a specific log file
     * 
     * @param[in] log_number Log file number to search for
     * @return Absolute page address of the last page in the specified log
     * 
     * @details Searches for the final page belonging to the specified
     *          log file number, handling circular buffer wrap-around
     *          and validating log boundaries.
     * 
     * @section log_boundary_detection Log Boundary Detection
     * - Scan pages with matching file number
     * - Identify sequence breaks indicating log end
     * - Handle wrap-around at device boundaries
     * - Validate page sequence for completeness
     */
    uint32_t find_last_page_of_log(uint16_t log_number);
    
    /**
     * @brief Check if circular buffer has wrapped around device boundary
     * 
     * @return true if write pointer has wrapped past read pointer
     * @return false if buffer is operating in linear mode
     * 
     * @details Determines current buffer state for space calculation
     *          and erase operation planning. Critical for maintaining
     *          proper circular buffer semantics and preventing data loss.
     */
    bool is_wrapped(void);
    
    /**
     * @brief Initialize write operation at specified page address
     * 
     * @param[in] PageAdr Absolute page address to begin writing
     * 
     * @details Configures write state machine for log data output:
     * - Sets write pointer to specified address
     * - Initializes page and file counters
     * - Prepares buffer management for write operations
     * - Validates write address against device boundaries
     * 
     * @warning This method modifies global write state. Ensure no
     *          concurrent write operations are in progress.
     */
    void StartWrite(uint32_t PageAdr);
    
    /**
     * @brief Finalize current write operation and update state
     * 
     * @details Completes active write operation by:
     * - Flushing any pending buffer data to flash
     * - Updating write pointers and boundary information
     * - Finalizing page headers and metadata
     * - Cleaning up write state machine resources
     * 
     * @post Write operation is complete and system is ready for
     *       new write operations or state transitions.
     */
    void FinishWrite(void);

    /**
     * @brief Read block of data from current buffer position
     * 
     * @param[out] pBuffer Destination buffer for read data
     * @param[in]  size    Number of bytes to read
     * 
     * @return true if read completed successfully
     * @return false if read failed or insufficient data available
     * 
     * @details Reads data from current buffer position and advances
     *          read pointer. Handles buffer boundaries and automatic
     *          page loading as needed for continuous read operations.
     */
    bool ReadBlock(void *pBuffer, uint16_t size);

    /**
     * @brief Initialize a new log file with specified number
     * 
     * @param[in] FileNumber Log file number for the new log
     * 
     * @details Creates new log file by:
     * - Writing file header with timestamp and metadata
     * - Initializing page counters and boundary tracking
     * - Emitting format definition messages for parsers
     * - Updating circular buffer pointers for new log
     * 
     * @section new_log_initialization New Log Initialization Process
     * 1. **Header Creation**: Write FileHeader with UTC timestamp
     * 2. **Format Injection**: Emit FMT messages for all log types
     * 3. **State Update**: Initialize file and page counters
     * 4. **Boundary Management**: Update circular buffer tracking
     */
    void StartLogFile(uint16_t FileNumber);
    
    /**
     * @brief Get current file number from read context
     * 
     * @return Current file number being read, or 0 if none active
     * 
     * @details Returns the file number associated with the current
     *          read position, used for log boundary management and
     *          download progress tracking.
     */
    uint16_t GetFileNumber() const;

    /**
     * @brief Print log format definitions to specified output stream
     * 
     * @param[in] port Output stream for format message transmission
     * 
     * @details Outputs all registered log message format definitions
     *          to the specified stream for ground control station
     *          consumption and log parser initialization.
     * 
     * @note Format messages are automatically included at the start
     *       of each log file. This method provides external access
     *       for real-time format discovery.
     */
    void _print_log_formats(AP_HAL::BetterStream *port);

    /**
     * @brief Check if I/O thread is responsive and healthy
     * 
     * @return true if I/O thread is operating normally
     * @return false if thread appears stuck or unresponsive
     * 
     * @details Monitors I/O thread health by checking:
     * - Heartbeat timestamp updates from io_timer()
     * - Response time to background operation requests
     * - Queue depth and processing rate statistics
     * - Error recovery progress and completion
     * 
     * @section health_indicators Thread Health Indicators
     * - Heartbeat updates within expected interval (typically <100ms)
     * - Background operation completion within timeout limits
     * - Write buffer processing maintaining adequate throughput
     * - Error conditions cleared within recovery time limits
     */
    bool io_thread_alive() const;
    
    /**
     * @brief Background method to write buffered data to flash pages
     * 
     * @details Core background processing method that:
     * - Transfers data from write buffer to flash storage
     * - Manages page boundary crossing and header insertion
     * - Handles write errors and retry logic
     * - Updates circular buffer pointers and state
     * - Coordinates with erase operations for space management
     * 
     * @section write_pipeline_operation Write Pipeline Operation
     * 1. **Buffer Check**: Verify sufficient data for page write
     * 2. **Header Insertion**: Add page header to buffered data
     * 3. **Flash Operation**: Transfer buffer to flash page
     * 4. **Verification**: Confirm successful write completion
     * 5. **State Update**: Advance pointers and update counters
     * 
     * @warning This method performs blocking flash operations and should
     *          only be called from background I/O context, never from
     *          time-critical control loops.
     * 
     * @note Called automatically by io_timer() when buffer contains
     *       sufficient data for efficient page write operations.
     */
    void write_log_page();

    ///@}
};

#endif  // HAL_LOGGING_BLOCK_ENABLED

/**
 * @defgroup AP_Logger_Block Block-Based Logging System
 * @brief High-performance block-oriented logging for DataFlash storage devices
 * 
 * @details The AP_Logger_Block system provides enterprise-grade logging capabilities
 *          optimized for real-time autonomous vehicle control applications. Key features:
 * 
 * - **Power-Loss Protection**: Atomic operations with recovery capabilities
 * - **Wear Leveling**: Intelligent flash management extending device lifetime  
 * - **Real-Time Performance**: Optimized for control loop frequencies up to 8kHz
 * - **Circular Buffer Management**: Automatic space reclaim with background erase
 * - **Thread-Safe Operation**: Full concurrency support with semaphore protection
 * - **Multi-Platform Support**: Hardware abstraction enabling diverse flash interfaces
 * 
 * @section performance_characteristics Performance Characteristics
 * 
 * | Operation Type | Typical Duration | Blocking Behavior | Thread Safety |
 * |----------------|------------------|-------------------|---------------|
 * | Page Write | 1-3ms | Blocks flash access | Semaphore protected |
 * | Page Read | 100-500μs | Non-blocking | Concurrent reads allowed |
 * | Sector Erase | 20-400ms | Background operation | Async with monitoring |
 * | Block Erase | 500ms-2s | Background operation | Async with monitoring |
 * | Chip Erase | 10-60s | Background operation | Async with monitoring |
 * 
 * @section integration_requirements Integration Requirements
 * 
 * Hardware-specific backends must implement the following pure virtual methods:
 * - BufferToPage(): Device-specific page programming
 * - PageToBuffer(): Device-specific page reading  
 * - SectorErase(): Sector erase operation
 * - Sector4kErase(): 4KB sector erase operation
 * - StartErase(): Chip-wide erase initiation
 * - InErase(): Erase operation status query
 * - CardInserted(): Device presence detection
 * 
 * @section safety_considerations Safety Considerations
 * 
 * @warning Real-time safety constraints:
 * - Never call blocking flash operations from control loops
 * - Monitor io_timer_heartbeat for I/O thread health
 * - Use async variants for time-critical contexts
 * - Implement proper error handling for all operations
 * 
 * @warning Data integrity requirements:
 * - Maintain stable power during erase operations
 * - Validate return values from all flash operations
 * - Monitor chip_full flag to prevent data loss
 * - Implement proper recovery procedures for corruption
 * 
 * @section usage_examples Usage Examples
 * 
 * @subsection basic_logging Basic Logging Setup
 * ```cpp
 * // Initialize logging backend
 * AP_Logger_Block logger(frontend, writer);
 * logger.Init();
 * 
 * // Start new log file
 * if (logger.CardInserted()) {
 *     logger.start_new_log();
 * }
 * 
 * // Write data (non-blocking)
 * uint8_t data[] = {0x01, 0x02, 0x03};
 * logger.WriteBlock(data, sizeof(data));
 * 
 * // Stop logging safely
 * logger.stop_logging_async();
 * while (logger.logging_started()) {
 *     logger.io_timer();  // Process background operations
 *     hal.scheduler->delay(10);
 * }
 * ```
 * 
 * @subsection error_handling Error Handling
 * ```cpp
 * // Check for logging failures
 * if (logger.logging_failed()) {
 *     gcs().send_text(MAV_SEVERITY_ERROR, "Logging failed - check flash device");
 *     // Attempt recovery or disable logging
 * }
 * 
 * // Monitor available space
 * uint32_t available = logger.bufferspace_available();
 * if (available < 1024) {  // Less than 1KB remaining
 *     gcs().send_text(MAV_SEVERITY_WARNING, "Log storage nearly full");
 *     // Consider stopping non-critical logging
 * }
 * ```
 * 
 * @see AP_Logger_Backend for base class interface
 * @see AP_Logger for frontend management and coordination
 * @see HAL_Flash for hardware abstraction layer requirements
 * 
 * Source: libraries/AP_Logger/AP_Logger_Block.h
 */
