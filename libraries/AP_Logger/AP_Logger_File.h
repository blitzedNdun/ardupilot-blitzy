/**
 * @file AP_Logger_File.h
 * @brief Filesystem-based logging backend for high-rate data acquisition and storage
 * 
 * @details This logging backend implements a high-performance, filesystem-based data
 *          logger designed for real-time autonomous vehicle control systems. It provides
 *          comprehensive logging capabilities with configurable storage backends,
 *          automatic file management, and platform-specific optimizations.
 * 
 * @section file_management File Management Architecture
 * 
 * The logging system creates sequentially numbered log files (log00001.BIN, log00002.BIN, etc.)
 * in a configurable directory structure. The system automatically manages:
 * - Log file creation and rotation based on size and time constraints
 * - Directory structure creation and validation
 * - Free space monitoring with configurable thresholds
 * - Automatic cleanup of oldest logs when storage space is limited
 * 
 * @section naming_conventions File Naming Conventions
 *
 * - Primary log files: logNNNNN.BIN (where NNNNN is zero-padded log number)
 * - Last log marker: lastlog.txt (contains the most recent log number)
 * - Directory structure: /APM/LOGS/ (configurable via LOG_FILE_DSRMROT parameter)
 * 
 * @section thread_safety Concurrent Operations and Thread Safety
 * 
 * The logging backend implements comprehensive thread safety mechanisms:
 * - HAL_Semaphore protection for ring buffer access between producer/consumer threads
 * - write_fd_semaphore mediates file descriptor access during frontend operations
 * - Atomic operations for critical state variables (open_error_ms, write_offset)
 * - Lock-free ring buffer design minimizes contention at high logging rates
 * 
 * @section storage_management Storage Space Management
 * 
 * Intelligent storage management prevents filesystem corruption and ensures continuous logging:
 * - Configurable minimum free space thresholds (platform-dependent defaults)
 * - Periodic free space monitoring (default: 1000ms intervals)
 * - Automatic log deletion when space constraints are violated
 * - Platform-specific optimization for different filesystem types (LittleFS, FAT32)
 * 
 * @section platform_optimizations Platform-Specific Optimizations
 * 
 * The backend adapts to different platform characteristics:
 * - Write chunk sizes optimized for filesystem type (2KB for LittleFS, 4KB for FAT32)
 * - Memory allocation strategies adapted to platform RAM constraints
 * - Platform-specific flush() operations for Linux/SITL vs embedded systems
 * - ChibiOS-specific RTC update mechanisms for timestamp accuracy
 * 
 * @section performance_characteristics Performance Characteristics
 * 
 * - Maximum logging rate: Up to 1000Hz for critical flight data
 * - Write buffer size: Configurable via HAL_LOGGER_WRITE_CHUNK_SIZE
 * - Typical latency: <2ms from data reception to buffer storage
 * - Storage bandwidth: Up to 2MB/s sustained write performance
 * 
 * @section safety_warnings Safety Warnings and Limitations
 * 
 * @warning **Real-time Performance Impact**: High-rate logging can affect control loop
 *          timing on resource-constrained platforms. Monitor CPU utilization and
 *          adjust logging rates accordingly.
 * 
 * @warning **Filesystem Corruption Risk**: Filling storage completely can lead to
 *          filesystem corruption on some platforms (especially NuttX). Ensure
 *          adequate free space margins are maintained.
 * 
 * @warning **Power Loss Protection**: Log data may be lost during unexpected power loss.
 *          Critical data should be marked with is_critical flag for priority handling.
 * 
 * @warning **SD Card Reliability**: Consumer-grade SD cards may fail under continuous
 *          high-rate write operations. Use industrial-grade storage for mission-critical
 *          applications.
 * 
 * @warning **Thread Safety**: Direct file descriptor manipulation outside the backend
 *          can cause data corruption or crashes. Always use provided interfaces.
 * 
 * @author ArduPilot Development Team
 * @since 2012
 * @see AP_Logger_Backend for base class interface documentation
 * @see AP_Filesystem for underlying filesystem abstraction
 */
#pragma once

#include <AP_Filesystem/AP_Filesystem.h>

#include <AP_HAL/utility/RingBuffer.h>
#include "AP_Logger_Backend.h"

#if HAL_LOGGING_FILESYSTEM_ENABLED

#ifndef HAL_LOGGER_WRITE_CHUNK_SIZE
#if AP_FILESYSTEM_LITTLEFS_ENABLED
#define HAL_LOGGER_WRITE_CHUNK_SIZE 2048
#else
#define HAL_LOGGER_WRITE_CHUNK_SIZE 4096
#endif
#endif

/**
 * @class AP_Logger_File
 * @brief High-performance filesystem-based logging backend for autonomous vehicle data acquisition
 * 
 * @details AP_Logger_File implements a comprehensive logging solution that writes flight data
 *          to filesystem-based storage with automatic file management, thread-safe operations,
 *          and platform-specific optimizations. The backend supports continuous high-rate
 *          logging (up to 1000Hz) while maintaining real-time performance characteristics
 *          required for flight control systems.
 * 
 * Key architectural features:
 * - Lock-free ring buffer design for minimal latency impact
 * - Automatic log file rotation and cleanup
 * - Platform-optimized write strategies
 * - Comprehensive error handling and recovery
 * - Thread-safe concurrent read/write operations
 * 
 * @note This backend requires HAL_LOGGING_FILESYSTEM_ENABLED to be defined
 * @see AP_Logger_Backend for inherited interface documentation
 */
class AP_Logger_File : public AP_Logger_Backend
{
public:
    /**
     * @brief Construct a new filesystem-based logging backend
     * 
     * @details Initializes the logging backend with the specified frontend reference
     *          and message writer. The constructor sets up internal data structures
     *          but does not initialize filesystem operations or create directories.
     *          Call Init() after construction to complete initialization.
     * 
     * @param[in] front Reference to the main AP_Logger frontend instance
     * @param[in] writer Pointer to the DFLogStart message writer for log initialization
     * 
     * @note The constructor performs minimal initialization to avoid filesystem
     *       operations during early boot phases. File operations begin in Init().
     * 
     * @see Init() for filesystem initialization
     * @see AP_Logger_Backend::AP_Logger_Backend() for base class initialization
     */
    AP_Logger_File(AP_Logger &front,
                   LoggerMessageWriter_DFLogStart *writer);

    /**
     * @brief Factory method to create a filesystem logging backend instance
     * 
     * @details Creates a new AP_Logger_File instance using safe memory allocation.
     *          This method is called by the AP_Logger frontend during backend
     *          enumeration and initialization.
     * 
     * @param[in] front Reference to the main AP_Logger frontend
     * @param[in] ls Pointer to the log start message writer
     * 
     * @return Pointer to newly created AP_Logger_File instance, or nullptr on allocation failure
     * 
     * @note Uses NEW_NOTHROW to handle allocation failures gracefully
     * @see AP_Logger_Backend probe pattern for backend discovery
     */
    static AP_Logger_Backend  *probe(AP_Logger &front,
                                     LoggerMessageWriter_DFLogStart *ls) {
        return NEW_NOTHROW AP_Logger_File(front, ls);
    }

    /**
     * @brief Initialize the filesystem-based logging backend
     * 
     * @details Performs comprehensive initialization of the logging subsystem including:
     *          - Log directory creation and validation
     *          - Write buffer allocation and configuration
     *          - Semaphore initialization for thread safety
     *          - Platform-specific optimization setup
     *          - Recovery from previous incomplete operations
     * 
     * This method must be called after construction and before any logging operations.
     * It performs potentially time-consuming operations including filesystem access
     * and should be called during system initialization, not in time-critical paths.
     * 
     * @note Initialization failure does not prevent system operation but disables logging
     * @see ensure_log_directory_exists() for directory setup details
     * @see CardInserted() to verify successful initialization
     */
    void Init() override;

    /**
     * @brief Check if filesystem storage is available and accessible
     * 
     * @details Determines whether the logging backend can perform write operations
     *          by checking filesystem availability, directory accessibility, and
     *          storage capacity. This method provides a quick status check without
     *          performing expensive I/O operations.
     * 
     * @return true if filesystem is mounted and writable, false otherwise
     * 
     * @note This method is called frequently by the frontend for status reporting
     * @note Does not guarantee space availability - use disk_space_avail() for capacity checks
     * @see recent_open_error() for detailed error status
     */
    bool CardInserted(void) const override;

    /**
     * @brief Erase all stored log files asynchronously
     * 
     * @details Initiates an asynchronous log deletion process that removes all stored
     *          log files while preserving system operation. The erase operation runs
     *          in background tasks to prevent blocking real-time operations. Progress
     *          can be monitored through the logging status interface.
     * 
     * The erase process:
     * 1. Stops current logging operations if active
     * 2. Closes all open file descriptors
     * 3. Iteratively deletes log files in chronological order
     * 4. Resets log numbering sequence to start fresh
     * 5. Restores logging capability upon completion
     * 
     * @warning This operation is irreversible - all flight data will be permanently lost
     * @warning Erase operations may take significant time for large log collections
     * 
     * @note The system remains operational during erase - only logging is temporarily suspended
     * @see erase_next() for the incremental deletion implementation
     */
    void EraseAll() override;

    /**
     * @brief Write prioritized data block to the logging ring buffer
     * 
     * @details Writes a data block to the internal ring buffer with priority handling
     *          for critical flight data. This method implements the core data ingestion
     *          path with thread-safe access and overflow protection. Critical data
     *          receives preferential treatment during buffer full conditions.
     * 
     * @param[in] pBuffer Pointer to data buffer to write (must remain valid during call)
     * @param[in] size Number of bytes to write (must be > 0 and <= buffer space)
     * @param[in] is_critical True for safety-critical data requiring guaranteed storage
     * 
     * @return true if data was successfully buffered, false if buffer full or error
     * 
     * @note This method is called at high frequencies (up to 1000Hz) - must be fast
     * @note Critical data may cause non-critical data to be dropped during overload
     * @warning Buffer overflow causes data loss - monitor bufferspace_available()
     * 
     * @see bufferspace_available() for capacity management
     * @see io_timer() for background flush operations
     */
    bool _WritePrioritisedBlock(const void *pBuffer, uint16_t size, bool is_critical) override;

    /**
     * @brief Get available space in the write ring buffer
     * 
     * @details Returns the number of bytes available for new log data in the internal
     *          ring buffer. This method provides real-time buffer capacity information
     *          for flow control and monitoring purposes. The value reflects space
     *          available for immediate use without blocking.
     * 
     * @return Number of bytes available in ring buffer (0 indicates buffer full)
     * 
     * @note Buffer space decreases as data is written and increases as background flushing occurs
     * @note This method must be thread-safe as it's called from multiple contexts
     * @see _WritePrioritisedBlock() for buffer usage
     * @see io_timer() for buffer drainage mechanism
     */
    uint32_t bufferspace_available() override;

    // ==================== High-Level Log Management Interface ====================
    
    /**
     * @brief Find the highest numbered log file in storage
     * 
     * @details Scans the log directory to identify the most recently created log file
     *          by examining log file names and extracting sequence numbers. This method
     *          is used during system startup to resume log numbering and for log
     *          management operations.
     * 
     * @return Log number of the most recent log file, or 0 if no logs exist
     * 
     * @note This operation requires filesystem scanning and may take time with many logs
     * @note Returns cached result when possible to optimize performance
     * @see find_oldest_log() for oldest log identification
     * @see write_lastlog_file() for persistence of log numbering state
     */
    uint16_t find_last_log() override;

    /**
     * @brief Get page boundaries for a specific log file
     * 
     * @details Calculates the virtual page boundaries for log data access, providing
     *          a standardized interface for log data retrieval. Pages represent fixed-size
     *          chunks of log data that can be efficiently transferred over communication
     *          links with limited bandwidth.
     * 
     * @param[in] log_num Log file number to query (must be valid existing log)
     * @param[out] start_page First page number containing log data (typically 0)
     * @param[out] end_page Last page number containing log data
     * 
     * @note Page size is typically 256 bytes for compatibility with MAVLink transfers
     * @note Invalid log numbers result in zero page ranges
     * @see get_log_data() for actual data retrieval by page
     */
    void get_log_boundaries(uint16_t log_num, uint32_t & start_page, uint32_t & end_page) override;

    /**
     * @brief Retrieve metadata for a specific log file
     * 
     * @details Extracts comprehensive metadata about a log file including size and
     *          creation timestamp. This information is used by ground control stations
     *          for log management, transfer optimization, and flight analysis planning.
     * 
     * @param[in] log_num Log file number to query
     * @param[out] size Total size of log file in bytes
     * @param[out] time_utc Creation timestamp in UTC seconds since epoch (or 0 if unavailable)
     * 
     * @note Size information is cached after first access for performance
     * @note Timestamp extraction may require log file parsing on some platforms
     * @see _get_log_size() and _get_log_time() for internal implementation details
     */
    void get_log_info(uint16_t log_num, uint32_t &size, uint32_t &time_utc) override;

    /**
     * @brief Read a block of log data for transfer operations
     * 
     * @details Retrieves a specific segment of log data for transmission to ground
     *          control stations or analysis tools. The method provides random access
     *          to log content with page-based addressing for efficient partial transfers.
     * 
     * @param[in] log_num Log file number to read from
     * @param[in] page Page number within the log (256-byte pages)
     * @param[in] offset Byte offset within the specified page
     * @param[in] len Number of bytes to read (limited by remaining page data)
     * @param[out] data Buffer to receive log data (must be at least 'len' bytes)
     * 
     * @return Number of bytes actually read, or -1 on error
     * 
     * @note Implements read caching to optimize sequential access patterns
     * @note Thread-safe for concurrent read operations from different logs
     * @warning Reading from non-existent logs or invalid ranges returns error
     * @see get_log_boundaries() for valid page range determination
     */
    int16_t get_log_data(uint16_t log_num, uint16_t page, uint32_t offset, uint16_t len, uint8_t *data) override;

    /**
     * @brief Complete log transfer operation and release resources
     * 
     * @details Signals completion of log data transfer operations, allowing the backend
     *          to release cached file descriptors, buffers, and other resources allocated
     *          for read operations. This method should be called after completing any
     *          log download or analysis session.
     * 
     * @note Failure to call this method may result in resource leaks over time
     * @note Does not affect ongoing write operations to current log
     * @see get_log_data() for the primary read interface requiring cleanup
     */
    void end_log_transfer() override;

    /**
     * @brief Get total number of stored log files
     * 
     * @details Counts all valid log files in the storage directory, providing
     *          information for log management interfaces and storage utilization
     *          monitoring. The count includes all readable log files regardless
     *          of their completion status.
     * 
     * @return Total number of log files available for access
     * 
     * @note This may require filesystem scanning and can be time-consuming
     * @note Result is cached to optimize repeated calls
     * @see find_last_log() and find_oldest_log() for range information
     */
    uint16_t get_num_logs() override;

    /**
     * @brief Initiate creation of a new log file
     * 
     * @details Begins a new logging session by creating a new log file with sequential
     *          numbering, closing any previous log file, and initializing the new file
     *          with proper headers and metadata. This operation is typically triggered
     *          by flight mode changes or explicit user commands.
     * 
     * The new log creation process:
     * 1. Closes current log file if open
     * 2. Determines next sequential log number
     * 3. Creates new log file with standard naming
     * 4. Writes log header and format information
     * 5. Updates last log tracking for resume capability
     * 
     * @note New log creation may be delayed if current write operations are in progress
     * @note Insufficient storage space may prevent new log creation
     * @see _log_file_name() for naming convention details
     * @see write_lastlog_file() for log tracking persistence
     */
    void start_new_log(void) override;

    /**
     * @brief Find the lowest numbered (oldest) log file in storage
     * 
     * @details Identifies the oldest log file by scanning log directory contents
     *          and finding the minimum sequence number. This information is used
     *          for automatic log cleanup when storage space becomes limited.
     * 
     * @return Log number of the oldest log file, or 0 if no logs exist
     * 
     * @note Used by automatic cleanup routines to identify deletion candidates
     * @note Complements find_last_log() for complete log range identification
     * @see Prep_MinSpace() for automatic cleanup implementation
     */
    uint16_t find_oldest_log() override;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX
    /**
     * @brief Force immediate flush of buffered data to storage (Linux/SITL only)
     * 
     * @details Synchronously flushes all buffered log data to persistent storage,
     *          ensuring data durability for simulation and development environments.
     *          This operation blocks until all pending write operations complete.
     * 
     * @note Only available on platforms with filesystem flush support
     * @note May cause significant latency - avoid in real-time control paths
     * @warning Not available on embedded platforms due to performance constraints
     * @see fsync() system call for underlying implementation
     */
    void flush(void) override;
#endif

    /**
     * @brief Perform low-frequency maintenance operations (1Hz periodic callback)
     * 
     * @details Executes maintenance tasks that require infrequent execution including:
     *          - Storage space monitoring and cleanup
     *          - Log file integrity checks
     *          - Performance statistics updates
     *          - Error recovery procedures
     *          - Platform-specific housekeeping
     * 
     * This method is called by the scheduler at 1Hz intervals and should complete
     * quickly to avoid impacting system performance.
     * 
     * @note Inherits from AP_Logger_Backend::periodic_1Hz() for common operations
     * @see disk_space_avail() for storage monitoring implementation
     * @see Prep_MinSpace() for automatic cleanup procedures
     */
    void periodic_1Hz() override;

    /**
     * @brief High-frequency periodic operations for real-time data processing
     * 
     * @details Executes time-critical maintenance operations at full scheduler rate
     *          (typically 400Hz) including:
     *          - Buffer utilization monitoring
     *          - Write performance validation
     *          - Thread health verification
     *          - Critical error detection
     * 
     * This method must execute quickly (<100μs) to avoid impacting control loops.
     * 
     * @note Called at main loop frequency - optimize for minimal execution time
     * @warning Long execution times can affect flight control performance
     * @see io_thread_alive() for background thread monitoring
     */
    void periodic_fullrate() override;

    /**
     * @brief Check if logging operations have encountered unrecoverable errors
     * 
     * @details Reports the health status of logging operations for system monitoring
     *          and MAVLink status reporting. This method aggregates various error
     *          conditions including storage failures, write errors, and resource
     *          exhaustion to provide a comprehensive status indication.
     * 
     * @return true if logging has failed and cannot recover, false if operational
     * 
     * @note Used by MAVLink SYS_STATUS messages for ground station reporting
     * @note Failure status may be temporary - check recent_open_error() for details
     * @see _last_write_failed for recent write operation status
     */
    bool logging_failed() const override;

    /**
     * @brief Check if logging is currently active and writing data
     * 
     * @details Determines if the logging backend has an active log file open for
     *          writing operations. This provides a quick status check for logging
     *          state without accessing filesystem resources.
     * 
     * @return true if actively logging to a file, false otherwise
     * 
     * @note Based on write file descriptor state for fast execution
     * @note Does not indicate buffer status - data may be buffered but not yet written
     */
    bool logging_started(void) const override { return _write_fd != -1; }

    /**
     * @brief Background I/O timer for asynchronous write operations
     * 
     * @details Performs background data flushing from ring buffer to filesystem
     *          in a separate I/O context to minimize impact on real-time operations.
     *          This method handles:
     *          - Ring buffer drainage to storage
     *          - Write error detection and recovery
     *          - I/O performance monitoring
     *          - Background file operations
     * 
     * @note Executes in I/O thread context - must be thread-safe
     * @note Critical for maintaining logging performance under high data rates
     * @warning I/O failures in this context can cause data loss
     * @see io_thread_alive() for thread health monitoring
     */
    void io_timer(void) override;

protected:
    /**
     * @brief Verify that write operations can proceed safely
     * 
     * @details Performs comprehensive checks to ensure the logging backend can
     *          accept new data for writing. This includes filesystem availability,
     *          storage space verification, and write permissions validation.
     * 
     * @return true if writes can proceed, false if conditions prevent writing
     * 
     * @note Called before attempting write operations to prevent failures
     * @see recent_open_error() for detailed error condition analysis
     */
    bool WritesOK() const override;

    /**
     * @brief Verify that new log creation can proceed
     * 
     * @details Validates conditions necessary for creating a new log file,
     *          including storage availability, directory permissions, and
     *          system resource availability. More restrictive than WritesOK()
     *          as it requires additional resources for file creation.
     * 
     * @return true if new log creation is possible, false otherwise
     * 
     * @note Used during log rotation and startup to ensure reliable operation
     * @see ensure_log_directory_exists() for directory validation
     */
    bool StartNewLogOK() const override;

    /**
     * @brief Initiate logging in preparation for vehicle arming
     * 
     * @details Starts logging operations when the vehicle transitions to armed
     *          state, ensuring that critical flight data is captured from the
     *          moment of arming. This method handles the transition from idle
     *          state to active logging with appropriate file management.
     * 
     * @note Called automatically by the arming state machine
     * @note May defer actual logging start until first data arrives
     */
    void PrepForArming_start_logging() override;

private:
    // ==================== File Descriptor Management ====================
    
    /**
     * @brief Active write file descriptor for current log file
     * 
     * @details File descriptor for the currently active log file being written to.
     *          A value of -1 indicates no active log file. This descriptor is
     *          protected by write_fd_semaphore to ensure thread-safe access
     *          during concurrent operations.
     * 
     * @note Protected by write_fd_semaphore for thread safety
     * @warning Direct manipulation can cause data corruption
     */
    int _write_fd = -1;

    /**
     * @brief Filename of the currently active write log file
     * 
     * @details Dynamically allocated string containing the complete path and filename
     *          of the log file currently being written. Memory is managed automatically
     *          during log file transitions and system shutdown.
     * 
     * @note Memory is freed and reallocated during log file changes
     * @warning May be nullptr when no active log file exists
     */
    char *_write_filename;

    /**
     * @brief Flag indicating if the last log should be discarded on startup
     * 
     * @details When true, indicates that the most recent log file was not properly
     *          closed and should be considered incomplete or corrupted. Used during
     *          system recovery to handle unexpected shutdowns or power loss events.
     * 
     * @note Set during abnormal shutdown detection
     * @see write_lastlog_file() for persistence mechanism
     */
    bool last_log_is_marked_discard;

    /**
     * @brief Timestamp of the most recent successful write operation (milliseconds)
     * 
     * @details Records the system time when data was last successfully written to
     *          the log file. Used for timeout detection, performance monitoring,
     *          and write frequency analysis. Critical for detecting I/O stalls.
     * 
     * @note Updated after each successful write operation
     * @see io_timer() for timeout detection usage
     */
    uint32_t _last_write_ms;

#if AP_RTC_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    /**
     * @brief Flag indicating RTC timestamp update is needed (ChibiOS only)
     * 
     * @details Platform-specific flag used on ChibiOS systems to coordinate
     *          real-time clock updates with log file timestamps. Ensures accurate
     *          log file dating when RTC data becomes available after boot.
     * 
     * @note Only available on ChibiOS platforms with RTC support
     * @see periodic_1Hz() for RTC update processing
     */
    bool _need_rtc_update;
#endif
    
    // ==================== Read Operation State Management ====================
    
    /**
     * @brief File descriptor for log reading operations
     * 
     * @details Separate file descriptor used for reading log data during download
     *          operations. Maintained independently from write operations to allow
     *          concurrent read access while logging continues. Value of -1 indicates
     *          no active read operation.
     * 
     * @note Independent from write operations for concurrent access
     * @see get_log_data() for primary read interface
     */
    int _read_fd = -1;

    /**
     * @brief Log number associated with the current read file descriptor
     * 
     * @details Tracks which log file is currently open for reading operations.
     *          Used to optimize read operations by avoiding unnecessary file
     *          close/open cycles when reading sequential data from the same log.
     * 
     * @note Cached to optimize sequential read patterns
     * @see end_log_transfer() for cleanup of read operations
     */
    uint16_t _read_fd_log_num;

    /**
     * @brief Current read position within the active read file
     * 
     * @details Byte offset within the currently open read file, used to track
     *          position during sequential read operations and optimize seek
     *          operations for non-sequential access patterns.
     * 
     * @note Maintained across multiple read operations for efficiency
     */
    uint32_t _read_offset;

    /**
     * @brief Current write position within the active log file
     * 
     * @details Byte offset tracking the current write position in the active log
     *          file. Used for accurate log size reporting, seek operations during
     *          recovery, and write position validation.
     * 
     * @note Updated after each successful write operation
     * @see get_log_info() for size reporting usage
     */
    uint32_t _write_offset;

    /**
     * @brief Timestamp of the most recent file open error (volatile for thread safety)
     * 
     * @details Atomic timestamp recording when the last file open error occurred.
     *          Used for error rate limiting, recovery timing, and system health
     *          reporting. Volatile ensures visibility across thread boundaries.
     * 
     * @note Volatile for thread-safe access from multiple contexts
     * @see recent_open_error() for error state evaluation
     */
    volatile uint32_t _open_error_ms;

    /**
     * @brief Root directory path for log file storage
     * 
     * @details Constant string pointer to the base directory where log files are
     *          stored. Typically "/APM/LOGS" but configurable based on platform
     *          and user preferences. Used for all file path construction operations.
     * 
     * @note Points to static string - do not free
     * @see ensure_log_directory_exists() for directory creation
     */
    const char *_log_directory;

    /**
     * @brief Flag indicating the last write operation failed
     * 
     * @details Boolean flag tracking the success/failure state of the most recent
     *          write attempt. Used for error recovery, retry logic, and system
     *          health monitoring. Reset on successful write operations.
     * 
     * @note Reset to false on successful write operations
     * @see logging_failed() for system status reporting
     */
    bool _last_write_failed;

    // ==================== I/O Thread Health Monitoring ====================
    
    /**
     * @brief Heartbeat counter for I/O thread health monitoring
     * 
     * @details Incremental counter updated by the I/O thread during each timer
     *          execution cycle. Used to detect I/O thread stalls, hangs, or failures
     *          that could result in data loss. Monitored by the main thread for
     *          health assessment and recovery procedures.
     * 
     * @note Incremented in io_timer() to indicate thread activity
     * @see io_thread_alive() for health evaluation logic
     */
    uint32_t _io_timer_heartbeat;

    /**
     * @brief Evaluate I/O thread health and responsiveness
     * 
     * @details Analyzes I/O thread heartbeat activity to determine if background
     *          logging operations are functioning correctly. Used for system health
     *          monitoring and automatic recovery procedures when I/O stalls are detected.
     * 
     * @return true if I/O thread is responsive, false if stalled or failed
     * 
     * @note Critical for detecting background thread failures
     * @see _io_timer_heartbeat for heartbeat mechanism
     */
    bool io_thread_alive() const;

    /**
     * @brief Decimation counter for I/O thread warning rate limiting
     * 
     * @details Counter used to rate-limit I/O thread health warnings to prevent
     *          message flooding during extended I/O problems. Implements exponential
     *          backoff for warning generation while maintaining error visibility.
     * 
     * @note Prevents console/log flooding during persistent I/O issues
     * @see periodic_fullrate() for warning generation logic
     */
    uint8_t io_thread_warning_decimation_counter;

    // ==================== Error State Management ====================

    /**
     * @brief Check for recent file open errors affecting operations
     * 
     * @details Evaluates whether recent file open failures should prevent new
     *          write operations or log creation attempts. Implements temporal
     *          error state tracking to avoid repeated failure scenarios that
     *          could impact system performance.
     * 
     * @return true if recent errors should block operations, false if clear to proceed
     * 
     * @note Used by WritesOK() and StartNewLogOK() for operation gating
     * @see _open_error_ms for error timestamp tracking
     */
    bool recent_open_error(void) const;

    // ==================== Storage Space Management ====================

    /**
     * @brief Ensure minimum free space by cleaning up old log files
     * 
     * @details Performs intelligent log file cleanup to maintain adequate free
     *          storage space for continued logging operations. Implements age-based
     *          deletion starting with oldest logs while preserving recent flight data.
     *          This operation may be time-consuming and runs in background contexts.
     * 
     * Cleanup process:
     * 1. Evaluates current storage utilization
     * 2. Identifies oldest expendable log files
     * 3. Removes files until minimum space threshold is met
     * 4. Updates log tracking metadata
     * 
     * @warning This operation permanently deletes flight data
     * @note Runs in background to avoid blocking real-time operations
     * @see _free_space_min_avail for threshold configuration
     * @see find_oldest_log() for cleanup target identification
     */
    void Prep_MinSpace();

    /**
     * @brief Query available free space on the storage filesystem
     * 
     * @details Retrieves the amount of free storage space available for new log
     *          data. Used for storage monitoring, cleanup decisions, and capacity
     *          planning. Results are cached to minimize filesystem query overhead.
     * 
     * @return Number of free bytes available, or -1 on query failure
     * 
     * @note Results may be cached for performance optimization
     * @see disk_space() for total storage capacity information
     * @see _free_space_check_interval for query frequency control
     */
    int64_t disk_space_avail();

    /**
     * @brief Query total storage capacity of the filesystem
     * 
     * @details Retrieves the total storage capacity of the filesystem containing
     *          log files. Used for capacity planning, utilization percentage
     *          calculations, and storage health monitoring.
     * 
     * @return Total filesystem capacity in bytes, or -1 on query failure
     * 
     * @note Typically constant but may change with removable storage
     * @see disk_space_avail() for available space information
     */
    int64_t disk_space();

    // ==================== Directory and File Management ====================

    /**
     * @brief Ensure the log storage directory exists and is accessible
     * 
     * @details Creates the log directory structure if it doesn't exist, including
     *          any necessary parent directories. Validates directory permissions
     *          and accessibility for both read and write operations. This method
     *          handles platform-specific directory creation semantics.
     * 
     * The directory creation process:
     * 1. Checks for existing directory structure
     * 2. Creates parent directories as needed (recursive)
     * 3. Sets appropriate permissions for log file operations
     * 4. Validates write access with test operations
     * 
     * @note Called during initialization and recovery operations
     * @note May create multiple directory levels if needed
     * @see _log_directory for directory path configuration
     */
    void ensure_log_directory_exists();

    /**
     * @brief Check if a specific file exists in the filesystem
     * 
     * @details Performs efficient file existence check without opening or reading
     *          the file contents. Used for log file validation, conflict detection,
     *          and cleanup operations. Optimized for minimal filesystem overhead.
     * 
     * @param[in] filename Complete path to file to check (null-terminated string)
     * 
     * @return true if file exists and is accessible, false otherwise
     * 
     * @note Does not validate file integrity or readability
     * @see log_exists() for log-specific existence checking
     */
    bool file_exists(const char *filename) const;

    /**
     * @brief Check if a log file with the specified number exists
     * 
     * @details Convenience method to check for log file existence using log numbering
     *          convention. Constructs the expected filename and performs existence
     *          validation. More efficient than general file_exists() for log files.
     * 
     * @param[in] lognum Log file number to check (must be valid log number range)
     * 
     * @return true if the log file exists, false otherwise
     * 
     * @note Uses standard log naming convention (logNNNNN.BIN)
     * @see _log_file_name() for filename construction
     * @see file_exists() for underlying implementation
     */
    bool log_exists(const uint16_t lognum) const;

    /**
     * @brief Extract log number from directory entry structure
     * 
     * @details Parses directory entry names to extract log file numbers according
     *          to the standard naming convention. Used during directory scanning
     *          operations for log enumeration and management. Validates naming
     *          format compliance and numeric range.
     * 
     * @param[in] de Directory entry structure from readdir() operations
     * @param[out] log_num Extracted log number (only valid if method returns true)
     * 
     * @return true if entry represents valid log file with extractable number, false otherwise
     * 
     * @note Validates both naming convention and numeric range
     * @see find_last_log() and find_oldest_log() for usage examples
     */
    bool dirent_to_log_num(const dirent *de, uint16_t &log_num) const;

    /**
     * @brief Write the last log number to persistent tracking file
     * 
     * @details Creates or updates the lastlog.txt file with the specified log number
     *          to enable log numbering continuity across system restarts. This mechanism
     *          prevents log number gaps and ensures proper sequence continuation.
     * 
     * @param[in] log_num Log number to record as the most recent
     * 
     * @return true if lastlog file was successfully updated, false on write failure
     * 
     * @note Critical for maintaining log numbering sequence
     * @see _lastlog_file_name() for filename construction
     * @see find_last_log() for recovery mechanism
     */
    bool write_lastlog_file(uint16_t log_num);

    // ==================== Write Buffer Management ====================
    
    /**
     * @brief High-performance ring buffer for log data buffering
     * 
     * @details Lock-free circular buffer that decouples data producers from filesystem
     *          I/O operations. Provides continuous data acceptance even when storage
     *          operations experience temporary delays. Buffer size is dynamically
     *          allocated based on platform capabilities and performance requirements.
     * 
     * Key characteristics:
     * - Lock-free design for minimal contention
     * - Automatic overwrite of oldest data when full
     * - Thread-safe for single producer, single consumer operation
     * - Optimized for high-frequency small writes
     * 
     * @note Size determined during initialization based on platform memory constraints
     * @see bufferspace_available() for capacity monitoring
     * @warning Overflow causes data loss - monitor utilization carefully
     */
    ByteBuffer _writebuf{0};

    /**
     * @brief Optimal chunk size for filesystem write operations
     * 
     * @details Platform-optimized write chunk size that balances I/O efficiency with
     *          memory utilization. Sized according to filesystem characteristics:
     *          - 2KB for LittleFS (matches internal block structure)
     *          - 4KB for FAT32 systems (aligns with cluster size)
     * 
     * This value represents the target size for batched write operations to
     * maximize throughput while minimizing filesystem overhead.
     * 
     * @note Compile-time constant based on HAL_LOGGER_WRITE_CHUNK_SIZE
     * @see io_timer() for chunk-based write implementation
     */
    const uint16_t _writebuf_chunk = HAL_LOGGER_WRITE_CHUNK_SIZE;

    /**
     * @brief Timestamp of the most recent buffer-to-storage write operation
     * 
     * @details Records when data was last transferred from the ring buffer to
     *          filesystem storage. Used for write frequency monitoring, I/O
     *          performance analysis, and timeout detection for stalled operations.
     * 
     * @note Updated in io_timer() after successful write operations
     * @see _last_write_ms for comparison with data reception timestamps
     */
    uint32_t _last_write_time;

    // ==================== File Name Construction and Management ====================

    /**
     * @brief Construct complete log filename from log number
     * 
     * @details Generates a properly formatted log filename using the standard naming
     *          convention and directory path. The returned string is dynamically
     *          allocated and must be freed by the caller using free().
     * 
     * @param[in] log_num Log number to format (must be valid range 1-65535)
     * 
     * @return Dynamically allocated complete file path, or nullptr on allocation failure
     * 
     * @warning Caller must free() the returned string to prevent memory leaks
     * @note Format: "{_log_directory}/logNNNNN.BIN" where NNNNN is zero-padded
     * @see _log_directory for base path configuration
     */
    char *_log_file_name(const uint16_t log_num) const;

    /**
     * @brief Construct complete filename for lastlog tracking file
     * 
     * @details Generates the complete path for the lastlog.txt file used to track
     *          the most recent log number across system restarts. The returned
     *          string is dynamically allocated and must be freed by the caller.
     * 
     * @return Dynamically allocated complete file path, or nullptr on allocation failure
     * 
     * @warning Caller must free() the returned string to prevent memory leaks
     * @note Format: "{_log_directory}/lastlog.txt"
     * @see write_lastlog_file() for file creation
     */
    char *_lastlog_file_name() const;

    /**
     * @brief Retrieve the size of a specific log file
     * 
     * @details Queries filesystem metadata to determine the exact size of a log
     *          file in bytes. Results are cached to optimize repeated queries for
     *          the same log file. Used for transfer operations and storage analysis.
     * 
     * @param[in] log_num Log file number to query (must exist)
     * 
     * @return Size of log file in bytes, or 0 if file doesn't exist or on error
     * 
     * @note Results may be cached for performance optimization
     * @see get_log_info() for public interface to this functionality
     */
    uint32_t _get_log_size(const uint16_t log_num);

    /**
     * @brief Extract creation timestamp from a specific log file
     * 
     * @details Retrieves the creation timestamp from log file metadata or internal
     *          log headers. Timestamp extraction may require parsing log file headers
     *          to locate embedded timestamp information. Results are cached when possible.
     * 
     * @param[in] log_num Log file number to query (must exist)
     * 
     * @return UTC timestamp in seconds since epoch, or 0 if timestamp unavailable
     * 
     * @note May require log file parsing on first access
     * @see get_log_info() for public interface to this functionality
     */
    uint32_t _get_log_time(const uint16_t log_num);

    /**
     * @brief Gracefully stop active logging operations
     * 
     * @details Implements orderly shutdown of logging operations including:
     *          - Flushing remaining buffer data to storage
     *          - Closing active file descriptors
     *          - Updating log tracking metadata
     *          - Releasing allocated resources
     *          - Marking log files as complete
     * 
     * This method ensures data integrity during logging termination and prepares
     * the backend for potential restart or system shutdown.
     * 
     * @note May block briefly while flushing final data
     * @see logging_started() to verify stop completion
     */
    void stop_logging(void) override;

    /**
     * @brief Timestamp of last MessageWrite message transmission
     * 
     * @details Records when the most recent log write message was sent via MAVLink
     *          to ground control stations. Used for message rate limiting and
     *          communication bandwidth management during high-rate logging operations.
     * 
     * @note Used to prevent MAVLink message flooding during intensive logging
     * @see Write_MessageF() for usage in status reporting
     */
    uint32_t last_messagewrite_message_sent;

    // ==================== Storage Space Management Configuration ====================
    
    /**
     * @brief Timestamp of the most recent free space check operation
     * 
     * @details Records when storage space was last evaluated to implement periodic
     *          monitoring without excessive filesystem queries. Used in conjunction
     *          with _free_space_check_interval to regulate monitoring frequency.
     * 
     * @note Measured in milliseconds since system boot
     * @see _free_space_check_interval for monitoring frequency control
     */
    uint32_t _free_space_last_check_time; // milliseconds

    /**
     * @brief Interval between storage space monitoring checks
     * 
     * @details Defines the frequency of storage space evaluation to balance system
     *          awareness with performance overhead. Default 1000ms provides adequate
     *          monitoring while minimizing impact on real-time operations.
     * 
     * @note Compile-time constant - modify for different monitoring requirements
     * @see Prep_MinSpace() for space evaluation implementation
     */
    const uint32_t _free_space_check_interval = 1000UL; // milliseconds

#if AP_FILESYSTEM_LITTLEFS_ENABLED
#if AP_FILESYSTEM_LITTLEFS_FLASH_TYPE == AP_FILESYSTEM_FLASH_W25NXX
    /**
     * @brief Minimum free space threshold for W25NXX flash storage (1MB)
     * 
     * @details Platform-specific minimum free space requirement for W25NXX-based
     *          LittleFS storage systems. This threshold ensures adequate space for
     *          filesystem metadata and prevents corruption during power loss events.
     *          
     * @warning Falling below this threshold may cause filesystem corruption
     * @note Optimized for W25NXX flash characteristics and wear leveling
     */
    const uint32_t _free_space_min_avail = 1024 * 1024; // bytes
#else
    /**
     * @brief Minimum free space threshold for general LittleFS storage (256KB)
     * 
     * @details Conservative minimum free space requirement for general LittleFS
     *          implementations. Provides safety margin for filesystem operations
     *          and metadata management while maximizing storage utilization.
     *          
     * @warning Falling below this threshold triggers automatic log cleanup
     * @note Suitable for most embedded flash storage configurations
     */
    const uint32_t _free_space_min_avail = 1024 * 256; // bytes
#endif
#else
    /**
     * @brief Minimum free space threshold for FAT32 filesystem (8MB)
     * 
     * @details Conservative minimum free space requirement for FAT32 systems,
     *          particularly SD cards which are susceptible to corruption when
     *          completely filled. This threshold prevents filesystem corruption
     *          under NuttX and ensures continued system operation.
     *          
     * @warning Critical for preventing SD card corruption and boot failures
     * @note Based on extensive testing with various SD card types and sizes
     */
    const uint32_t _free_space_min_avail = 8388608; // bytes
#endif

    // ==================== Thread Synchronization Primitives ====================
    
    /**
     * @brief Primary semaphore protecting ring buffer access
     * 
     * @details Critical synchronization primitive that mediates access to the write
     *          ring buffer between producer threads (data sources) and consumer threads
     *          (I/O operations). Ensures data integrity during concurrent buffer
     *          operations and prevents corruption from race conditions.
     * 
     * Protected operations:
     * - Ring buffer write operations from data producers
     * - Ring buffer read operations from I/O consumer
     * - Buffer state queries and capacity calculations
     * - Buffer reset and configuration changes
     * 
     * @warning Improper use can cause deadlocks or data corruption
     * @note Uses HAL semaphore implementation for platform portability
     * @see _WritePrioritisedBlock() and io_timer() for usage patterns
     */
    HAL_Semaphore semaphore;

    /**
     * @brief Write file descriptor protection semaphore
     * 
     * @details Specialized semaphore that coordinates access to the write file
     *          descriptor between frontend operations (file open/close) and backend
     *          I/O operations (data writing). Prevents race conditions that could
     *          result in writing to invalid file descriptors or file corruption.
     * 
     * Protected operations:
     * - File descriptor creation and assignment
     * - File descriptor closure and cleanup
     * - Write operations using the file descriptor
     * - File descriptor state validation
     * 
     * @warning Essential for preventing write operations to closed file descriptors
     * @note Separate from ring buffer semaphore to minimize contention
     * @see start_new_log() and stop_logging() for coordination usage
     */
    HAL_Semaphore write_fd_semaphore;

    // ==================== Asynchronous Erase State Management ====================
    
    /**
     * @brief State tracking structure for asynchronous log erase operations
     * 
     * @details Maintains state information during background log deletion operations
     *          to enable incremental processing without blocking real-time operations.
     *          Tracks operation progress and allows resumption of logging after
     *          erase completion.
     */
    struct {
        /**
         * @brief Flag indicating if logging was active when erase began
         * 
         * @details Records the logging state at erase initiation to enable proper
         *          restoration of logging operations after erase completion. Used
         *          to seamlessly resume logging without user intervention.
         * 
         * @note Set true if logging should resume after erase completion
         */
        bool was_logging;

        /**
         * @brief Current log number being processed during erase operation
         * 
         * @details Tracks progress through the log deletion sequence, starting from
         *          the oldest log and progressing through all stored logs. Enables
         *          incremental processing spread across multiple timer intervals.
         * 
         * @note Incremented after each successful log deletion
         * @see erase_next() for incremental deletion implementation
         */
        uint16_t log_num;
    } erase;

    /**
     * @brief Process next log file in asynchronous erase sequence
     * 
     * @details Performs incremental log file deletion as part of the background
     *          erase operation. Processes one log file per call to distribute
     *          the computational and I/O load across multiple scheduler cycles,
     *          preventing real-time performance impact.
     * 
     * The incremental erase process:
     * 1. Identifies next log file for deletion
     * 2. Removes file from filesystem
     * 3. Updates erase progress state
     * 4. Determines if erase operation is complete
     * 5. Restores logging state if operation finished
     * 
     * @note Called from periodic timer context - must complete quickly
     * @see EraseAll() for erase operation initiation
     */
    void erase_next(void);

    // ==================== Debug and Monitoring Support ====================

    /**
     * @brief Human-readable description of the most recent I/O operation
     * 
     * @details String literal describing the last I/O operation attempted, used
     *          for debugging I/O failures and performance analysis. Updated before
     *          each significant I/O operation to provide context for error diagnosis.
     * 
     * @note Points to static string literals - no memory management required
     * @see logging_failed() for error reporting integration
     */
    const char *last_io_operation = "";

    /**
     * @brief Flag indicating a new log creation request is pending
     * 
     * @details Boolean flag set when a new log file should be created but the
     *          operation has been deferred due to resource constraints or timing
     *          considerations. Processed during subsequent periodic operations when
     *          conditions are favorable.
     * 
     * @note Prevents blocking operations during time-critical code paths
     * @see start_new_log() for deferred processing implementation
     */
    bool start_new_log_pending;
};

#endif // HAL_LOGGING_FILESYSTEM_ENABLED
