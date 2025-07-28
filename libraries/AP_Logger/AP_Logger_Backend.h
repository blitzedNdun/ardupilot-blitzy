/**
 * @file AP_Logger_Backend.h
 * @brief ArduPilot abstract data logging backend interface and rate limiting system
 * 
 * @details This header defines the comprehensive logging backend architecture for
 *          ArduPilot's binary data logging system. It provides abstract interfaces
 *          that concrete logging backends (File, DataFlash, MAVLink, Block) must
 *          implement to support high-rate flight data recording across diverse
 *          storage media and communication channels.
 * 
 * @section architecture Backend Architecture Overview
 * 
 * The logging backend system implements a polymorphic architecture where:
 * - **AP_Logger_Backend**: Abstract base class defining the logging interface
 * - **AP_Logger_RateLimiter**: Configurable rate limiting for message flow control
 * - **Concrete Backends**: Platform-specific implementations (File, DataFlash, MAVLink, Block)
 * 
 * @section thread_safety Thread Safety and Real-Time Constraints
 * 
 * @warning **CRITICAL SAFETY NOTICE**: This logging system operates in a real-time
 * embedded environment with strict timing constraints. Backend implementations must:
 * - Execute within microsecond-level timing budgets
 * - Avoid blocking operations that could impact flight control loops
 * - Use appropriate locking mechanisms for thread-safe operations
 * - Handle memory allocation failures gracefully
 * - Implement deterministic execution paths for safety-critical operations
 * 
 * @section performance Performance Requirements
 * 
 * Backend implementations must support:
 * - High-rate logging up to 8kHz for critical flight data (IMU, attitude control)
 * - Sustained write rates of 400Hz for navigation and sensor data
 * - Burst write capabilities for emergency data preservation
 * - Buffer management to prevent data loss during high-load conditions
 * - Adaptive rate limiting based on storage capacity and link bandwidth
 * 
 * @section safety Safety-Critical Design Principles
 * 
 * This system handles flight-critical data and must prioritize:
 * - **Critical Message Priority**: Emergency and safety data receives highest priority
 * - **Fault Tolerance**: Graceful degradation when storage or communication fails
 * - **Data Integrity**: Checksums and validation for logged data
 * - **Resource Management**: Preventing memory exhaustion or storage overflow
 * - **Real-Time Guarantees**: Never block critical flight control operations
 * 
 * @section integration Backend Integration Points
 * 
 * Concrete backend implementations integrate with:
 * - **Storage Systems**: SD cards, SPI flash, internal flash memory
 * - **Communication Channels**: MAVLink telemetry, USB, serial interfaces
 * - **File Systems**: FAT32, LittleFS, custom binary formats
 * - **Hardware Interfaces**: SPI, I2C, UART, USB via AP_HAL abstraction
 * 
 * @warning Modifications to this interface affect all logging backends and require
 *          comprehensive testing across all supported hardware platforms.
 * 
 * Source: /libraries/AP_Logger/AP_Logger_Backend.h
 */
#pragma once

#include "AP_Logger_config.h"

#if HAL_LOGGING_ENABLED

#include <AP_Common/Bitmask.h>
#include <AP_Param/AP_Param.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
#include <AP_Mission/AP_Mission.h>
#include <AP_Vehicle/ModeReason.h>
#include "LogStructure.h"

class LoggerMessageWriter_DFLogStart;

/**
 * @class AP_Logger_RateLimiter
 * @brief Adaptive rate limiting system for log message flow control
 * 
 * @details The RateLimiter provides sophisticated message flow control to prevent
 *          logging system overload while preserving critical flight data. It implements
 *          configurable rate limits with armed/disarmed state awareness and multi-instance
 *          message handling to optimize logging performance across diverse operational
 *          scenarios.
 * 
 * @section algorithm Rate Limiting Algorithm
 * 
 * The rate limiter uses a token-bucket-like algorithm with these characteristics:
 * - **Per-Message-Type Control**: Individual rate limits for each of 256 message types
 * - **Time-Based Filtering**: Minimum interval enforcement between identical messages
 * - **Scheduler Integration**: Multi-instance message detection via scheduler counters
 * - **State-Aware Limiting**: Different limits for armed vs disarmed vehicle states
 * - **Streaming Optimization**: Special handling for high-rate continuous data streams
 * 
 * @section performance Performance Optimization Features
 * 
 * - **Cached Stream Detection**: Bitmask cache avoids expensive message type lookups
 * - **Multi-Instance Handling**: Prevents duplicate messages from multiple sensor instances
 * - **Scheduler Counter Integration**: Efficient multi-instance detection mechanism
 * - **Decision Caching**: Last decision cache for consistent multi-instance behavior
 * 
 * @section thread_safety Thread Safety Considerations
 * 
 * @warning This class is **NOT thread-safe** and must be accessed from the same thread
 *          that owns the logging backend. Concurrent access from multiple threads
 *          requires external synchronization using HAL semaphores or similar mechanisms.
 * 
 * @section configuration Configuration Parameters
 * 
 * The rate limiter behavior is controlled by two key parameters:
 * - **rate_limit_hz**: Maximum message rate when vehicle is armed (typical: 10-50Hz)
 * - **disarm_rate_limit_hz**: Reduced rate when disarmed to conserve storage (typical: 1-5Hz)
 * 
 * @note Rate limiting applies to individual message types, not the aggregate logging rate.
 *       Critical safety messages may bypass rate limiting through the priority system.
 */
class AP_Logger_RateLimiter
{
public:
    /**
     * @brief Initialize rate limiter with configurable limits
     * 
     * @param[in] _front Reference to the main AP_Logger instance
     * @param[in] _limit_hz Armed state maximum message rate parameter
     * @param[in] _disarm_limit_hz Disarmed state maximum message rate parameter
     * 
     * @details Constructs a rate limiter linked to the specified logger instance with
     *          configurable rate limits for armed and disarmed operational states.
     *          The parameters are typically AP_Float references that can be modified
     *          at runtime through the parameter system.
     * 
     * @note The front logger reference provides access to vehicle state information
     *       required for armed/disarmed rate limit selection.
     */
    AP_Logger_RateLimiter(const class AP_Logger &_front, const AP_Float &_limit_hz, const AP_Float &_disarm_limit_hz);

    /**
     * @brief Determine if a message should be logged based on rate limits
     * 
     * @param[in] msgid Message type identifier (0-255)
     * @param[in] writev_streaming True if this is a streaming write operation
     * @return true if message passes rate limit test and should be logged
     * 
     * @details This is the primary rate limiting function that determines whether
     *          a specific message type should be logged based on:
     *          - Time since last message of this type
     *          - Current vehicle armed/disarmed state
     *          - Message streaming characteristics
     *          - Multi-instance detection and handling
     * 
     * @note The writev_streaming parameter optimizes handling for high-rate
     *       continuous data streams vs. discrete event messages.
     * 
     * @warning This function must be called for every message before logging
     *          to maintain rate limit accuracy and multi-instance detection.
     */
    bool should_log(uint8_t msgid, bool writev_streaming);

    /**
     * @brief Specialized rate limiting for streaming data at specific rates
     * 
     * @param[in] msgid Message type identifier (0-255)
     * @param[in] rate_hz Desired streaming rate in Hertz
     * @return true if message should be logged at this time
     * 
     * @details Provides precise rate control for streaming data sources that need
     *          to maintain specific logging frequencies. This method bypasses the
     *          standard armed/disarmed rate limits and uses the specified rate_hz
     *          parameter for fine-grained control.
     * 
     * @note Primarily used for sensor data streams that require consistent
     *       logging rates regardless of vehicle operational state.
     * 
     * @warning The rate_hz parameter must be reasonable (typically 0.1-1000Hz)
     *          to prevent excessive CPU usage or storage consumption.
     */
    bool should_log_streaming(uint8_t msgid, float rate_hz);

private:
    const AP_Logger &front;                     ///< Reference to main logger for state information
    const AP_Float &rate_limit_hz;              ///< Armed state rate limit parameter
    const AP_Float &disarm_rate_limit_hz;       ///< Disarmed state rate limit parameter

    /**
     * @brief Last transmission time for each message type
     * @details Array indexed by message ID storing the millisecond timestamp
     *          when each message type was last transmitted. Used to enforce
     *          minimum intervals between messages of the same type.
     */
    uint16_t last_send_ms[256];

    /**
     * @brief Scheduler counter values for multi-instance detection
     * @details Stores the scheduler counter value when each message type was
     *          last processed, enabling detection of multi-instance messages
     *          that occur within the same scheduler execution cycle.
     */
    uint16_t last_sched_count[256];

    /**
     * @brief Cached streaming status for each message type
     * @details Bitmask cache indicating which message types are streaming
     *          (vs. discrete events) to avoid expensive structure lookups
     *          during rate limit processing. Updated lazily on first access.
     */
    Bitmask<256> not_streaming;

    /**
     * @brief Cached decision results for multi-instance consistency
     * @details Stores the last rate limiting decision for each message type
     *          to ensure consistent behavior when multiple instances of the
     *          same message type are processed in a single scheduler cycle.
     */
    Bitmask<256> last_return;
};

/**
 * @class AP_Logger_Backend
 * @brief Abstract base class for ArduPilot's data logging backend implementations
 * 
 * @details The AP_Logger_Backend defines the comprehensive interface that all concrete
 *          logging backends must implement to support ArduPilot's binary data logging
 *          system. This abstract class provides a unified API for logging operations
 *          while allowing backend-specific optimizations for different storage media
 *          and communication channels.
 * 
 * @section backend_types Supported Backend Types
 * 
 * Concrete implementations include:
 * - **AP_Logger_File**: SD card and filesystem-based logging
 * - **AP_Logger_DataFlash**: SPI flash memory logging for high-rate data
 * - **AP_Logger_MAVLink**: Real-time telemetry streaming to ground stations
 * - **AP_Logger_Block**: RAM-based logging for emergency data preservation
 * 
 * @section lifecycle Backend Lifecycle Management
 * 
 * Backends follow this initialization and operational lifecycle:
 * 1. **Construction**: Backend instantiated with frontend and message writer references
 * 2. **Initialization**: Init() called to configure hardware and allocate resources
 * 3. **Pre-Arming**: PrepForArming() prepares logging for flight operations
 * 4. **Active Logging**: start_new_log() begins data recording
 * 5. **Data Writing**: Continuous WriteBlock/WriteCriticalBlock operations
 * 6. **Log Management**: Log rotation, storage management, and data retrieval
 * 7. **Shutdown**: stop_logging() terminates active logging operations
 * 
 * @section interface_contracts Interface Implementation Contracts
 * 
 * All backend implementations must provide:
 * - **Storage Management**: Log creation, rotation, and deletion
 * - **Data Writing**: High-rate binary data recording with priority handling
 * - **Data Retrieval**: Log enumeration, reading, and transfer capabilities
 * - **Resource Management**: Buffer allocation, storage capacity monitoring
 * - **Error Handling**: Graceful failure recovery and status reporting
 * 
 * @section performance Performance Requirements
 * 
 * Backend implementations must support:
 * - **High-Rate Writing**: Up to 8kHz for critical flight control data
 * - **Deterministic Timing**: Predictable execution times for real-time operations
 * - **Memory Efficiency**: Minimal dynamic allocation in flight-critical paths
 * - **Storage Optimization**: Efficient use of available storage capacity
 * 
 * @section thread_safety Threading and Safety Considerations
 * 
 * @warning **CRITICAL SAFETY NOTICE**: Backend implementations operate in a
 * real-time embedded environment and must:
 * - Never block flight control loops with slow operations
 * - Implement appropriate locking for multi-threaded access
 * - Handle hardware failures gracefully without crashing
 * - Prioritize critical data over non-essential information
 * - Maintain deterministic behavior under all operational conditions
 * 
 * @warning Backend methods may be called from interrupt context or high-priority
 * threads. Implementations must be interrupt-safe and avoid blocking operations.
 * 
 * @note This class follows the Template Method pattern where the base class
 *       provides common functionality and derived classes implement storage-specific
 *       operations through pure virtual methods.
 */
class AP_Logger_Backend
{

public:
    /**
     * @brief Function pointer type for vehicle startup message writers
     * @details Used to register callback functions that write vehicle-specific
     *          startup messages during log initialization. These messages typically
     *          include firmware version, hardware configuration, and initial
     *          parameter values.
     */
    FUNCTOR_TYPEDEF(vehicle_startup_message_Writer, void);

    /**
     * @brief Construct a logging backend with frontend and message writer
     * 
     * @param[in] front Reference to the main AP_Logger frontend instance
     * @param[in] writer Pointer to the startup message writer for log initialization
     * 
     * @details Initializes a logging backend with references to the frontend logger
     *          and startup message writer. The frontend provides configuration
     *          parameters and coordinates multiple backends, while the message
     *          writer handles initial log setup messages.
     * 
     * @note The constructor performs minimal initialization. Full backend setup
     *       occurs in the Init() method to allow for proper error handling.
     * 
     * @warning The frontend reference must remain valid for the backend's lifetime.
     *          The message writer pointer may be null for backends that don't
     *          support startup message sequences.
     */
    AP_Logger_Backend(AP_Logger &front,
                      class LoggerMessageWriter_DFLogStart *writer);

    /**
     * @brief Get the vehicle startup message writer function
     * 
     * @return Function pointer for writing vehicle startup messages
     * 
     * @details Returns a function pointer that can be used to write vehicle-specific
     *          startup messages during log initialization. These messages provide
     *          essential context for log analysis including firmware version,
     *          hardware configuration, and vehicle parameters.
     * 
     * @note The returned function pointer may be null if no startup message
     *       writer was provided during backend construction.
     * 
     * @warning The returned function should only be called during log initialization
     *          to ensure proper message sequencing and formatting.
     */
    vehicle_startup_message_Writer vehicle_message_writer() const;

    /**
     * @brief Check if storage media is available and ready for logging
     * 
     * @return true if storage media is inserted and accessible
     * 
     * @details This pure virtual method must be implemented by concrete backends to
     *          report storage media availability. The method should perform rapid
     *          hardware detection without expensive operations like filesystem mounting.
     * 
     * @section implementation_notes Implementation Guidelines
     * 
     * Backend implementations should check:
     * - **File Backend**: SD card insertion and basic accessibility
     * - **DataFlash Backend**: SPI flash chip detection and communication
     * - **MAVLink Backend**: Always return true (no physical media required)
     * - **Block Backend**: RAM allocation success and availability
     * 
     * @warning This method may be called frequently and must execute quickly
     *          (typically <1ms) to avoid impacting real-time operations.
     * 
     * @note The return value affects log initialization and determines whether
     *       the backend participates in active logging operations.
     */
    virtual bool CardInserted(void) const = 0;

    /**
     * @brief Erase all stored log data and reset storage media
     * 
     * @details This pure virtual method provides complete log data erasure for
     *          storage media reset or privacy protection. The implementation must
     *          safely erase all log files, format structures, and temporary data
     *          while preserving the storage media's usability.
     * 
     * @section implementation_requirements Implementation Requirements
     * 
     * Backend implementations must:
     * - **File Backend**: Delete all log files and temporary data
     * - **DataFlash Backend**: Perform chip erase or sector-by-sector clearing
     * - **MAVLink Backend**: Clear any cached log data (if applicable)
     * - **Block Backend**: Reset RAM buffers and allocation pointers
     * 
     * @section safety Safety and Data Protection
     * 
     * @warning **DATA LOSS WARNING**: This operation permanently destroys all
     *          stored flight data. Implementations should provide appropriate
     *          safeguards against accidental erasure, such as requiring vehicle
     *          disarm state or explicit confirmation sequences.
     * 
     * @warning This method may take significant time to complete (seconds to minutes
     *          for large storage devices). Implementations must not block critical
     *          flight operations and should provide progress indication where possible.
     * 
     * @note After successful erasure, the storage media should be ready for new
     *       log creation without requiring additional formatting or initialization.
     */
    virtual void EraseAll() = 0;

    /**
     * @brief Write a standard priority data block to the log
     * 
     * @param[in] pBuffer Pointer to data buffer containing log message
     * @param[in] size Size of data buffer in bytes (must be >0 and <65536)
     * @return true if data was successfully queued/written
     * 
     * @details Writes a data block with normal priority to the active log. This method
     *          is used for routine flight data such as sensor readings, navigation
     *          updates, and general system status information. Normal priority data
     *          may be dropped if storage buffers are full or bandwidth is limited.
     * 
     * @note This is a convenience wrapper around WritePrioritisedBlock() with
     *       is_critical=false for improved code readability.
     * 
     * @warning The data buffer must remain valid until the write operation completes.
     *          For asynchronous backends, this may require data copying or careful
     *          buffer management to prevent corruption.
     */
    bool WriteBlock(const void *pBuffer, uint16_t size) {
        return WritePrioritisedBlock(pBuffer, size, false);
    }

    /**
     * @brief Write a critical priority data block to the log
     * 
     * @param[in] pBuffer Pointer to data buffer containing critical log message
     * @param[in] size Size of data buffer in bytes (must be >0 and <65536)
     * @return true if data was successfully queued/written
     * 
     * @details Writes a data block with critical priority to the active log. Critical
     *          data includes safety events, failure conditions, emergency procedures,
     *          and other information essential for flight safety analysis. Critical
     *          messages receive priority allocation of storage buffers and bandwidth.
     * 
     * @section critical_data Critical Data Types
     * 
     * Examples of critical data include:
     * - Failsafe activations and recovery actions
     * - Hardware failure detection and diagnostics
     * - Emergency mode transitions and pilot overrides
     * - System error conditions and fault reports
     * - Battery critical warnings and power failures
     * 
     * @note This is a convenience wrapper around WritePrioritisedBlock() with
     *       is_critical=true for improved code readability and safety emphasis.
     * 
     * @warning Critical data should only be used for genuinely safety-critical
     *          information to prevent overwhelming the priority system with
     *          routine messages marked as critical.
     */
    bool WriteCriticalBlock(const void *pBuffer, uint16_t size) {
        return WritePrioritisedBlock(pBuffer, size, true);
    }

    /**
     * @brief Write a data block with configurable priority and streaming characteristics
     * 
     * @param[in] pBuffer Pointer to data buffer containing log message
     * @param[in] size Size of data buffer in bytes (must be >0 and <65536)
     * @param[in] is_critical true for critical priority, false for normal priority
     * @param[in] writev_streaming true if this is part of a streaming data sequence
     * @return true if data was successfully queued/written, false if dropped or failed
     * 
     * @details This is the primary data writing interface that all logging backends
     *          must support. It provides comprehensive priority handling and streaming
     *          optimization for efficient log data management across diverse storage
     *          and communication backends.
     * 
     * @section priority_handling Priority and Buffer Management
     * 
     * The priority system ensures critical data preservation:
     * - **Critical Messages**: Reserved buffer space, never dropped
     * - **Normal Messages**: May be dropped if buffers full or bandwidth limited
     * - **Streaming Data**: Optimized for high-rate continuous data flows
     * - **Buffer Allocation**: Critical messages get dedicated buffer reservation
     * 
     * @section streaming_optimization Streaming Data Optimization
     * 
     * When writev_streaming=true, the backend optimizes for:
     * - Reduced per-message overhead for high-rate data
     * - Batch processing to improve storage efficiency
     * - Rate limiting integration for bandwidth management
     * - Multi-instance message handling for sensor arrays
     * 
     * @section error_handling Error Handling and Recovery
     * 
     * This method handles various error conditions:
     * - **Buffer Full**: Normal messages dropped, critical messages force space
     * - **Storage Error**: Backend-specific recovery (retry, failover, etc.)
     * - **Invalid Parameters**: Returns false, may log error message
     * - **Backend Offline**: Silently drops data, logs backend status
     * 
     * @warning **REAL-TIME SAFETY**: This method must never block for extended
     *          periods as it may be called from high-priority flight control
     *          threads. Maximum execution time should be <100 microseconds.
     * 
     * @warning The data buffer must contain a valid log message structure with
     *          proper formatting and checksums. Invalid data may corrupt the log
     *          or cause analysis tool failures.
     * 
     * @note The return value indicates queuing success, not necessarily storage
     *       completion. Asynchronous backends may complete the write later.
     */
    bool WritePrioritisedBlock(const void *pBuffer, uint16_t size, bool is_critical, bool writev_streaming=false);

    /**
     * @defgroup log_management Log Management Interface
     * @brief High-level log enumeration, access, and transfer interface
     * 
     * @details These methods provide a standardized interface for log management
     *          operations including enumeration, metadata retrieval, and data access.
     *          All methods are indexed by list position rather than absolute log numbers
     *          to provide consistent access across different storage backends.
     * 
     * @warning These methods may involve storage I/O operations and should not be
     *          called from time-critical code paths during active flight operations.
     * @{
     */

    /**
     * @brief Find the most recently created log entry
     * 
     * @return List index of the most recent log, or 0 if no logs exist
     * 
     * @details This pure virtual method must be implemented to identify the newest
     *          log entry in the storage system. The returned value is a list index
     *          (not a log number) that can be used with other log management methods.
     * 
     * @section implementation_notes Implementation Guidelines
     * 
     * Backend implementations should:
     * - **File Backend**: Search filesystem for highest-numbered log file
     * - **DataFlash Backend**: Scan flash memory for most recent log header
     * - **MAVLink Backend**: Return index of current streaming log (typically 0)
     * - **Block Backend**: Return 0 (single active log in RAM)
     * 
     * @note The list index returned may not correspond to the actual log number
     *       due to log deletion and storage reorganization.
     * 
     * @warning This method may perform storage scanning and could take significant
     *          time on storage systems with many logs.
     */
    virtual uint16_t find_last_log() = 0;

    /**
     * @brief Get storage boundaries for a specific log entry
     * 
     * @param[in] list_entry Log list index (0-based position in log list)
     * @param[out] start_page Starting page/sector number for this log
     * @param[out] end_page Ending page/sector number for this log
     * 
     * @details This pure virtual method retrieves the storage location boundaries
     *          for a specific log entry. Page/sector numbers are backend-specific
     *          units that define the log's physical storage location.
     * 
     * @section page_semantics Page/Sector Semantics by Backend
     * 
     * - **File Backend**: Pages may represent file offset blocks (typically 4KB)
     * - **DataFlash Backend**: Hardware-specific flash sectors (typically 256B-4KB)
     * - **MAVLink Backend**: Logical message sequence numbers
     * - **Block Backend**: RAM buffer offsets or block numbers
     * 
     * @warning Invalid list_entry values may cause undefined behavior. Callers
     *          must validate the list_entry is within bounds (0 to get_num_logs()-1).
     * 
     * @note The page numbers are used internally for log data retrieval and
     *       should not be interpreted as file system or hardware addresses.
     */
    virtual void get_log_boundaries(uint16_t list_entry, uint32_t & start_page, uint32_t & end_page) = 0;

    /**
     * @brief Get metadata information for a specific log entry
     * 
     * @param[in] list_entry Log list index (0-based position in log list)
     * @param[out] size Total size of the log in bytes
     * @param[out] time_utc UTC timestamp when log was created (Unix epoch seconds)
     * 
     * @details This pure virtual method retrieves essential metadata for a log entry
     *          including its size and creation timestamp. This information is used
     *          by ground control stations for log selection and management.
     * 
     * @section metadata_accuracy Metadata Accuracy Requirements
     * 
     * - **Size**: Must be accurate to prevent transfer buffer overruns
     * - **Timestamp**: Should reflect log creation time in UTC when available
     * - **Invalid Entries**: Set size=0 and time_utc=0 for invalid list_entry
     * 
     * @warning The size value is critical for log transfer operations. Incorrect
     *          size values can cause transfer failures or buffer overruns.
     * 
     * @note If UTC time is not available, backends may use monotonic time or
     *       return 0 to indicate unknown timestamp.
     */
    virtual void get_log_info(uint16_t list_entry, uint32_t &size, uint32_t &time_utc) = 0;

    /**
     * @brief Read a portion of log data for transfer or analysis
     * 
     * @param[in] list_entry Log list index (0-based position in log list)
     * @param[in] page Page number within the specified log
     * @param[in] offset Byte offset within the specified page
     * @param[in] len Number of bytes to read (must not exceed buffer size)
     * @param[out] data Buffer to receive the log data
     * @return Number of bytes actually read, or -1 on error
     * 
     * @details This pure virtual method provides random access to log data for
     *          transfer to ground control stations or real-time analysis. The
     *          method uses a hierarchical addressing scheme (log -> page -> offset)
     *          to support efficient access across different storage backends.
     * 
     * @section addressing_scheme Hierarchical Addressing
     * 
     * The three-level addressing allows backends to optimize access patterns:
     * - **Log Level**: Selects the specific log file or storage region
     * - **Page Level**: Selects a logical block within the log
     * - **Offset Level**: Selects the byte position within the page
     * 
     * @section error_conditions Error Handling
     * 
     * Returns -1 and sets data buffer to undefined state for:
     * - Invalid list_entry (beyond available logs)
     * - Invalid page number (beyond log boundaries)
     * - Invalid offset (beyond page size)
     * - Storage I/O errors or hardware failures
     * - Corrupted log data or checksum failures
     * 
     * @warning **BUFFER SAFETY**: The caller must ensure the data buffer has
     *          sufficient space for len bytes. Buffer overruns can cause system
     *          crashes or memory corruption.
     * 
     * @warning This method may perform storage I/O and should not be called
     *          from interrupt context or time-critical code paths.
     * 
     * @note The returned byte count may be less than requested if the read
     *       reaches the end of the log or encounters a storage boundary.
     */
    virtual int16_t get_log_data(uint16_t list_entry, uint16_t page, uint32_t offset, uint16_t len, uint8_t *data) = 0;

    /**
     * @brief Signal completion of log transfer operations
     * 
     * @details This pure virtual method notifies the backend that log transfer
     *          operations are complete, allowing for cleanup of temporary resources,
     *          cache invalidation, and optimization state reset. Backends may use
     *          this notification to release cached data or reset internal state.
     * 
     * @section cleanup_operations Backend Cleanup Actions
     * 
     * - **File Backend**: Close file handles, release filesystem locks
     * - **DataFlash Backend**: Invalidate read caches, reset addressing state
     * - **MAVLink Backend**: Reset streaming state, clear transfer buffers
     * - **Block Backend**: No action typically required (data remains in RAM)
     * 
     * @note This method should be called after completing any sequence of
     *       get_log_data() operations to ensure proper resource cleanup.
     * 
     * @warning Failure to call this method may result in resource leaks or
     *          degraded performance for subsequent log operations.
     */
    virtual void end_log_transfer() = 0;

    /**
     * @brief Get the total number of available logs
     * 
     * @return Number of logs available for access (0 if no logs exist)
     * 
     * @details This pure virtual method returns the count of logs available through
     *          the log management interface. The count represents the number of
     *          valid list indices (0 to count-1) that can be used with other
     *          log management methods.
     * 
     * @section count_reliability Count Reliability
     * 
     * The returned count should be stable during log transfer operations but
     * may change if:
     * - New logs are created during active logging
     * - Logs are deleted due to storage space management
     * - Storage media is removed or becomes unavailable
     * - Storage corruption is detected and logs become inaccessible
     * 
     * @note This count may be cached by backends for performance. Ensure the
     *       cache is invalidated when the underlying log set changes.
     * 
     * @warning The count may change between calls during active logging operations.
     *          Callers should handle graceful degradation if list indices become invalid.
     */
    virtual uint16_t get_num_logs() = 0;

    /**
     * @brief Find the oldest available log entry
     * 
     * @return List index of the oldest log, or 0 if no logs exist
     * 
     * @details This virtual method identifies the oldest log entry in the storage
     *          system. The default implementation scans all available logs to find
     *          the one with the earliest timestamp, but backends may override this
     *          with more efficient implementations.
     * 
     * @section optimization_opportunities Backend Optimization
     * 
     * Backends can optimize this method by:
     * - **File Backend**: Scanning filenames for lowest log numbers
     * - **DataFlash Backend**: Maintaining creation order metadata
     * - **Circular Storage**: Tracking wrap-around and insertion points
     * - **Timestamp Indexing**: Maintaining sorted timestamp indexes
     * 
     * @note The default implementation may be slow for storage systems with many
     *       logs. Performance-critical applications should consider backend-specific
     *       optimizations.
     * 
     * @warning Like find_last_log(), this method may perform storage scanning
     *          and should not be called from time-critical code paths.
     */
    virtual uint16_t find_oldest_log();

    /** @} */ // end of log_management group

    /**
     * @defgroup logging_lifecycle Logging Lifecycle Management
     * @brief Backend lifecycle control and status monitoring interface
     * 
     * @details These methods manage the logging backend lifecycle from initialization
     *          through active logging to shutdown. The lifecycle ensures proper
     *          resource allocation, data integrity, and graceful handling of
     *          operational state transitions.
     * @{
     */

    /**
     * @brief Check if the backend is currently actively logging data
     * 
     * @return true if backend is actively writing log data
     * 
     * @details This pure virtual method reports the current logging state of the
     *          backend. The method must accurately reflect whether the backend is
     *          accepting and processing new log data. This state information is
     *          used for system monitoring and ground control station status display.
     * 
     * @section state_accuracy State Accuracy Requirements
     * 
     * The returned state must accurately reflect:
     * - **Active Writing**: Backend is accepting and processing new log data
     * - **Buffer Status**: Write buffers are allocated and functional
     * - **Storage Health**: Underlying storage medium is accessible and writable
     * - **Error Conditions**: Backend has not encountered fatal errors
     * 
     * @section backend_states Backend-Specific State Semantics
     * 
     * - **File Backend**: Log file is open and writable
     * - **DataFlash Backend**: Flash memory is accessible and not full
     * - **MAVLink Backend**: Ground control station connection is active
     * - **Block Backend**: RAM buffers are allocated and available
     * 
     * @warning This method may be called frequently from various system components
     *          and must execute quickly (<10 microseconds) without storage I/O.
     * 
     * @note The logging state can change asynchronously due to storage errors,
     *       connection loss, or resource exhaustion. Callers should handle
     *       state changes gracefully.
     */
    virtual bool logging_started(void) const = 0;

    /**
     * @brief Initialize the logging backend and allocate required resources
     * 
     * @details This pure virtual method performs complete backend initialization
     *          including hardware setup, resource allocation, and storage validation.
     *          The method must prepare the backend for logging operations but should
     *          not begin active data recording.
     * 
     * @section initialization_sequence Initialization Sequence
     * 
     * Backend implementations must perform these critical steps:
     * 1. **Hardware Detection**: Verify storage media availability and accessibility
     * 2. **Resource Allocation**: Allocate buffers, handles, and working memory
     * 3. **Storage Validation**: Check storage format and available capacity
     * 4. **Configuration Setup**: Apply parameters and prepare for data writing
     * 5. **Error State Reset**: Clear any previous error conditions
     * 
     * @section backend_initialization Backend-Specific Initialization
     * 
     * - **File Backend**: Mount filesystem, create log directory, check SD card
     * - **DataFlash Backend**: Initialize SPI interface, detect flash chip, verify capacity
     * - **MAVLink Backend**: Setup communication channels, allocate transmission buffers
     * - **Block Backend**: Allocate RAM buffers, initialize circular buffer pointers
     * 
     * @section error_handling Initialization Error Handling
     * 
     * Initialization failures should be handled gracefully:
     * - Log error conditions to system console or debug output
     * - Set internal error flags to prevent unsafe operations
     * - Ensure backend remains safe to call (no crashes or corruption)
     * - Allow retry operations if hardware conditions change
     * 
     * @warning **CRITICAL SAFETY**: Initialization must never crash or hang the
     *          system even if hardware is faulty or unavailable. Failed initialization
     *          should result in a safely non-functional backend.
     * 
     * @warning This method may take significant time (seconds) for storage-intensive
     *          operations and should not be called from time-critical code paths.
     * 
     * @note Initialization may be called multiple times if system conditions change.
     *       Implementations should handle re-initialization safely.
     */
    virtual void Init() = 0;

    /**
     * @brief Get available buffer space for new log data
     * 
     * @return Number of bytes available in write buffers
     * 
     * @details This pure virtual method reports the current capacity for new log data
     *          in bytes. The returned value indicates how much data can be written
     *          before buffers become full and data might be dropped. This information
     *          is used for flow control and buffer management.
     * 
     * @section buffer_semantics Buffer Space Semantics
     * 
     * The returned value represents:
     * - **Immediate Capacity**: Bytes that can be written without blocking
     * - **Queue Space**: Available space in intermediate buffers
     * - **Flow Control**: Information for adaptive rate limiting
     * - **Health Monitoring**: Buffer utilization for system status
     * 
     * @section backend_buffering Backend-Specific Buffering
     * 
     * - **File Backend**: Available space in filesystem write cache
     * - **DataFlash Backend**: Free space in RAM buffers before flash writes
     * - **MAVLink Backend**: Available space in transmission queues
     * - **Block Backend**: Remaining capacity in circular RAM buffers
     * 
     * @warning This method may be called frequently (hundreds of Hz) and must
     *          execute quickly without storage I/O or expensive calculations.
     * 
     * @note Buffer space can change rapidly during high-rate logging. The returned
     *       value is a point-in-time snapshot and may be outdated immediately.
     */
    virtual uint32_t bufferspace_available() = 0;

    /**
     * @brief Prepare the backend for vehicle arming and active flight operations
     * 
     * @details This virtual method prepares the logging backend for the transition
     *          from ground operations to active flight. The default implementation
     *          calls PrepForArming_start_logging() to begin active logging, but
     *          backends may override this for specialized arming preparation.
     * 
     * @section arming_preparation Arming Preparation Activities
     * 
     * This method typically performs:
     * - **Log Rotation**: Start a new log file for the flight session
     * - **Buffer Flushing**: Ensure previous data is safely stored
     * - **State Reset**: Clear flight-specific counters and state variables
     * - **Priority Setup**: Configure message priorities for flight operations
     * - **Resource Optimization**: Prepare for high-rate data logging
     * 
     * @section safety_considerations Safety Considerations
     * 
     * @warning **ARMING SAFETY**: This method is called during the vehicle arming
     *          sequence and must complete quickly to avoid delaying flight operations.
     *          Expensive operations should be performed asynchronously or during
     *          system initialization.
     * 
     * @note The method may be called multiple times if arming is attempted repeatedly.
     *       Implementations should handle repeated calls safely without resource leaks.
     * 
     * @note This method is called regardless of whether logging is enabled to allow
     *       backends to perform necessary state management for flight operations.
     */
    virtual void PrepForArming();

    /**
     * @brief Begin active logging with a new log session
     * 
     * @details This virtual method initiates a new logging session for flight data
     *          recording. The default implementation provides a no-op base behavior,
     *          allowing backends that don't support explicit log sessions to ignore
     *          this call. Backends that manage discrete log files or sessions should
     *          override this method.
     * 
     * @section log_session Log Session Management
     * 
     * For backends that support log sessions, this method should:
     * - **Create New Log**: Initialize a new log file or storage region
     * - **Write Headers**: Output log format definitions and startup messages
     * - **Reset Counters**: Clear message counters and session statistics
     * - **Initialize State**: Set up per-log tracking and management data
     * 
     * @section backend_behavior Backend-Specific Behavior
     * 
     * - **File Backend**: Create new log file with incremented number
     * - **DataFlash Backend**: Initialize new flash storage region
     * - **MAVLink Backend**: Begin streaming session to ground control station
     * - **Block Backend**: Reset circular buffer pointers (no-op default)
     * 
     * @warning This method may involve storage I/O operations and should not be
     *          called from interrupt context or time-critical code paths.
     * 
     * @note Multiple calls to this method may occur during system operation due
     *       to log rotation or operational state changes. Implementations should
     *       handle this gracefully.
     */
    virtual void start_new_log() { }

    /**
     * @brief Stop active logging and finalize current log session
     * 
     * @details This pure virtual method terminates active logging operations and
     *          performs necessary cleanup for the current log session. The method
     *          must ensure data integrity, close resources, and prepare for potential
     *          log restart operations.
     * 
     * @section shutdown_sequence Logging Shutdown Sequence
     * 
     * Backend implementations must perform:
     * 1. **Buffer Flushing**: Write all pending data to storage
     * 2. **File Closure**: Close log files and release file handles
     * 3. **Resource Cleanup**: Free temporary buffers and allocated memory
     * 4. **State Finalization**: Update log metadata and status information
     * 5. **Error Handling**: Log any shutdown errors or data loss conditions
     * 
     * @section data_integrity Data Integrity Guarantees
     * 
     * The shutdown process must ensure:
     * - **Complete Writes**: All queued data written to storage before return
     * - **File Integrity**: Log files properly closed with valid structure
     * - **Metadata Update**: Log size and timestamp information finalized
     * - **Error Logging**: Any data loss or corruption events recorded
     * 
     * @section restart_capability Restart Capability
     * 
     * @note **RESTART BEHAVIOR**: This method does not prevent immediate restart
     *       of logging operations. For example, MAVLink backends may receive new
     *       start packets from ground control stations immediately after stopping.
     *       The method only terminates the current logging session.
     * 
     * @warning **DATA LOSS PREVENTION**: This method must complete all pending
     *          write operations before returning to prevent data loss. However,
     *          it should not block indefinitely if storage hardware fails.
     * 
     * @warning This method may take significant time to complete (seconds) for
     *          large buffer flushes or slow storage media. It should not be called
     *          from time-critical code paths during active flight operations.
     */
    virtual void stop_logging(void) = 0;

    /**
     * @brief Initiate asynchronous logging shutdown
     * 
     * @details This virtual method begins asynchronous logging shutdown for backends
     *          that support non-blocking stop operations. The default implementation
     *          calls the synchronous stop_logging() method, but backends may override
     *          this to provide truly asynchronous shutdown with status monitoring
     *          through logging_started().
     * 
     * @section async_shutdown Asynchronous Shutdown Benefits
     * 
     * Asynchronous shutdown allows:
     * - **Non-blocking Operation**: Immediate return without waiting for completion
     * - **Progress Monitoring**: Status tracking through logging_started() polling
     * - **Graceful Degradation**: Continued system operation during shutdown
     * - **Timeout Handling**: External timeout management for shutdown operations
     * 
     * @section status_monitoring Status Monitoring
     * 
     * After calling this method:
     * - **logging_started()** will return false when shutdown completes
     * - **bufferspace_available()** should reflect shutdown progress
     * - **WritePrioritisedBlock()** may continue to accept data until shutdown completes
     * 
     * @note The default implementation provides immediate synchronous shutdown
     *       for backends that don't require asynchronous operation.
     * 
     * @warning Backends implementing true asynchronous shutdown must ensure data
     *          integrity and proper resource cleanup even if the shutdown process
     *          is interrupted by system reset or power loss.
     */
    virtual void stop_logging_async(void) { stop_logging(); }

    /** @} */ // end of logging_lifecycle group

    /**
     * @defgroup format_handling Log Format Definition and Metadata Management
     * @brief Message format definition, units, and metadata handling methods
     * 
     * @details These methods manage the binary log format system that enables
     *          ground control stations and analysis tools to parse log data correctly.
     *          The format system defines data types, field names, units, and scaling
     *          factors for all logged messages.
     * @{
     */

    /**
     * @brief Fill a log format message with structure definition data
     * 
     * @param[in] structure Pointer to LogStructure definition containing message metadata
     * @param[out] pkt Reference to log_Format packet to be populated
     * 
     * @details This method converts a LogStructure definition into a standardized
     *          log_Format packet that can be written to the log. The format packet
     *          contains essential metadata including message ID, field names, data types,
     *          and structure information required for log parsing.
     * 
     * @section format_packet Format Packet Contents
     * 
     * The generated format packet includes:
     * - **Message ID**: Unique identifier for this message type (0-255)
     * - **Message Length**: Total size of the message in bytes
     * - **Message Name**: Human-readable name for the message type
     * - **Field Format**: Data type specification string for all fields
     * - **Field Labels**: Comma-separated field names for analysis tools
     * 
     * @section field_types Supported Field Data Types
     * 
     * The format system supports these data type encodings:
     * - **'b'**: int8_t (signed 8-bit integer)
     * - **'B'**: uint8_t (unsigned 8-bit integer)
     * - **'h'**: int16_t (signed 16-bit integer)
     * - **'H'**: uint16_t (unsigned 16-bit integer)
     * - **'i'**: int32_t (signed 32-bit integer)
     * - **'I'**: uint32_t (unsigned 32-bit integer)
     * - **'f'**: float (32-bit IEEE 754 floating point)
     * - **'d'**: double (64-bit IEEE 754 floating point)
     * - **'Q'**: uint64_t (unsigned 64-bit integer)
     * - **'q'**: int64_t (signed 64-bit integer)
     * 
     * @warning **FORMAT STABILITY**: Once a message format is published, it must
     *          remain stable to maintain compatibility with existing analysis tools.
     *          New fields may only be added at the end of existing structures.
     * 
     * @note This method performs data copying and string manipulation. It should
     *       not be called frequently during high-rate logging operations.
     */
    void Fill_Format(const struct LogStructure *structure, struct log_Format &pkt);

    /**
     * @brief Fill a log format units message with unit definition data
     * 
     * @param[in] s Pointer to LogStructure definition containing unit information
     * @param[out] pkt Reference to log_Format_Units packet to be populated
     * 
     * @details This method generates a units definition packet that provides SI unit
     *          information and scaling factors for message fields. The units packet
     *          enables analysis tools to display data with proper units and apply
     *          appropriate scaling for numeric values.
     * 
     * @section units_system Units and Multipliers System
     * 
     * The units system provides:
     * - **SI Base Units**: Standard International System units (meters, seconds, etc.)
     * - **Derived Units**: Composite units (m/s, rad/s, etc.)
     * - **Scaling Factors**: Multipliers for fixed-point arithmetic
     * - **Unit Symbols**: Standard symbols for display (m, s, °, etc.)
     * 
     * @section common_units Common Unit Definitions
     * 
     * Frequently used units include:
     * - **Distance**: 'm' (meters), 'km' (kilometers)
     * - **Time**: 's' (seconds), 'ms' (milliseconds), 'us' (microseconds)
     * - **Angles**: 'rad' (radians), 'deg' (degrees), 'cdeg' (centidegrees)
     * - **Velocity**: 'm/s' (meters per second), 'km/h' (kilometers per hour)
     * - **Angular Rate**: 'rad/s' (radians per second), 'deg/s' (degrees per second)
     * - **Acceleration**: 'm/s/s' (meters per second squared)
     * - **Electrical**: 'V' (volts), 'A' (amperes), 'W' (watts)
     * 
     * @warning Units information must be consistent with the actual data stored
     *          in log messages. Incorrect units can lead to misinterpretation of
     *          flight data and potentially unsafe analysis conclusions.
     * 
     * @note Not all message types require units information. Simple status messages
     *       or enumerated values may omit units definitions.
     */
    void Fill_Format_Units(const struct LogStructure *s, struct log_Format_Units &pkt);

    /** @} */ // end of format_handling group

    /**
     * @defgroup platform_specific Platform-Specific and Optional Backend Methods
     * @brief Platform-specific optimizations and optional backend functionality
     * 
     * @details These methods provide platform-specific optimizations and optional
     *          functionality that may not be available on all backends or hardware
     *          platforms. Implementations should provide safe no-op defaults where
     *          the functionality is not supported.
     * @{
     */

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX
    /**
     * @brief Force immediate flush of all buffered log data to storage
     * 
     * @details This virtual method forces immediate synchronization of all buffered
     *          log data to persistent storage. It is primarily supported on SITL
     *          (Software In The Loop) and Linux platforms where filesystem flush
     *          operations are available and beneficial for testing and debugging.
     * 
     * @section flush_behavior Platform-Specific Flush Behavior
     * 
     * - **Linux/SITL**: Calls filesystem sync operations (fsync, fdatasync)
     * - **Embedded Platforms**: No-op (not supported due to performance constraints)
     * - **Flash Storage**: May trigger immediate flash write cycles
     * - **RAM Backends**: No effect (data already in fastest storage)
     * 
     * @section use_cases Flush Use Cases
     * 
     * This method is primarily used for:
     * - **Testing**: Ensuring data persistence before test validation
     * - **Debugging**: Guaranteeing log data availability for analysis
     * - **System Shutdown**: Explicit data preservation before power-off
     * - **Critical Events**: Forcing immediate storage of emergency data
     * 
     * @warning **PERFORMANCE IMPACT**: This method may block for significant time
     *          (milliseconds to seconds) while storage operations complete. It should
     *          never be called from time-critical code paths during flight operations.
     * 
     * @note The flush operation may have no effect on platforms without filesystem
     *       support or where immediate persistence is not feasible.
     */
    virtual void flush(void) { }
#endif

    /**
     * @brief Handle remote log block status messages from MAVLink clients
     * 
     * @param[in] link Reference to the GCS MAVLink connection
     * @param[in] msg MAVLink message containing log block status information
     * 
     * @details This virtual method handles log block status messages from MAVLink
     *          clients, primarily used by the MAVLink logging backend to manage
     *          real-time log streaming. The default implementation provides a no-op
     *          for backends that don't support MAVLink log streaming.
     * 
     * @section mavlink_streaming MAVLink Log Streaming Protocol
     * 
     * The MAVLink logging protocol supports:
     * - **Real-time Streaming**: Live log data transmission to ground stations
     * - **Block Acknowledgment**: Confirmation of received log blocks
     * - **Flow Control**: Adaptive rate control based on link capacity
     * - **Retry Management**: Retransmission of lost or corrupted blocks
     * 
     * @section message_handling Status Message Handling
     * 
     * Status messages may contain:
     * - **Block Acknowledgments**: Confirmation of successfully received blocks
     * - **Missing Block Requests**: Requests for retransmission of lost data
     * - **Flow Control Signals**: Rate adjustment requests from clients
     * - **Session Management**: Stream start/stop control messages
     * 
     * @note Only MAVLink backends typically override this method. Other backend
     *       types can safely ignore these messages using the default no-op implementation.
     * 
     * @warning The message parameter contains raw MAVLink data that must be validated
     *          before processing to prevent security vulnerabilities or system instability.
     */
    virtual void remote_log_block_status_msg(const class GCS_MAVLINK &link,
                                             const mavlink_message_t &msg) { }

    /**
     * @brief Perform periodic maintenance and housekeeping tasks
     * 
     * @details This virtual method performs regular backend maintenance tasks that
     *          don't require precise timing. The method is called periodically by
     *          the logging system scheduler to handle background operations, status
     *          updates, and resource management tasks.
     * 
     * @section maintenance_tasks Common Maintenance Tasks
     * 
     * Typical periodic tasks include:
     * - **Buffer Management**: Cleanup of old buffers and memory optimization
     * - **Status Updates**: Internal state synchronization and health checks
     * - **Performance Monitoring**: Collection of throughput and error statistics
     * - **Resource Cleanup**: Garbage collection and resource optimization
     * - **Hardware Health**: Storage media health monitoring and error detection
     * 
     * @section timing_requirements Timing and Performance
     * 
     * This method is called at regular intervals (typically 1-10Hz) and should:
     * - Execute quickly (typically <1ms) to avoid impacting logging performance
     * - Avoid blocking operations that could affect real-time logging
     * - Distribute expensive operations across multiple calls if necessary
     * - Handle errors gracefully without crashing or hanging
     * 
     * @section backend_customization Backend-Specific Customization
     * 
     * - **File Backend**: Log rotation, disk space monitoring, file cleanup
     * - **DataFlash Backend**: Flash wear leveling, bad block detection
     * - **MAVLink Backend**: Connection status updates, flow control adjustment
     * - **Block Backend**: Memory usage optimization, circular buffer management
     * 
     * @note The default implementation provides common maintenance functionality
     *       including statistics collection and buffer management. Backend-specific
     *       implementations should call the base class method for shared functionality.
     * 
     * @warning This method may be called from interrupt context on some systems.
     *          Implementations must be interrupt-safe and avoid operations that
     *          could cause priority inversion or system instability.
     */
   virtual void periodic_tasks();

    /** @} */ // end of platform_specific group

    /**
     * @defgroup metadata_access Log Structure and Metadata Access
     * @brief Access methods for log message definitions and metadata
     * 
     * @details These methods provide access to the logging system's metadata including
     *          message structure definitions, unit information, and scaling multipliers.
     *          This metadata is essential for log parsing, analysis, and ground control
     *          station integration.
     * @{
     */

    /**
     * @brief Get the total number of defined log message types
     * 
     * @return Number of log message types registered with the system
     * 
     * @details Returns the count of LogStructure definitions available in the system.
     *          This count includes all message types registered by vehicle-specific
     *          code, subsystem libraries, and core logging infrastructure. The count
     *          is used to iterate through all available message definitions.
     * 
     * @note The message count is determined at compile time and remains constant
     *       during system operation. It includes both active and inactive message types.
     */
    uint8_t num_types() const;

    /**
     * @brief Get a specific log message structure definition
     * 
     * @param[in] structure Index of the desired structure definition (0-based)
     * @return Pointer to LogStructure definition, or nullptr if index invalid
     * 
     * @details Retrieves a specific LogStructure definition by index. The LogStructure
     *          contains comprehensive metadata about a message type including field
     *          names, data types, message size, and formatting information required
     *          for binary log parsing.
     * 
     * @section structure_contents LogStructure Contents
     * 
     * Each LogStructure contains:
     * - **Message ID**: Unique identifier for the message type
     * - **Message Length**: Total size of the message in bytes
     * - **Message Name**: Human-readable name for the message
     * - **Field Format**: Data type specification string
     * - **Field Labels**: Comma-separated field names
     * - **Units**: SI unit specifications for numeric fields
     * - **Multipliers**: Scaling factors for fixed-point arithmetic
     * 
     * @warning The structure index must be within bounds (0 to num_types()-1).
     *          Invalid indices may return nullptr or undefined data.
     * 
     * @note The returned pointer references static data and remains valid for
     *       the system lifetime. No memory management is required.
     */
    const struct LogStructure *structure(uint8_t structure) const;

    /**
     * @brief Get the total number of defined unit types
     * 
     * @return Number of unit definitions available in the system
     * 
     * @details Returns the count of UnitStructure definitions that provide SI unit
     *          information for log message fields. Units enable proper data interpretation
     *          and display in analysis tools with appropriate scaling and symbols.
     * 
     * @note Unit definitions are shared across all message types and provide a
     *       centralized registry of measurement units used throughout the system.
     */
    uint8_t num_units() const;

    /**
     * @brief Get a specific unit definition structure
     * 
     * @param[in] unit Index of the desired unit definition (0-based)
     * @return Pointer to UnitStructure definition, or nullptr if index invalid
     * 
     * @details Retrieves a specific UnitStructure definition containing SI unit
     *          information, symbols, and scaling factors. This information enables
     *          analysis tools to display data with proper units and apply appropriate
     *          scaling for human-readable values.
     * 
     * @section unit_information Unit Structure Information
     * 
     * Each UnitStructure provides:
     * - **Unit Symbol**: Standard symbol for display (m, s, °, etc.)
     * - **Unit Name**: Full descriptive name of the unit
     * - **SI Base**: Relationship to SI base units
     * - **Scaling Factor**: Conversion factor to standard units
     * 
     * @warning The unit index must be within bounds (0 to num_units()-1).
     *          Invalid indices may return nullptr or undefined data.
     */
    const struct UnitStructure *unit(uint8_t unit) const;

    /**
     * @brief Get the total number of defined scaling multipliers
     * 
     * @return Number of multiplier definitions available in the system
     * 
     * @details Returns the count of MultiplierStructure definitions that provide
     *          scaling factors for numeric data. Multipliers enable efficient
     *          fixed-point arithmetic and appropriate precision for different
     *          types of numeric data in log messages.
     * 
     * @note Multipliers are used to maintain precision in integer representations
     *       of floating-point data, reducing storage requirements while preserving
     *       necessary accuracy for analysis.
     */
    uint8_t num_multipliers() const;

    /**
     * @brief Get a specific scaling multiplier definition
     * 
     * @param[in] multiplier Index of the desired multiplier definition (0-based)
     * @return Pointer to MultiplierStructure definition, or nullptr if index invalid
     * 
     * @details Retrieves a specific MultiplierStructure definition containing scaling
     *          factor information. Multipliers define how integer values in log messages
     *          should be scaled to obtain the actual floating-point values for analysis.
     * 
     * @section multiplier_usage Multiplier Usage Examples
     * 
     * Common multiplier applications:
     * - **1e-2**: Centidegrees to degrees conversion (0.01)
     * - **1e-3**: Millimeters to meters conversion (0.001)
     * - **1e-6**: Microseconds to seconds conversion (0.000001)
     * - **1e2**: Percent scaling for efficiency values (100)
     * 
     * @warning The multiplier index must be within bounds (0 to num_multipliers()-1).
     *          Invalid indices may return nullptr or undefined data.
     * 
     * @note Multipliers enable space-efficient storage of high-precision data
     *       while maintaining compatibility with integer-based embedded systems.
     */
    const struct MultiplierStructure *multiplier(uint8_t multiplier) const;

    /** @} */ // end of metadata_access group

    /**
     * @defgroup mission_logging Mission and Navigation Data Logging
     * @brief Methods for logging mission plans, rally points, and geofence data
     * 
     * @details These methods provide comprehensive logging of mission planning data
     *          including waypoints, rally points, and geofence boundaries. This data
     *          is essential for flight plan analysis, mission replay, and safety
     *          system verification.
     * @{
     */

    /**
     * @brief Write the complete mission plan to the log
     * 
     * @return true if mission was successfully logged
     * 
     * @details Logs the entire current mission plan including all waypoints, mission
     *          commands, and navigation parameters. This provides a complete record
     *          of the planned flight path for analysis and mission replay. The method
     *          iterates through all mission items and logs them with appropriate
     *          sequencing information.
     * 
     * @section mission_content Mission Content Logged
     * 
     * The complete mission log includes:
     * - **Waypoints**: All navigation waypoints with coordinates and parameters
     * - **Mission Commands**: DO commands, conditional logic, and special operations
     * - **Parameter Values**: Speed settings, acceptance radii, and timing constraints
     * - **Sequence Information**: Command ordering and jump/loop structures
     * 
     * @warning This method may generate significant log data (hundreds of bytes to
     *          kilobytes depending on mission complexity). It should be called
     *          during mission initialization rather than during active flight.
     * 
     * @note The mission is logged as it exists at call time. Mission changes
     *       during flight will not be reflected unless this method is called again.
     */
    bool Write_EntireMission();

    /**
     * @brief Write a single rally point to the log
     * 
     * @param[in] total Total number of rally points in the set
     * @param[in] sequence Sequence number of this rally point (0-based)
     * @param[in] rally_point Reference to the rally point location and parameters
     * @return true if rally point was successfully logged
     * 
     * @details Logs a single rally point with its position, altitude, and operational
     *          parameters. Rally points provide alternative landing sites for emergency
     *          return-to-launch operations and are critical for flight safety analysis.
     * 
     * @section rally_data Rally Point Data
     * 
     * Each rally point log includes:
     * - **Position**: Latitude, longitude coordinates
     * - **Altitude**: Rally point altitude above mean sea level
     * - **Approach Parameters**: Minimum altitude, landing approach information
     * - **Sequence Information**: Position within the rally point set
     * 
     * @warning Rally point coordinates and altitudes are critical for safety analysis.
     *          Ensure coordinate system consistency (WGS84) and proper altitude references.
     * 
     * @note Rally points are typically logged as a complete set during mission
     *       initialization. Individual rally point changes may require complete
     *       set re-logging for consistency.
     */
    bool Write_RallyPoint(uint8_t total,
                          uint8_t sequence,
                          const class RallyLocation &rally_point);

    /**
     * @brief Write all configured rally points to the log
     * 
     * @return true if all rally points were successfully logged
     * 
     * @details Logs the complete set of configured rally points for emergency
     *          landing site analysis. This method iterates through all rally points
     *          and logs them with proper sequencing using Write_RallyPoint().
     * 
     * @note This method provides a convenient way to log all rally points without
     *       requiring manual iteration and sequencing by the caller.
     */
    bool Write_Rally();

#if HAL_LOGGER_FENCE_ENABLED
    /**
     * @brief Write a single geofence boundary point to the log
     * 
     * @param[in] total Total number of fence points in the boundary
     * @param[in] sequence Sequence number of this fence point (0-based)
     * @param[in] fence_point Reference to the fence boundary point
     * @return true if fence point was successfully logged
     * 
     * @details Logs a single geofence boundary point that defines spatial constraints
     *          for vehicle operations. Geofence logs are essential for understanding
     *          boundary violations, containment system behavior, and safety analysis.
     * 
     * @section fence_types Geofence Boundary Types
     * 
     * Fence points may define:
     * - **Inclusion Boundaries**: Areas where vehicle operation is permitted
     * - **Exclusion Boundaries**: Areas where vehicle operation is prohibited
     * - **Altitude Constraints**: Maximum and minimum altitude limits
     * - **Complex Polygons**: Multi-point boundaries with inclusion/exclusion logic
     * 
     * @warning Geofence boundary definitions are critical for safety system analysis.
     *          Incorrect or incomplete fence logging can prevent proper analysis of
     *          boundary violations and containment system effectiveness.
     * 
     * @note Fence points must be logged in the correct sequence to properly define
     *       polygon boundaries. The sequence parameter ensures proper reconstruction
     *       of complex boundary shapes during analysis.
     */
    bool Write_FencePoint(uint8_t total, uint8_t sequence, const class AC_PolyFenceItem &fence_point);

    /**
     * @brief Write all configured geofence boundaries to the log
     * 
     * @return true if all fence boundaries were successfully logged
     * 
     * @details Logs the complete geofence configuration including all boundary points,
     *          altitude limits, and containment parameters. This provides a complete
     *          record of spatial constraints for safety analysis and boundary violation
     *          investigation.
     * 
     * @note This method is only available when geofence logging is enabled at compile
     *       time through the HAL_LOGGER_FENCE_ENABLED configuration option.
     */
    bool Write_Fence();
#endif

    /** @} */ // end of mission_logging group
    /**
     * @defgroup message_writing Message Writing and Format Management
     * @brief Core message writing methods for log data output
     * 
     * @details These methods provide the primary interface for writing structured
     *          log messages, format definitions, and system information to the log.
     *          They handle message formatting, validation, and ensure proper log structure.
     * @{
     */

    /**
     * @brief Write a format definition message to the log
     * 
     * @param[in] structure Pointer to LogStructure containing message format definition
     * @return true if format message was successfully written
     * 
     * @details Writes a format definition message (FMT) that describes the structure
     *          of a specific log message type. Format messages must be written before
     *          any data messages of that type to enable proper log parsing. The format
     *          defines field names, data types, and structure information.
     * 
     * @section format_importance Format Message Importance
     * 
     * Format messages are essential because they:
     * - **Enable Parsing**: Provide structure information for binary log parsing
     * - **Define Fields**: Specify field names and data types for analysis tools
     * - **Ensure Compatibility**: Maintain log format consistency across versions
     * - **Support Metadata**: Include units and scaling information for numeric fields
     * 
     * @warning Format messages should be written once per log session before any
     *          data messages of the corresponding type. Multiple format messages
     *          for the same type may confuse analysis tools.
     * 
     * @note The backend automatically tracks which formats have been emitted to
     *       prevent duplicate format messages within a single log session.
     */
    bool Write_Format(const struct LogStructure *structure);

    /**
     * @brief Check if a format message has been emitted for a message type
     * 
     * @param[in] a_type LogMessages enumeration value for the message type
     * @return true if format has been emitted, false otherwise
     * 
     * @details Checks whether a format definition message has already been written
     *          for the specified message type. This prevents duplicate format messages
     *          and ensures efficient log structure while maintaining compatibility.
     * 
     * @note This method uses an internal bitmask to track emitted formats efficiently.
     *       The tracking is reset when a new log session begins.
     */
    bool have_emitted_format_for_type(LogMessages a_type) const {
        return _formats_written.get(uint8_t(a_type));
    }

    /**
     * @brief Write a text message to the log
     * 
     * @param[in] message Null-terminated string containing the message text
     * @return true if message was successfully written
     * 
     * @details Writes a human-readable text message (MSG) to the log for debugging,
     *          status reporting, or operational annotations. Text messages provide
     *          context and explanatory information that aids in log analysis and
     *          troubleshooting.
     * 
     * @section message_uses Text Message Applications
     * 
     * Text messages are commonly used for:
     * - **Status Reports**: System state changes and operational milestones
     * - **Error Messages**: Fault conditions and diagnostic information
     * - **Debug Information**: Development and troubleshooting data
     * - **Operational Notes**: Flight phase transitions and pilot actions
     * 
     * @warning Message strings should be concise and informative. Excessive text
     *          logging can consume significant log space and impact performance.
     * 
     * @note The message string is copied into the log structure and does not need
     *       to remain valid after the method returns.
     */
    bool Write_Message(const char *message);

    /**
     * @brief Write a formatted text message to the log
     * 
     * @param[in] fmt Printf-style format string
     * @param[in] ... Variable arguments for format string substitution
     * @return true if formatted message was successfully written
     * 
     * @details Writes a formatted text message using printf-style formatting.
     *          This method provides convenient string formatting for dynamic
     *          message content with numeric values, timestamps, and variable data.
     * 
     * @section format_specifiers Supported Format Specifiers
     * 
     * Common format specifiers include:
     * - **%d, %i**: Signed decimal integers
     * - **%u**: Unsigned decimal integers
     * - **%x, %X**: Hexadecimal integers (lowercase/uppercase)
     * - **%f**: Floating-point numbers
     * - **%s**: Null-terminated strings
     * - **%c**: Single characters
     * 
     * @warning **BUFFER SAFETY**: This method uses internal buffer space for
     *          string formatting. Very long formatted strings may be truncated
     *          to prevent buffer overruns. Keep formatted messages concise.
     * 
     * @warning Format strings must be valid printf format strings. Invalid
     *          format strings may cause undefined behavior or system instability.
     * 
     * @note The formatting is performed using embedded-safe printf implementations
     *       that may have limitations compared to full-featured desktop versions.
     */
    bool Write_MessageF(const char *fmt, ...);

    /**
     * @brief Write a mission command to the log
     * 
     * @param[in] mission Reference to the mission object containing the command
     * @param[in] cmd Reference to the specific mission command to log
     * @param[in] id LogMessages identifier for the command type
     * @return true if mission command was successfully logged
     * 
     * @details Logs a specific mission command with all its parameters and metadata.
     *          Mission command logs provide detailed records of autonomous flight
     *          operations, waypoint navigation, and mission execution for analysis
     *          and mission replay capabilities.
     * 
     * @section command_data Mission Command Data
     * 
     * Logged command data includes:
     * - **Command ID**: MAVLink command identifier (MAV_CMD_*)
     * - **Parameters**: All command-specific parameters (p1-p7)
     * - **Coordinates**: Target latitude, longitude, altitude
     * - **Options**: Autocontinue, frame type, mission options
     * 
     * @warning Mission commands contain critical navigation data. Ensure all
     *          parameters are logged accurately to enable proper mission analysis
     *          and replay functionality.
     * 
     * @note The id parameter specifies which log message format to use for the
     *       command, allowing different command types to use optimized structures.
     */
    bool Write_Mission_Cmd(const AP_Mission &mission,
                           const AP_Mission::Mission_Command &cmd,
                           LogMessages id);

    /**
     * @brief Write a flight mode change to the log
     * 
     * @param[in] mode New flight mode number
     * @param[in] reason Reason code for the mode change
     * @return true if mode change was successfully logged
     * 
     * @details Logs flight mode transitions with the new mode and the reason for
     *          the change. Mode change logs are essential for understanding flight
     *          behavior, pilot actions, and automatic system responses during
     *          autonomous and manual operations.
     * 
     * @section mode_reasons Mode Change Reasons
     * 
     * Common mode change reasons include:
     * - **Pilot Input**: Manual mode switch by pilot
     * - **Mission**: Automatic mode change during mission execution
     * - **Failsafe**: Emergency mode change due to system failures
     * - **GCS Command**: Mode change commanded by ground control station
     * - **Scripting**: Mode change initiated by Lua scripting system
     * 
     * @warning Mode changes are critical flight events. Ensure all mode transitions
     *          are logged to provide complete operational history for analysis.
     * 
     * @note Mode numbers are vehicle-specific and may have different meanings
     *       for different vehicle types (Copter, Plane, Rover, etc.).
     */
    bool Write_Mode(uint8_t mode, const ModeReason reason);

    /**
     * @brief Write a parameter value to the log
     * 
     * @param[in] name Parameter name string
     * @param[in] value Current parameter value
     * @param[in] default_val Default value for the parameter
     * @return true if parameter was successfully logged
     * 
     * @details Logs a parameter value with its name, current value, and default value.
     *          Parameter logs provide essential configuration information for flight
     *          analysis and enable reproduction of specific vehicle configurations.
     * 
     * @section parameter_logging Parameter Logging Importance
     * 
     * Parameter logs enable:
     * - **Configuration Recording**: Complete vehicle setup documentation
     * - **Analysis Reproducibility**: Exact configuration for analysis tools
     * - **Troubleshooting**: Parameter-related issue identification
     * - **Tuning History**: Parameter change tracking over time
     * 
     * @warning Parameter names should match exactly with the parameter system
     *          naming conventions to ensure compatibility with analysis tools.
     * 
     * @note This overload is for simple parameter logging with string names.
     *       The AP_Param overload below provides more comprehensive metadata.
     */
    bool Write_Parameter(const char *name, float value, float default_val);

    /**
     * @brief Write a parameter value with full AP_Param metadata
     * 
     * @param[in] ap Pointer to the AP_Param object
     * @param[in] token Parameter token for identification
     * @param[in] type Parameter variable type
     * @param[in] default_val Default value for the parameter
     * @return true if parameter was successfully logged
     * 
     * @details Logs a parameter using the complete AP_Param system metadata including
     *          parameter tokens, type information, and hierarchical naming. This
     *          overload provides more comprehensive parameter information than the
     *          simple string-based version.
     * 
     * @section param_metadata AP_Param Metadata
     * 
     * The full parameter log includes:
     * - **Parameter Token**: Unique identifier within the parameter system
     * - **Type Information**: Data type and size information
     * - **Hierarchical Name**: Full parameter path including group names
     * - **Default Value**: Factory default for comparison
     * 
     * @warning The AP_Param pointer must be valid and the token must correspond
     *          to the parameter object. Invalid pointers or tokens may cause
     *          system instability or incorrect parameter logging.
     * 
     * @note This method integrates with the AP_Param system's hierarchical
     *       parameter organization and provides the most complete parameter logging.
     */
    bool Write_Parameter(const AP_Param *ap,
                             const AP_Param::ParamToken &token,
                             enum ap_var_type type,
                             float default_val);

    /**
     * @brief Write system version information to the log
     * 
     * @return true if version information was successfully logged
     * 
     * @details Logs comprehensive system version information including firmware
     *          version, hardware platform, build information, and configuration
     *          details. Version logs are essential for analysis tool compatibility
     *          and troubleshooting support.
     * 
     * @section version_data System Version Data
     * 
     * Version logs typically include:
     * - **Firmware Version**: ArduPilot version string and build hash
     * - **Hardware Platform**: Flight controller type and hardware revision
     * - **Build Information**: Compilation date, compiler version, build flags
     * - **Feature Configuration**: Enabled/disabled features and capabilities
     * 
     * @warning Version information should be logged early in each log session
     *          to ensure analysis tools have necessary compatibility information.
     * 
     * @note Version logs help identify firmware-specific behaviors and ensure
     *       analysis tools use appropriate parsing logic for the log format.
     */
    bool Write_VER();

    /** @} */ // end of message_writing group

    /**
     * @defgroup status_monitoring Backend Status and Monitoring
     * @brief Status monitoring and diagnostic methods for backend health
     * 
     * @details These methods provide comprehensive status monitoring and diagnostic
     *          information for logging backend health, performance, and error conditions.
     *          They enable system monitoring and troubleshooting of logging operations.
     * @{
     */

    /**
     * @brief Get the number of log messages dropped due to buffer overflow
     * 
     * @return Total count of dropped messages since backend initialization
     * 
     * @details Returns the cumulative count of log messages that could not be
     *          written due to buffer overflow, storage errors, or other backend
     *          limitations. This metric is essential for monitoring logging system
     *          performance and detecting data loss conditions.
     * 
     * @section drop_causes Common Causes of Message Drops
     * 
     * Messages may be dropped due to:
     * - **Buffer Overflow**: Write buffers full during high-rate logging
     * - **Storage Errors**: Hardware failures or storage media problems
     * - **Bandwidth Limits**: Communication channel capacity exceeded
     * - **Resource Exhaustion**: Memory or processing limits reached
     * 
     * @warning Dropped messages indicate potential data loss that may affect
     *          flight analysis and troubleshooting. Monitor this value to ensure
     *          logging system health and adjust logging rates if necessary.
     * 
     * @note The drop count continues to accumulate throughout the backend's
     *       lifetime and is not reset between log sessions.
     */
    uint32_t num_dropped(void) const {
        return _dropped;
    }

    /** @} */ // end of status_monitoring group

    /**
     * @defgroup format_emission Format Emission and Message Writing Support
     * @brief Low-level format emission and message writing infrastructure
     * 
     * @details These methods provide the core infrastructure for format message
     *          emission and structured message writing. They ensure proper log
     *          format consistency and handle the low-level details of message
     *          construction and validation.
     * @{
     */

    /**
     * @brief Emit a format definition message if not already written
     * 
     * @param[in] msg_type Message type identifier for format emission
     * @return true if format message has been written (now or previously)
     * 
     * @details Ensures that a format definition message (FMT) has been written
     *          for the specified message type. If the format has not been emitted
     *          yet, it writes the format message. If already emitted, it simply
     *          returns true indicating the format is available.
     * 
     * @section format_emission Format Emission Strategy
     * 
     * The format emission system ensures:
     * - **One-time Emission**: Each format is written only once per log session
     * - **Lazy Loading**: Formats are emitted when first needed
     * - **Dependency Tracking**: Tracks which formats have been written
     * - **Error Handling**: Handles format writing failures gracefully
     * 
     * @warning This method should be called before writing any data message of
     *          the specified type to ensure proper log structure and parsing.
     * 
     * @note The method is safe to call multiple times for the same message type.
     *       Subsequent calls will return immediately without duplicating formats.
     */
    bool Write_Emit_FMT(uint8_t msg_type);

    /**
     * @brief Safely emit a format message with error handling
     * 
     * @param[in] msg_type Message type identifier for format emission
     * 
     * @details Attempts to emit a format definition message with comprehensive
     *          error handling. Unlike Write_Emit_FMT(), this method does not
     *          return a status value but handles errors internally to prevent
     *          disruption of logging operations.
     * 
     * @section safe_emission Safe Emission Characteristics
     * 
     * This method provides:
     * - **Error Tolerance**: Continues operation even if format emission fails
     * - **Silent Handling**: Does not propagate format writing errors
     * - **Logging Continuity**: Ensures data logging continues despite format issues
     * - **Defensive Programming**: Protects against format system failures
     * 
     * @note This method is typically used in high-rate logging paths where
     *       format emission errors should not interrupt data recording.
     * 
     * @warning While this method handles errors gracefully, format emission
     *          failures may result in unparseable log data for analysis tools.
     */
    void Safe_Write_Emit_FMT(uint8_t msg_type);

    /**
     * @brief Write a structured log message with variable arguments
     * 
     * @param[in] msg_type Message type identifier from LogMessages enumeration
     * @param[in] arg_list Variable argument list containing message field values
     * @param[in] is_critical true if message has critical priority
     * @param[in] is_streaming true if message is part of a streaming data sequence
     * @return true if message was successfully written or queued
     * 
     * @details This is the core message writing method that handles structured
     *          binary log messages with type safety, format validation, and
     *          priority handling. It automatically manages format emission,
     *          message construction, and backend-specific writing operations.
     * 
     * @section message_processing Message Processing Pipeline
     * 
     * The method performs these operations:
     * 1. **Format Emission**: Ensures format definition is written
     * 2. **Message Construction**: Builds binary message from arguments
     * 3. **Priority Handling**: Applies critical/normal priority rules
     * 4. **Rate Limiting**: Applies configured rate limits if applicable
     * 5. **Backend Writing**: Calls backend-specific write operations
     * 
     * @section argument_handling Variable Argument Handling
     * 
     * The arg_list must contain values matching the message format exactly:
     * - **Argument Count**: Must match format definition field count
     * - **Argument Types**: Must match format data type specifications
     * - **Argument Order**: Must follow format field ordering exactly
     * 
     * @warning **TYPE SAFETY**: The variable argument list must exactly match
     *          the message format definition. Type mismatches can cause memory
     *          corruption, invalid log data, or system crashes.
     * 
     * @warning **CRITICAL PRIORITY**: Use is_critical=true only for genuinely
     *          safety-critical data. Overuse of critical priority can overwhelm
     *          the priority system and degrade overall logging performance.
     * 
     * @note This method is typically called through higher-level wrapper functions
     *       that provide type safety and convenient parameter handling.
     */
    bool Write(uint8_t msg_type, va_list arg_list, bool is_critical=false, bool is_streaming=false);

    /** @} */ // end of format_emission group

    /**
     * @defgroup system_status System Status and State Management
     * @brief System status reporting and operational state management
     * 
     * @details These methods provide system status information for MAVLink
     *          reporting, EKF coordination, and vehicle state management.
     *          They enable integration with ArduPilot's broader system architecture.
     * @{
     */

    /**
     * @brief Check if logging is enabled for this backend
     * 
     * @return true if logging is enabled and should be active
     * 
     * @details This virtual method reports whether logging should be active based
     *          on system configuration, user preferences, and operational conditions.
     *          The default implementation checks system-wide logging enable status,
     *          but backends may override this for specialized enable logic.
     * 
     * @section enable_logic Logging Enable Logic
     * 
     * Logging may be disabled due to:
     * - **User Configuration**: Logging disabled via parameters
     * - **Storage Unavailable**: No storage media available for logging
     * - **Resource Limits**: Insufficient memory or processing capacity
     * - **Operational Mode**: Certain flight modes may disable logging
     * 
     * @note This method reports configuration state, not operational state.
     *       Use logging_started() to check if logging is actually active.
     */
    virtual bool logging_enabled() const;

    /**
     * @brief Check if logging operations have failed
     * 
     * @return true if backend has encountered fatal errors
     * 
     * @details This pure virtual method reports whether the backend has encountered
     *          fatal errors that prevent normal logging operations. Failed backends
     *          should not accept new log data and may require reinitialization.
     * 
     * @section failure_conditions Backend Failure Conditions
     * 
     * Common failure conditions include:
     * - **Storage Hardware Failure**: SD card errors, flash corruption
     * - **Communication Errors**: MAVLink connection loss, serial errors
     * - **Resource Exhaustion**: Out of memory, buffer allocation failures
     * - **Format Errors**: Invalid log structures, corruption detection
     * 
     * @warning Failed backends may lose log data and should be monitored
     *          for recovery or replacement with alternative logging methods.
     * 
     * @note Backend failure does not necessarily prevent other backends from
     *       operating normally. The logging system supports multiple backends
     *       for redundancy and fault tolerance.
     */
    virtual bool logging_failed() const = 0;

    /**
     * @brief Check if EKF startup should be allowed based on logging readiness
     * 
     * @return true if EKF can be started safely with current logging status
     * 
     * @details Determines whether the Extended Kalman Filter should be allowed
     *          to start based on logging system readiness. EKF data is critical
     *          for flight analysis, so EKF startup may be delayed until logging
     *          is confirmed operational.
     * 
     * @section ekf_coordination EKF-Logging Coordination
     * 
     * This coordination ensures:
     * - **Data Availability**: EKF data will be logged for analysis
     * - **Startup Synchronization**: Logging ready before EKF generates data
     * - **Flight Safety**: Critical navigation data is preserved
     * - **Analysis Completeness**: Full EKF state history available
     * 
     * @warning Delaying EKF startup affects navigation accuracy and vehicle
     *          readiness. Balance logging requirements with operational needs.
     * 
     * @note This method may return true even if some backends have failed,
     *       as long as sufficient logging capability remains available.
     */
    bool allow_start_ekf() const;

    /**
     * @brief Handle vehicle disarm event for backend cleanup
     * 
     * @details This virtual method is called when the vehicle transitions from
     *          armed to disarmed state, allowing backends to perform disarm-specific
     *          cleanup, log finalization, or resource optimization. The default
     *          implementation provides common disarm handling that may be extended
     *          by specific backends.
     * 
     * @section disarm_operations Disarm Operations
     * 
     * Common disarm operations include:
     * - **Log Finalization**: Flush remaining data, finalize log files
     * - **Resource Optimization**: Reduce buffer usage, lower update rates
     * - **State Reset**: Clear flight-specific counters and state variables
     * - **Maintenance Tasks**: Perform housekeeping operations safely
     * 
     * @note Disarm operations should complete quickly to avoid delaying
     *       the disarm sequence. Expensive operations should be deferred
     *       to background tasks or periodic maintenance.
     * 
     * @warning Ensure all critical flight data is preserved before performing
     *          any cleanup operations that might affect data integrity.
     */
    virtual void vehicle_was_disarmed();

    /** @} */ // end of system_status group

    /**
     * @defgroup metadata_writing Metadata and Format Units Writing
     * @brief Methods for writing log metadata, units, and multiplier information
     * 
     * @details These methods handle the writing of metadata information that
     *          complements message format definitions with units, scaling factors,
     *          and other analysis-critical information.
     * @{
     */

    /**
     * @brief Write a unit definition to the log
     * 
     * @param[in] s Pointer to UnitStructure containing unit definition
     * @return true if unit definition was successfully written
     * 
     * @details Writes a unit definition message that provides SI unit information
     *          for log message fields. Unit definitions enable analysis tools to
     *          display data with proper units and scaling.
     * 
     * @note Unit definitions are typically written during log initialization
     *       before any data messages that reference the units.
     */
    bool Write_Unit(const struct UnitStructure *s);

    /**
     * @brief Write a scaling multiplier definition to the log
     * 
     * @param[in] s Pointer to MultiplierStructure containing multiplier definition
     * @return true if multiplier definition was successfully written
     * 
     * @details Writes a multiplier definition message that provides scaling
     *          factor information for numeric fields. Multipliers enable
     *          accurate conversion from stored integer values to actual
     *          floating-point values during analysis.
     * 
     * @note Multiplier definitions are typically written during log initialization
     *       before any data messages that use the scaling factors.
     */
    bool Write_Multiplier(const struct MultiplierStructure *s);

    /**
     * @brief Write format units message for a log structure
     * 
     * @param[in] structure Pointer to LogStructure containing unit information
     * @return true if format units message was successfully written
     * 
     * @details Writes a format units message (FMTU) that associates unit and
     *          multiplier information with a specific message format. This
     *          provides the complete metadata needed for proper data interpretation.
     * 
     * @warning The structure pointer must contain valid unit and multiplier
     *          references that correspond to previously written unit and
     *          multiplier definitions.
     */
    bool Write_Format_Units(const struct LogStructure *structure);

    /** @} */ // end of metadata_writing group

    /**
     * @brief I/O timer callback for time-critical backend operations
     * 
     * @details This virtual method is called at high frequency from the I/O timer
     *          interrupt to handle time-critical backend operations that require
     *          precise timing. The default implementation provides a no-op for
     *          backends that don't require timer processing.
     * 
     * @section timer_operations Timer Operation Uses
     * 
     * Timer callbacks may be used for:
     * - **Buffer Management**: High-frequency buffer flushing
     * - **Hardware Servicing**: Flash memory or communication hardware servicing
     * - **Precise Timing**: Operations requiring microsecond-level timing
     * - **Interrupt Processing**: Deferred interrupt handling
     * 
     * @warning **INTERRUPT CONTEXT**: This method is called from interrupt context
     *          and must be interrupt-safe. Avoid blocking operations, memory
     *          allocation, or operations that could cause priority inversion.
     * 
     * @warning **EXECUTION TIME**: Keep execution time minimal (<10 microseconds)
     *          to avoid impacting real-time system performance.
     * 
     * @note Only backends requiring high-frequency timer processing should
     *       override this method. Most backends can use the default no-op implementation.
     */
    virtual void io_timer(void) {}

protected:
    /**
     * @defgroup protected_interface Protected Backend Interface
     * @brief Protected methods and data for backend implementation use
     * 
     * @details These protected members provide the implementation interface for
     *          concrete backend classes. They include periodic tasks, status checks,
     *          and internal state management that derived classes use to implement
     *          the public logging interface.
     * @{
     */

    /**
     * @brief Reference to the main AP_Logger frontend instance
     * 
     * @details Provides access to the frontend logger instance that coordinates
     *          multiple backends, manages global logging parameters, and provides
     *          system-wide logging services. Backends use this reference to
     *          access configuration parameters, vehicle state, and shared services.
     * 
     * @note This reference is set during backend construction and remains valid
     *       for the backend's lifetime. It provides the primary interface to
     *       the logging system's shared functionality.
     */
    AP_Logger &_front;

    /**
     * @defgroup periodic_maintenance Periodic Maintenance and Housekeeping
     * @brief Virtual methods for periodic backend maintenance tasks
     * 
     * @details These virtual methods provide structured periodic maintenance
     *          interfaces for backend implementations. They are called at
     *          different frequencies to handle various maintenance tasks.
     * @{
     */

    /**
     * @brief Perform 10Hz periodic maintenance tasks
     * 
     * @param[in] now Current system time in milliseconds
     * 
     * @details This virtual method is called approximately every 100ms to perform
     *          medium-frequency maintenance tasks. The default implementation
     *          provides common 10Hz maintenance operations, and backends may
     *          override this to add specialized maintenance tasks.
     * 
     * @section maintenance_10hz 10Hz Maintenance Tasks
     * 
     * Typical 10Hz tasks include:
     * - **Buffer Status Monitoring**: Check buffer utilization and health
     * - **Performance Statistics**: Update throughput and latency metrics
     * - **Hardware Health Checks**: Monitor storage media and interface status
     * - **Rate Limit Updates**: Adjust rate limiting based on system conditions
     * 
     * @warning Maintain execution time under 1ms to avoid impacting system
     *          performance. Defer expensive operations to lower-frequency tasks.
     * 
     * @note The 'now' parameter provides consistent timing information across
     *       all maintenance tasks and should be used for time-based decisions.
     */
    virtual void periodic_10Hz(const uint32_t now);

    /**
     * @brief Perform 1Hz periodic maintenance tasks
     * 
     * @details This virtual method is called approximately every second to perform
     *          low-frequency maintenance tasks. The default implementation provides
     *          common 1Hz maintenance operations including statistics logging
     *          and resource monitoring.
     * 
     * @section maintenance_1hz 1Hz Maintenance Tasks
     * 
     * Typical 1Hz tasks include:
     * - **Statistics Logging**: Write performance and health statistics
     * - **Resource Monitoring**: Check storage space and memory usage
     * - **Log Management**: Handle log rotation and cleanup operations
     * - **Health Reporting**: Update system health status and error conditions
     * 
     * @warning Even at 1Hz, maintain reasonable execution times (<10ms) to
     *          avoid impacting overall system responsiveness.
     * 
     * @note 1Hz tasks can perform more expensive operations than higher-frequency
     *       tasks but should still avoid blocking operations during active flight.
     */
    virtual void periodic_1Hz();

    /**
     * @brief Perform full-rate periodic maintenance tasks
     * 
     * @details This virtual method is called at the full scheduler rate (typically
     *          400Hz or faster) to perform high-frequency maintenance tasks that
     *          require precise timing or immediate response to changing conditions.
     * 
     * @section maintenance_fullrate Full-Rate Maintenance Tasks
     * 
     * Typical full-rate tasks include:
     * - **Buffer Management**: Immediate buffer flush when thresholds reached
     * - **Critical Data Handling**: Emergency data preservation operations
     * - **Real-time Status**: Update critical status flags and conditions
     * - **Hardware Servicing**: Service hardware requiring high-frequency attention
     * 
     * @warning **PERFORMANCE CRITICAL**: This method is called at high frequency
     *          and must execute in minimal time (<10 microseconds). Avoid any
     *          operations that could block or cause timing jitter.
     * 
     * @note Most backends should use the default no-op implementation unless
     *       they specifically require high-frequency maintenance operations.
     */
    virtual void periodic_fullrate();

    /** @} */ // end of periodic_maintenance group

    /**
     * @defgroup status_checks Protected Status and Validation Methods
     * @brief Internal status checking and validation methods for backend use
     * 
     * @details These methods provide internal status checking and validation
     *          functionality that backends use to make operational decisions
     *          and maintain consistent behavior across different conditions.
     * @{
     */

    /**
     * @brief Determine if a message should be logged based on system conditions
     * 
     * @param[in] is_critical true if the message has critical priority
     * @return true if the message should be logged
     * 
     * @details This method evaluates system conditions to determine whether a
     *          message should be logged. It considers factors like vehicle state,
     *          logging configuration, backend health, and priority settings to
     *          make logging decisions that balance data preservation with system
     *          performance.
     * 
     * @section logging_criteria Logging Decision Criteria
     * 
     * The method considers:
     * - **System State**: Vehicle armed/disarmed status affects logging rates
     * - **Backend Health**: Failed backends should not accept new data
     * - **Configuration**: User preferences and parameter settings
     * - **Priority**: Critical messages may bypass normal restrictions
     * - **Performance**: System load and resource availability
     * 
     * @warning Critical messages (is_critical=true) should generally be logged
     *          regardless of system conditions to preserve safety-critical data.
     * 
     * @note This method is used internally by backends to implement consistent
     *       logging policies across different operational scenarios.
     */
    bool ShouldLog(bool is_critical);

    /**
     * @brief Check if the backend is ready to accept write operations
     * 
     * @return true if writes should succeed under normal conditions
     * 
     * @details This pure virtual method must be implemented by concrete backends
     *          to report their readiness for write operations. It should check
     *          all conditions necessary for successful data writing including
     *          hardware status, buffer availability, and operational state.
     * 
     * @section write_readiness Write Readiness Conditions
     * 
     * Backends should verify:
     * - **Hardware Status**: Storage media accessible and functional
     * - **Buffer Availability**: Sufficient buffer space for new writes
     * - **Resource Status**: Memory, file handles, and other resources available
     * - **Error State**: No fatal errors that would prevent writing
     * 
     * @warning This method is called frequently and must execute quickly without
     *          performing expensive I/O operations. Cache status information
     *          and update it periodically rather than checking hardware directly.
     * 
     * @note The return value affects whether new log data is accepted or dropped.
     *       Conservative implementations should err on the side of rejecting
     *       writes to prevent data corruption or system instability.
     */
    virtual bool WritesOK() const = 0;

    /**
     * @brief Check if conditions are suitable for starting a new log
     * 
     * @return true if new log creation should proceed
     * 
     * @details This virtual method evaluates conditions for starting a new log
     *          session. The default implementation provides common checks, but
     *          backends may override this to add specialized requirements for
     *          log creation.
     * 
     * @section log_start_conditions Log Start Conditions
     * 
     * Common conditions checked include:
     * - **Storage Availability**: Sufficient space for new log files
     * - **System Readiness**: All required subsystems initialized
     * - **Configuration Validity**: Logging parameters properly configured
     * - **Resource Availability**: Buffers and handles available for allocation
     * 
     * @warning Starting a new log may involve significant resource allocation
     *          and storage operations. Ensure conditions are truly suitable
     *          before returning true to avoid partial initialization failures.
     * 
     * @note This method is typically called during arming or major operational
     *       state transitions when new log sessions are most appropriate.
     */
    virtual bool StartNewLogOK() const;

    /**
     * @brief Backend-specific implementation for arming preparation logging start
     * 
     * @details This virtual method is called by PrepForArming() to actually begin
     *          logging operations when the vehicle is being prepared for arming.
     *          The default implementation simply calls start_new_log(), but
     *          backends may override this for specialized arming behavior.
     * 
     * @section arming_start_customization Arming Start Customization
     * 
     * Backends may customize arming start to:
     * - **Configure Buffers**: Allocate or resize buffers for flight operations
     * - **Set Priority Modes**: Adjust message priorities for flight data
     * - **Initialize Resources**: Prepare hardware or communication channels
     * - **Log Flight Start**: Record arming event and configuration snapshot
     * 
     * @warning This method is called during the arming sequence and must complete
     *          quickly to avoid delaying flight operations. Expensive operations
     *          should be deferred or performed asynchronously.
     * 
     * @note The separation between PrepForArming() and this method allows the
     *       base class to perform common arming preparation while enabling
     *       backend-specific customization of the actual logging start process.
     */
    virtual void PrepForArming_start_logging(void) {
        start_new_log();
    }

    /** @} */ // end of status_checks group

    /** @} */ // end of protected_interface group

    /**
     * @defgroup internal_operations Internal Backend Operations
     * @brief Internal operation methods for backend implementation
     * 
     * @details These methods handle internal backend operations including
     *          startup message processing, log block management, and internal
     *          state management that concrete backends use for implementation.
     * @{
     */

    /**
     * @brief Write additional startup messages to the log
     * 
     * @details This virtual method allows backends to write additional startup
     *          messages beyond the standard message writer sequence. Backends
     *          may override this to add backend-specific initialization messages,
     *          status information, or configuration data to new logs.
     * 
     * @section startup_messages Startup Message Types
     * 
     * Additional startup messages may include:
     * - **Backend Configuration**: Backend-specific parameter settings
     * - **Hardware Status**: Storage media information and health status
     * - **Performance Settings**: Buffer sizes, rate limits, and optimization settings
     * - **Diagnostic Data**: Backend state information for troubleshooting
     * 
     * @note This method is called during log initialization after the primary
     *       startup message writer has completed its sequence.
     * 
     * @warning Keep startup message writing efficient to avoid delaying log
     *          initialization. Excessive startup messages can impact system
     *          startup time and consume unnecessary log space.
     */
    virtual void WriteMoreStartupMessages();

    /**
     * @brief Push queued log blocks to storage
     * 
     * @details This virtual method handles the transfer of queued log blocks
     *          from intermediate buffers to final storage. It manages the
     *          background writing process that moves data from fast buffers
     *          to slower persistent storage without blocking real-time operations.
     * 
     * @section block_processing Block Processing Strategy
     * 
     * Block pushing typically involves:
     * - **Queue Management**: Process blocks in priority order
     * - **Batch Operations**: Group blocks for efficient storage writes
     * - **Error Handling**: Manage storage errors and retry logic
     * - **Flow Control**: Balance throughput with system load
     * 
     * @warning This method may perform storage I/O operations and should be
     *          called from background tasks rather than time-critical paths.
     * 
     * @note The default implementation may provide common block pushing logic
     *       that backends can extend or override for specialized behavior.
     */
    virtual void push_log_blocks();

    /** @} */ // end of internal_operations group

    /**
     * @defgroup state_variables Protected State Variables
     * @brief Protected member variables for backend state management
     * 
     * @details These protected members maintain backend state information
     *          including message writers, counters, flags, and configuration
     *          data that concrete backends use for implementation.
     * @{
     */

    /**
     * @brief Startup message writer for log initialization
     * @details Pointer to the message writer responsible for writing initial
     *          log messages including format definitions, system information,
     *          and startup diagnostics. May be null for backends that don't
     *          support startup message sequences.
     */
    LoggerMessageWriter_DFLogStart *_startup_messagewriter;

    /**
     * @brief Flag indicating startup message writing is in progress
     * @details Set to true while startup messages are being written to prevent
     *          interference with normal logging operations and ensure proper
     *          message sequencing during log initialization.
     */
    bool _writing_startup_messages;

    /**
     * @brief Cached oldest log number for performance optimization
     * @details Caches the oldest available log number to avoid expensive
     *          storage scanning operations. Updated when logs are deleted
     *          or storage is reorganized.
     */
    uint16_t _cached_oldest_log;

    /**
     * @brief Count of messages dropped due to buffer overflow or errors
     * @details Accumulates the total number of messages that could not be
     *          written due to buffer overflow, storage errors, or other
     *          backend limitations. Used for performance monitoring and
     *          system health assessment.
     */
    uint32_t _dropped;

    /**
     * @brief Flag indicating log rotation is pending
     * @details Set to true when a log rotation should occur at the next
     *          logging stop event. Used to coordinate log rotation with
     *          operational state changes.
     */
    bool _rotate_pending;

    /** @} */ // end of state_variables group

    /**
     * @defgroup utility_methods Protected Utility Methods
     * @brief Internal utility methods for backend implementation support
     * 
     * @details These methods provide utility functions for log management,
     *          buffer allocation, statistics, and internal operations that
     *          concrete backends use for implementation.
     * @{
     */

    /**
     * @brief Reset variables when starting a new log session
     * 
     * @details This virtual method is called when a new log is being started
     *          to reset session-specific variables and prepare for new log
     *          operations. The default implementation resets common variables,
     *          and backends may override this to add specialized reset operations.
     * 
     * @section reset_operations Reset Operations
     * 
     * Common reset operations include:
     * - **Counter Reset**: Clear message counters and statistics
     * - **State Reset**: Initialize session-specific state variables
     * - **Buffer Reset**: Prepare buffers for new log session
     * - **Format Reset**: Clear format emission tracking
     * 
     * @warning Ensure all session-specific state is properly reset to prevent
     *          data contamination between different log sessions.
     * 
     * @note This method is typically called automatically during log initialization
     *       and should not be called directly by external code.
     */
    virtual void start_new_log_reset_variables();

    /**
     * @brief Convert log list entry to actual log number
     * 
     * @param[in] list_entry List index position (0-based)
     * @return Actual log number for the specified list entry
     * 
     * @details Converts between list-based indexing used by the log management
     *          interface and actual log numbers used for storage. This conversion
     *          handles gaps in log numbering due to log deletion or storage
     *          reorganization.
     * 
     * @section numbering_systems Log Numbering Systems
     * 
     * - **List Entry**: Sequential index from 0 to num_logs()-1
     * - **Log Number**: Actual log identifier that may have gaps
     * - **Storage Mapping**: Backend-specific storage identifiers
     * 
     * @warning The list_entry parameter must be within valid bounds
     *          (0 to get_num_logs()-1) to prevent undefined behavior.
     * 
     * @note This method enables consistent log access interfaces while
     *       supporting flexible storage numbering schemes.
     */
    uint16_t log_num_from_list_entry(const uint16_t list_entry);

    /**
     * @brief Calculate reserved buffer space for critical messages
     * 
     * @param[in] bufsize Total buffer size in bytes
     * @return Number of bytes reserved for critical messages
     * 
     * @details Calculates the amount of buffer space that should be reserved
     *          exclusively for critical priority messages. This ensures that
     *          critical safety data can always be logged even when buffers
     *          are full of normal priority messages.
     * 
     * @section reservation_strategy Critical Message Reservation Strategy
     * 
     * The reservation algorithm:
     * - **Default Reservation**: 1024 bytes for critical messages
     * - **Small Buffer Handling**: Use entire buffer if smaller than reservation
     * - **Proportional Scaling**: May scale with buffer size in future versions
     * - **Priority Enforcement**: Critical messages get exclusive access to reserved space
     * 
     * @warning **SAFETY CRITICAL**: Critical message reservation is essential
     *          for preserving safety-critical data during high-load conditions.
     *          Insufficient reservation can result in loss of critical safety
     *          information needed for accident investigation.
     * 
     * @note The current implementation uses a fixed 1KB reservation, but this
     *       may be enhanced to scale proportionally with buffer size in future versions.
     */
    uint32_t critical_message_reserved_space(uint32_t bufsize) const {
        // possibly make this a proportional to buffer size?
        uint32_t ret = 1024;
        if (ret > bufsize) {
            // in this case you will only get critical messages
            ret = bufsize;
        }
        return ret;
    };

    /**
     * @brief Calculate reserved buffer space for non-messagewriter messages
     * 
     * @param[in] bufsize Total buffer size in bytes
     * @return Number of bytes reserved for non-messagewriter messages
     * 
     * @details Calculates buffer space reserved for messages that don't come
     *          from the messagewriter system (direct message writes, emergency
     *          messages, etc.). This ensures that messagewriter operations
     *          don't completely consume all buffer space.
     * 
     * @section messagewriter_balance MessageWriter Balance
     * 
     * The reservation system:
     * - **Default Reservation**: 1024 bytes for non-messagewriter messages
     * - **Small Buffer Handling**: No reservation if buffer too small (allows messagewriters to function)
     * - **Corner Case Management**: Handles extreme memory constraints gracefully
     * - **Flow Control**: Prevents messagewriter monopolization of buffers
     * 
     * @warning In very small buffer configurations (<=1KB), this method returns 0
     *          to allow messagewriters to function. This creates a corner case where
     *          only messagewriter messages may be logged.
     * 
     * @note The messagewriter system is used for startup messages and scheduled
     *       message sequences that require guaranteed delivery to maintain log structure.
     */
    uint32_t non_messagewriter_message_reserved_space(uint32_t bufsize) const {
        // possibly make this a proportional to buffer size?
        uint32_t ret = 1024;
        if (ret >= bufsize) {
            // need to allow messages out from the messagewriters.  In
            // this case while you have a messagewriter you won't get
            // any other messages.  This should be a corner case!
            ret = 0;
        }
        return ret;
    };

    /**
     * @brief Backend-specific implementation of prioritized block writing
     * 
     * @param[in] pBuffer Pointer to data buffer containing log message
     * @param[in] size Size of data buffer in bytes
     * @param[in] is_critical true for critical priority, false for normal priority
     * @return true if data was successfully written or queued
     * 
     * @details This pure virtual method must be implemented by concrete backends
     *          to handle the actual writing of prioritized log blocks. It provides
     *          the low-level writing interface that handles backend-specific
     *          storage operations, buffering, and error handling.
     * 
     * @section backend_implementation Backend Implementation Requirements
     * 
     * Concrete implementations must:
     * - **Priority Handling**: Respect critical vs normal priority differences
     * - **Buffer Management**: Implement appropriate buffering strategies
     * - **Error Handling**: Handle storage errors gracefully
     * - **Performance**: Maintain real-time performance requirements
     * - **Thread Safety**: Ensure thread-safe operation if required
     * 
     * @warning **REAL-TIME CONSTRAINT**: This method is called from time-critical
     *          code paths and must execute quickly (<100 microseconds typical).
     *          Avoid blocking operations that could impact flight control timing.
     * 
     * @warning **DATA INTEGRITY**: Ensure data buffer remains valid throughout
     *          the write operation. For asynchronous backends, this may require
     *          data copying or careful buffer lifetime management.
     * 
     * @note This method forms the core of the backend's writing functionality
     *       and is where backend-specific optimizations and features are implemented.
     */
    virtual bool _WritePrioritisedBlock(const void *pBuffer, uint16_t size, bool is_critical) = 0;

    /**
     * @brief Backend initialization completion flag
     * @details Set to true when the backend has completed initialization
     *          successfully. Used to prevent operations on uninitialized
     *          backends and ensure proper startup sequencing.
     */
    bool _initialised;

    /**
     * @brief Gather statistics about write operations
     * 
     * @param[in] bytes_written Number of bytes written in this operation
     * @param[in] space_remaining Available buffer space after write
     * 
     * @details Collects performance statistics about write operations including
     *          throughput, buffer utilization, and system performance. Statistics
     *          are used for monitoring, debugging, and system optimization.
     * 
     * @section stats_collection Statistics Collection
     * 
     * Collected statistics include:
     * - **Throughput**: Bytes per second write rates
     * - **Buffer Utilization**: Minimum, maximum, and average buffer usage
     * - **Write Frequency**: Number of write operations per time period
     * - **Performance Trends**: Long-term performance monitoring data
     * 
     * @note Statistics collection has minimal performance impact and provides
     *       valuable insight into logging system behavior and performance.
     */
    void df_stats_gather(uint16_t bytes_written, uint32_t space_remaining);

    /**
     * @brief Log collected statistics to the data log
     * 
     * @details Writes accumulated performance statistics to the log for analysis
     *          and monitoring. Statistics provide insight into logging system
     *          performance, buffer utilization, and potential bottlenecks.
     * 
     * @note Statistics logging typically occurs at low frequency (1Hz or less)
     *       to avoid impacting logging performance while providing useful
     *       monitoring information.
     */
    void df_stats_log();

    /**
     * @brief Clear accumulated statistics
     * 
     * @details Resets all accumulated performance statistics to initial values.
     *          Used to restart statistics collection for new measurement periods
     *          or after configuration changes.
     * 
     * @note Statistics clearing is typically done when starting new log sessions
     *       or when resetting system performance monitoring.
     */
    void df_stats_clear();

    /**
     * @brief Rate limiter instance for message flow control
     * @details Pointer to the rate limiter instance used to control message
     *          flow and prevent system overload. May be null if rate limiting
     *          is not configured or not supported by the backend.
     */
    AP_Logger_RateLimiter *rate_limiter;

    /** @} */ // end of utility_methods group

private:
    /**
     * @defgroup private_implementation Private Implementation Details
     * @brief Private data structures and methods for internal backend operation
     * 
     * @details These private members handle internal backend operations including
     *          statistics collection, message validation, format management, and
     *          maintenance timing. They are not accessible to derived classes
     *          and provide the internal infrastructure for backend operation.
     * @{
     */

    /**
     * @struct df_stats
     * @brief Statistical data collection structure for performance monitoring
     * 
     * @details This structure accumulates performance statistics about logging
     *          operations including throughput, buffer utilization, and system
     *          performance metrics. Statistics are collected continuously and
     *          periodically written to the log for analysis.
     */
    struct df_stats {
        /**
         * @brief Number of data blocks written
         * @details Count of individual write operations performed by the backend.
         *          Used to calculate average block sizes and write frequency.
         */
        uint16_t blocks;

        /**
         * @brief Total bytes written
         * @details Cumulative count of all bytes written through the backend.
         *          Used to calculate throughput rates and data volume metrics.
         */
        uint32_t bytes;

        /**
         * @brief Minimum buffer space observed
         * @details Lowest buffer space level observed during the statistics
         *          collection period. Indicates peak buffer utilization and
         *          potential bottleneck conditions.
         */
        uint32_t buf_space_min;

        /**
         * @brief Maximum buffer space observed
         * @details Highest buffer space level observed during the collection
         *          period. Combined with minimum, provides buffer utilization
         *          range information for performance analysis.
         */
        uint32_t buf_space_max;

        /**
         * @brief Sum of buffer space samples for average calculation
         * @details Accumulates buffer space readings to enable calculation
         *          of average buffer utilization over the statistics period.
         *          Used with block count to compute mean buffer usage.
         */
        uint32_t buf_space_sigma;
    };

    /**
     * @brief Current statistics accumulation structure
     * @details Active statistics collection structure that accumulates
     *          performance data during logging operations. Periodically
     *          written to the log and reset for continued monitoring.
     */
    struct df_stats stats;

    /**
     * @defgroup timing_state Private Timing State Variables
     * @brief Private timing variables for periodic task management
     * 
     * @details These variables track timing for periodic maintenance tasks
     *          to ensure proper scheduling and prevent excessive task execution.
     * @{
     */

    /**
     * @brief Timestamp of last 1Hz periodic task execution
     * @details Stores the system time (in milliseconds) when the last 1Hz
     *          periodic maintenance task was executed. Used to schedule
     *          the next 1Hz task execution at the appropriate interval.
     */
    uint32_t _last_periodic_1Hz;

    /**
     * @brief Timestamp of last 10Hz periodic task execution
     * @details Stores the system time (in milliseconds) when the last 10Hz
     *          periodic maintenance task was executed. Used to schedule
     *          the next 10Hz task execution at the appropriate interval.
     */
    uint32_t _last_periodic_10Hz;

    /**
     * @brief Flag indicating if armed state has been logged
     * @details Set to true when the vehicle armed state has been logged
     *          to the current log session. Used to ensure armed state
     *          information is captured for flight analysis.
     */
    bool have_logged_armed;

    /** @} */ // end of timing_state group

    /**
     * @defgroup private_methods Private Implementation Methods
     * @brief Private methods for internal backend operation and validation
     * 
     * @details These methods handle internal operations including statistics
     *          logging, message validation, format management, and data
     *          integrity checking that support the public interface.
     * @{
     */

    /**
     * @brief Write accumulated statistics to the log
     * 
     * @param[in] _stats Reference to statistics structure to log
     * 
     * @details Writes the provided statistics structure to the log as a
     *          formatted message for performance analysis and monitoring.
     *          Statistics include throughput, buffer utilization, and
     *          performance metrics collected during logging operations.
     * 
     * @section stats_format Statistics Log Format
     * 
     * The statistics log message includes:
     * - **Block Count**: Number of write operations performed
     * - **Byte Count**: Total bytes written during collection period
     * - **Buffer Metrics**: Minimum, maximum, and average buffer utilization
     * - **Performance Indicators**: Derived metrics for analysis tools
     * 
     * @note Statistics logging provides valuable performance monitoring
     *       data but should be done at low frequency to avoid impacting
     *       the performance being measured.
     * 
     * @warning Ensure the statistics structure contains valid data before
     *          calling this method to prevent logging of uninitialized values.
     */
    void Write_AP_Logger_Stats_File(const struct df_stats &_stats);

    /**
     * @brief Validate parameters for WritePrioritisedBlock operation
     * 
     * @param[in] pBuffer Pointer to data buffer to validate
     * @param[in] size Size of data buffer in bytes
     * 
     * @details Performs comprehensive validation of parameters passed to the
     *          WritePrioritisedBlock method to ensure data integrity and
     *          prevent buffer overruns or invalid operations. Validation
     *          includes buffer pointer checks, size validation, and content verification.
     * 
     * @section validation_checks Validation Performed
     * 
     * Parameter validation includes:
     * - **Null Pointer Check**: Ensures buffer pointer is valid
     * - **Size Validation**: Checks buffer size is within reasonable limits
     * - **Alignment Check**: Verifies buffer alignment requirements
     * - **Content Validation**: Performs basic message structure validation
     * 
     * @warning **DEBUG ONLY**: This method may be compiled out in release
     *          builds for performance. Do not rely on it for production
     *          error handling. It is primarily a development and debugging aid.
     * 
     * @note Validation failures may trigger assertions or error logging
     *       to aid in debugging invalid write operations during development.
     */
    void validate_WritePrioritisedBlock(const void *pBuffer, uint16_t size);

    /**
     * @brief Extract message type from a data block
     * 
     * @param[in] pBuffer Pointer to message data buffer
     * @param[in] size Size of message data in bytes
     * @param[out] type Reference to LogMessages variable to receive message type
     * @return true if message type was successfully extracted
     * 
     * @details Analyzes a message data block to determine its message type.
     *          This is used for format emission checking, message validation,
     *          and logging system internal operations that need to understand
     *          message content.
     * 
     * @section type_extraction Message Type Extraction
     * 
     * Type extraction process:
     * - **Header Analysis**: Examines message header for type information
     * - **Structure Validation**: Verifies message structure matches expectations
     * - **Type Verification**: Confirms extracted type is valid and registered
     * - **Error Handling**: Returns false for invalid or corrupted messages
     * 
     * @warning The buffer must contain a valid message structure with proper
     *          formatting. Invalid or corrupted message data may cause
     *          extraction failures or incorrect type identification.
     * 
     * @note Message type extraction is used internally by the logging system
     *       and should not be called directly by external code unless
     *       implementing specialized logging functionality.
     */
    bool message_type_from_block(const void *pBuffer, uint16_t size, LogMessages &type) const;

    /**
     * @brief Ensure format definition has been emitted for a message
     * 
     * @param[in] pBuffer Pointer to message data buffer
     * @param[in] size Size of message data in bytes
     * @return true if format has been emitted or emission succeeded
     * 
     * @details Checks if a format definition message has been emitted for the
     *          message type contained in the provided buffer. If not emitted,
     *          attempts to emit the format definition. This ensures proper
     *          log structure and parsing capability for analysis tools.
     * 
     * @section format_emission_logic Format Emission Logic
     * 
     * The emission process:
     * 1. **Type Extraction**: Determine message type from buffer content
     * 2. **Emission Check**: Verify if format already emitted for this type
     * 3. **Format Emission**: Write format definition if not already present
     * 4. **Tracking Update**: Mark format as emitted to prevent duplicates
     * 
     * @warning Format emission must succeed for proper log parsing. Format
     *          emission failures may result in unparseable log data that
     *          cannot be analyzed by ground control stations or analysis tools.
     * 
     * @note This method is called automatically by the logging system and
     *       provides transparent format management for all logged messages.
     */
    bool ensure_format_emitted(const void *pBuffer, uint16_t size);

    /**
     * @brief Emit format definition for a specific message type
     * 
     * @param[in] a_type LogMessages enumeration value for the message type
     * @return true if format emission succeeded or was already complete
     * 
     * @details Emits a format definition message for the specified message type
     *          if it has not already been emitted. This method handles the
     *          actual format writing and tracking to ensure each message type
     *          has proper format definition in the log.
     * 
     * @section format_lookup Format Definition Lookup
     * 
     * Format emission process:
     * - **Structure Lookup**: Find LogStructure definition for message type
     * - **Format Generation**: Create format message from structure data
     * - **Emission Write**: Write format definition to log
     * - **Tracking Update**: Mark type as having emitted format
     * 
     * @warning The message type must be valid and have a corresponding
     *          LogStructure definition. Invalid message types will cause
     *          format emission to fail and may result in logging errors.
     * 
     * @note Format emission is tracked to prevent duplicate format messages
     *       within a single log session while ensuring all message types
     *       have proper format definitions for analysis.
     */
    bool emit_format_for_type(LogMessages a_type);

    /**
     * @brief Bitmask tracking which message formats have been written
     * @details This bitmask tracks which message types have had their format
     *          definitions written to the current log session. It prevents
     *          duplicate format messages while ensuring all message types
     *          have proper format definitions for log parsing.
     * 
     * @note The bitmask supports up to 256 different message types, which
     *       covers the complete range of possible message type identifiers
     *       in the logging system.
     */
    Bitmask<256> _formats_written;

    /** @} */ // end of private_methods group

    /** @} */ // end of private_implementation group

};

#endif  // HAL_LOGGING_ENABLED
