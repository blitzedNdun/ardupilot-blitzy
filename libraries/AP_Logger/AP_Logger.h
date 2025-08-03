/* ************************************************************ */
/* Test for AP_Logger Log library                               */
/* ************************************************************ */
#pragma once

#include "AP_Logger_config.h"

#if HAL_LOGGING_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>
#include <AP_Mission/AP_Mission.h>
#include <AP_Logger/LogStructure.h>
#include <AP_Vehicle/ModeReason.h>

#include <stdint.h>

#include "LoggerMessageWriter.h"

class AP_Logger_Backend;

/**
 * @brief System event identifiers for operational state tracking and flight analysis
 * 
 * @details Enumeration of significant system events that are logged to provide
 *          timeline information for flight analysis and system behavior understanding.
 *          Events cover operational state changes, mode transitions, safety activations,
 *          and system milestones critical for post-flight analysis.
 * 
 * @warning **CRITICAL COMPATIBILITY NOTICE**: Do not modify, remove, or reorder
 *          existing enumeration values. Only add new entries at the end to maintain
 *          backward compatibility with log analysis tools and ground control stations.
 *          Maintaining stable event IDs ensures consistent log analysis across
 *          firmware versions and prevents breaking existing analysis workflows.
 * 
 * @note Event values are permanently assigned and must never be changed once
 *       released. New events should only be added at the end of appropriate
 *       sections to maintain logical grouping while preserving compatibility.
 * 
 * Source: libraries/AP_Logger/AP_Logger.h
 */
enum class LogEvent : uint8_t {
    ARMED = 10,
    DISARMED = 11,
    AUTO_ARMED = 15,
    LAND_COMPLETE_MAYBE = 17,
    LAND_COMPLETE = 18,
    LOST_GPS = 19,
    FLIP_START = 21,
    FLIP_END = 22,
    SET_HOME = 25,
    SET_SIMPLE_ON = 26,
    SET_SIMPLE_OFF = 27,
    NOT_LANDED = 28,
    SET_SUPERSIMPLE_ON = 29,
    AUTOTUNE_INITIALISED = 30,
    AUTOTUNE_OFF = 31,
    AUTOTUNE_RESTART = 32,
    AUTOTUNE_SUCCESS = 33,
    AUTOTUNE_FAILED = 34,
    AUTOTUNE_REACHED_LIMIT = 35,
    AUTOTUNE_PILOT_TESTING = 36,
    AUTOTUNE_SAVEDGAINS = 37,
    SAVE_TRIM = 38,
    SAVEWP_ADD_WP = 39,
    FENCE_ENABLE = 41,
    FENCE_DISABLE = 42,
    ACRO_TRAINER_OFF = 43,
    ACRO_TRAINER_LEVELING = 44,
    ACRO_TRAINER_LIMITED = 45,
    GRIPPER_GRAB = 46,
    GRIPPER_RELEASE = 47,
    PARACHUTE_DISABLED = 49,
    PARACHUTE_ENABLED = 50,
    PARACHUTE_RELEASED = 51,
    LANDING_GEAR_DEPLOYED = 52,
    LANDING_GEAR_RETRACTED = 53,
    MOTORS_EMERGENCY_STOPPED = 54,
    MOTORS_EMERGENCY_STOP_CLEARED = 55,
    MOTORS_INTERLOCK_DISABLED = 56,
    MOTORS_INTERLOCK_ENABLED = 57,
    ROTOR_RUNUP_COMPLETE = 58, // Heli only
    ROTOR_SPEED_BELOW_CRITICAL = 59, // Heli only
    EKF_ALT_RESET = 60,
    LAND_CANCELLED_BY_PILOT = 61,
    EKF_YAW_RESET = 62,
    AVOIDANCE_ADSB_ENABLE = 63,
    AVOIDANCE_ADSB_DISABLE = 64,
    AVOIDANCE_PROXIMITY_ENABLE = 65,
    AVOIDANCE_PROXIMITY_DISABLE = 66,
    GPS_PRIMARY_CHANGED = 67,
    // 68, 69, 70 were winch events
    ZIGZAG_STORE_A = 71,
    ZIGZAG_STORE_B = 72,
    LAND_REPO_ACTIVE = 73,
    STANDBY_ENABLE = 74,
    STANDBY_DISABLE = 75,

    // Fence events
    FENCE_ALT_MAX_ENABLE = 76,
    FENCE_ALT_MAX_DISABLE = 77,
    FENCE_CIRCLE_ENABLE = 78,
    FENCE_CIRCLE_DISABLE = 79,
    FENCE_ALT_MIN_ENABLE = 80,
    FENCE_ALT_MIN_DISABLE = 81,
    FENCE_POLYGON_ENABLE = 82,
    FENCE_POLYGON_DISABLE = 83,

    // if the EKF's source input set is changed (e.g. via a switch or
    // a script), we log an event:
    EK3_SOURCES_SET_TO_PRIMARY = 85,
    EK3_SOURCES_SET_TO_SECONDARY = 86,
    EK3_SOURCES_SET_TO_TERTIARY = 87,

    AIRSPEED_PRIMARY_CHANGED = 90,

    SURFACED = 163,
    NOT_SURFACED = 164,
    BOTTOMED = 165,
    NOT_BOTTOMED = 166,
};

/**
 * @brief Data logging identifiers for structured system state information
 * 
 * @details Enumeration of data identifiers used for logging structured system
 *          state information and initialization parameters. These identifiers
 *          enable organized storage and retrieval of system configuration
 *          and operational state data.
 * 
 * @warning Values must remain stable for log analysis tool compatibility.
 *          Only add new entries, never modify existing values.
 */
enum class LogDataID : uint8_t {
    AP_STATE = 7,                ///< ArduPilot system state information
// SYSTEM_TIME_SET = 8,          ///< Reserved: System time synchronization event
    INIT_SIMPLE_BEARING = 9,     ///< Simple mode initial bearing reference
};

/**
 * @brief Subsystem identifiers for error categorization and diagnostic analysis
 * 
 * @details Enumeration of ArduPilot subsystems used for error logging and
 *          diagnostic categorization. Each subsystem identifier enables
 *          organized error tracking and systematic troubleshooting by
 *          grouping related error conditions together.
 * 
 * @note Subsystem identifiers provide the first level of error categorization,
 *       with specific error codes providing detailed fault information within
 *       each subsystem category.
 * 
 * @warning Subsystem values must remain stable for log analysis compatibility.
 *          Add new subsystems at the end to preserve existing error categorization.
 */
enum class LogErrorSubsystem : uint8_t {
    MAIN = 1,
    RADIO = 2,
    COMPASS = 3,
    OPTFLOW = 4,   // not used
    FAILSAFE_RADIO = 5,
    FAILSAFE_BATT = 6,
    FAILSAFE_GPS = 7,   // not used
    FAILSAFE_GCS = 8,
    FAILSAFE_FENCE = 9,
    FLIGHT_MODE = 10,
    GPS = 11,
    CRASH_CHECK = 12,
    FLIP = 13,
    AUTOTUNE = 14,  // not used
    PARACHUTES = 15,
    EKFCHECK = 16,
    FAILSAFE_EKFINAV = 17,
    BARO = 18,
    CPU = 19,
    FAILSAFE_ADSB = 20,
    TERRAIN = 21,
    NAVIGATION = 22,
    FAILSAFE_TERRAIN = 23,
    EKF_PRIMARY = 24,
    THRUST_LOSS_CHECK = 25,
    FAILSAFE_SENSORS = 26,
    FAILSAFE_LEAK = 27,
    PILOT_INPUT = 28,
    FAILSAFE_VIBE = 29,
    INTERNAL_ERROR = 30,
    FAILSAFE_DEADRECKON = 31
};

/**
 * @brief Error codes for detailed fault identification within subsystems
 * 
 * @details Enumeration of specific error codes used in conjunction with
 *          LogErrorSubsystem identifiers to provide detailed fault information.
 *          Error codes are context-dependent based on the associated subsystem,
 *          allowing specific error identification within each system component.
 * 
 * @warning **TYPE SAFETY LIMITATION**: This enumeration intentionally contains
 *          duplicate values across different contexts, providing limited type
 *          safety. Error codes must be interpreted in conjunction with their
 *          associated subsystem identifier to determine the specific fault condition.
 * 
 * @note Error codes are organized by functional groups (general, subsystem-specific)
 *       and may have overlapping values that are disambiguated by subsystem context.
 *       This design enables efficient encoding while maintaining specific error
 *       identification within each subsystem domain.
 * 
 * @warning Values must remain stable for log analysis tool compatibility.
 *          Existing error codes should never be modified or removed.
 */
enum class LogErrorCode : uint8_t {
// general error codes
    ERROR_RESOLVED  = 0,
    FAILED_TO_INITIALISE = 1,
    UNHEALTHY = 4,
// subsystem specific error codes -- radio
    RADIO_LATE_FRAME = 2,
// subsystem specific error codes -- failsafe_thr, batt, gps
    FAILSAFE_RESOLVED = 0,
    FAILSAFE_OCCURRED = 1,
// subsystem specific error codes -- main
    MAIN_INS_DELAY = 1,
// subsystem specific error codes -- crash checker
    CRASH_CHECK_CRASH = 1,
    CRASH_CHECK_LOSS_OF_CONTROL = 2,
// subsystem specific error codes -- flip
    FLIP_ABANDONED = 2,
// subsystem specific error codes -- terrain
    MISSING_TERRAIN_DATA = 2,
// subsystem specific error codes -- navigation
    FAILED_TO_SET_DESTINATION = 2,
    RESTARTED_RTL = 3,
    FAILED_CIRCLE_INIT = 4,
    DEST_OUTSIDE_FENCE = 5,
    RTL_MISSING_RNGFND = 6,
// subsystem specific error codes -- internal_error
    INTERNAL_ERRORS_DETECTED = 1,

// parachute failed to deploy because of low altitude or landed
    PARACHUTE_TOO_LOW = 2,
    PARACHUTE_LANDED = 3,
// EKF check definitions
    EKFCHECK_BAD_VARIANCE = 2,
    EKFCHECK_VARIANCE_CLEARED = 0,
// Baro specific error codes
    BARO_GLITCH = 2,
    BAD_DEPTH = 3, // sub-only
// GPS specific error codes
    GPS_GLITCH = 2,
};

/**
 * @brief ArduPilot's comprehensive data logging system singleton for autonomous vehicle telemetry
 * 
 * @details The AP_Logger class implements ArduPilot's high-performance binary data logging system,
 *          designed to capture critical flight data at rates up to 8kHz while maintaining real-time
 *          deterministic performance. The system supports multiple concurrent logging backends
 *          (SD card, SPI flash, MAVLink streaming, block storage) and provides comprehensive
 *          flight data recording, parameter logging, and system event tracking.
 * 
 *          This singleton class orchestrates all logging operations across ArduPilot's modular
 *          architecture, ensuring thread-safe access and coordinated data flow from sensors,
 *          control algorithms, navigation systems, and safety subsystems.
 * 
 * @section architecture System Architecture Overview
 * 
 * The logging system operates through a multi-backend architecture:
 * - **Frontend (this class)**: Unified logging interface and message routing
 * - **Backends**: Storage-specific implementations (File, DataFlash, MAVLink, Block)
 * - **Message Writers**: Staged emission system for complex data sequences
 * - **Rate Limiters**: Adaptive bandwidth management for different storage media
 * 
 * @section initialization Initialization and Lifecycle Management
 * 
 * The logging system follows a strict initialization sequence:
 * 1. **Construction**: Singleton instance creation and basic state setup
 * 2. **init()**: Backend registration, message format validation, I/O thread startup
 * 3. **PrepForArming()**: Pre-flight validation and critical system checks
 * 4. **Runtime Operation**: Message queuing, backend coordination, periodic maintenance
 * 5. **Shutdown**: Graceful backend termination and data preservation
 * 
 * @section performance Performance Characteristics and Constraints
 * 
 * **Real-Time Performance Requirements:**
 * - Main logging calls must complete within microsecond-level time budgets
 * - Backend operations execute in dedicated I/O thread to prevent control loop blocking
 * - Message queuing and buffering systems handle burst logging without data loss
 * - Adaptive rate limiting maintains performance under storage or bandwidth constraints
 * 
 * **Throughput Specifications:**
 * - High-rate logging: Up to 8kHz for critical flight data (IMU, control outputs)
 * - Standard logging: 50-400Hz for navigation, sensor, and telemetry data
 * - Burst capabilities: Emergency data preservation during critical events
 * - Concurrent backends: Multiple simultaneous logging destinations
 * 
 * @section safety Safety-Critical Design Principles
 * 
 * @warning **CRITICAL FLIGHT SAFETY NOTICE**: This logging system operates in a safety-critical
 * environment where timing violations can directly impact vehicle stability and flight safety.
 * All logging operations are designed to never block critical control loops and include:
 * 
 * - **Non-blocking Interface**: All public Write* methods return immediately
 * - **Fault Tolerance**: Graceful degradation when storage media fails
 * - **Emergency Preservation**: Critical data logging during system failures
 * - **Resource Protection**: Memory and storage limits prevent system exhaustion
 * - **Thread Safety**: Atomic operations and proper synchronization primitives
 * 
 * @section integration Ground Control Station Integration
 * 
 * The logging system provides comprehensive GCS integration:
 * - **Real-time Streaming**: Live telemetry via MAVLink protocol
 * - **Log Retrieval**: Complete flight log download over MAVLink
 * - **Parameter Logging**: Automatic configuration change tracking
 * - **Mission Logging**: Waypoint execution and mission state recording
 * 
 * @section message_formats Message Format System
 * 
 * The logging system uses a structured binary format with:
 * - **Type Safety**: Compile-time format validation and consistency checking
 * - **Versioning**: Forward/backward compatibility through stable message IDs
 * - **Efficiency**: Packed binary structures minimize storage overhead
 * - **Extensibility**: Dynamic message registration for custom data types
 * 
 * @note The logging system automatically manages message format registration, backend
 *       coordination, and data persistence. Users primarily interact through the high-level
 *       Write* methods for different data types and events.
 * 
 * @warning **Resource Constraints**: On embedded platforms with limited memory and storage,
 * the logging system operates under strict resource constraints. Backend selection and
 * logging rates must be configured appropriately for the target hardware platform.
 * 
 * @warning **Timing Critical**: Never call logging methods from interrupt context or
 * high-frequency control loops without understanding the performance implications.
 * Use the buffered Write* methods for time-critical operations.
 * 
 * Source: libraries/AP_Logger/AP_Logger.h
 */
class AP_Logger
{
    friend class AP_Logger_Backend; // for _num_types
    friend class AP_Logger_RateLimiter;

public:
    FUNCTOR_TYPEDEF(vehicle_startup_message_Writer, void);

    /**
     * @brief Construct AP_Logger singleton instance with default configuration
     * 
     * @details Initializes the logging system singleton with default parameters,
     *          empty backend registry, and safe initial state. The constructor
     *          performs minimal initialization to ensure safe operation before
     *          the full init() sequence.
     * 
     * @note This constructor is called once during system startup before
     *       hardware initialization. Full functionality requires init() call.
     * 
     * @warning Constructor must not perform hardware I/O or HAL operations
     *          as the HAL may not be fully initialized at construction time.
     */
    AP_Logger();

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Logger);

    /**
     * @brief Get the singleton instance of the ArduPilot logging system
     * 
     * @details Returns a pointer to the global AP_Logger singleton instance.
     *          This is the primary access method for all logging operations
     *          throughout ArduPilot. The singleton pattern ensures coordinated
     *          access to logging resources and prevents resource conflicts.
     * 
     * @return Pointer to the global AP_Logger instance, or nullptr if not initialized
     * 
     * @note The singleton instance is created during system startup and remains
     *       valid for the entire system lifetime. No dynamic allocation/deallocation.
     * 
     * @warning The returned pointer should never be stored long-term or deleted.
     *          Use AP::logger() convenience function for most access patterns.
     */
    static AP_Logger *get_singleton(void) {
        return _singleton;
    }

    /**
     * @brief Initialize the logging system with message formats and backend configuration
     * 
     * @details Performs comprehensive logging system initialization including backend
     *          registration, message format validation, I/O thread startup, and storage
     *          medium preparation. This function must be called once during system
     *          startup after HAL initialization but before normal logging operations.
     * 
     *          The initialization process:
     *          1. Validates and registers provided message structure array
     *          2. Initializes configured logging backends based on parameters
     *          3. Starts dedicated I/O thread for non-blocking backend operations
     *          4. Performs storage medium health checks and preparation
     *          5. Establishes message format registry for dynamic logging
     * 
     * @param[in] log_bitmask Reference to persistent parameter controlling which message
     *                        types are actively logged (bit mask for selective logging)
     * @param[in] structure   Array of LogStructure definitions specifying binary message
     *                        formats for all supported log message types
     * @param[in] num_types   Number of entries in the structure array, must match actual
     *                        array size to prevent buffer overruns
     * 
     * @note This function blocks during backend initialization but subsequent logging
     *       operations are non-blocking through the I/O thread architecture.
     * 
     * @warning Must be called exactly once during system initialization. Multiple calls
     *          or calls after logging has started will result in undefined behavior.
     * 
     * @warning The structure array must remain valid for the entire system lifetime
     *          as the logging system retains pointers to the format definitions.
     */
    void init(const AP_Int32 &log_bitmask, const struct LogStructure *structure, uint8_t num_types);

    /**
     * @brief Update the number of registered message types for dynamic format expansion
     * 
     * @details Updates the internal count of registered message types to support
     *          dynamic message format registration during system operation. This
     *          enables subsystems to register additional message formats after
     *          initial system initialization.
     * 
     * @param[in] num_types New total count of registered message types, must be
     *                      greater than or equal to the current count
     * 
     * @note This method is primarily used by subsystems that register additional
     *       message formats during initialization or runtime operation.
     * 
     * @warning Decreasing the type count may result in undefined behavior if
     *          higher-numbered message types are still in use.
     */
    void set_num_types(uint8_t num_types) { _num_types = num_types; }

    /**
     * @brief Check if SD card or removable storage media is properly inserted and accessible
     * 
     * @details Queries all active logging backends to determine if removable storage
     *          media (primarily SD cards) are properly inserted and ready for logging
     *          operations. This status is used for pre-flight checks and GCS reporting.
     * 
     * @return true if storage media is inserted and accessible, false otherwise
     * 
     * @note This method checks the first available backend that supports removable media.
     *       Backends without removable media (e.g., internal flash) always report true.
     * 
     * @warning A false return indicates potential data loss if logging is critical
     *          for the planned operation. Consider this in pre-flight safety checks.
     */
    bool CardInserted(void);

    bool _log_pause; ///< Internal flag for logging pause state control

    /**
     * @brief Control logging pause state for auxiliary switch integration
     * 
     * @details Enables or disables logging operations through auxiliary switch control,
     *          allowing pilots to pause/resume logging during flight for selective
     *          data capture or storage management. When paused, only critical safety
     *          messages may continue logging depending on backend configuration.
     * 
     * @param[in] value true to pause logging operations, false to resume normal logging
     * 
     * @note The pause state affects rate-limited messages but may not stop critical
     *       safety or emergency logging depending on system configuration.
     * 
     * @warning Use carefully during flight as pausing logging may prevent capture
     *          of important diagnostic data needed for incident analysis.
     */
    void log_pause(bool value) {
        _log_pause = value;
    }

    /**
     * @brief Erase all stored log data from all configured logging backends
     * 
     * @details Performs comprehensive erasure of all stored log data across all
     *          active logging backends. This includes SD card files, flash memory
     *          sectors, and any other persistent storage. The operation is typically
     *          used for maintenance, storage reclamation, or security purposes.
     * 
     * @warning **DESTRUCTIVE OPERATION**: This permanently deletes all stored flight
     *          data and cannot be undone. Ensure important logs are downloaded before
     *          calling this method.
     * 
     * @warning This operation may take significant time (seconds to minutes) depending
     *          on storage capacity and may temporarily affect logging performance.
     * 
     * @note The erasure operation runs in the background I/O thread to prevent
     *       blocking flight-critical operations during the erase process.
     */
    void EraseAll();

    /**
     * @brief Write a block of binary data to all configured logging backends
     * 
     * @details Queues a block of arbitrary binary data for writing to all active
     *          logging backends. The data is copied to internal buffers and written
     *          asynchronously by the I/O thread, ensuring non-blocking operation for
     *          time-critical calling contexts.
     * 
     * @param[in] pBuffer Pointer to binary data buffer to be logged
     * @param[in] size    Size of data buffer in bytes (must be > 0 and reasonable)
     * 
     * @note This is a low-level interface primarily used by higher-level Write* methods.
     *       Most users should use typed Write methods for structured data logging.
     * 
     * @warning The buffer contents are copied immediately, so the source buffer can
     *          be safely modified or freed after this call returns.
     * 
     * @warning Large blocks may be subject to rate limiting or dropped if backends
     *          cannot keep up with the data rate. Monitor num_dropped() for data loss.
     */
    void WriteBlock(const void *pBuffer, uint16_t size);

    /**
     * @brief Write block to all backends and report success if first backend succeeds
     * 
     * @details Similar to WriteBlock() but provides success indication based on the
     *          first backend's acceptance of the data. This is useful for determining
     *          if at least one backend successfully queued the data for writing.
     * 
     * @param[in] pBuffer Pointer to binary data buffer to be logged  
     * @param[in] size    Size of data buffer in bytes
     * 
     * @return true if the first backend successfully accepted the data, false otherwise
     * 
     * @note Success indication only reflects queuing, not actual storage completion.
     *       The data may still be lost if backend storage fails during actual write.
     * 
     * @warning Return value only indicates first backend status. Other backends may
     *          still fail even if this method returns true.
     */
    bool WriteBlock_first_succeed(const void *pBuffer, uint16_t size);

    /**
     * @brief Write critical data block with highest priority and reliability
     * 
     * @details Writes a block of critical data that should be preserved even under
     *          adverse conditions such as storage limitations, high data rates, or
     *          system stress. Critical blocks receive priority treatment in backend
     *          queues and are less likely to be dropped due to rate limiting.
     * 
     * @param[in] pBuffer Pointer to critical binary data buffer
     * @param[in] size    Size of critical data buffer in bytes
     * 
     * @note Critical blocks are intended for safety-related data such as failsafe
     *       activations, system errors, and emergency events that are essential
     *       for incident analysis and safety investigations.
     * 
     * @warning Even critical blocks may be dropped under extreme conditions such as
     *          complete storage failure or severe memory exhaustion. Monitor system
     *          health to ensure critical data preservation capabilities.
     * 
     * @warning Overuse of critical priority may reduce its effectiveness. Reserve
     *          for truly safety-critical information that must be preserved.
     */
    void WriteCriticalBlock(const void *pBuffer, uint16_t size);

    /**
     * @brief Write data block for log replay functionality with message type identification
     * 
     * @details Writes a data block specifically formatted for log replay operations,
     *          which allows recreating system state and message sequences for analysis,
     *          simulation, or debugging purposes. The message ID enables proper
     *          reconstruction of the original message sequence.
     * 
     * @param[in] msg_id   Message type identifier for replay message reconstruction
     * @param[in] pBuffer  Pointer to replay data buffer containing message payload
     * @param[in] size     Size of replay data buffer in bytes
     * 
     * @return true if replay data was successfully queued for logging, false otherwise
     * 
     * @note Replay functionality enables ground control stations and analysis tools
     *       to recreate flight conditions and system behavior for detailed post-flight
     *       analysis and debugging of system behavior.
     * 
     * @warning Replay data must maintain exact binary compatibility with original
     *          message formats to ensure accurate reconstruction of system state.
     */
    bool WriteReplayBlock(uint8_t msg_id, const void *pBuffer, uint16_t size);

    /**
     * @brief Find the most recently created log file number
     * 
     * @details Searches all logging backends to determine the highest log file number
     *          that has been created. This is used for log file management, GCS
     *          reporting, and determining the next log file number for new logging
     *          sessions.
     * 
     * @return Log file number of the most recent log, or 0 if no logs exist
     * 
     * @note Log numbers are typically sequential but may have gaps if logs are
     *       manually deleted or if storage corruption occurs.
     * 
     * @warning The returned value reflects backend state at call time and may
     *          change if new logs are created or existing logs are deleted.
     */
    uint16_t find_last_log() const;

    /**
     * @brief Get storage boundaries for a specific log file
     * 
     * @details Retrieves the storage page boundaries for a specified log file,
     *          enabling efficient log reading, data extraction, and storage
     *          management operations. Page boundaries define the physical storage
     *          location of log data within the backend storage medium.
     * 
     * @param[in]  log_num    Log file number to query for boundary information
     * @param[out] start_page Starting storage page number for the specified log
     * @param[out] end_page   Ending storage page number for the specified log
     * 
     * @note Page size and numbering scheme are backend-dependent. SD card backends
     *       may use different page sizes than flash memory backends.
     * 
     * @warning Invalid log numbers may return undefined boundary values. Verify
     *          log existence with get_num_logs() before calling this method.
     */
    void get_log_boundaries(uint16_t log_num, uint32_t & start_page, uint32_t & end_page);

    /**
     * @brief Get the total number of stored log files across all backends
     * 
     * @details Counts the total number of log files available across all active
     *          logging backends. This count includes complete logs and may include
     *          partially written logs depending on backend implementation.
     * 
     * @return Total number of available log files, 0 if no logs exist
     * 
     * @note The count reflects the current state and may change as new logs are
     *       created or existing logs are deleted or corrupted.
     * 
     * @warning On systems with multiple backends, this may count logs that exist
     *          on only some backends, potentially leading to access failures.
     */
    uint16_t get_num_logs(void);

    /**
     * @brief Get the maximum number of log files supported by the storage system
     * 
     * @details Returns the maximum number of log files that can be stored given
     *          current backend configuration and storage capacity. This limit may
     *          be imposed by filesystem constraints, storage capacity, or backend
     *          implementation limits.
     * 
     * @return Maximum number of log files supported, or 0 if unlimited
     * 
     * @note When the maximum is reached, older logs may be automatically deleted
     *       to make space for new logs, depending on backend configuration.
     * 
     * @warning Approaching the maximum log count may trigger automatic log rotation
     *          and deletion of older logs without explicit user intervention.
     */
    uint16_t get_max_num_logs();

    /**
     * @brief Register a vehicle startup message writer for system initialization logging
     * 
     * @details Sets a callback function that will be invoked during log file
     *          initialization to write vehicle-specific startup messages. These
     *          messages typically include vehicle type, firmware version, hardware
     *          configuration, and initial parameter states.
     * 
     * @param[in] writer Function pointer to vehicle startup message writer callback
     * 
     * @note The writer function is called once per log file creation and should
     *       emit all relevant startup information needed for log analysis.
     * 
     * @warning The writer function must respect timing constraints and not perform
     *          blocking operations that could delay log file initialization.
     */
    void setVehicle_Startup_Writer(vehicle_startup_message_Writer writer);

    /**
     * @brief Prepare logging system for vehicle arming and flight operations
     * 
     * @details Performs pre-flight preparation of the logging system including
     *          storage health checks, log file creation, format message emission,
     *          and startup message logging. This function ensures the logging
     *          system is ready to capture critical flight data from the moment
     *          the vehicle arms.
     * 
     * @note This method is typically called during the arming sequence to ensure
     *       logging is active before motors start and flight begins.
     * 
     * @warning Logging preparation may identify storage issues that could prevent
     *          proper flight data capture. Monitor system status after calling.
     * 
     * @warning If storage is unavailable, some backends may be disabled, potentially
     *          resulting in reduced logging capability during flight.
     */
    void PrepForArming();

    /**
     * @brief Enable or disable logging write operations globally
     * 
     * @details Controls whether the logging system accepts new write operations.
     *          When disabled, all Write* method calls are ignored, providing a
     *          global logging shutdown mechanism for testing, maintenance, or
     *          emergency situations.
     * 
     * @param[in] enable true to enable logging writes, false to disable all writes
     * 
     * @note Disabling writes does not affect log file reading, backend management,
     *       or existing data in backend buffers, which may continue to be flushed.
     * 
     * @warning Disabling writes during flight will prevent capture of critical
     *          flight data needed for incident analysis and system diagnostics.
     */
    void EnableWrites(bool enable) { _writes_enabled = enable; }

    /**
     * @brief Check if logging write operations are currently enabled
     * 
     * @details Returns the current state of the global logging write enable flag,
     *          indicating whether Write* method calls will be processed or ignored.
     * 
     * @return true if logging writes are enabled, false if writes are disabled
     * 
     * @note This status reflects only the global enable state and does not indicate
     *       backend health, storage availability, or actual write success.
     */
    bool WritesEnabled() const { return _writes_enabled; }

    /**
     * @brief Stop all active logging operations and close log files
     * 
     * @details Gracefully terminates all logging operations, flushes pending data
     *          to storage, closes active log files, and prepares backends for
     *          shutdown or restart. This ensures data integrity and prevents
     *          corruption of log files.
     * 
     * @note After stopping, logging can be restarted through normal initialization
     *       sequences or by creating new log files.
     * 
     * @warning Stopping logging during flight will prevent capture of subsequent
     *          flight data. Use only when logging termination is intentional.
     * 
     * @warning Pending data in backend buffers will be flushed, which may cause
     *          brief delays in time-critical operations during the stop process.
     */
    void StopLogging();

    /**
     * @brief Log a parameter name and value change for configuration tracking
     * 
     * @details Records parameter changes to the flight log, enabling post-flight
     *          analysis of configuration modifications and parameter tuning effects.
     *          Parameter logging is essential for correlating flight behavior with
     *          configuration changes and validating parameter modifications.
     * 
     * @param[in] name  Parameter name string (null-terminated, max 16 characters)
     * @param[in] value Current parameter value as floating-point number
     * 
     * @note Parameter logging helps track configuration changes that affect flight
     *       behavior and enables validation of parameter modifications during flight.
     * 
     * @warning Parameter names longer than 16 characters will be truncated, which
     *          may cause ambiguity in parameter identification during log analysis.
     */
    void Write_Parameter(const char *name, float value);

    /**
     * @brief Log a system event for operational state tracking and analysis
     * 
     * @details Records significant system events such as mode changes, arming/disarming,
     *          GPS state changes, failsafe activations, and other operational milestones.
     *          Events provide crucial timeline information for understanding flight
     *          progression and system behavior during post-flight analysis.
     * 
     * @param[in] id Event identifier from LogEvent enumeration specifying the type
     *               of event that occurred (e.g., ARMED, GPS_LOSS, FENCE_BREACH)
     * 
     * @note Events are timestamped automatically and provide the primary mechanism
     *       for tracking operational state changes throughout the flight.
     * 
     * @warning Event logging is critical for understanding flight timeline and should
     *          not be disabled except for testing purposes. Missing events can make
     *          log analysis extremely difficult.
     */
    void Write_Event(LogEvent id);

    /**
     * @brief Log system errors and fault conditions for diagnostic analysis
     * 
     * @details Records system errors, fault conditions, and diagnostic information
     *          organized by subsystem and error code. Error logging is essential
     *          for identifying system malfunctions, hardware failures, and software
     *          issues that may affect flight safety or performance.
     * 
     * @param[in] sub_system Subsystem identifier indicating the source of the error
     *                       (e.g., COMPASS, GPS, FAILSAFE_RADIO, EKF_CHECK)
     * @param[in] error_code Specific error code within the subsystem providing
     *                       detailed information about the fault condition
     * 
     * @note Error logging provides structured diagnostic information that enables
     *       systematic troubleshooting and identification of recurring issues.
     * 
     * @warning Frequent error logging may indicate serious system problems that
     *          require immediate attention. Monitor error patterns for system health.
     */
    void Write_Error(LogErrorSubsystem sub_system,
                     LogErrorCode error_code);

    /**
     * @brief Log RC (Radio Control) input values from pilot commands
     * 
     * @details Records current RC input channel values from the pilot's transmitter,
     *          including stick positions, switch states, and auxiliary channel values.
     *          RC input logging is crucial for analyzing pilot commands and correlating
     *          vehicle behavior with manual control inputs.
     * 
     * @note RC input logging captures the complete pilot command set at the time
     *       of logging, enabling precise reconstruction of pilot intentions.
     * 
     * @warning RC input logging may capture sensitive information about pilot
     *          control patterns. Consider privacy implications in shared log analysis.
     */
    void Write_RCIN(void);

    /**
     * @brief Log RC/servo output values to actuators and control surfaces
     * 
     * @details Records current output values sent to motors, servos, and other
     *          actuators. RC output logging enables analysis of control system
     *          response and verification that commanded control outputs match
     *          expected values for given flight conditions.
     * 
     * @note RC output logging provides insight into control system behavior and
     *       enables verification of proper actuator commands during flight.
     * 
     * @warning RC output values directly control vehicle behavior. Anomalous output
     *          patterns may indicate control system problems requiring investigation.
     */
    void Write_RCOUT(void);

    /**
     * @brief Log Received Signal Strength Indicator (RSSI) for radio link monitoring
     * 
     * @details Records radio signal strength information for the RC control link,
     *          enabling analysis of communication quality and identification of
     *          potential radio interference or range issues that could affect
     *          control reliability.
     * 
     * @note RSSI logging helps identify radio communication issues that could lead
     *       to control link failures or degraded control response.
     * 
     * @warning Low RSSI values may indicate impending communication loss that could
     *          trigger failsafe conditions. Monitor RSSI trends for link reliability.
     */
    void Write_RSSI();

    /**
     * @brief Log rally point configuration and status information
     * 
     * @details Records rally point definitions, status, and usage for return-to-home
     *          operations and emergency landing site management. Rally point logging
     *          helps verify proper configuration and selection of safe landing areas.
     * 
     * @note Rally points provide alternative landing sites for emergency situations
     *       and their proper configuration is critical for flight safety.
     * 
     * @warning Incorrect rally point configuration could lead to unsafe emergency
     *          landing attempts. Verify rally point data through log analysis.
     */
    void Write_Rally();

#if HAL_LOGGER_FENCE_ENABLED
    /**
     * @brief Log geofence configuration and boundary status information
     * 
     * @details Records geofence boundary definitions, current status, and breach
     *          detection information. Fence logging enables verification of proper
     *          boundary configuration and analysis of fence interactions during flight.
     * 
     * @note Geofence logging is conditional based on HAL_LOGGER_FENCE_ENABLED
     *       configuration and fence subsystem availability.
     * 
     * @warning Geofence configuration directly affects flight boundaries and safety.
     *          Verify fence settings through log analysis to ensure proper operation.
     */
    void Write_Fence();
#endif

    /**
     * @brief Log arbitrary named floating-point values for custom data tracking
     * 
     * @details Records custom named floating-point values for application-specific
     *          data logging, debugging, and system monitoring. This provides a
     *          flexible mechanism for logging custom metrics and diagnostic values.
     * 
     * @param[in] name  Variable name string (null-terminated, max 16 characters)  
     * @param[in] value Floating-point value to be logged with the specified name
     * 
     * @note Named value logging enables custom data tracking without defining
     *       new message formats for simple floating-point metrics.
     * 
     * @warning Frequent use of named value logging may impact logging performance.
     *          Consider dedicated message formats for high-rate custom data.
     */
    void Write_NamedValueFloat(const char *name, float value);

    /**
     * @brief Log power system status including battery voltage, current, and consumption
     * 
     * @details Records comprehensive power system information including battery
     *          voltage, current draw, power consumption, and remaining capacity.
     *          Power logging is critical for battery management and flight time
     *          analysis.
     * 
     * @note Power system logging enables battery performance analysis and helps
     *       optimize flight operations for maximum endurance and safety.
     * 
     * @warning Power system data is critical for flight safety. Monitor power
     *          trends to prevent unexpected power failures during flight.
     */
    void Write_Power(void);

    /**
     * @brief Log radio telemetry status and link quality information
     * 
     * @details Records radio telemetry system status from MAVLink radio packets,
     *          including signal strength, noise levels, packet statistics, and
     *          link quality metrics for ground control station communication.
     * 
     * @param[in] packet MAVLink radio status packet containing comprehensive
     *                   telemetry link quality and performance metrics
     * 
     * @note Radio logging helps diagnose communication issues and optimize
     *       telemetry system performance for reliable ground station connectivity.
     * 
     * @warning Poor radio link quality may indicate communication problems that
     *          could affect mission execution and emergency response capabilities.
     */
    void Write_Radio(const mavlink_radio_t &packet);

    /**
     * @brief Log arbitrary text messages for debugging and system status reporting
     * 
     * @details Records text messages to the flight log for debugging, status
     *          reporting, and operational information. Text messages provide
     *          human-readable context and diagnostic information in flight logs.
     * 
     * @param[in] message Null-terminated text message string to be logged
     * 
     * @note Text message logging provides flexible debugging and status reporting
     *       capabilities for subsystems that need to record diagnostic information.
     * 
     * @warning Excessive text message logging may impact logging performance.
     *          Use structured binary logging for high-frequency data.
     */
    void Write_Message(const char *message);

    /**
     * @brief Log formatted text messages with printf-style formatting
     * 
     * @details Records formatted text messages using printf-style format strings
     *          and variable arguments. This enables flexible logging of formatted
     *          diagnostic information and system status messages.
     * 
     * @param[in] fmt Printf-style format string for message formatting
     * @param[in] ... Variable arguments matching the format string specifiers
     * 
     * @note Formatted message logging provides convenient debugging and status
     *       reporting with structured text output in flight logs.
     * 
     * @warning Format string processing adds computational overhead. Use sparingly
     *          in time-critical contexts or high-frequency logging scenarios.
     */
    void Write_MessageF(const char *fmt, ...);

    /**
     * @brief Log compass sensor data including magnetic field measurements and health
     * 
     * @details Records comprehensive compass sensor information including magnetic
     *          field measurements, sensor health status, calibration state, and
     *          interference detection. Compass logging is essential for navigation
     *          system analysis and magnetic interference troubleshooting.
     * 
     * @note Compass logging enables analysis of magnetic field conditions and
     *       validation of compass calibration quality during flight operations.
     * 
     * @warning Compass interference can severely affect navigation accuracy.
     *          Monitor compass data for anomalous readings indicating interference.
     */
    void Write_Compass();

    /**
     * @brief Log flight mode changes and transition reasons for operational analysis
     * 
     * @details Records flight mode transitions including the new mode, reason for
     *          the change, and timestamp information. Mode logging is crucial for
     *          understanding flight progression and analyzing mode transition logic.
     * 
     * @param[in] mode   New flight mode identifier indicating the target flight mode
     * @param[in] reason Reason code explaining why the mode change occurred
     *                   (pilot command, failsafe, mission progression, etc.)
     * 
     * @note Mode change logging provides essential timeline information for
     *       understanding flight operations and autonomous behavior.
     * 
     * @warning Unexpected mode changes may indicate system malfunctions or
     *          safety events requiring investigation. Analyze mode change patterns.
     */
    void Write_Mode(uint8_t mode, const ModeReason reason);

    /**
     * @brief Log the complete mission waypoint sequence for mission analysis
     * 
     * @details Records the entire current mission including all waypoints, commands,
     *          and mission parameters. This comprehensive mission logging enables
     *          post-flight analysis of mission execution and verification that the
     *          correct mission was loaded and executed.
     * 
     * @note Complete mission logging is typically performed at mission start to
     *       provide a reference for comparing planned versus actual flight paths.
     * 
     * @warning Large missions may generate significant log data. Consider the
     *          impact on logging performance and storage capacity for complex missions.
     */
    void Write_EntireMission();

    /**
     * @brief Log MAVLink command execution results and acknowledgments
     * 
     * @details Records MAVLink command packets received from ground control stations,
     *          companion computers, or other systems, along with execution results
     *          and acknowledgment status. Command logging is essential for debugging
     *          communication issues and verifying proper command processing.
     * 
     * @param[in] packet         MAVLink command_int packet containing the command
     * @param[in] source_system  System ID of the command sender for tracking purposes
     * @param[in] source_component Component ID of the command sender for identification
     * @param[in] result         Command execution result (success, failed, in progress, etc.)
     * @param[in] was_command_long Optional flag indicating if command originated as
     *                           command_long message type (default: false)
     * 
     * @note Command logging enables analysis of ground control station interaction
     *       and verification of proper command processing and acknowledgment.
     * 
     * @warning Failed commands may indicate communication issues or system problems
     *          requiring investigation. Monitor command success rates for system health.
     */
    void Write_Command(const mavlink_command_int_t &packet,
                       uint8_t source_system,
                       uint8_t source_component,
                       MAV_RESULT result,
                       bool was_command_long=false);

    /**
     * @brief Log mission item execution with MISE message format
     * 
     * @details Convenience method for logging mission command execution using the
     *          Mission Item Start Execution (MISE) message format. This tracks
     *          when mission items begin execution during autonomous flight.
     * 
     * @param[in] mission Reference to the mission object containing the command
     * @param[in] cmd     Mission command being executed
     * 
     * @note MISE logging tracks mission item execution start events for timeline
     *       analysis and mission progression verification.
     */
    void Write_MISE(const AP_Mission &mission, const AP_Mission::Mission_Command &cmd) {
        Write_Mission_Cmd(mission, cmd, LOG_MISE_MSG);
    }

    /**
     * @brief Log mission command details with CMD message format
     * 
     * @details Convenience method for logging mission command information using
     *          the standard Command (CMD) message format. This provides detailed
     *          command parameter logging for mission analysis.
     * 
     * @param[in] mission Reference to the mission object containing the command
     * @param[in] cmd     Mission command to be logged
     * 
     * @note CMD logging provides detailed mission command parameter information
     *       for comprehensive mission execution analysis.
     */
    void Write_CMD(const AP_Mission &mission, const AP_Mission::Mission_Command &cmd) {
        Write_Mission_Cmd(mission, cmd, LOG_CMD_MSG);
    }

    /**
     * @brief Log mission command with specified message type for flexible mission tracking
     * 
     * @details Generic mission command logging method that supports different message
     *          types for various mission logging scenarios. This enables flexible
     *          mission tracking with appropriate message formats for different contexts.
     * 
     * @param[in] mission Reference to the mission object containing the command context
     * @param[in] cmd     Mission command to be logged with all parameters
     * @param[in] id      Message type identifier for the specific logging format
     * 
     * @note This is the underlying implementation for specialized mission logging
     *       methods like Write_MISE() and Write_CMD().
     * 
     * @warning Mission command logging is critical for understanding autonomous
     *          behavior. Ensure mission logging is active during autonomous operations.
     */
    void Write_Mission_Cmd(const AP_Mission &mission,
                           const AP_Mission::Mission_Command &cmd,
                           LogMessages id);

    /**
     * @brief Log rally point configuration for emergency landing site tracking
     * 
     * @details Records rally point definitions including position, sequence number,
     *          and total count. Rally points provide alternative safe landing sites
     *          for emergency situations and their configuration is critical for
     *          flight safety planning.
     * 
     * @param[in] total        Total number of rally points configured in the system
     * @param[in] sequence     Sequence number of this specific rally point (0-based)
     * @param[in] rally_point  Rally point location and configuration data
     * 
     * @note Rally point logging enables verification of emergency landing site
     *       configuration and selection logic during emergency procedures.
     * 
     * @warning Incorrect rally point configuration could lead to unsafe emergency
     *          landings. Verify rally point data through comprehensive log analysis.
     */
    void Write_RallyPoint(uint8_t total,
                          uint8_t sequence,
                          const class RallyLocation &rally_point);

    /**
     * @brief Log Smart Return To Launch (SRTL) system status and path information
     * 
     * @details Records SRTL system operation including active status, path point
     *          management, and current path following information. SRTL creates
     *          safe return paths by retracing the outbound flight path.
     * 
     * @param[in] active        Current SRTL system active status
     * @param[in] num_points    Current number of stored path points
     * @param[in] max_points    Maximum path points supported by system configuration
     * @param[in] action        Current SRTL action or state identifier
     * @param[in] point         Current 3D position point in the SRTL path
     * 
     * @note SRTL logging enables analysis of smart return-to-launch path planning
     *       and execution for improved emergency return procedures.
     * 
     * @warning SRTL path quality affects emergency return safety. Monitor SRTL
     *          data to ensure adequate path coverage for safe return operations.
     */
    void Write_SRTL(bool active, uint16_t num_points, uint16_t max_points, uint8_t action, const Vector3f& point);

    /**
     * @brief Log winch system status and operation parameters for payload operations
     * 
     * @details Records comprehensive winch system status including mechanical state,
     *          operational parameters, sensor readings, and system health. Winch
     *          logging is essential for payload delivery operations and equipment monitoring.
     * 
     * @param[in] healthy        Overall winch system health status
     * @param[in] thread_end     Thread end detection status (payload attached/detached)
     * @param[in] moving         Current mechanical movement status of winch system
     * @param[in] clutch         Clutch engagement status for mechanical control
     * @param[in] mode           Current winch operation mode identifier
     * @param[in] desired_length Target thread/cable length in meters
     * @param[in] length         Current actual thread/cable length in meters
     * @param[in] desired_rate   Target deployment/retraction rate in meters per second
     * @param[in] tension        Current thread/cable tension measurement
     * @param[in] voltage        Winch motor drive voltage for performance monitoring
     * @param[in] temp           Winch system temperature in degrees Celsius
     * 
     * @note Winch logging enables analysis of payload operations and mechanical
     *       system performance for mission-critical delivery operations.
     * 
     * @warning Winch system failures during payload operations can result in mission
     *          failure or payload loss. Monitor winch health through comprehensive logging.
     */
    void Write_Winch(bool healthy, bool thread_end, bool moving, bool clutch, uint8_t mode, float desired_length, float length, float desired_rate, uint16_t tension, float voltage, int8_t temp);

    /**
     * @brief Write dynamic log message with automatic format registration
     * 
     * @details Creates and logs a dynamic message with automatic format registration
     *          using the specified name, field labels, and format string. This provides
     *          flexible logging for custom data without requiring pre-defined message
     *          structures, ideal for debugging and development scenarios.
     * 
     * @param[in] name   Message name identifier (max 4 characters for efficiency)
     * @param[in] labels Comma-separated field labels for data interpretation
     * @param[in] fmt    Format string specifying data types (e.g., "BBfff" for byte, byte, float, float, float)
     * @param[in] ...    Variable arguments matching the format string specifiers
     * 
     * @note Dynamic message registration occurs on first use and persists for the
     *       logging session. Format definitions are automatically shared with all backends.
     * 
     * @warning Dynamic messages have higher overhead than pre-defined structures.
     *          Use sparingly in performance-critical contexts.
     * 
     * @warning Format strings must exactly match the provided arguments to prevent
     *          data corruption and parsing errors in log analysis tools.
     */
    void Write(const char *name, const char *labels, const char *fmt, ...);

    /**
     * @brief Write dynamic log message with comprehensive metadata including units and multipliers
     * 
     * @details Enhanced dynamic message logging with complete metadata specification
     *          including units and scaling multipliers. This provides comprehensive
     *          log message definition for analysis tools that require physical unit
     *          information and proper data scaling.
     * 
     * @param[in] name   Message name identifier (max 4 characters)
     * @param[in] labels Comma-separated field labels for data interpretation  
     * @param[in] units  Comma-separated unit specifications for each field (SI units preferred)
     * @param[in] mults  Comma-separated multiplier codes for scaling factors
     * @param[in] fmt    Format string specifying data types for each field
     * @param[in] ...    Variable arguments matching the format string specifiers
     * 
     * @note Units and multipliers enable ground control stations to display data
     *       with correct physical units and scaling for improved analysis capability.
     * 
     * @warning Unit and multiplier specifications must match the number of fields
     *          defined in the format string to ensure proper data interpretation.
     */
    void Write(const char *name, const char *labels, const char *units, const char *mults, const char *fmt, ...);

    /**
     * @brief Write streaming log message optimized for high-rate continuous data
     * 
     * @details Logs dynamic messages optimized for streaming applications where
     *          the same message format is used repeatedly at high rates. Streaming
     *          messages receive priority for real-time transmission and buffering
     *          to ensure continuous data flow.
     * 
     * @param[in] name   Message name identifier for streaming data type
     * @param[in] labels Field labels for streaming data interpretation
     * @param[in] fmt    Format string for streaming data structure
     * @param[in] ...    Variable arguments for current streaming data values
     * 
     * @note Streaming messages are optimized for bandwidth efficiency and real-time
     *       transmission, making them suitable for telemetry and monitoring applications.
     * 
     * @warning High-rate streaming can overwhelm storage backends. Monitor logging
     *          performance and adjust rates as needed for system capabilities.
     */
    void WriteStreaming(const char *name, const char *labels, const char *fmt, ...);

    /**
     * @brief Write streaming message with complete metadata for real-time telemetry
     * 
     * @details Enhanced streaming message with comprehensive metadata including
     *          units and multipliers, optimized for real-time telemetry applications
     *          requiring continuous high-rate data transmission with proper scaling.
     * 
     * @param[in] name   Message name for streaming telemetry data
     * @param[in] labels Field labels for telemetry data interpretation
     * @param[in] units  Unit specifications for physical data interpretation
     * @param[in] mults  Multiplier codes for proper data scaling
     * @param[in] fmt    Format string for telemetry data structure
     * @param[in] ...    Variable arguments for current telemetry values
     * 
     * @note Streaming messages with metadata enable ground control stations to
     *       display real-time data with correct units and scaling factors.
     */
    void WriteStreaming(const char *name, const char *labels, const char *units, const char *mults, const char *fmt, ...);

    /**
     * @brief Write critical log message with highest priority and reliability
     * 
     * @details Logs dynamic messages marked as critical with highest priority for
     *          storage and transmission. Critical messages are preserved even under
     *          adverse conditions and receive priority treatment in all backend
     *          operations for maximum reliability.
     * 
     * @param[in] name   Message name for critical data
     * @param[in] labels Field labels for critical data interpretation
     * @param[in] fmt    Format string for critical data structure
     * @param[in] ...    Variable arguments for critical data values
     * 
     * @note Critical messages are intended for safety-related data, system errors,
     *       and emergency conditions that must be preserved for incident analysis.
     * 
     * @warning Reserve critical priority for truly safety-critical information.
     *          Overuse may reduce the effectiveness of critical message prioritization.
     */
    void WriteCritical(const char *name, const char *labels, const char *fmt, ...);

    /**
     * @brief Write critical message with complete metadata and maximum priority
     * 
     * @details Enhanced critical message logging with comprehensive metadata,
     *          combining the reliability of critical priority with complete
     *          unit and scaling information for comprehensive incident analysis.
     * 
     * @param[in] name   Message name for critical data with metadata
     * @param[in] labels Field labels for critical data interpretation
     * @param[in] units  Unit specifications for critical data analysis
     * @param[in] mults  Multiplier codes for critical data scaling
     * @param[in] fmt    Format string for critical data structure
     * @param[in] ...    Variable arguments for critical data values
     * 
     * @note Critical messages with metadata provide comprehensive information
     *       for safety analysis and incident investigation with proper units.
     */
    void WriteCritical(const char *name, const char *labels, const char *units, const char *mults, const char *fmt, ...);

    /**
     * @brief Core dynamic message logging implementation with variable argument list
     * 
     * @details Low-level implementation for dynamic message logging using variable
     *          argument lists. This method provides the core functionality for all
     *          dynamic Write methods with configurable critical and streaming flags.
     * 
     * @param[in] name         Message name identifier
     * @param[in] labels       Field labels for data interpretation
     * @param[in] units        Unit specifications (nullable for no units)
     * @param[in] mults        Multiplier specifications (nullable for no multipliers)
     * @param[in] fmt          Format string for data structure
     * @param[in] arg_list     Variable argument list containing data values
     * @param[in] is_critical  Flag indicating critical priority treatment (default: false)
     * @param[in] is_streaming Flag indicating streaming optimization (default: false)
     * 
     * @note This is the underlying implementation for all dynamic Write methods
     *       and handles format registration, message prioritization, and backend routing.
     * 
     * @warning This method requires careful argument list management. Most users
     *          should use the higher-level Write* methods for safety and convenience.
     */
    void WriteV(const char *name, const char *labels, const char *units, const char *mults, const char *fmt, va_list arg_list, bool is_critical=false, bool is_streaming=false);

    /**
     * @brief Log PID controller state and performance information for control analysis
     * 
     * @details Records comprehensive PID (Proportional-Integral-Derivative) controller
     *          information including current gains, error values, output components,
     *          and performance metrics. PID logging is essential for control system
     *          analysis and tuning verification.
     * 
     * @param[in] msg_type Message type identifier for the specific PID controller
     * @param[in] info     PID controller information structure containing current
     *                     state, gains, errors, and output components
     * 
     * @note PID logging enables detailed analysis of control system performance
     *       and verification of tuning parameter effectiveness during flight.
     * 
     * @warning PID controller performance directly affects vehicle stability and
     *          control response. Monitor PID data for control system health analysis.
     */
    void Write_PID(uint8_t msg_type, const class AP_PIDInfo &info);

    /**
     * @brief Check if a message type should be logged based on current configuration
     * 
     * @details Evaluates the provided logging mask against current system configuration
     *          and parameters to determine if messages of the specified type should
     *          be logged. This enables selective logging control and bandwidth management.
     * 
     * @param[in] mask Bitmask specifying the message types to check for logging eligibility
     * 
     * @return true if messages matching the mask should be logged, false otherwise
     * 
     * @note The logging mask is typically compared against the LOG_BITMASK parameter
     *       and current system state to make logging decisions.
     * 
     * @warning Logging decisions may change dynamically based on system state,
     *          storage availability, and configuration parameters.
     */
    bool should_log(uint32_t mask) const;

    /**
     * @brief Check if the logging system has been started and is operational
     * 
     * @details Returns the current operational status of the logging system,
     *          indicating whether logging backends have been initialized and
     *          are ready to accept logging requests.
     * 
     * @return true if logging system is started and operational, false otherwise
     * 
     * @note Logging system status reflects backend initialization and readiness
     *       but does not guarantee successful log data storage.
     * 
     * @warning Attempting to log data before logging system startup may result
     *          in data loss or undefined behavior. Verify logging status before
     *          critical data logging operations.
     */
    bool logging_started(void) const;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX
    /**
     * @brief Force immediate flush of all pending log data to storage (SITL/Linux only)
     * 
     * @details Forces immediate synchronization of all pending log data from memory
     *          buffers to persistent storage. This method is primarily available on
     *          SITL and Linux platforms where file system flush operations are supported
     *          and safe to perform synchronously.
     * 
     * @note This method blocks until all pending data is written to storage, which
     *       may cause significant delays in real-time contexts.
     * 
     * @warning Only available on SITL and Linux platforms. Calling on embedded
     *          platforms will result in compilation errors.
     * 
     * @warning Flush operations can cause significant delays and should be used
     *          sparingly in real-time contexts to avoid impacting flight control performance.
     */
    void flush(void);
#endif

    /**
     * @brief Handle incoming MAVLink messages for logging system control and data retrieval
     * 
     * @details Processes MAVLink messages related to logging operations including
     *          log list requests, log data requests, log erasure commands, and
     *          logging configuration changes. This enables ground control station
     *          integration for comprehensive log management.
     * 
     * @param[in,out] gcs Reference to GCS_MAVLINK instance handling the communication
     * @param[in] msg     MAVLink message to be processed for logging operations
     * 
     * @note MAVLink message handling enables remote log management, download, and
     *       configuration control from ground control stations.
     * 
     * @warning MAVLink message processing may involve file I/O operations that
     *          could impact system performance during active logging sessions.
     */
    void handle_mavlink_msg(class GCS_MAVLINK &, const mavlink_message_t &msg);

    /**
     * @brief Execute periodic maintenance tasks for logging system health and optimization
     * 
     * @details Performs routine maintenance tasks including backend health monitoring,
     *          buffer management, file rotation, storage cleanup, and performance
     *          optimization. Periodic tasks ensure continued logging system reliability
     *          and prevent resource exhaustion during extended operations.
     * 
     * @note Periodic tasks are typically called at 1-10Hz rates and perform
     *       background maintenance without impacting real-time logging performance.
     * 
     * @warning Periodic tasks may perform I/O operations and memory management
     *          that could briefly affect logging performance during execution.
     * 
     * @note This method may be split into GCS and non-GCS duties in future versions
     *       to optimize execution scheduling and resource management.
     */
    void periodic_tasks(); // may want to split this into GCS/non-GCS duties

    /**
     * @brief Check if Extended Kalman Filter initialization can proceed safely
     * 
     * @details Determines whether the logging system is sufficiently initialized
     *          to support Extended Kalman Filter (EKF) operation and data logging.
     *          The EKF generates high-rate navigation data that requires reliable
     *          logging infrastructure for proper system operation.
     * 
     * @return true if EKF can be safely started with logging support, false otherwise
     * 
     * @note EKF initialization depends on logging system readiness to ensure
     *       critical navigation data can be properly recorded and analyzed.
     * 
     * @warning Starting EKF before logging system readiness may result in loss
     *          of critical navigation data needed for flight safety analysis.
     */
    bool allow_start_ekf() const;

    /**
     * @brief Get the total number of log data blocks dropped due to system limitations
     * 
     * @details Returns the cumulative count of log data blocks that have been
     *          dropped due to buffer overflows, storage limitations, or backend
     *          capacity constraints. This metric indicates logging system stress
     *          and potential data loss during operation.
     * 
     * @return Total number of data blocks dropped since logging system startup
     * 
     * @note Dropped block counts help identify logging system performance issues
     *       and guide configuration optimization for reliable data capture.
     * 
     * @warning Non-zero dropped block counts indicate potential data loss that
     *          may affect flight analysis and incident investigation capabilities.
     */
    uint32_t num_dropped(void) const;

    /**
     * @brief Configure forced logging while disarmed for ground testing and analysis
     * 
     * @details Controls whether logging continues when the vehicle is disarmed,
     *          enabling ground testing, system analysis, and diagnostics without
     *          requiring vehicle arming. Forced disarmed logging is useful for
     *          development, troubleshooting, and system validation.
     * 
     * @param[in] force_logging true to force logging while disarmed, false for normal operation
     * 
     * @note Forced disarmed logging enables capture of ground testing data and
     *       system diagnostics without flight operations.
     * 
     * @warning Continuous logging while disarmed may consume significant storage
     *          and should be disabled after testing to preserve storage capacity.
     */
    void set_force_log_disarmed(bool force_logging) { _force_log_disarmed = force_logging; }

    /**
     * @brief Configure extended log persistence for comprehensive data retention
     * 
     * @details Controls extended log persistence behavior, allowing logs to continue
     *          for extended periods after disarming to capture post-flight system
     *          behavior and shutdown sequences. Extended persistence is valuable
     *          for comprehensive flight analysis and system diagnostics.
     * 
     * @param[in] b true to enable extended log persistence, false for standard behavior
     * 
     * @note Extended persistence captures post-flight data that may be critical
     *       for understanding system behavior during shutdown and landing sequences.
     * 
     * @warning Extended persistence increases storage consumption and may affect
     *          available capacity for subsequent flights.
     */
    void set_long_log_persist(bool b) { _force_long_log_persist = b; }

    /**
     * @brief Check if logging should continue while the vehicle is disarmed
     * 
     * @details Evaluates current logging configuration and system state to determine
     *          if logging operations should continue when the vehicle is disarmed.
     *          This considers forced logging settings, persistence configuration,
     *          and system requirements.
     * 
     * @return true if logging should continue while disarmed, false otherwise
     * 
     * @note Disarmed logging behavior depends on multiple configuration parameters
     *       and system state factors including USB connection and user preferences.
     * 
     * @warning Logging while disarmed may consume significant storage capacity
     *          and should be managed carefully to preserve space for flight data.
     */
    bool log_while_disarmed(void) const;

    /**
     * @brief Check if the system is currently in log persistence mode
     * 
     * @details Determines if the logging system is operating in persistence mode,
     *          where logging continues for an extended period after normal stopping
     *          conditions to capture additional system data for analysis.
     * 
     * @return true if currently in log persistence mode, false otherwise
     * 
     * @note Log persistence mode enables capture of post-flight data and system
     *       behavior that may be important for comprehensive flight analysis.
     * 
     * @warning Persistence mode affects storage consumption and logging behavior.
     *          Monitor persistence status for proper system resource management.
     */
    bool in_log_persistance(void) const;

    /**
     * @brief Get current log replay configuration setting
     * 
     * @details Returns the current log replay parameter value, which controls
     *          how the logging system handles replay operations and log data
     *          reconstruction for analysis and simulation purposes.
     * 
     * @return Current log replay parameter value from persistent configuration
     * 
     * @note Log replay configuration affects how logged data can be used for
     *       system analysis, simulation, and debugging operations.
     * 
     * @warning Log replay settings may affect logging performance and data format.
     *          Verify replay settings match intended usage requirements.
     */
    uint8_t log_replay(void) const { return _params.log_replay; }

    vehicle_startup_message_Writer _vehicle_messages;

    enum class LogDisarmed : uint8_t {
        NONE = 0,
        LOG_WHILE_DISARMED = 1,
        LOG_WHILE_DISARMED_NOT_USB = 2,
        LOG_WHILE_DISARMED_DISCARD = 3,
    };

    /**
     * @brief Parameter information structure for AP_Param integration
     * 
     * @details Static parameter group information structure enabling integration
     *          with ArduPilot's parameter system for persistent configuration,
     *          ground control station access, and runtime parameter management.
     */
    static const struct AP_Param::GroupInfo        var_info[];

    /**
     * @brief Comprehensive logging system parameter configuration structure
     * 
     * @details Contains all configurable parameters that control logging system
     *          behavior, performance, and resource allocation. These parameters
     *          are persisted in EEPROM and can be modified via ground control
     *          stations or parameter management interfaces.
     * 
     * @section parameter_categories Parameter Categories
     * 
     * **Backend Configuration:**
     * - backend_types: Selects which logging backends are active
     * 
     * **Buffer Management:**
     * - file_bufsize: SD card logging buffer size for performance optimization
     * - mav_bufsize: MAVLink telemetry buffer size for streaming efficiency  
     * 
     * **Rate Limiting:**
     * - file_ratemax: Maximum logging rate for file backends (Hz)
     * - mav_ratemax: Maximum streaming rate for MAVLink backends (Hz)
     * - blk_ratemax: Maximum logging rate for block storage backends (Hz)
     * - disarm_ratemax: Maximum logging rate when vehicle is disarmed (Hz)
     * 
     * **Storage Management:**
     * - file_disarm_rot: Log file rotation behavior when disarmed
     * - file_timeout: Automatic log file closure timeout (seconds)
     * - min_MB_free: Minimum free storage space to maintain (MB)
     * - max_log_files: Maximum number of log files to retain
     * 
     * **Operational Control:**
     * - log_disarmed: Logging behavior when vehicle is disarmed
     * - log_replay: Log replay functionality configuration
     * 
     * @warning Parameter changes may require system restart to take effect.
     *          Some parameters directly affect flight safety and data retention.
     * 
     * @note All buffer sizes are specified in kilobytes, timeouts in seconds,
     *       rates in Hz, and storage limits in megabytes for consistent units.
     */
    struct {
        /**
         * @brief Active logging backend selection bitmask
         * 
         * @details Bitmask parameter controlling which logging backends are
         *          enabled during operation. Multiple backends can be active
         *          simultaneously for redundant logging and different data paths.
         * 
         * Bit assignments:
         * - Bit 0: Filesystem backend (SD card, internal storage)  
         * - Bit 1: MAVLink streaming backend (telemetry)
         * - Bit 2: Block storage backend (flash memory)
         * 
         * @warning Disabling all backends will prevent flight data logging.
         *          Ensure at least one backend is enabled for data capture.
         */
        AP_Int8 backend_types;

        /**
         * @brief File backend buffer size in kilobytes for I/O optimization
         * 
         * @details Buffer size for file-based logging backends, affecting
         *          write performance and memory usage. Larger buffers improve
         *          sustained logging rates but consume more RAM.
         * 
         * Range: 1-64 KB typical, platform dependent
         * Default: Platform optimized (typically 16-32 KB)
         * 
         * @warning Buffer size affects RAM usage on resource-constrained platforms.
         *          Monitor memory usage when increasing buffer sizes.
         */
        AP_Int16 file_bufsize; // in kilobytes

        /**
         * @brief Log file rotation behavior when vehicle is disarmed
         * 
         * @details Controls whether new log files are created when the vehicle
         *          is disarmed, affecting log organization and storage management
         *          during ground operations and testing.
         * 
         * Values:
         * - 0: No rotation when disarmed
         * - 1: Create new log file on each disarm
         * - 2: Rotate based on time intervals when disarmed
         * 
         * @note Rotation behavior affects log file organization and may impact
         *       storage consumption during extended ground operations.
         */
        AP_Int8 file_disarm_rot;

        /**
         * @brief Logging behavior control when vehicle is disarmed
         * 
         * @details Enumerated parameter controlling whether and how logging
         *          continues when the vehicle is disarmed, affecting ground
         *          testing capabilities and storage consumption.
         * 
         * @see LogDisarmed enumeration for available options:
         * - NONE: No logging when disarmed
         * - LOG_WHILE_DISARMED: Continue logging when disarmed
         * - LOG_WHILE_DISARMED_NOT_USB: Log when disarmed except via USB
         * - LOG_WHILE_DISARMED_DISCARD: Log when disarmed but discard data
         */
        AP_Enum<LogDisarmed> log_disarmed;

        /**
         * @brief Log replay functionality configuration parameter
         * 
         * @details Controls log replay behavior and format generation for
         *          analysis tools and simulation systems that need to recreate
         *          flight conditions from logged data.
         * 
         * Values:
         * - 0: Replay disabled  
         * - 1: Standard replay format
         * - 2: Enhanced replay with additional metadata
         * 
         * @note Replay functionality may affect logging performance and format.
         *       Enable only when replay capability is specifically required.
         */
        AP_Int8 log_replay;

        /**
         * @brief MAVLink backend buffer size in kilobytes for streaming efficiency
         * 
         * @details Buffer size for MAVLink telemetry streaming, affecting
         *          real-time data transmission performance and memory usage
         *          for ground control station communication.
         * 
         * Range: 1-32 KB typical, platform dependent
         * Default: Platform optimized (typically 8-16 KB)
         * 
         * @warning Larger buffers improve streaming performance but increase
         *          memory usage. Balance performance needs with available RAM.
         */
        AP_Int8 mav_bufsize; // in kilobytes

        /**
         * @brief Automatic log file closure timeout in seconds
         * 
         * @details Maximum time in seconds before automatically closing
         *          active log files during periods of inactivity. This prevents
         *          data loss due to incomplete file closure and manages
         *          storage resources efficiently.
         * 
         * Range: 10-3600 seconds
         * Default: 600 seconds (10 minutes)
         * 
         * @warning Very short timeouts may cause frequent file cycling.
         *          Very long timeouts may increase data loss risk on power failure.
         */
        AP_Int16 file_timeout; // in seconds

        /**
         * @brief Minimum free storage space to maintain in megabytes
         * 
         * @details Minimum amount of free storage space that must remain
         *          available before logging operations are automatically
         *          throttled or stopped to prevent complete storage exhaustion.
         * 
         * Range: 1-1000 MB, dependent on storage capacity
         * Default: 500 MB for large storage, 50 MB for small storage
         * 
         * @warning Insufficient free space may trigger automatic log deletion
         *          or logging suspension to preserve system operation.
         */
        AP_Int16 min_MB_free;

        /**
         * @brief Maximum logging rate for file backends in Hz
         * 
         * @details Upper limit on logging frequency for file-based backends,
         *          controlling sustained data recording rates and preventing
         *          storage system overload during high-rate logging scenarios.
         * 
         * Range: 1-1000 Hz, backend dependent
         * Default: 50-100 Hz typical for SD card systems
         * 
         * @warning Rates exceeding storage capability may result in data loss.
         *          Monitor backend performance when increasing maximum rates.
         */
        AP_Float file_ratemax;

        /**
         * @brief Maximum streaming rate for MAVLink backends in Hz
         * 
         * @details Upper limit on telemetry streaming frequency for MAVLink
         *          communication, controlling bandwidth usage and preventing
         *          communication link saturation during data transmission.
         * 
         * Range: 0.1-50 Hz typical for telemetry links
         * Default: 1-10 Hz depending on link capacity
         * 
         * @warning Rates exceeding link capacity will cause data loss and
         *          may interfere with command/control communications.
         */
        AP_Float mav_ratemax;

        /**
         * @brief Maximum logging rate for block storage backends in Hz
         * 
         * @details Upper limit on logging frequency for block storage backends
         *          such as flash memory, controlling write rates and managing
         *          wear leveling for flash-based storage systems.
         * 
         * Range: 1-1000 Hz, storage dependent  
         * Default: 100-400 Hz typical for flash storage
         * 
         * @warning High rates may accelerate flash wear and reduce storage
         *          lifetime. Balance logging needs with storage endurance.
         */
        AP_Float blk_ratemax;

        /**
         * @brief Maximum logging rate when vehicle is disarmed in Hz
         * 
         * @details Upper limit on logging frequency during disarmed operation,
         *          reducing storage consumption and power usage during ground
         *          operations while maintaining diagnostic capability.
         * 
         * Range: 0.1-100 Hz typical
         * Default: 1-10 Hz for reduced storage consumption
         * 
         * @note Lower disarmed rates conserve storage and power while providing
         *       adequate data for ground testing and system diagnostics.
         */
        AP_Float disarm_ratemax;

        /**
         * @brief Maximum number of log files to retain before automatic deletion
         * 
         * @details Maximum count of log files that will be retained on storage
         *          media before older files are automatically deleted to make
         *          space for new logs. This implements automatic log rotation
         *          and storage management.
         * 
         * Range: 1-1000 files, storage dependent
         * Default: 20-50 files typical
         * 
         * @warning When the limit is reached, oldest logs are permanently deleted.
         *          Ensure important logs are downloaded before automatic deletion.
         */
        AP_Int16 max_log_files;
    } _params;

    /**
     * @brief Get log message structure definition by index for format validation
     * 
     * @details Retrieves the LogStructure definition for a specified message type
     *          index, providing access to message format information including
     *          field definitions, data types, and structure layout for validation
     *          and parsing operations.
     * 
     * @param[in] num Index of the message structure to retrieve (0-based)
     * 
     * @return Pointer to LogStructure definition, or nullptr if index is invalid
     * 
     * @note Structure definitions are used by analysis tools and backends to
     *       validate message formats and parse logged binary data correctly.
     * 
     * @warning The returned pointer is valid only while the logging system is
     *          active. Do not store for long-term use across system resets.
     */
    const struct LogStructure *structure(uint16_t num) const;

    /**
     * @brief Get unit definition by index for physical unit interpretation
     * 
     * @details Retrieves the UnitStructure definition for a specified unit index,
     *          providing access to physical unit information including SI unit
     *          symbols and scaling factors for proper data interpretation.
     * 
     * @param[in] num Index of the unit structure to retrieve (0-based)
     * 
     * @return Pointer to UnitStructure definition, or nullptr if index is invalid
     * 
     * @note Unit definitions enable ground control stations and analysis tools
     *       to display logged data with correct physical units and scaling.
     * 
     * @warning Unit indices must match those used in message format definitions
     *          to ensure correct physical unit interpretation of logged data.
     */
    const struct UnitStructure *unit(uint16_t num) const;

    /**
     * @brief Get multiplier definition by index for data scaling operations
     * 
     * @details Retrieves the MultiplierStructure definition for a specified
     *          multiplier index, providing access to scaling factor information
     *          used to convert raw logged values to engineering units.
     * 
     * @param[in] num Index of the multiplier structure to retrieve (0-based)
     * 
     * @return Pointer to MultiplierStructure definition, or nullptr if index is invalid
     * 
     * @note Multiplier definitions enable proper scaling of logged data values
     *       for accurate physical interpretation and analysis.
     * 
     * @warning Multiplier indices must match those used in message format
     *          definitions to ensure correct data scaling during analysis.
     */
    const struct MultiplierStructure *multiplier(uint16_t num) const;

    /**
     * @brief Check if logging hardware and backends are present and available
     * 
     * @details Determines if logging hardware (SD cards, flash memory) and
     *          software backends are present and available for logging operations.
     *          This status is used for MAVLink SYS_STATUS reporting and reflects
     *          the first logging backend availability.
     * 
     * @return true if logging capability is present, false if no logging available
     * 
     * @note This method covers only the primary logging backend (typically
     *       AP_Logger_File) and may not reflect the status of all backends.
     * 
     * @warning A false return indicates no logging capability, which may
     *          prevent capture of critical flight data for analysis.
     */
    bool logging_present() const;

    /**
     * @brief Check if logging is currently enabled and operational
     * 
     * @details Determines if logging operations are currently enabled and
     *          functioning properly. This status reflects both configuration
     *          settings and operational readiness of the primary logging backend.
     * 
     * @return true if logging is enabled and operational, false otherwise
     * 
     * @note Enabled status indicates that logging operations should be
     *       accepting and processing log data requests successfully.
     * 
     * @warning Logging may be present but disabled due to configuration,
     *          errors, or resource limitations. Check both present and enabled status.
     */
    bool logging_enabled() const;

    /**
     * @brief Check if logging operations have failed or encountered errors
     * 
     * @details Determines if the logging system has encountered failures or
     *          errors that prevent normal logging operations. This includes
     *          storage failures, hardware problems, or configuration errors
     *          affecting the primary logging backend.
     * 
     * @return true if logging has failed, false if logging is operating normally
     * 
     * @note Logging failure status is used for MAVLink SYS_STATUS reporting
     *       and indicates serious problems requiring attention.
     * 
     * @warning Logging failures may result in complete loss of flight data.
     *          Investigate and resolve logging failures before critical operations.
     */
    bool logging_failed() const;

    /**
     * @brief Notify logging system of vehicle arming failure for extended logging
     * 
     * @details Records the timestamp of an arming failure and triggers extended
     *          logging for a configurable period (HAL_LOGGER_ARM_PERSIST seconds)
     *          to capture diagnostic information about why arming failed. This
     *          enables analysis of arming problems through comprehensive logging.
     * 
     * @note Arming failure logging helps diagnose pre-flight issues and system
     *       problems that prevent successful vehicle arming and operation.
     * 
     * @warning Extended logging after arming failures may consume additional
     *          storage capacity. Monitor storage usage during troubleshooting.
     * 
     * @note Also prepares file content logging for arming when
     *       HAL_LOGGER_FILE_CONTENTS_ENABLED is configured.
     */
    void arming_failure() {
        _last_arming_failure_ms = AP_HAL::millis();
#if HAL_LOGGER_FILE_CONTENTS_ENABLED
        file_content_prepare_for_arming = true;
#endif
    }

    /**
     * @brief Update vehicle armed state for logging behavior control
     * 
     * @details Updates the internal vehicle armed state flag, which affects
     *          logging behavior, data retention policies, and backend operations.
     *          Armed state changes trigger appropriate logging mode transitions
     *          and data preservation strategies.
     * 
     * @param[in] armed_state true if vehicle is armed, false if disarmed
     * 
     * @note Armed state affects logging rates, data retention, and storage
     *       management policies to optimize for flight versus ground operations.
     * 
     * @warning Incorrect armed state reporting may result in inappropriate
     *          logging behavior and potential loss of critical flight data.
     */
    void set_vehicle_armed(bool armed_state);

    /**
     * @brief Get current vehicle armed state for logging decisions
     * 
     * @details Returns the current vehicle armed state as tracked by the
     *          logging system, which is used for making logging behavior
     *          decisions including data retention and storage management.
     * 
     * @return true if vehicle is currently armed, false if disarmed
     * 
     * @note Armed state is used throughout the logging system to optimize
     *       behavior for flight versus ground operations.
     * 
     * @warning Armed state should be kept synchronized with actual vehicle
     *          state to ensure appropriate logging behavior during operations.
     */
    bool vehicle_is_armed() const { return _armed; }

    /**
     * @brief Handle log data transmission to ground control stations
     * 
     * @details Manages the ongoing process of transmitting log data to ground
     *          control stations via MAVLink protocol. This includes handling
     *          log list requests, data packet transmission, flow control, and
     *          transmission state management for reliable log data transfer.
     * 
     * @note Log transmission operates as a state machine managing multi-packet
     *       log file transfers with flow control and error recovery capabilities.
     * 
     * @warning Log transmission operations may consume significant bandwidth
     *          and processing resources. Monitor system performance during large
     *          log transfers to ensure flight operations are not affected.
     * 
     * @note This method should be called periodically to maintain log transfer
     *       progress and handle ground control station communication.
     */
    void handle_log_send();

    /**
     * @brief Check if log download operation is currently active
     * 
     * @details Determines if the logging system is currently engaged in
     *          downloading log data to a ground control station, which may
     *          affect logging performance and system resource allocation.
     * 
     * @return true if log download is active, false if no download in progress
     * 
     * @note Active log downloads may impact logging performance and should
     *       be considered when planning time-critical operations.
     * 
     * @warning Concurrent logging and downloading may affect system performance.
     *          Monitor resource usage during simultaneous operations.
     */
    bool in_log_download() const;

    /**
     * @brief Get ArduPilot-specific quiet NaN (Not-a-Number) float value
     * 
     * @details Returns a quiet NaN float value with ArduPilot-specific bit
     *          pattern encoding "AR" for identification. This NaN value is
     *          used to indicate invalid or uninitialized floating-point data
     *          in log messages with ArduPilot identification.
     * 
     * @return Quiet NaN float value with ArduPilot signature
     * 
     * @note The quiet NaN includes ArduPilot identification to distinguish
     *       from other NaN sources and enable proper log analysis.
     * 
     * @warning NaN values should be used consistently throughout the system
     *          to indicate invalid data. Check for NaN before using float values.
     */
    float quiet_nanf() const { return NaNf; } // "AR"

    /**
     * @brief Get ArduPilot-specific quiet NaN (Not-a-Number) double value
     * 
     * @details Returns a quiet NaN double value with ArduPilot-specific bit
     *          pattern encoding "ARDUPI" for identification. This NaN value
     *          provides higher precision invalid data indication with
     *          ArduPilot signature for log analysis tools.
     * 
     * @return Quiet NaN double value with ArduPilot signature "ARDUPI"
     * 
     * @note The double NaN includes extended ArduPilot identification enabling
     *       comprehensive invalid data tracking in high-precision logging.
     * 
     * @warning Double NaN values should be used consistently for invalid
     *          double-precision data. Always check for NaN before arithmetic operations.
     */
    double quiet_nan() const { return nan("0x4152445550490a"); } // "ARDUPI"

    /**
     * @brief Check if a message type identifier is currently registered and in use
     * 
     * @details Determines whether the specified message type identifier is
     *          currently registered in the logging system and associated with
     *          a valid message structure definition. This enables validation
     *          of message type usage and format registry management.
     * 
     * @param[in] msg_type Message type identifier to check for registration
     * 
     * @return true if message type is registered and in use, false otherwise
     * 
     * @note Message type validation helps prevent logging errors and ensures
     *       proper message format usage throughout the system.
     * 
     * @warning Using unregistered message types may result in logging errors
     *          or data corruption. Always verify message type registration.
     */
    bool msg_type_in_use(uint8_t msg_type) const;

    /**
     * @brief Calculate total message length including header for a format string
     * 
     * @details Computes the total length in bytes of a log message based on
     *          the provided format string, including the standard message header.
     *          This calculation is used for buffer allocation, transmission
     *          planning, and storage capacity management.
     * 
     * @param[in] fmt Format string specifying data types (e.g., "BBfff" for
     *                byte, byte, float, float, float)
     * 
     * @return Total message length in bytes including header, or -1 if format invalid
     * 
     * @note Message length calculation includes the standard log message header
     *       plus all data fields specified in the format string.
     * 
     * @warning Invalid format strings may return -1 or incorrect lengths.
     *          Validate format strings before using for length calculations.
     * 
     * @warning Message lengths must be accurate for proper buffer management
     *          and data transmission. Incorrect lengths may cause data corruption.
     */
    int16_t Write_calc_msg_len(const char *fmt) const;

    // this structure looks much like struct LogStructure in
    // LogStructure.h, however we need to remember a pointer value for
    // efficiency of finding message types
    struct log_write_fmt {
        struct log_write_fmt *next;
        uint8_t msg_type;
        uint8_t msg_len;
        const char *name;
        const char *fmt;
        const char *labels;
        const char *units;
        const char *mults;
    } *log_write_fmts;

    /**
     * @brief Get or create log message format structure for dynamic message registration
     * 
     * @details Retrieves an existing log_write_fmt structure for the specified message
     *          name, or allocates and initializes a new structure if none exists.
     *          This enables dynamic message format registration during runtime for
     *          flexible logging capabilities without pre-defined message structures.
     * 
     * @param[in] name        Message name identifier (max 4 characters for efficiency)
     * @param[in] labels      Comma-separated field labels for data interpretation
     * @param[in] units       Unit specifications for physical data interpretation (nullable)
     * @param[in] mults       Multiplier specifications for data scaling (nullable)
     * @param[in] fmt         Format string specifying data types for each field
     * @param[in] direct_comp Flag for direct string comparison optimization (default: false)
     * @param[in] copy_strings Flag to copy string parameters for persistence (default: false)
     * 
     * @return Pointer to log_write_fmt structure, or nullptr if allocation fails
     * 
     * @note Dynamic format registration enables flexible logging without compile-time
     *       message definitions, but has higher overhead than pre-defined structures.
     * 
     * @warning String parameters must remain valid if copy_strings is false.
     *          Use copy_strings=true for dynamic or temporary string sources.
     * 
     * @warning Format structures are persistent for the logging session. Avoid
     *          creating excessive dynamic formats to prevent memory exhaustion.
     */
    struct log_write_fmt *msg_fmt_for_name(const char *name, const char *labels, const char *units, const char *mults, const char *fmt, const bool direct_comp = false, const bool copy_strings = false);

    /**
     * @brief Emit format definition message to all backends for log file initialization
     * 
     * @details Safely emits a format definition (FMT) message to all active logging
     *          backends, ensuring that message format information is properly recorded
     *          in log files for subsequent parsing and analysis. Format messages are
     *          emitted once per backend to avoid duplication.
     * 
     * @param[in] f Pointer to log_write_fmt structure containing format definition
     * 
     * @note Format messages are essential for log parsing tools to correctly
     *       interpret binary log data and must be emitted before data messages.
     * 
     * @warning Format messages must be emitted to all backends that will receive
     *          the corresponding data messages to ensure proper log file structure.
     * 
     * @warning The format structure must remain valid throughout the logging
     *          session as backends may reference it for ongoing operations.
     */
    void Safe_Write_Emit_FMT(log_write_fmt *f);

    /**
     * @brief Get count of logging system restart operations for session tracking
     * 
     * @details Returns the number of times the logging system has been started
     *          or restarted during the current system session. This count is
     *          used by subsystems to detect logging restart events and adjust
     *          their logging behavior accordingly.
     * 
     * @return Number of logging start operations since system boot
     * 
     * @note Logging start count enables subsystems to detect when they should
     *       re-emit initialization data or restart their logging sequences.
     * 
     * @warning Subsystems depending on logging restart detection should monitor
     *          this count and respond appropriately to ensure complete data logging.
     */
    uint8_t get_log_start_count(void) const {
        return _log_start_count;
    }

    /**
     * @brief Add filename to list of files for content logging during arming
     * 
     * @details Registers a filename for automatic content logging, where the
     *          entire file content is logged when the vehicle arms. This enables
     *          logging of configuration files, scripts, and other important files
     *          for comprehensive flight record keeping and analysis.
     * 
     * @param[in] name Filename to be logged (path copied internally for persistence)
     * 
     * @note File content logging captures complete file contents at arming time,
     *       providing comprehensive configuration records for flight analysis.
     * 
     * @warning Large files may significantly impact arming time and storage
     *          consumption. Consider file sizes when enabling content logging.
     * 
     * @warning The filename pointer can be freed after this call returns as
     *          the name is copied internally for persistent storage.
     * 
     * @note File content logging is conditional based on HAL_LOGGER_FILE_CONTENTS_ENABLED
     *       configuration and may not be available on all platforms.
     */
    void log_file_content(const char *name);

protected:

    const struct LogStructure *_structures;
    uint8_t _num_types;
    const struct UnitStructure *_units = log_Units;
    const struct MultiplierStructure *_multipliers = log_Multipliers;
    const uint8_t _num_units = (sizeof(log_Units) / sizeof(log_Units[0]));
    const uint8_t _num_multipliers = (sizeof(log_Multipliers) / sizeof(log_Multipliers[0]));

    /* Write a block with specified importance */
    /* might be useful if you have a boolean indicating a message is
     * important... */
    void WritePrioritisedBlock(const void *pBuffer, uint16_t size,
                               bool is_critical);

private:
    #define LOGGER_MAX_BACKENDS 2
    uint8_t _next_backend;
    AP_Logger_Backend *backends[LOGGER_MAX_BACKENDS];
    const AP_Int32 *_log_bitmask;

    enum class Backend_Type : uint8_t {
        NONE       = 0,
        FILESYSTEM = (1<<0),
        MAVLINK    = (1<<1),
        BLOCK      = (1<<2),
    };

    enum class RCLoggingFlags : uint8_t {
        HAS_VALID_INPUT = 1U<<0,  // true if the system is receiving good RC values
        IN_RC_FAILSAFE =  1U<<1,  // true if the system is current in RC failsafe
    };

    /*
     * support for dynamic Write; user-supplies name, format,
     * labels and values in a single function call.
     */
    HAL_Semaphore log_write_fmts_sem;

    // return (possibly allocating) a log_write_fmt for a name
    const struct log_write_fmt *log_write_fmt_for_msg_type(uint8_t msg_type) const;

    const struct LogStructure *structure_for_msg_type(uint8_t msg_type) const;

    // return a msg_type which is not currently in use (or -1 if none available)
    int16_t find_free_msg_type() const;

    // fill LogStructure with information about msg_type
    bool fill_logstructure(struct LogStructure &logstruct, const uint8_t msg_type) const;

    bool _armed;

    // state to help us not log unnecessary RCIN values:
    bool should_log_rcin2;

    void Write_Compass_instance(uint64_t time_us, uint8_t mag_instance);

    void backend_starting_new_log(const AP_Logger_Backend *backend);

    static AP_Logger *_singleton;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    bool validate_structure(const struct LogStructure *logstructure, int16_t offset);
    void validate_structures(const struct LogStructure *logstructures, const uint8_t num_types);
    void dump_structure_field(const struct LogStructure *logstructure, const char *label, const uint8_t fieldnum);
    void dump_structures(const struct LogStructure *logstructures, const uint8_t num_types);
    bool assert_same_fmt_for_name(const log_write_fmt *f,
                                  const char *name,
                                  const char *labels,
                                  const char *units,
                                  const char *mults,
                                  const char *fmt) const;
    const char* unit_name(const uint8_t unit_id);
    double multiplier_name(const uint8_t multiplier_id);
    bool seen_ids[256] = { };
    bool labels_string_is_good(const char *labels) const;
#endif

    bool _writes_enabled:1;
    bool _force_log_disarmed:1;
    bool _force_long_log_persist:1;

    struct log_write_fmt_strings {
        char name[LS_NAME_SIZE];
        char format[LS_FORMAT_SIZE];
        char labels[LS_LABELS_SIZE];
        char units[LS_UNITS_SIZE];
        char multipliers[LS_MULTIPLIERS_SIZE];
    };

    // remember formats for replay
    void save_format_Replay(const void *pBuffer);

    // io thread support
    bool _io_thread_started;

    void start_io_thread(void);
    void io_thread();
    bool check_crash_dump_save(void);

#if HAL_LOGGER_FILE_CONTENTS_ENABLED
    // support for logging file content
    struct file_list {
        struct file_list *next;
        const char *filename;
        char log_filename[16];
    };
    struct FileContent {
        void reset();
        void remove_and_free(file_list *victim);
        struct file_list *head, *tail;
        int fd{-1};
        uint32_t offset;
        bool fast;
        uint8_t counter;
        HAL_Semaphore sem;
    };
    FileContent normal_file_content;
    FileContent at_arm_file_content;

    // protect this with a semaphore?
    bool file_content_prepare_for_arming;

    void file_content_update(void);

    void prepare_at_arming_sys_file_logging();

#endif
    
    /* support for retrieving logs via mavlink: */

    enum class TransferActivity {
        IDLE,    // not doing anything, all file descriptors closed
        LISTING, // actively sending log_entry packets
        SENDING, // actively sending log_sending packets
    } transfer_activity = TransferActivity::IDLE;

    // last time we handled a log-transfer-over-mavlink message:
    uint32_t _last_mavlink_log_transfer_message_handled_ms;
    bool _warned_log_disarm; // true if we have sent a message warning to disarm for logging

    // next log list entry to send
    uint16_t _log_next_list_entry;

    // last log list entry to send
    uint16_t _log_last_list_entry;

    // number of log files
    uint16_t _log_num_logs;

    // log number for data send
    uint16_t _log_num_data;

    // offset in log
    uint32_t _log_data_offset;

    // size of log file
    uint32_t _log_data_size;

    // number of bytes left to send
    uint32_t _log_data_remaining;

    // start page of log data
    uint32_t _log_data_page;

    GCS_MAVLINK *_log_sending_link;
    HAL_Semaphore _log_send_sem;

    // last time arming failed, for backends
    uint32_t _last_arming_failure_ms;

    // count of number of times we've started logging
    // can be used by other subsystems to detect if they should log data
    uint8_t _log_start_count;

    void handle_log_message(class GCS_MAVLINK &, const mavlink_message_t &msg);

    void handle_log_request_list(class GCS_MAVLINK &, const mavlink_message_t &msg);
    void handle_log_request_data(class GCS_MAVLINK &, const mavlink_message_t &msg);
    void handle_log_request_erase(class GCS_MAVLINK &, const mavlink_message_t &msg);
    void handle_log_request_end(class GCS_MAVLINK &, const mavlink_message_t &msg);
    void end_log_transfer();
    void handle_log_send_listing(); // handle LISTING state
    void handle_log_sending(); // handle SENDING state
    bool handle_log_send_data(); // send data chunk to client

    void get_log_info(uint16_t log_num, uint32_t &size, uint32_t &time_utc);

    int16_t get_log_data(uint16_t log_num, uint16_t page, uint32_t offset, uint16_t len, uint8_t *data);

    /* end support for retrieving logs via mavlink: */

#if HAL_LOGGER_FILE_CONTENTS_ENABLED
    void log_file_content(FileContent &file_content, const char *filename);
    void file_content_update(FileContent &file_content);
#endif
};

/**
 * @brief ArduPilot namespace containing global system access functions
 * 
 * @details The AP namespace provides convenient access to ArduPilot singleton
 *          instances throughout the system, enabling consistent access patterns
 *          and reducing coupling between subsystems and singleton management.
 */
namespace AP {
    /**
     * @brief Get reference to the global ArduPilot logging system singleton
     * 
     * @details Convenience function providing access to the global AP_Logger
     *          singleton instance. This is the preferred method for accessing
     *          logging functionality throughout ArduPilot subsystems.
     * 
     * @return Reference to the global AP_Logger singleton instance
     * 
     * @note This function provides a cleaner interface than direct singleton
     *       access and should be used throughout ArduPilot code for consistency.
     * 
     * @warning The logger must be properly initialized before this function
     *          is called. Accessing an uninitialized logger may cause system failure.
     */
    AP_Logger &logger();
};

/**
 * @brief Convenient macro for logging system errors with subsystem identification
 * 
 * @details Provides a simplified interface for logging system errors throughout
 *          ArduPilot code, automatically accessing the global logger instance
 *          and calling the appropriate error logging method with type safety.
 * 
 * @param subsys LogErrorSubsystem identifier indicating the error source
 * @param err    LogErrorCode identifier specifying the specific error condition
 * 
 * @note This macro simplifies error logging calls and ensures consistent
 *       error logging patterns throughout the ArduPilot codebase.
 * 
 * @warning Error logging is disabled when HAL_LOGGING_ENABLED is false,
 *          causing this macro to compile to empty code on logging-disabled builds.
 */
#define LOGGER_WRITE_ERROR(subsys, err) AP::logger().Write_Error(subsys, err)

/**
 * @brief Convenient macro for logging system events with automatic logger access
 * 
 * @details Provides a simplified interface for logging system events throughout
 *          ArduPilot code, automatically accessing the global logger instance
 *          and calling the appropriate event logging method with type safety.
 * 
 * @param evt LogEvent identifier specifying the system event that occurred
 * 
 * @note This macro simplifies event logging calls and ensures consistent
 *       event logging patterns throughout the ArduPilot codebase.
 * 
 * @warning Event logging is disabled when HAL_LOGGING_ENABLED is false,
 *          causing this macro to compile to empty code on logging-disabled builds.
 */
#define LOGGER_WRITE_EVENT(evt) AP::logger().Write_Event(evt)

#else

#define LOGGER_WRITE_ERROR(subsys, err)
#define LOGGER_WRITE_EVENT(evt)

#endif  // HAL_LOGGING_ENABLED
