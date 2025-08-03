# AP_Logger API Reference

This document provides comprehensive API reference documentation for the ArduPilot AP_Logger system, covering all public interfaces, classes, and methods with Doxygen-style documentation.

## Table of Contents

1. [Core Classes](#core-classes)
   - [AP_Logger](#ap_logger)
   - [AP_Logger_Backend](#ap_logger_backend)
   - [AP_Logger_RateLimiter](#ap_logger_ratelimiter)
2. [Backend Implementations](#backend-implementations)
   - [AP_Logger_File](#ap_logger_file)
   - [AP_Logger_MAVLink](#ap_logger_mavlink)
3. [Message Writers](#message-writers)
   - [LoggerMessageWriter](#loggermessagewriter)
   - [LoggerMessageWriter_DFLogStart](#loggermessagewriter_dflogstart)
4. [Data Structures](#data-structures)
   - [LogEvent](#logevent)
   - [LogErrorSubsystem](#logerrorsubsystem)
   - [LogErrorCode](#logerrorcode)
5. [Format and Structure](#format-and-structure)
   - [LogStructure](#logstructure)
   - [UnitStructure](#unitstructure)
   - [MultiplierStructure](#multiplierstructure)

---

## Core Classes

### AP_Logger

Main logger class that provides the primary interface for logging operations across the ArduPilot system.

#### Constructor and Initialization

```cpp
/**
 * @brief Default constructor for AP_Logger
 * 
 * @details Initializes the logging system with default values. The actual
 *          initialization of backends and structures happens in init().
 * 
 * @note This is a singleton class - use get_singleton() for access
 */
AP_Logger();
```

```cpp
/**
 * @brief Initialize the logging system with message structures and log bitmask
 * 
 * @details Sets up the logging framework with vehicle-specific message types
 *          and configures which messages should be logged based on the bitmask.
 *          This method must be called before any logging operations.
 * 
 * @param[in] log_bitmask Reference to AP_Int32 parameter controlling which message types to log
 * @param[in] structure   Pointer to array of LogStructure definitions for this vehicle
 * @param[in] num_types   Number of message types in the structure array
 * 
 * @note Call this method once during vehicle startup after parameter system initialization
 * @warning Calling this multiple times may cause memory leaks and undefined behavior
 */
void init(const AP_Int32 &log_bitmask, const struct LogStructure *structure, uint8_t num_types);
```

#### Singleton Access

```cpp
/**
 * @brief Get singleton instance of AP_Logger
 * 
 * @details Returns the global AP_Logger instance. The logging system uses
 *          a singleton pattern to ensure consistent access across all subsystems.
 * 
 * @return Pointer to the singleton AP_Logger instance, or nullptr if not created
 * 
 * @note Always check for nullptr before use in early initialization code
 */
static AP_Logger *get_singleton(void);
```

#### Core Writing Methods

```cpp
/**
 * @brief Write a block of data at current offset
 * 
 * @details Writes raw binary data to all active logging backends. This is the
 *          primary method for logging structured data and ensures data reaches
 *          all configured storage destinations.
 * 
 * @param[in] pBuffer Pointer to data buffer to write
 * @param[in] size    Number of bytes to write from buffer
 * 
 * @note This method is thread-safe and can be called from interrupt context
 * @warning Buffer must remain valid for the duration of the call
 * @warning Large writes may impact real-time performance - consider WriteCriticalBlock for urgent data
 */
void WriteBlock(const void *pBuffer, uint16_t size);
```

```cpp
/**
 * @brief Write block of data and return success status from first backend
 * 
 * @details Similar to WriteBlock but returns true if at least the first
 *          backend successfully accepts the data. Useful for determining
 *          if logging is functional.
 * 
 * @param[in] pBuffer Pointer to data buffer to write  
 * @param[in] size    Number of bytes to write from buffer
 * 
 * @return true if first backend successfully queued the data, false otherwise
 * 
 * @note First backend is typically the primary storage (SD card/DataFlash)
 */
bool WriteBlock_first_succeed(const void *pBuffer, uint16_t size);
```

```cpp
/**
 * @brief Write an important block of data with high priority
 * 
 * @details Writes data that should not be dropped even under high load conditions.
 *          Critical blocks bypass normal rate limiting and buffer management to
 *          ensure safety-critical information is preserved.
 * 
 * @param[in] pBuffer Pointer to critical data buffer
 * @param[in] size    Number of bytes to write
 * 
 * @note Reserved for safety-critical events like failsafe activations, crashes, errors
 * @warning Overuse of critical blocks may overwhelm storage and cause normal logging to fail
 */
void WriteCriticalBlock(const void *pBuffer, uint16_t size);
```

```cpp
/**
 * @brief Write a block of replay data for log replay functionality
 * 
 * @details Specialized write method for replay logs that preserves message
 *          structure for accurate system state reconstruction. Used primarily
 *          for testing and development.
 * 
 * @param[in] msg_id   Message type identifier for the replay data
 * @param[in] pBuffer  Pointer to replay data buffer
 * @param[in] size     Number of bytes to write
 * 
 * @return true if replay data was successfully queued, false if replay disabled or buffer full
 * 
 * @note Only active when LOG_REPLAY parameter is enabled
 */
bool WriteReplayBlock(uint8_t msg_id, const void *pBuffer, uint16_t size);
```

#### High-Level Logging Interface

```cpp
/**
 * @brief Dynamic message logging with runtime format specification
 * 
 * @details Allows logging of messages with formats defined at runtime rather than
 *          compile-time. Automatically handles format registration and message
 *          structure generation.
 * 
 * @param[in] name   Message name (4 characters max, will be padded/truncated)
 * @param[in] labels Comma-separated field labels for data analysis tools
 * @param[in] fmt    Format string specifying data types (see LogStructure.h)
 * @param[in] ...    Variable arguments matching the format specification
 * 
 * @note Format characters: b=int8, B=uint8, h=int16, H=uint16, i=int32, I=uint32, f=float, d=double
 * @warning Dynamic formats have overhead - prefer compile-time structures for high-rate data
 * 
 * Example:
 * @code
 * logger.Write("TEST", "Roll,Pitch,Yaw", "fff", roll_rad, pitch_rad, yaw_rad);
 * @endcode
 */
void Write(const char *name, const char *labels, const char *fmt, ...);
```

```cpp
/**
 * @brief Dynamic message logging with units and multipliers
 * 
 * @details Extended version of Write() that includes physical units and scaling
 *          information for ground control station display and analysis tools.
 * 
 * @param[in] name   Message name (4 characters max)
 * @param[in] labels Comma-separated field labels  
 * @param[in] units  Unit identifiers for each field (see log_Units array)
 * @param[in] mults  Multiplier identifiers for scaling (see log_Multipliers array)
 * @param[in] fmt    Format string specifying data types
 * @param[in] ...    Variable arguments matching format
 * 
 * @note Units: 'd'=degrees, 'm'=meters, 's'=seconds, 'v'=volts, etc.
 * @note Multipliers: '0'=1e0, 'A'=1e-1, 'B'=1e-2, 'C'=1e-3, etc.
 * 
 * Example:
 * @code
 * logger.Write("BATT", "Volt,Curr,Remain", "ffB", "vA%", "0BC", 
 *              battery_voltage, battery_current, battery_percent);
 * @endcode
 */
void Write(const char *name, const char *labels, const char *units, const char *mults, const char *fmt, ...);
```

```cpp
/**
 * @brief Write high-rate streaming data with optimized buffering
 * 
 * @details Optimized for high-frequency data logging with reduced overhead.
 *          Uses streaming-optimized buffers and rate limiting appropriate
 *          for continuous sensor data.
 * 
 * @param[in] name   Message name for the streaming data
 * @param[in] labels Field labels for data interpretation
 * @param[in] fmt    Format string for data types
 * @param[in] ...    Variable arguments matching format
 * 
 * @note Intended for data rates >50Hz (IMU, attitude, control outputs)
 * @warning Subject to aggressive rate limiting under storage constraints
 */
void WriteStreaming(const char *name, const char *labels, const char *fmt, ...);
```

```cpp
/**
 * @brief Write critical data that must not be dropped
 * 
 * @details Combines dynamic message format with critical priority. Data written
 *          with this method bypasses normal rate limiting and buffer management
 *          to ensure preservation of safety-critical information.
 * 
 * @param[in] name   Message name for critical data
 * @param[in] labels Field labels for interpretation
 * @param[in] fmt    Format string for data types  
 * @param[in] ...    Variable arguments matching format
 * 
 * @note Use sparingly for genuine emergencies only (crashes, failsafes, errors)
 * @warning Overuse will degrade normal logging performance
 */
void WriteCritical(const char *name, const char *labels, const char *fmt, ...);
```

#### System Event Logging

```cpp
/**
 * @brief Log a system event with predefined event codes
 * 
 * @details Records significant system state changes and events using standardized
 *          event codes. Events are always logged regardless of log bitmask settings
 *          as they represent critical system state information.
 * 
 * @param[in] id Event identifier from LogEvent enumeration
 * 
 * @note Events include: ARMED, DISARMED, GPS_LOSS, FENCE_BREACH, FAILSAFE_RADIO, etc.
 * @note Event logs are essential for incident analysis and system health monitoring
 * 
 * Example:
 * @code
 * AP::logger().Write_Event(LogEvent::ARMED);
 * @endcode
 */
void Write_Event(LogEvent id);
```

```cpp
/**
 * @brief Log a system error with subsystem and error code classification
 * 
 * @details Records error conditions with structured classification to enable
 *          systematic analysis of failure modes and subsystem health trends.
 * 
 * @param[in] sub_system Subsystem where error occurred (from LogErrorSubsystem enum)
 * @param[in] error_code Specific error condition (from LogErrorCode enum)
 * 
 * @note Subsystems: MAIN, RADIO, COMPASS, GPS, FAILSAFE_*, CRASH_CHECK, etc.
 * @note Error codes vary by subsystem - see LogErrorCode documentation
 * @note Errors are automatically timestamped and logged with high priority
 * 
 * Example:
 * @code
 * AP::logger().Write_Error(LogErrorSubsystem::GPS, LogErrorCode::GPS_GLITCH);
 * @endcode
 */
void Write_Error(LogErrorSubsystem sub_system, LogErrorCode error_code);
```

```cpp
/**
 * @brief Log a text message for debugging and system status
 * 
 * @details Records human-readable text messages in the log for debugging,
 *          status reporting, and operator notifications. Messages are
 *          automatically timestamped.
 * 
 * @param[in] message Null-terminated text string to log (max ~200 characters)
 * 
 * @note Useful for startup messages, configuration changes, and debug output
 * @warning Long messages may be truncated - keep concise for reliability
 * 
 * Example:
 * @code
 * AP::logger().Write_Message("GPS: Using SBAS corrections");
 * @endcode
 */
void Write_Message(const char *message);
```

```cpp
/**
 * @brief Log a formatted text message with printf-style formatting
 * 
 * @details Provides formatted message logging similar to printf(), enabling
 *          structured text output with variable substitution.
 * 
 * @param[in] fmt Format string with printf-style format specifiers
 * @param[in] ... Variable arguments for format string substitution
 * 
 * @note Format string is processed at runtime - prefer Write_Message for simple strings
 * @warning Limited buffer size (~200 chars) - long formatted strings may be truncated
 * 
 * Example:
 * @code
 * AP::logger().Write_MessageF("Battery: %.1fV %.1fA %d%%", 
 *                             voltage, current, remaining_percent);
 * @endcode
 */
void Write_MessageF(const char *fmt, ...);
```

#### Specialized Data Logging

```cpp
/**
 * @brief Log a system parameter change with name and value
 * 
 * @details Records parameter modifications for configuration tracking and
 *          audit purposes. Essential for understanding vehicle setup changes
 *          and troubleshooting configuration-related issues.
 * 
 * @param[in] name  Parameter name (typically from AP_Param system)
 * @param[in] value New parameter value being set
 * 
 * @note Parameter logs help track configuration changes during flight
 * @note Useful for verifying GCS parameter updates and in-flight modifications
 */
void Write_Parameter(const char *name, float value);
```

```cpp
/**
 * @brief Log RC (radio control) input channels and signal status
 * 
 * @details Records all RC input channel values and receiver status information
 *          for pilot input analysis and failsafe diagnostics.
 * 
 * @note Logs PWM values, signal quality, and failsafe flags
 * @note Essential for analyzing pilot commands and RC system health
 * @warning High-rate logging - typically rate-limited to manageable frequency
 */
void Write_RCIN(void);
```

```cpp
/**
 * @brief Log RC/servo output channels and actuator commands
 * 
 * @details Records all output channel values sent to motors, servos, and other
 *          actuators. Critical for analyzing vehicle response and control system
 *          performance.
 * 
 * @note Includes PWM output values, motor mixing results, and servo positions
 * @note Essential for control system analysis and actuator diagnostics
 * @warning High-rate logging - subject to rate limiting
 */
void Write_RCOUT(void);
```

```cpp
/**
 * @brief Log radio signal strength and telemetry radio status
 * 
 * @details Records RSSI (Received Signal Strength Indicator) and telemetry
 *          radio performance metrics for communication link analysis.
 * 
 * @note Includes local and remote RSSI, noise levels, and packet statistics
 * @note Useful for diagnosing communication range and interference issues
 */
void Write_RSSI();
```

```cpp
/**
 * @brief Log all compass/magnetometer sensor data and health status
 * 
 * @details Records magnetic field measurements from all available compass
 *          sensors along with calibration status and health indicators.
 * 
 * @note Includes raw magnetic field vectors, calibrated values, and health flags
 * @note Critical for heading accuracy analysis and compass interference detection
 * @warning Multiple compasses generate separate log entries
 */
void Write_Compass();
```

```cpp
/**
 * @brief Log flight mode change with reason code
 * 
 * @details Records vehicle mode transitions with classification of what
 *          triggered the change (pilot, failsafe, mission, etc.).
 * 
 * @param[in] mode   New flight mode number (vehicle-specific encoding)
 * @param[in] reason Reason for mode change (from ModeReason enumeration)
 * 
 * @note Mode changes are critical events for flight analysis
 * @note Reason codes help distinguish pilot-commanded vs automatic mode changes
 * 
 * Example:
 * @code
 * AP::logger().Write_Mode(LOITER, ModeReason::RC_COMMAND);
 * @endcode
 */
void Write_Mode(uint8_t mode, const ModeReason reason);
```

```cpp
/**
 * @brief Log power system status including voltages, currents, and power consumption
 * 
 * @details Records comprehensive power system information from all available
 *          power monitors and battery management systems.
 * 
 * @note Includes battery voltages, currents, power consumption, and health status
 * @note Essential for analyzing power consumption patterns and battery performance
 * @note May include multiple power modules if configured
 */
void Write_Power(void);
```

#### Mission and Navigation Logging

```cpp
/**
 * @brief Log complete mission waypoint list
 * 
 * @details Records all waypoints in the current mission for mission analysis
 *          and verification. Useful for confirming mission upload and analyzing
 *          planned vs actual flight paths.
 * 
 * @note Generates multiple log entries for complex missions
 * @note Called automatically when missions are uploaded or changed
 * @warning Large missions may generate significant log data
 */
void Write_EntireMission();
```

```cpp
/**
 * @brief Log rally point locations for emergency return procedures
 * 
 * @details Records all configured rally points that serve as alternative
 *          landing sites during failsafe conditions.
 * 
 * @note Rally points provide safe return options when home position is unsuitable
 * @note Logged when rally point configuration changes
 */
void Write_Rally();
```

```cpp
/**
 * @brief Log PID controller state and performance data
 * 
 * @details Records PID controller internal state for performance analysis
 *          and tuning verification. Essential for control system optimization.
 * 
 * @param[in] msg_type Message type identifier for the specific PID controller
 * @param[in] info     PID state information structure containing gains, errors, outputs
 * 
 * @note Different controllers (attitude, position, etc.) use different message types
 * @note Critical for analyzing control performance and stability
 * @note Used extensively during autotune procedures
 */
void Write_PID(uint8_t msg_type, const class AP_PIDInfo &info);
```

#### Control and Status Methods

```cpp
/**
 * @brief Check if logging should occur for specific message types
 * 
 * @details Evaluates the current log bitmask and system state to determine
 *          if messages of the specified type should be logged. Used internally
 *          to implement selective logging.
 * 
 * @param[in] mask Bitmask value for the message type being checked
 * 
 * @return true if messages with this mask should be logged, false otherwise
 * 
 * @note Considers log bitmask parameter, armed state, and backend availability
 * @note Used by Write_* methods to implement conditional logging
 */
bool should_log(uint32_t mask) const;
```

```cpp
/**
 * @brief Check if any logging backend has started logging
 * 
 * @details Indicates whether the logging system is actively recording data
 *          to any storage backend. Used to verify logging system readiness.
 * 
 * @return true if at least one backend is actively logging, false otherwise
 * 
 * @note Returns false during system startup until backends are initialized
 * @note Useful for conditional logging decisions in vehicle code
 */
bool logging_started(void) const;
```

```cpp
/**
 * @brief Enable or disable logging writes globally
 * 
 * @details Provides global control over logging operations. When disabled,
 *          all write operations are ignored regardless of other settings.
 * 
 * @param[in] enable true to enable logging writes, false to disable
 * 
 * @note Useful for temporarily suspending logging during critical operations
 * @warning Disabling writes will cause loss of log data until re-enabled
 */
void EnableWrites(bool enable);
```

```cpp
/**
 * @brief Check if logging writes are currently enabled
 * 
 * @details Returns the current state of the global write enable flag.
 * 
 * @return true if writes are enabled, false if disabled
 * 
 * @note Does not consider backend-specific states, only global enable flag
 */
bool WritesEnabled() const;
```

```cpp
/**
 * @brief Stop all active logging operations
 * 
 * @details Cleanly stops all logging backends, closes files, and flushes
 *          any pending data. Called during system shutdown or emergency stops.
 * 
 * @note Does not prevent logging from restarting if conditions change
 * @note Ensures data integrity by properly closing log files
 */
void StopLogging();
```

```cpp
/**
 * @brief Prepare logging system for vehicle arming
 * 
 * @details Initializes logging backends and prepares storage for flight data
 *          recording. Called as part of the arming sequence to ensure logging
 *          readiness before flight.
 * 
 * @note May start new log files and perform storage space checks
 * @note Critical for ensuring flight data capture from takeoff
 */
void PrepForArming();
```

#### Storage Management

```cpp
/**
 * @brief Check if storage media is inserted and available
 * 
 * @details Queries all backends to determine if storage media (SD cards,
 *          DataFlash chips, etc.) are properly inserted and accessible.
 * 
 * @return true if at least one backend reports available storage, false otherwise
 * 
 * @note Used for pre-flight checks and storage status reporting
 * @note May return false during initialization even if media is present
 */
bool CardInserted(void);
```

```cpp
/**
 * @brief Erase all stored log data from all backends
 * 
 * @details Performs complete erasure of all log files and data from all
 *          available storage backends. This is an irreversible operation.
 * 
 * @warning ALL LOG DATA WILL BE PERMANENTLY LOST
 * @note Operation may take significant time for large storage devices
 * @note Some backends may require vehicle disarm state for safety
 */
void EraseAll();
```

```cpp
/**
 * @brief Find the number of the most recent log file
 * 
 * @details Searches storage backends to identify the log number of the
 *          most recently created log file.
 * 
 * @return Log number of the most recent log, or 0 if no logs exist
 * 
 * @note Log numbers typically increment with each new flight
 * @note Used for log file management and download operations
 */
uint16_t find_last_log() const;
```

```cpp
/**
 * @brief Get storage boundaries for a specific log
 * 
 * @details Retrieves the storage location information for a specific log
 *          number, used for log download and analysis operations.
 * 
 * @param[in]  log_num    Log number to query
 * @param[out] start_page Starting storage page/sector for this log
 * @param[out] end_page   Ending storage page/sector for this log
 * 
 * @note Page numbers are backend-specific storage units
 * @note Used internally for log transfer operations
 */
void get_log_boundaries(uint16_t log_num, uint32_t & start_page, uint32_t & end_page);
```

```cpp
/**
 * @brief Get total number of stored log files
 * 
 * @details Counts the number of distinct log files available across
 *          all storage backends.
 * 
 * @return Total number of stored log files
 * 
 * @note Number may vary between backends if storage becomes full
 * @note Used for log management and download interfaces
 */
uint16_t get_num_logs(void);
```

```cpp
/**
 * @brief Get maximum number of log files that can be stored
 * 
 * @details Returns the storage capacity limit for log files based on
 *          current configuration and available storage space.
 * 
 * @return Maximum number of log files that can be stored
 * 
 * @note Actual limit may be lower due to storage space constraints
 * @note Used for storage capacity planning and user interface displays
 */
uint16_t get_max_num_logs();
```

```cpp
/**
 * @brief Get count of dropped log blocks due to storage constraints
 * 
 * @details Returns the number of log data blocks that could not be
 *          written due to buffer overflows or storage limitations.
 * 
 * @return Number of dropped blocks since system startup
 * 
 * @note Non-zero values indicate logging performance issues
 * @note Used for system health monitoring and performance analysis
 * @warning High drop counts suggest storage bandwidth insufficient for log rate
 */
uint32_t num_dropped(void) const;
```

#### Vehicle State Management

```cpp
/**
 * @brief Set vehicle armed state for logging behavior control
 * 
 * @details Updates the logging system's understanding of vehicle armed state,
 *          which affects logging behavior, rate limiting, and storage management.
 * 
 * @param[in] armed_state true if vehicle is armed, false if disarmed
 * 
 * @note Armed state affects which messages are logged and at what rates
 * @note Disarming may trigger log file closure and storage management
 * @note Used by vehicle code to coordinate logging with flight state
 */
void set_vehicle_armed(bool armed_state);
```

```cpp
/**
 * @brief Check current vehicle armed state known to logger
 * 
 * @details Returns the logging system's current understanding of vehicle
 *          armed state.
 * 
 * @return true if logger believes vehicle is armed, false otherwise
 * 
 * @note May differ from actual vehicle state if updates are delayed
 * @note Used for conditional logging decisions based on flight state
 */
bool vehicle_is_armed() const;
```

```cpp
/**
 * @brief Notify logging system of an arming failure
 * 
 * @details Informs the logging system that an arming attempt failed,
 *          which may trigger extended logging to capture diagnostic
 *          information about the failure.
 * 
 * @note Triggers logging for HAL_LOGGER_ARM_PERSIST seconds after failure
 * @note Helps capture pre-arm check failures and arming problems
 * @note Called automatically by arming system when checks fail
 */
void arming_failure();
```

#### Advanced Features

```cpp
/**
 * @brief Set the vehicle startup message writer callback
 * 
 * @details Configures a callback function that will be called to write
 *          vehicle-specific startup messages during log initialization.
 * 
 * @param[in] writer Function pointer to vehicle startup message writer
 * 
 * @note Vehicle startup messages include system identification and configuration
 * @note Called once per log file during initialization phase
 */
void setVehicle_Startup_Writer(vehicle_startup_message_Writer writer);
```

```cpp
/**
 * @brief Handle MAVLink messages related to logging operations
 * 
 * @details Processes MAVLink messages for log download, erase requests,
 *          and other logging-related ground control station commands.
 * 
 * @param[in] gcs_link Reference to GCS MAVLink link handling the message
 * @param[in] msg      MAVLink message to process
 * 
 * @note Handles LOG_REQUEST_LIST, LOG_REQUEST_DATA, LOG_ERASE, etc.
 * @note Enables ground control station log download functionality
 * @note Called by GCS message handling framework
 */
void handle_mavlink_msg(class GCS_MAVLINK &gcs_link, const mavlink_message_t &msg);
```

```cpp
/**
 * @brief Perform periodic logging maintenance tasks
 * 
 * @details Executes regular maintenance operations including log transfer,
 *          storage management, statistics collection, and backend maintenance.
 * 
 * @note Called regularly by main vehicle loop (typically 50Hz)
 * @note Handles log downloads, buffer management, and system health monitoring
 * @note Critical for maintaining logging system health and responsiveness
 */
void periodic_tasks();
```

```cpp
/**
 * @brief Force flush of all pending log data to storage
 * 
 * @details Immediately writes all buffered log data to permanent storage,
 *          ensuring data persistence even in case of sudden power loss.
 * 
 * @note Available only on SITL and Linux platforms
 * @note Used before system shutdown or critical operations
 * @warning May cause temporary performance impact during flush operation
 */
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX
void flush(void);
#endif
```

#### Status and Health Monitoring

```cpp
/**
 * @brief Check if logging backend is present and available
 * 
 * @details Determines if at least one logging backend is configured and
 *          available for logging operations.
 * 
 * @return true if logging backend is present, false otherwise
 * 
 * @note Used for MAVLink SYS_STATUS message generation
 * @note Returns false if no backends are configured or all have failed
 */
bool logging_present() const;
```

```cpp
/**
 * @brief Check if logging is currently enabled and active
 * 
 * @details Indicates whether logging is enabled through configuration
 *          and system state allows logging operations.
 * 
 * @return true if logging is enabled, false if disabled
 * 
 * @note Used for MAVLink SYS_STATUS message generation  
 * @note Considers global enable state and backend availability
 */
bool logging_enabled() const;
```

```cpp
/**
 * @brief Check if logging system has failed
 * 
 * @details Indicates whether the logging system has encountered failures
 *          that prevent normal operation.
 * 
 * @return true if logging has failed, false if operating normally
 * 
 * @note Used for MAVLink SYS_STATUS message generation
 * @note Includes storage failures, backend errors, and configuration issues
 */
bool logging_failed() const;
```

```cpp
/**
 * @brief Check if system is ready for EKF (Extended Kalman Filter) startup
 * 
 * @details Determines if logging system is ready to record EKF data,
 *          which is required before navigation systems can be started.
 * 
 * @return true if logging can handle EKF data, false if not ready
 * 
 * @note EKF generates high-rate data that requires logging system readiness
 * @note Used by navigation startup sequence to ensure data capture
 */
bool allow_start_ekf() const;
```

```cpp
/**
 * @brief Check if log transfer/download is currently in progress
 * 
 * @details Indicates whether the logging system is actively transferring
 *          log data to a ground control station.
 * 
 * @return true if log download is active, false otherwise
 * 
 * @note Used to adjust system behavior during log downloads
 * @note May affect logging performance while transfer is active
 */
bool in_log_download() const;
```

#### Message Format Management

```cpp
/**
 * @brief Get structure definition for a specific message type number
 * 
 * @details Retrieves the LogStructure definition for a given message type,
 *          providing format information for log parsing and analysis.
 * 
 * @param[in] num Message type number to look up
 * 
 * @return Pointer to LogStructure definition, or nullptr if not found
 * 
 * @note Used by log analysis tools and format validation
 * @note Message types are defined at compile time for vehicle-specific sets
 */
const struct LogStructure *structure(uint16_t num) const;
```

```cpp
/**
 * @brief Check if a message type number is currently in use
 * 
 * @details Determines if a specific message type ID has been allocated
 *          and is available for logging operations.
 * 
 * @param[in] msg_type Message type number to check
 * 
 * @return true if message type is allocated and in use, false otherwise
 * 
 * @note Used for message type validation and dynamic format allocation
 * @note Prevents conflicts when allocating new message types
 */
bool msg_type_in_use(uint8_t msg_type) const;
```

```cpp
/**
 * @brief Calculate message length for a format string
 * 
 * @details Computes the total message length including header for a given
 *          format specification string.
 * 
 * @param[in] fmt Format string using LogStructure format characters
 * 
 * @return Message length in bytes including header, or -1 if format invalid
 * 
 * @note Used for buffer allocation and storage space calculation
 * @note Format characters define field sizes (see LogStructure.h)
 */
int16_t Write_calc_msg_len(const char *fmt) const;
```

#### Parameter System Integration

```cpp
/**
 * @brief Control forced logging while disarmed
 * 
 * @details Overrides normal disarmed logging behavior to force logging
 *          even when vehicle is disarmed. Used for ground testing and
 *          system debugging.
 * 
 * @param[in] force_logging true to force logging while disarmed, false for normal behavior
 * 
 * @note Normal behavior respects LOG_DISARMED parameter setting
 * @note Forced logging may consume storage space more rapidly
 */
void set_force_log_disarmed(bool force_logging);
```

```cpp
/**
 * @brief Control long log persistence after disarming
 * 
 * @details Extends logging duration after disarming to capture post-flight
 *          data and ensure complete flight record preservation.
 * 
 * @param[in] b true to enable long persistence, false for normal timeout
 * 
 * @note Useful for capturing landing and post-flight system behavior
 * @note May extend logging significantly beyond normal disarm timeout
 */
void set_long_log_persist(bool b);
```

```cpp
/**
 * @brief Check if logging should continue while disarmed
 * 
 * @details Evaluates current configuration and system state to determine
 *          if logging should continue while the vehicle is disarmed.
 * 
 * @return true if logging should continue while disarmed, false otherwise
 * 
 * @note Considers LOG_DISARMED parameter, force settings, and system state
 * @note Used to implement conditional logging behavior
 */
bool log_while_disarmed(void) const;
```

```cpp
/**
 * @brief Check if currently in log persistence period after disarming
 * 
 * @details Indicates whether the system is in the extended logging period
 *          that follows vehicle disarming.
 * 
 * @return true if in persistence period, false otherwise
 * 
 * @note Persistence period captures post-flight data for analysis
 * @note Duration controlled by HAL_LOGGER_ARM_PERSIST configuration
 */
bool in_log_persistance(void) const;
```

```cpp
/**
 * @brief Get current log replay mode setting
 * 
 * @details Returns the current log replay configuration, which determines
 *          how replay data is handled during logging operations.
 * 
 * @return Current LOG_REPLAY parameter value
 * 
 * @note Replay mode affects storage of replay-specific data
 * @note Used primarily for testing and development scenarios
 */
uint8_t log_replay(void) const;
```

---

## AP_Logger_Backend

Abstract base class for all logging backend implementations. Provides common interface and functionality for different storage mechanisms.

### Core Interface Methods

```cpp
/**
 * @brief Constructor for logging backend
 * 
 * @details Initializes backend with reference to main logger and startup writer.
 *          All backends must implement this constructor signature.
 * 
 * @param[in] front  Reference to main AP_Logger instance
 * @param[in] writer Pointer to startup message writer for initialization
 */
AP_Logger_Backend(AP_Logger &front, class LoggerMessageWriter_DFLogStart *writer);
```

```cpp
/**
 * @brief Check if storage media is inserted and available
 * 
 * @details Pure virtual method that must be implemented by each backend
 *          to report storage media availability.
 * 
 * @return true if storage media is available, false otherwise
 * 
 * @note Implementation varies by backend type (SD card detection, flash chip presence, etc.)
 * @warning Must be safe to call from any thread context
 */
virtual bool CardInserted(void) const = 0;
```

```cpp
/**
 * @brief Initialize the logging backend
 * 
 * @details Pure virtual method for backend-specific initialization including
 *          storage detection, file system mounting, and buffer allocation.
 * 
 * @note Called once during system startup after parameter initialization
 * @note Must be implemented by each concrete backend class
 * @warning Initialization failures should be handled gracefully
 */
virtual void Init() = 0;
```

```cpp
/**
 * @brief Erase all stored log data
 * 
 * @details Pure virtual method to permanently erase all log data from
 *          this backend's storage medium.
 * 
 * @warning ALL DATA WILL BE PERMANENTLY LOST
 * @note Implementation must handle erasure safely and completely
 * @note May take significant time for large storage devices
 */
virtual void EraseAll() = 0;
```

### Data Writing Interface

```cpp
/**
 * @brief Write a standard priority data block
 * 
 * @details Convenience wrapper for WritePrioritisedBlock with normal priority.
 *          Used for regular logging data that can be dropped under high load.
 * 
 * @param[in] pBuffer Pointer to data buffer to write
 * @param[in] size    Number of bytes to write
 * 
 * @return true if data was successfully queued, false if dropped
 * 
 * @note Subject to rate limiting and buffer management
 */
bool WriteBlock(const void *pBuffer, uint16_t size);
```

```cpp
/**
 * @brief Write a critical priority data block
 * 
 * @details Convenience wrapper for WritePrioritisedBlock with critical priority.
 *          Used for safety-critical data that should not be dropped.
 * 
 * @param[in] pBuffer Pointer to critical data buffer
 * @param[in] size    Number of bytes to write
 * 
 * @return true if data was successfully queued, false if backend full
 * 
 * @note Bypasses normal rate limiting and gets priority queuing
 * @warning Should only be used for genuine emergencies
 */
bool WriteCriticalBlock(const void *pBuffer, uint16_t size);
```

```cpp
/**
 * @brief Write a prioritised block with specified importance and streaming hint
 * 
 * @details Core writing method that handles priority management, rate limiting,
 *          and buffer allocation. All other write methods eventually call this.
 * 
 * @param[in] pBuffer         Pointer to data buffer to write
 * @param[in] size           Number of bytes to write
 * @param[in] is_critical    true if data is critical and should not be dropped
 * @param[in] writev_streaming true if this is high-rate streaming data
 * 
 * @return true if data was successfully queued, false if dropped or backend full
 * 
 * @note Critical data bypasses rate limiting and gets priority handling
 * @note Streaming hint enables optimized buffering for high-rate data
 * @warning Critical flag should be used sparingly to maintain system performance
 */
bool WritePrioritisedBlock(const void *pBuffer, uint16_t size, bool is_critical, bool writev_streaming=false);
```

### Storage Management Interface

```cpp
/**
 * @brief Get available buffer space in bytes
 * 
 * @details Pure virtual method returning available buffer space for queuing
 *          new log data. Used for flow control and buffer management.
 * 
 * @return Number of bytes available in write buffers
 * 
 * @note Returns 0 when buffers are full and writes would be dropped
 * @note Used by rate limiting system to manage data flow
 */
virtual uint32_t bufferspace_available() = 0;
```

```cpp
/**
 * @brief Find the number of the most recent log
 * 
 * @details Pure virtual method to identify the most recently created log
 *          number in this backend's storage.
 * 
 * @return Log number of most recent log, or 0 if no logs exist
 * 
 * @note Log numbers typically increment for each flight
 * @note Used for log management and download operations
 */
virtual uint16_t find_last_log() = 0;
```

```cpp
/**
 * @brief Get storage boundaries for a specific log number
 * 
 * @details Pure virtual method to retrieve storage location information
 *          for log download and management operations.
 * 
 * @param[in]  list_entry Index in the log list (not necessarily the log number)
 * @param[out] start_page Starting storage page/sector
 * @param[out] end_page   Ending storage page/sector
 * 
 * @note Page numbers are backend-specific storage units
 * @note list_entry may differ from log number if logs have been deleted
 */
virtual void get_log_boundaries(uint16_t list_entry, uint32_t & start_page, uint32_t & end_page) = 0;
```

```cpp
/**
 * @brief Get log size and timestamp information
 * 
 * @details Pure virtual method to retrieve metadata about a specific log
 *          for download and management operations.
 * 
 * @param[in]  list_entry Index in the log list
 * @param[out] size       Log size in bytes
 * @param[out] time_utc   Log creation time as UTC timestamp
 * 
 * @note Timestamp may be 0 if RTC was not available during log creation
 * @note Size includes all log data but may not include file system overhead
 */
virtual void get_log_info(uint16_t list_entry, uint32_t &size, uint32_t &time_utc) = 0;
```

```cpp
/**
 * @brief Read log data for download operations
 * 
 * @details Pure virtual method to extract log data for transfer to ground
 *          control stations or analysis tools.
 * 
 * @param[in]  list_entry Log list index to read from
 * @param[in]  page       Storage page/sector number
 * @param[in]  offset     Byte offset within the page
 * @param[in]  len        Number of bytes to read
 * @param[out] data       Buffer to store read data
 * 
 * @return Number of bytes actually read, or -1 on error
 * 
 * @note Page and offset are backend-specific addressing
 * @note May return fewer bytes than requested at end of log
 */
virtual int16_t get_log_data(uint16_t list_entry, uint16_t page, uint32_t offset, uint16_t len, uint8_t *data) = 0;
```

```cpp
/**
 * @brief Clean up after log transfer operations
 * 
 * @details Pure virtual method called when log download/transfer operations
 *          are complete, allowing backend cleanup of transfer state.
 * 
 * @note Called after successful or failed download completion
 * @note Opportunity to close files, release buffers, update state
 */
virtual void end_log_transfer() = 0;
```

```cpp
/**
 * @brief Get total number of logs stored in this backend
 * 
 * @details Pure virtual method returning count of distinct log files
 *          available in this backend's storage.
 * 
 * @return Number of stored log files
 * 
 * @note May be limited by storage capacity or configuration settings
 * @note Used for log management and user interface display
 */
virtual uint16_t get_num_logs() = 0;
```

### State Management

```cpp
/**
 * @brief Check if backend is currently logging
 * 
 * @details Pure virtual method indicating whether this backend is actively
 *          writing log data to storage.
 * 
 * @return true if actively logging, false if stopped or not started
 * 
 * @note Used to coordinate logging state across multiple backends
 * @note May return false during initialization even if backend will start logging
 */
virtual bool logging_started(void) const = 0;
```

```cpp
/**
 * @brief Start a new log file or logging session
 * 
 * @details Virtual method called when a new log should be started, typically
 *          when the vehicle arms or logging is manually initiated.
 * 
 * @note Default implementation does nothing - backends override as needed
 * @note May involve creating new files, rotating logs, or initializing storage
 */
virtual void start_new_log() { }
```

```cpp
/**
 * @brief Stop logging operations cleanly
 * 
 * @details Pure virtual method to cleanly stop logging, close files, and
 *          flush any pending data to ensure data integrity.
 * 
 * @note Must be implemented to ensure clean shutdown
 * @note Should flush all pending data before returning
 * @warning Data may be lost if not implemented properly
 */
virtual void stop_logging(void) = 0;
```

```cpp
/**
 * @brief Stop logging asynchronously without blocking
 * 
 * @details Virtual method for non-blocking logging stop operations.
 *          Default implementation calls stop_logging() synchronously.
 * 
 * @note Useful for backends that need time to flush large amounts of data
 * @note logging_started() should return false once stop is complete
 */
virtual void stop_logging_async(void) { stop_logging(); }
```

### Maintenance and Health

```cpp
/**
 * @brief Prepare backend for vehicle arming
 * 
 * @details Virtual method called during arming sequence to prepare logging
 *          for flight data capture. May start new logs or verify readiness.
 * 
 * @note Default implementation calls PrepForArming_start_logging()
 * @note Critical for ensuring flight data capture from takeoff
 */
virtual void PrepForArming();
```

```cpp
/**
 * @brief Perform periodic maintenance tasks
 * 
 * @details Virtual method called regularly to perform backend maintenance
 *          including buffer management, storage checks, and housekeeping.
 * 
 * @note Called by main logger periodic_tasks() method
 * @note Default implementation handles statistics and multi-rate updates
 */
virtual void periodic_tasks();
```

```cpp
/**
 * @brief Check if logging backend has failed
 * 
 * @details Pure virtual method indicating whether this backend has
 *          encountered errors that prevent normal operation.
 * 
 * @return true if backend has failed, false if operating normally
 * 
 * @note Used for system health monitoring and status reporting
 * @note Should consider storage errors, initialization failures, etc.
 */
virtual bool logging_failed() const = 0;
```

### Format and Structure Management

```cpp
/**
 * @brief Fill format packet with structure information
 * 
 * @details Populates a log_Format packet with information from a LogStructure
 *          definition for transmission to ground control stations.
 * 
 * @param[in]  structure Pointer to LogStructure definition
 * @param[out] pkt       Format packet to populate
 * 
 * @note Used during log initialization to transmit format information
 * @note Format packets enable ground stations to parse log messages
 */
void Fill_Format(const struct LogStructure *structure, struct log_Format &pkt);
```

```cpp
/**
 * @brief Fill format units packet with unit information
 * 
 * @details Populates a log_Format_Units packet with unit and multiplier
 *          information for enhanced ground control station display.
 * 
 * @param[in]  s   Pointer to LogStructure with unit information
 * @param[out] pkt Format units packet to populate
 * 
 * @note Units enable proper scaling and display in analysis tools
 * @note Multipliers provide scaling information for raw log values
 */
void Fill_Format_Units(const struct LogStructure *s, struct log_Format_Units &pkt);
```

### Message Writing Interface

```cpp
/**
 * @brief Write formatted message with variable arguments
 * 
 * @details Core message writing method that handles format validation,
 *          timestamping, and backend-specific output formatting.
 * 
 * @param[in] msg_type     Message type identifier
 * @param[in] arg_list     Variable argument list matching message format
 * @param[in] is_critical  true if message is critical priority
 * @param[in] is_streaming true if message is high-rate streaming data
 * 
 * @return true if message was successfully written, false if dropped
 * 
 * @note Handles format emission, timestamps, and priority management
 * @note Used by all higher-level Write_* methods
 */
bool Write(uint8_t msg_type, va_list arg_list, bool is_critical=false, bool is_streaming=false);
```

```cpp
/**
 * @brief Write format definition message if not already emitted
 * 
 * @details Ensures that format definition for a message type has been
 *          written to the log before data messages are written.
 * 
 * @param[in] msg_type Message type to check and emit format for
 * 
 * @return true if format has been emitted (now or previously), false on error
 * 
 * @note Format messages must precede data messages in logs
 * @note Tracks emitted formats to avoid duplicate format messages
 */
bool Write_Emit_FMT(uint8_t msg_type);
```

### Statistics and Performance

```cpp
/**
 * @brief Get number of dropped blocks due to buffer overflows
 * 
 * @details Returns count of log blocks that could not be written due to
 *          insufficient buffer space or backend overload.
 * 
 * @return Number of blocks dropped since backend initialization
 * 
 * @note Non-zero values indicate performance problems or insufficient buffer size
 * @note Used for system health monitoring and performance tuning
 */
uint32_t num_dropped(void) const;
```

### Vehicle Integration

```cpp
/**
 * @brief Get vehicle startup message writer function
 * 
 * @details Returns the configured vehicle-specific startup message writer
 *          that generates vehicle identification and configuration messages.
 * 
 * @return Function pointer to vehicle startup message writer
 * 
 * @note Vehicle messages include system identification and initial configuration
 * @note Called during log initialization to establish log context
 */
vehicle_startup_message_Writer vehicle_message_writer() const;
```

```cpp
/**
 * @brief Notification that vehicle was disarmed
 * 
 * @details Virtual method called when vehicle transitions to disarmed state,
 *          allowing backend-specific handling of disarm events.
 * 
 * @note May trigger log file closure, storage management, or state changes
 * @note Default implementation does nothing - backends override as needed
 */
virtual void vehicle_was_disarmed();
```

---

## AP_Logger_RateLimiter

Rate limiting class that manages logging frequency to prevent storage system overload while ensuring critical data is preserved.

```cpp
/**
 * @brief Constructor for rate limiter with configurable limits
 * 
 * @details Initializes rate limiter with references to configuration parameters
 *          that control logging rates for armed and disarmed states.
 * 
 * @param[in] _front           Reference to main logger instance
 * @param[in] _limit_hz        Reference to armed state rate limit parameter
 * @param[in] _disarm_limit_hz Reference to disarmed state rate limit parameter
 * 
 * @note Rate limits are in Hz (messages per second) per message type
 * @note Different limits for armed vs disarmed allow power/storage conservation
 */
AP_Logger_RateLimiter(const class AP_Logger &_front, const AP_Float &_limit_hz, const AP_Float &_disarm_limit_hz);
```

```cpp
/**
 * @brief Check if message should be logged based on rate limits
 * 
 * @details Evaluates whether a message type should be logged considering
 *          rate limits, message priority, and current system state.
 * 
 * @param[in] msgid           Message type identifier to check
 * @param[in] writev_streaming true if this is a streaming write operation
 * 
 * @return true if message should be logged, false if rate limited
 * 
 * @note Streaming messages may have different rate limiting behavior
 * @note Critical messages may bypass rate limiting entirely
 * @note Rate limits vary based on vehicle armed state
 */
bool should_log(uint8_t msgid, bool writev_streaming);
```

```cpp
/**
 * @brief Check if streaming message should be logged at specified rate
 * 
 * @details Specialized rate limiting for streaming data with explicit rate
 *          specification, used for high-frequency sensor data.
 * 
 * @param[in] msgid   Message type identifier
 * @param[in] rate_hz Desired logging rate in Hz
 * 
 * @return true if message should be logged at this time, false if rate limited
 * 
 * @note Used for precise rate control of high-frequency data streams
 * @note Considers system performance and storage bandwidth
 */
bool should_log_streaming(uint8_t msgid, float rate_hz);
```

---

## Backend Implementations

### AP_Logger_File

File-based logging backend that stores log data in files on filesystem storage (SD cards, eMMC, etc.).

#### Core Functionality

```cpp
/**
 * @brief Constructor for file-based logging backend
 * 
 * @details Initializes file logging backend with main logger reference and
 *          startup message writer for log file initialization.
 * 
 * @param[in] front  Reference to main AP_Logger instance
 * @param[in] writer Pointer to startup message writer
 * 
 * @note File backend requires filesystem support in HAL layer
 * @note Default log directory is configurable per platform
 */
AP_Logger_File(AP_Logger &front, LoggerMessageWriter_DFLogStart *writer);
```

```cpp
/**
 * @brief Static factory method for file backend creation
 * 
 * @details Creates new file backend instance if filesystem logging is enabled
 *          and supported on the current platform.
 * 
 * @param[in] front Reference to main logger
 * @param[in] ls    Pointer to startup message writer
 * 
 * @return Pointer to new AP_Logger_File instance, or nullptr if creation failed
 * 
 * @note Used by backend selection system during initialization
 * @note Returns nullptr if filesystem not available or configured
 */
static AP_Logger_Backend *probe(AP_Logger &front, LoggerMessageWriter_DFLogStart *ls);
```

#### Storage Management

```cpp
/**
 * @brief Initialize file system and prepare for logging
 * 
 * @details Sets up filesystem access, creates log directory if needed,
 *          allocates buffers, and prepares for log file creation.
 * 
 * @note Creates log directory structure if it doesn't exist
 * @note Verifies filesystem access and available space
 * @note Must be called before any logging operations
 * @warning Initialization failure disables file logging
 */
void Init() override;
```

```cpp
/**
 * @brief Check if storage media (SD card) is inserted and accessible
 * 
 * @details Verifies that filesystem storage is available and writable
 *          for log file operations.
 * 
 * @return true if storage media is available, false otherwise
 * 
 * @note Checks both physical presence and filesystem accessibility
 * @note May return false during initialization even if media is present
 */
bool CardInserted(void) const override;
```

```cpp
/**
 * @brief Erase all log files from filesystem storage
 * 
 * @details Permanently deletes all log files from the log directory,
 *          freeing storage space for new logs.
 * 
 * @warning ALL LOG FILES WILL BE PERMANENTLY DELETED
 * @note Operation may take significant time for large numbers of files
 * @note Preserves log directory structure and configuration files
 */
void EraseAll() override;
```

```cpp
/**
 * @brief Get available buffer space for new log data
 * 
 * @details Returns available space in write buffers that can accept
 *          new log data without blocking.
 * 
 * @return Number of bytes available in write buffers
 * 
 * @note Buffer space varies based on write performance and filesystem speed
 * @note Returns 0 when buffers are full and writes would block
 */
uint32_t bufferspace_available() override;
```

#### File Operations

```cpp
/**
 * @brief Start a new log file for current flight
 * 
 * @details Creates a new log file with incremented log number and begins
 *          logging operations for the current flight session.
 * 
 * @note Log files are numbered sequentially (log001.BIN, log002.BIN, etc.)
 * @note Automatically handles log file rotation and cleanup
 * @note Writes startup messages and format definitions to new log
 */
void start_new_log(void) override;
```

```cpp
/**
 * @brief Stop logging and close current log file
 * 
 * @details Cleanly stops logging operations, flushes all pending data,
 *          and properly closes the current log file.
 * 
 * @note Ensures data integrity by flushing buffers before closure
 * @note May take time to complete if large amounts of data are pending
 * @warning Data may be lost if power is removed before completion
 */
void stop_logging(void) override;
```

```cpp
/**
 * @brief Find the log number of the most recent log file
 * 
 * @details Scans log directory to identify the highest-numbered log file
 *          that has been created.
 * 
 * @return Log number of most recent log, or 0 if no logs exist
 * 
 * @note Log numbers increment with each flight/logging session
 * @note Used for log management and determining next log number
 */
uint16_t find_last_log() override;
```

```cpp
/**
 * @brief Find the log number of the oldest log file
 * 
 * @details Scans log directory to identify the lowest-numbered log file,
 *          which is typically the oldest log available.
 * 
 * @return Log number of oldest log, or 0 if no logs exist
 * 
 * @note Used for log cleanup and storage management
 * @note May not be log number 1 if older logs have been deleted
 */
uint16_t find_oldest_log() override;
```

```cpp
/**
 * @brief Get total number of log files in storage
 * 
 * @details Counts all valid log files in the log directory to determine
 *          total number of stored logs.
 * 
 * @return Number of log files found in storage
 * 
 * @note Excludes temporary files and non-log files
 * @note May be limited by filesystem limitations or storage space
 */
uint16_t get_num_logs() override;
```

#### Data Transfer Interface

```cpp
/**
 * @brief Get storage boundaries for a specific log
 * 
 * @details For file backend, returns file size information rather than
 *          physical storage pages since files are managed by filesystem.
 * 
 * @param[in]  log_num    Log number to query
 * @param[out] start_page File start position (typically 0)
 * @param[out] end_page   File size in bytes
 * 
 * @note File backend interprets pages as byte positions
 * @note Used by log download system for transfer operations
 */
void get_log_boundaries(uint16_t log_num, uint32_t & start_page, uint32_t & end_page) override;
```

```cpp
/**
 * @brief Get log file size and creation timestamp
 * 
 * @details Retrieves metadata about a log file including size and
 *          filesystem creation timestamp.
 * 
 * @param[in]  log_num  Log number to query
 * @param[out] size     Log file size in bytes
 * @param[out] time_utc File creation time as UTC timestamp
 * 
 * @note Timestamp may be inaccurate if system clock was wrong during creation
 * @note Size includes complete log file but not filesystem overhead
 */
void get_log_info(uint16_t log_num, uint32_t &size, uint32_t &time_utc) override;
```

```cpp
/**
 * @brief Read log data from file for download operations
 * 
 * @details Reads specified amount of data from a log file for transfer
 *          to ground control stations or analysis tools.
 * 
 * @param[in]  log_num Log number to read from
 * @param[in]  page    Byte offset in file (page used as offset)
 * @param[in]  offset  Additional offset within page
 * @param[in]  len     Number of bytes to read
 * @param[out] data    Buffer to store read data
 * 
 * @return Number of bytes actually read, or -1 on error
 * 
 * @note For file backend, page parameter is treated as byte offset
 * @note May return fewer bytes than requested at end of file
 */
int16_t get_log_data(uint16_t log_num, uint16_t page, uint32_t offset, uint16_t len, uint8_t *data) override;
```

```cpp
/**
 * @brief Complete log transfer and cleanup transfer state
 * 
 * @details Closes any files opened for log transfer and cleans up
 *          transfer-related state and resources.
 * 
 * @note Called after successful or failed log download completion
 * @note Ensures files are properly closed and resources freed
 */
void end_log_transfer() override;
```

#### Performance and Health

```cpp
/**
 * @brief Check if file logging has failed
 * 
 * @details Indicates whether file logging has encountered errors that
 *          prevent normal operation.
 * 
 * @return true if logging has failed, false if operating normally
 * 
 * @note Considers filesystem errors, disk full conditions, write failures
 * @note Used for system health monitoring and status reporting
 */
bool logging_failed() const override;
```

```cpp
/**
 * @brief Check if file logging is currently active
 * 
 * @details Indicates whether file logging is actively writing data
 *          to a log file.
 * 
 * @return true if actively logging to file, false otherwise
 * 
 * @note Returns true when log file is open and writes are being processed
 * @note May return false briefly during log file rotation
 */
bool logging_started(void) const override;
```

```cpp
/**
 * @brief Perform I/O thread maintenance tasks
 * 
 * @details Handles background I/O operations including buffer flushing,
 *          file writing, and storage management on systems with I/O threads.
 * 
 * @note Called regularly to maintain I/O performance
 * @note Ensures write buffers don't overflow during high data rates
 */
void io_timer(void) override;
```

```cpp
/**
 * @brief Force immediate flush of all pending data to storage
 * 
 * @details Immediately writes all buffered log data to the filesystem,
 *          ensuring data persistence even if power is lost.
 * 
 * @note Available only on SITL and Linux platforms
 * @note Useful before critical operations or system shutdown
 * @warning May cause temporary performance impact during flush
 */
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX
void flush(void) override;
#endif
```

---

### AP_Logger_MAVLink

MAVLink-based logging backend that streams log data in real-time to ground control stations over communication links.

#### Core Functionality

```cpp
/**
 * @brief Constructor for MAVLink streaming backend
 * 
 * @details Initializes MAVLink logging backend for real-time log data
 *          streaming to ground control stations over telemetry links.
 * 
 * @param[in] front  Reference to main AP_Logger instance
 * @param[in] writer Pointer to startup message writer
 * 
 * @note MAVLink backend provides real-time log streaming capability
 * @note Useful for real-time analysis and systems without local storage
 */
AP_Logger_MAVLink(class AP_Logger &front, LoggerMessageWriter_DFLogStart *writer);
```

```cpp
/**
 * @brief Static factory method for MAVLink backend creation
 * 
 * @details Creates new MAVLink backend instance if MAVLink logging is enabled
 *          and communication links are available.
 * 
 * @param[in] front Reference to main logger
 * @param[in] ls    Pointer to startup message writer
 * 
 * @return Pointer to new AP_Logger_MAVLink instance, or nullptr if disabled
 * 
 * @note Used by backend selection system during initialization
 * @note Requires MAVLink communication system to be functional
 */
static AP_Logger_Backend *probe(AP_Logger &front, LoggerMessageWriter_DFLogStart *ls);
```

#### Streaming Interface

```cpp
/**
 * @brief Initialize MAVLink logging backend
 * 
 * @details Sets up MAVLink message structures, allocates streaming buffers,
 *          and prepares for real-time log data streaming.
 * 
 * @note Allocates block buffers for queuing log data before transmission
 * @note Configures message routing for log data streaming
 */
void Init() override;
```

```cpp
/**
 * @brief Check if MAVLink logging is started (always true when enabled)
 * 
 * @details MAVLink backend is considered started when initialized, as it
 *          streams data immediately when received rather than storing locally.
 * 
 * @return true if backend is initialized, false otherwise
 * 
 * @note Unlike file backends, MAVLink starts immediately when enabled
 * @note Data is streamed in real-time rather than stored locally
 */
bool logging_started() const override;
```

```cpp
/**
 * @brief Stop MAVLink log streaming
 * 
 * @details Stops streaming log data and cleans up MAVLink logging state.
 *          Any pending blocks in transmission queues are discarded.
 * 
 * @note Immediate operation - no file closure or flush needed
 * @note Pending transmission blocks are lost when stopped
 */
void stop_logging() override;
```

#### Buffer and Flow Management

```cpp
/**
 * @brief Get available space in MAVLink transmission buffers
 * 
 * @details Returns space available in block buffers for queuing new log
 *          data before transmission to ground control stations.
 * 
 * @return Number of bytes available in transmission buffers
 * 
 * @note Buffer space depends on transmission rate vs log data generation rate
 * @note Returns 0 when buffers are full and data would be dropped
 */
uint32_t bufferspace_available() override;
```

```cpp
/**
 * @brief Handle remote log block status messages from ground station
 * 
 * @details Processes acknowledgments and status messages from ground control
 *          stations about received log blocks for flow control.
 * 
 * @param[in] link Reference to GCS MAVLink link
 * @param[in] msg  MAVLink message with block status information
 * 
 * @note Used for reliable transmission and flow control
 * @note Enables retransmission of lost blocks and rate adjustment
 */
void remote_log_block_status_msg(const GCS_MAVLINK &link, const mavlink_message_t& msg) override;
```

#### Null Storage Interface Implementation

Since MAVLink backend streams data rather than storing it, many storage interface methods return empty/null results:

```cpp
/**
 * @brief Storage not available - returns true (streaming only)
 * 
 * @details MAVLink backend doesn't use physical storage media, so card
 *          insertion status is not applicable.
 * 
 * @return Always returns true (no physical storage required)
 */
bool CardInserted(void) const override { return true; }
```

```cpp
/**
 * @brief No storage to erase (streaming only)
 * 
 * @details MAVLink backend streams data in real-time and doesn't store
 *          data locally, so erase operation is not applicable.
 */
void EraseAll() override {}
```

```cpp
/**
 * @brief No stored logs available (streaming only)
 * 
 * @details MAVLink backend doesn't store logs locally, so log count
 *          is always zero.
 * 
 * @return Always returns 0 (no stored logs)
 */
uint16_t get_num_logs(void) override { return 0; }
```

```cpp
/**
 * @brief No log retrieval available (streaming only)
 * 
 * @details MAVLink backend doesn't store logs for later retrieval,
 *          so log data access always returns no data.
 * 
 * @return Always returns 0 (no stored log data)
 */
int16_t get_log_data(uint16_t log_num, uint16_t page, uint32_t offset, uint16_t len, uint8_t *data) override { return 0; }
```

---

## Message Writers

### LoggerMessageWriter

Abstract base class for message writing subsystems that generate specific types of log content during initialization and operation.

```cpp
/**
 * @brief Pure virtual method to reset writer state
 * 
 * @details Resets the message writer to initial state, typically called
 *          when starting a new log or restarting the writing process.
 * 
 * @note Must be implemented by all concrete message writer classes
 * @note Called before process() to ensure clean state
 */
virtual void reset() = 0;
```

```cpp
/**
 * @brief Pure virtual method to process message writing
 * 
 * @details Performs the actual message writing work, typically called
 *          repeatedly until finished() returns true.
 * 
 * @note Must be implemented by all concrete message writer classes
 * @note Should check out_of_time_for_writing_messages() to avoid overruns
 */
virtual void process() = 0;
```

```cpp
/**
 * @brief Check if message writer has completed its work
 * 
 * @details Indicates whether the message writer has finished generating
 *          all required messages and can be considered complete.
 * 
 * @return true if writer has finished, false if more work remains
 * 
 * @note Used by logging system to determine when to stop calling process()
 */
bool finished() const;
```

```cpp
/**
 * @brief Set the logging backend for this message writer
 * 
 * @details Configures which logging backend this writer should use for
 *          output operations.
 * 
 * @param[in] backend Pointer to the logging backend to use
 * 
 * @note Virtual method that can be overridden for specialized backend handling
 * @note Called during writer initialization to establish output destination
 */
virtual void set_logger_backend(class AP_Logger_Backend *backend);
```

```cpp
/**
 * @brief Check if time allocation for writing messages is exhausted
 * 
 * @details Determines if the current time slice for message writing has
 *          been used up, used to prevent message writing from impacting
 *          real-time flight control.
 * 
 * @return true if time allocation is exhausted, false if time remains
 * 
 * @note Writers should check this regularly and yield when time is up
 * @note Helps maintain real-time performance during message generation
 */
bool out_of_time_for_writing_messages() const;
```

---

### LoggerMessageWriter_DFLogStart

Comprehensive message writer that handles log initialization including format definitions, system information, parameters, and vehicle-specific startup messages.

#### Core Functionality

```cpp
/**
 * @brief Constructor for startup message writer
 * 
 * @details Initializes the startup message writer with all required
 *          sub-writers for complete log initialization.
 * 
 * @note Creates sub-writers for system info, mission, rally points, and fence data
 * @note Conditional compilation includes only available subsystems
 */
LoggerMessageWriter_DFLogStart();
```

```cpp
/**
 * @brief Set logging backend for all sub-writers
 * 
 * @details Configures the logging backend for this writer and all its
 *          constituent sub-writers to ensure coordinated output.
 * 
 * @param[in] backend Pointer to logging backend to use
 * 
 * @note Overrides base class to propagate backend to all sub-writers
 * @note Ensures all startup messages go to the same backend
 */
void set_logger_backend(class AP_Logger_Backend *backend) override final;
```

```cpp
/**
 * @brief Reset all sub-writers to initial state
 * 
 * @details Resets the startup writer and all its sub-writers to initial
 *          state for beginning a new log initialization sequence.
 * 
 * @note Called when starting a new log to ensure clean state
 * @note Coordinates reset across all startup message types
 */
void reset() override;
```

```cpp
/**
 * @brief Process startup message writing sequence
 * 
 * @details Manages the complete startup message writing sequence including
 *          formats, units, parameters, and vehicle-specific messages.
 * 
 * @note Implements state machine to write different message types in sequence
 * @note Respects time limits to avoid impacting real-time performance
 * @note Handles both required and optional startup message types
 */
void process() override;
```

#### Status and Control

```cpp
/**
 * @brief Check if format definition phase is complete
 * 
 * @details Indicates whether all message format definitions have been
 *          written to the log.
 * 
 * @return true if all formats have been written, false otherwise
 * 
 * @note Format definitions must be written before corresponding data messages
 * @note Used to coordinate startup sequence timing
 */
bool fmt_done() const;
```

```cpp
/**
 * @brief Check if parameter writing phase is complete
 * 
 * @details Indicates whether all system parameters have been written
 *          to the log for configuration recording.
 * 
 * @return true if all parameters have been written, false otherwise
 * 
 * @note Parameter values provide configuration context for log analysis
 * @note Large parameter sets may take multiple process() calls to complete
 */
bool params_done() const;
```

#### Sub-Writer Control

```cpp
/**
 * @brief Restart mission writing sub-writer
 * 
 * @details Re-activates the mission writing sub-writer to output current
 *          mission waypoints to the log.
 * 
 * @return true if mission writer was successfully restarted, false otherwise
 * 
 * @note Only works if main startup writer is in DONE state
 * @note Useful for logging mission changes during flight
 */
#if AP_MISSION_ENABLED
bool writeentiremission();
#endif
```

```cpp
/**
 * @brief Restart rally point writing sub-writer
 * 
 * @details Re-activates the rally point writing sub-writer to output
 *          current rally point locations to the log.
 * 
 * @return true if rally writer was successfully restarted, false otherwise
 * 
 * @note Only works if main startup writer is in DONE state
 * @note Useful for logging rally point changes
 */
#if HAL_RALLY_ENABLED
bool writeallrallypoints();
#endif
```

```cpp
/**
 * @brief Restart fence writing sub-writer
 * 
 * @details Re-activates the fence writing sub-writer to output current
 *          geofence configuration to the log.
 * 
 * @return true if fence writer was successfully restarted, false otherwise
 * 
 * @note Only works if main startup writer is in DONE state
 * @note Useful for logging fence changes during operation
 */
#if HAL_LOGGER_FENCE_ENABLED
bool writeallfence();
#endif
```

---

## Data Structures

### LogEvent

Enumeration of system events that are logged to track significant state changes and occurrences in the vehicle.

```cpp
/**
 * @brief System event codes for logging significant state changes
 * 
 * @details Standardized event codes used to log important system state
 *          transitions, user actions, and automatic system responses.
 *          Events are always logged regardless of log bitmask settings.
 * 
 * @note Event codes are stable - adding new events only, never changing existing ones
 * @note Used for incident analysis and system behavior understanding
 * @warning Do not change existing values - breaks log analysis compatibility
 */
enum class LogEvent : uint8_t {
    ARMED = 10,                    ///< Vehicle armed and ready for flight
    DISARMED = 11,                 ///< Vehicle disarmed and safe
    AUTO_ARMED = 15,               ///< Vehicle automatically armed (e.g., mission start)
    LAND_COMPLETE_MAYBE = 17,      ///< Landing detection threshold reached
    LAND_COMPLETE = 18,            ///< Landing confirmed complete
    LOST_GPS = 19,                 ///< GPS signal lost
    FLIP_START = 21,               ///< Aerobatic flip maneuver started
    FLIP_END = 22,                 ///< Aerobatic flip maneuver completed
    SET_HOME = 25,                 ///< Home position set or updated
    SET_SIMPLE_ON = 26,            ///< Simple mode enabled
    SET_SIMPLE_OFF = 27,           ///< Simple mode disabled
    NOT_LANDED = 28,               ///< Vehicle determined to not be landed
    AUTOTUNE_INITIALISED = 30,     ///< Autotune procedure started
    AUTOTUNE_OFF = 31,             ///< Autotune procedure stopped
    AUTOTUNE_RESTART = 32,         ///< Autotune procedure restarted
    AUTOTUNE_SUCCESS = 33,         ///< Autotune completed successfully
    AUTOTUNE_FAILED = 34,          ///< Autotune failed to complete
    AUTOTUNE_REACHED_LIMIT = 35,   ///< Autotune reached parameter limits
    SAVE_TRIM = 38,                ///< Trim values saved
    FENCE_ENABLE = 41,             ///< Geofence system enabled
    FENCE_DISABLE = 42,            ///< Geofence system disabled
    PARACHUTE_DISABLED = 49,       ///< Parachute system disabled
    PARACHUTE_ENABLED = 50,        ///< Parachute system enabled
    PARACHUTE_RELEASED = 51,       ///< Parachute deployed
    MOTORS_EMERGENCY_STOPPED = 54, ///< Emergency motor stop activated
    EKF_ALT_RESET = 60,            ///< EKF altitude reference reset
    EKF_YAW_RESET = 62,            ///< EKF yaw reference reset
    GPS_PRIMARY_CHANGED = 67,      ///< Primary GPS receiver changed
    // Additional events continue...
};
```

### LogErrorSubsystem

Enumeration of subsystems that can report errors for structured error logging and analysis.

```cpp
/**
 * @brief Subsystem identifiers for error logging classification
 * 
 * @details Standardized subsystem codes used to classify errors by
 *          the system component where they occurred. Enables systematic
 *          analysis of failure modes and reliability trends.
 * 
 * @note Subsystem codes are stable - maintain compatibility with analysis tools
 * @note Each subsystem may have specific error codes (see LogErrorCode)
 */
enum class LogErrorSubsystem : uint8_t {
    MAIN = 1,              ///< Main vehicle control system
    RADIO = 2,             ///< Radio/RC receiver system
    COMPASS = 3,           ///< Compass/magnetometer system
    FAILSAFE_RADIO = 5,    ///< Radio failsafe system
    FAILSAFE_BATT = 6,     ///< Battery failsafe system
    FAILSAFE_GCS = 8,      ///< Ground control station failsafe
    FAILSAFE_FENCE = 9,    ///< Geofence failsafe system
    FLIGHT_MODE = 10,      ///< Flight mode management
    GPS = 11,              ///< GPS/GNSS receiver system
    CRASH_CHECK = 12,      ///< Crash detection system
    PARACHUTES = 15,       ///< Parachute deployment system
    EKFCHECK = 16,         ///< Extended Kalman Filter monitoring
    BARO = 18,             ///< Barometer/altimeter system
    CPU = 19,              ///< CPU performance and timing
    TERRAIN = 21,          ///< Terrain following and databases
    NAVIGATION = 22,       ///< Navigation and waypoint systems
    EKF_PRIMARY = 24,      ///< Primary EKF instance
    INTERNAL_ERROR = 30,   ///< Internal software errors
    // Additional subsystems continue...
};
```

### LogErrorCode

Enumeration of specific error conditions that can occur within subsystems.

```cpp
/**
 * @brief Specific error condition codes for detailed error classification
 * 
 * @details Error codes provide specific information about what went wrong
 *          within a subsystem. Some codes are shared across subsystems while
 *          others are subsystem-specific.
 * 
 * @note Error codes may have different meanings depending on the subsystem
 * @note ERROR_RESOLVED = 0 is universal for clearing error conditions
 * @warning Some error codes are reused across subsystems with different meanings
 */
enum class LogErrorCode : uint8_t {
    ERROR_RESOLVED = 0,           ///< Error condition cleared (universal)
    FAILED_TO_INITIALISE = 1,     ///< Subsystem failed to initialize
    UNHEALTHY = 4,                ///< Subsystem unhealthy but functional
    
    // Radio-specific codes
    RADIO_LATE_FRAME = 2,         ///< RC frame received late
    
    // Failsafe-specific codes
    FAILSAFE_RESOLVED = 0,        ///< Failsafe condition cleared
    FAILSAFE_OCCURRED = 1,        ///< Failsafe condition triggered
    
    // Navigation-specific codes
    FAILED_TO_SET_DESTINATION = 2,///< Waypoint setting failed
    RESTARTED_RTL = 3,            ///< Return-to-launch restarted
    FAILED_CIRCLE_INIT = 4,       ///< Circle mode initialization failed
    
    // EKF-specific codes
    EKFCHECK_BAD_VARIANCE = 2,    ///< EKF variance exceeded limits
    EKFCHECK_VARIANCE_CLEARED = 0,///< EKF variance returned to normal
    
    // Additional error codes continue...
};
```

---

## Format and Structure

### LogStructure

Structure defining the format and metadata for log message types.

```cpp
/**
 * @brief Log message format definition structure
 * 
 * @details Defines the structure, format, and metadata for a specific
 *          log message type, enabling automated parsing and analysis.
 * 
 * @note Structure layout must match log analysis tool expectations
 * @note Format strings use specific characters for data types (see format documentation)
 * @warning Changing existing structures breaks log compatibility
 */
struct LogStructure {
    uint8_t msg_type;        ///< Unique message type identifier (0-255)
    uint8_t msg_len;         ///< Total message length including header
    const char name[4];      ///< Human-readable message name (4 chars)
    const char format[16];   ///< Format string defining field types
    const char labels[64];   ///< Comma-separated field labels
    const char units[16];    ///< Unit identifiers for each field
    const char multipliers[16]; ///< Scaling multiplier identifiers
};
```

**Format Characters:**
- `b` = int8_t, `B` = uint8_t
- `h` = int16_t, `H` = uint16_t  
- `i` = int32_t, `I` = uint32_t
- `f` = float, `d` = double
- `n` = char[4], `N` = char[16], `Z` = char[64]
- `c` = int16_t * 100, `C` = uint16_t * 100
- `L` = int32_t latitude/longitude, `M` = uint8_t flight mode
- `q` = int64_t, `Q` = uint64_t

### UnitStructure

Structure defining physical units for log message fields.

```cpp
/**
 * @brief Physical unit definition for log message fields
 * 
 * @details Maps unit identifier characters to human-readable unit names
 *          for proper display and analysis in ground control stations.
 * 
 * @note Units should be base SI units where possible for consistency
 * @note Some non-SI units are included for user convenience (degrees, etc.)
 */
struct UnitStructure {
    const char ID;           ///< Single character unit identifier
    const char *unit;        ///< Human-readable unit name
};
```

**Common Units:**
- `'d'` = "deg" (degrees), `'m'` = "m" (meters), `'s'` = "s" (seconds)
- `'v'` = "V" (volts), `'A'` = "A" (amperes), `'%'` = "%" (percent)
- `'k'` = "deg/s" (degrees per second), `'n'` = "m/s" (meters per second)
- `'G'` = "Gauss" (magnetic field), `'P'` = "Pa" (pascals)

### MultiplierStructure

Structure defining scaling multipliers for log message fields.

```cpp
/**
 * @brief Scaling multiplier definition for log message fields
 * 
 * @details Maps multiplier identifier characters to scaling factors
 *          for converting raw log values to proper units.
 * 
 * @note Multipliers are applied to raw log values for display
 * @note Format field scaling (e.g., centidegrees) is separate from multipliers
 */
struct MultiplierStructure {
    const char ID;           ///< Single character multiplier identifier  
    const double multiplier; ///< Scaling factor to apply
};
```

**Common Multipliers:**
- `'0'` = 1e0 (no scaling), `'A'` = 1e-1, `'B'` = 1e-2, `'C'` = 1e-3
- `'1'` = 1e1, `'2'` = 1e2 (for values stored in smaller units)
- `'!'` = 3.6 (special: A·s → mA·h, km/h → m/s)
- `'/'` = 3600 (special: A·s → A·h)

---

## Usage Examples

### Basic Logging

```cpp
// Log a simple message
AP::logger().Write_Message("System initialized");

// Log a system event
AP::logger().Write_Event(LogEvent::ARMED);

// Log an error
AP::logger().Write_Error(LogErrorSubsystem::GPS, LogErrorCode::GPS_GLITCH);

// Log a parameter change
AP::logger().Write_Parameter("BATT_CAPACITY", 5000.0f);
```

### Dynamic Message Logging

```cpp
// Simple dynamic message
AP::logger().Write("TEMP", "CPU,Baro", "ff", cpu_temp, baro_temp);

// Dynamic message with units and multipliers
AP::logger().Write("BATT", "Voltage,Current,Remaining", 
                   "ffB", "vA%", "0BC",
                   battery_voltage, battery_current, battery_percent);

// Critical message that won't be dropped
AP::logger().WriteCritical("FAIL", "System,Error", "BB", 
                          SYSTEM_MOTOR, ERROR_OVERHEAT);

// High-rate streaming data
AP::logger().WriteStreaming("RATE", "Roll,Pitch,Yaw", "fff",
                           gyro_x, gyro_y, gyro_z);
```

### Backend-Specific Operations

```cpp
// Check logging status
if (AP::logger().logging_started()) {
    // Logging is active
}

// Check for storage issues
if (AP::logger().num_dropped() > 0) {
    // Some log data has been dropped
}

// Force log closure before critical operation
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
AP::logger().flush();
#endif

// Prepare for arming
AP::logger().PrepForArming();
```

### Log Management

```cpp
// Get log information
uint16_t last_log = AP::logger().find_last_log();
uint16_t num_logs = AP::logger().get_num_logs();

// Check storage media
if (!AP::logger().CardInserted()) {
    // No storage media available
}

// Emergency erase (use with caution!)
// AP::logger().EraseAll();
```

---

## Safety and Performance Notes

### Critical Data Handling
- Use `WriteCriticalBlock()` only for genuine emergencies (crashes, failsafes)
- Critical messages bypass rate limiting but can degrade normal logging performance
- Reserve critical priority for safety-critical events that must be preserved

### Rate Limiting Considerations
- High-rate logging (>50Hz) is subject to aggressive rate limiting
- Use `WriteStreaming()` for high-frequency sensor data
- Monitor `num_dropped()` to detect logging performance issues
- Consider reducing log rates if storage bandwidth is insufficient

### Thread Safety
- All write methods are thread-safe and can be called from interrupt context
- Buffer management handles concurrent access automatically
- File operations may block briefly - avoid from time-critical contexts

### Storage Management
- Monitor available storage space - full storage can cause filesystem corruption
- Log rotation happens automatically when storage approaches full
- Some backends require specific storage media (SD cards, etc.)
- Erase operations are permanent and cannot be undone

### Performance Impact
- Dynamic format logging has overhead compared to compile-time structures
- Message writers respect time limits to avoid impacting flight control
- Large parameter sets or missions may take multiple cycles to log completely
- Flush operations can cause temporary performance impact

---

## See Also

- [AP_Logger Architecture Documentation](architecture.md) - System design and backend details
- [AP_Logger Usage Examples](examples.md) - Practical usage patterns and code samples
- [LogStructure.h](../LogStructure.h) - Complete message format definitions
- ArduPilot Developer Documentation - Integration guidelines and best practices