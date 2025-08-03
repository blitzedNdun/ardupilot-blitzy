# AP_HAL::Util Class API Documentation

## Overview

The `AP_HAL::Util` class provides essential system utilities and platform abstraction services for ArduPilot autopilot software. This class serves as the foundation for cross-platform functionality, offering formatted output, safety state management, system diagnostics, hardware abstraction, and persistent data handling across diverse embedded platforms.

## Architecture

The Util class implements a virtual interface pattern, enabling platform-specific implementations while maintaining a consistent API across ChibiOS, Linux, Windows, and macOS platforms. The class provides critical services for safety-critical autonomous vehicle operations, including watchdog recovery, persistent state management, and system diagnostics.

```mermaid
classDiagram
    class AP_HAL_Util {
        +snprintf(char*, size_t, const char*, ...) int
        +vsnprintf(char*, size_t, const char*, va_list) int
        +set_soft_armed(bool) void
        +get_soft_armed() bool
        +was_watchdog_reset() bool
        +get_hw_rtc() uint64_t
        +set_hw_rtc(uint64_t) void
        +available_memory() uint32_t
        +thread_info(ExpandingString&) void
        +persistent_data PersistentData
        -soft_armed bool
        -last_armed_change_ms uint32_t
    }
    
    class PersistentData {
        +roll_rad float
        +pitch_rad float
        +yaw_rad float
        +home_lat int32_t
        +home_lon int32_t
        +home_alt_cm int32_t
        +fault_addr uint32_t
        +armed bool
        +safety_state safety_state
    }
    
    AP_HAL_Util --> PersistentData : contains
```

## Public Interface

### Formatted Output Functions

#### snprintf()

```cpp
/**
 * @brief Format string with type-safe printf-style formatting
 * 
 * @details Provides safe formatted string output with compile-time format 
 *          string validation. Uses FMT_PRINTF attribute for format checking
 *          and prevents buffer overflows through size-bounded operation.
 * 
 * @param[out] str       Destination buffer for formatted string
 * @param[in]  size      Maximum size of destination buffer including null terminator
 * @param[in]  format    Printf-style format string with type specifiers
 * @param[in]  ...       Variable arguments matching format specifiers
 * 
 * @return Number of characters that would be written (excluding null terminator)
 *         if buffer was large enough, or negative on encoding error
 * 
 * @note Format string validation occurs at compile-time via FMT_PRINTF(4,5)
 * @warning Buffer must be at least size bytes to prevent overflow
 * 
 * @code{.cpp}
 * char buffer[64];
 * int result = hal.util->snprintf(buffer, sizeof(buffer), 
 *                                "GPS: %d sats, HDOP: %.2f", 
 *                                gps_sats, hdop_value);
 * @endcode
 */
int snprintf(char* str, size_t size, const char *format, ...) FMT_PRINTF(4, 5);
```

#### vsnprintf()

```cpp
/**
 * @brief Format string using variadic argument list
 * 
 * @details Variadic version of snprintf() accepting va_list for argument 
 *          forwarding. Handles size==0 case for length calculation without
 *          buffer modification, supporting vasprintf()-style operations.
 * 
 * @param[out] str       Destination buffer for formatted string
 * @param[in]  size      Maximum size of destination buffer including null terminator
 * @param[in]  format    Printf-style format string with type specifiers
 * @param[in]  ap        Variadic argument list from va_start()
 * 
 * @return Number of characters that would be written (excluding null terminator)
 *         Returns actual length needed even if buffer too small
 * 
 * @note Supports size==0 for length calculation without buffer writes
 * @warning Always null-terminates output when size > 0
 * 
 * @code{.cpp}
 * void log_formatted(const char* format, ...) {
 *     va_list args;
 *     va_start(args, format);
 *     char buffer[256];
 *     hal.util->vsnprintf(buffer, sizeof(buffer), format, args);
 *     va_end(args);
 * }
 * @endcode
 */
int vsnprintf(char* str, size_t size, const char *format, va_list ap);
```

### Safety State Management

#### set_soft_armed()

```cpp
/**
 * @brief Set vehicle soft-armed state for safety control
 * 
 * @details Updates the software arming state which controls actuator output
 *          enablement. Tracks arming state changes with millisecond timestamps
 *          and updates persistent data for watchdog recovery scenarios.
 *          Prevents actuator activation until vehicle code fully initialized.
 * 
 * @param[in] b  New armed state (true=armed, false=disarmed)
 * 
 * @note State changes are timestamped using AP_HAL::millis()
 * @note Persistent data updated only when not recovering from watchdog reset
 * @warning Actuators remain disabled when soft_armed=false regardless of RC input
 * 
 * @code{.cpp}
 * // ARM vehicle after pre-flight checks pass
 * if (all_preflight_checks_passed()) {
 *     hal.util->set_soft_armed(true);
 *     gcs().send_text(MAV_SEVERITY_INFO, "Vehicle ARMED");
 * }
 * @endcode
 */
virtual void set_soft_armed(const bool b);
```

#### get_soft_armed()

```cpp
/**
 * @brief Get current vehicle soft-armed state
 * 
 * @details Returns the current software arming state which determines
 *          whether actuators are enabled for output. This state is
 *          independent of hardware safety switches and RC transmitter
 *          arming sequences.
 * 
 * @return true if vehicle is software-armed, false if disarmed
 * 
 * @note Default state is false to ensure safe system startup
 * @note State persists across watchdog resets via persistent_data
 * 
 * @code{.cpp}
 * if (hal.util->get_soft_armed()) {
 *     // Safe to output motor commands
 *     motors_output();
 * } else {
 *     // Hold motors at zero output
 *     motors_disable();
 * }
 * @endcode
 */
bool get_soft_armed() const { return soft_armed; }
```

#### get_last_armed_change()

```cpp
/**
 * @brief Get timestamp of last arming state change
 * 
 * @details Returns millisecond timestamp when soft_armed state was
 *          last modified. Useful for timing-based safety logic and
 *          arming state transition detection.
 * 
 * @return Millisecond timestamp from AP_HAL::millis() when arming state changed
 * 
 * @note Timestamp updated automatically by set_soft_armed()
 * @note Returns 0 if no state changes have occurred since boot
 * 
 * @code{.cpp}
 * uint32_t armed_duration = AP_HAL::millis() - hal.util->get_last_armed_change();
 * if (hal.util->get_soft_armed() && armed_duration > 1000) {
 *     // Vehicle has been armed for more than 1 second
 *     enable_autonomous_mode();
 * }
 * @endcode
 */
uint32_t get_last_armed_change() const { return last_armed_change_ms; }
```

### Watchdog Recovery System

#### was_watchdog_reset()

```cpp
/**
 * @brief Check if current boot resulted from watchdog timer reset
 * 
 * @details Platform-specific detection of watchdog timer resets enabling
 *          recovery of persistent data and state information. Critical for
 *          fault analysis and automatic recovery procedures.
 * 
 * @return true if watchdog timer caused the reset, false for normal boot
 * 
 * @note Implementation varies by platform (returns false in base class)
 * @note Used to validate persistent_data structure contents
 * @warning Only read persistent_data when this returns true
 * 
 * @code{.cpp}
 * if (hal.util->was_watchdog_reset()) {
 *     // Recover vehicle state from persistent data
 *     recover_attitude(hal.util->last_persistent_data.roll_rad,
 *                     hal.util->last_persistent_data.pitch_rad,
 *                     hal.util->last_persistent_data.yaw_rad);
 *     gcs().send_text(MAV_SEVERITY_CRITICAL, "Recovered from watchdog reset");
 * }
 * @endcode
 */
virtual bool was_watchdog_reset() const { return false; }
```

#### was_watchdog_safety_off()

```cpp
/**
 * @brief Check if watchdog reset occurred with safety switch armed
 * 
 * @details Determines if the watchdog reset happened while the hardware
 *          safety switch was in the armed position, indicating potential
 *          in-flight failure requiring immediate attention.
 * 
 * @return true if watchdog reset with safety switch armed, false otherwise
 * 
 * @note Combines watchdog detection with persistent safety state
 * @warning Critical safety indicator for crash analysis
 * 
 * @code{.cpp}
 * if (hal.util->was_watchdog_safety_off()) {
 *     // Critical: potential in-flight failure
 *     gcs().send_text(MAV_SEVERITY_EMERGENCY, 
 *                    "WATCHDOG RESET WITH SAFETY OFF - CHECK VEHICLE");
 *     // Initiate emergency procedures
 * }
 * @endcode
 */
bool was_watchdog_safety_off() const {
    return was_watchdog_reset() && persistent_data.safety_state == SAFETY_ARMED;
}
```

#### was_watchdog_armed()

```cpp
/**
 * @brief Check if watchdog reset occurred while vehicle was armed
 * 
 * @details Detects watchdog resets that occurred during armed flight,
 *          indicating potential in-flight system failure. Critical for
 *          accident investigation and safety analysis.
 * 
 * @return true if watchdog reset while armed, false otherwise
 * 
 * @note Combines watchdog detection with persistent armed state
 * @warning High-priority safety event requiring investigation
 * 
 * @code{.cpp}
 * if (hal.util->was_watchdog_armed()) {
 *     // Log critical safety event
 *     logger.Write_Error(LogErrorSubsystem::SYSTEM, 
 *                       LogErrorCode::WATCHDOG_RESET_ARMED);
 *     // Disable autonomous modes until investigation
 *     disable_autonomous_modes();
 * }
 * @endcode
 */
bool was_watchdog_armed() const { 
    return was_watchdog_reset() && persistent_data.armed; 
}
```

### Persistent Data Structure

#### PersistentData

```cpp
/**
 * @brief Persistent data structure for watchdog recovery
 * 
 * @details Critical vehicle state preserved across watchdog resets to enable
 *          recovery and fault analysis. Limited to 76 bytes on STM32 platforms
 *          due to backup RAM constraints. Data is only valid after watchdog reset.
 * 
 * @note Structure size limited to 76 bytes on STM32 backup RAM
 * @note Data only valid when was_watchdog_reset() returns true
 * @warning Do not modify structure size without considering platform limits
 * 
 * @code{.cpp}
 * struct PersistentData {
 *     // Vehicle attitude at time of fault (radians)
 *     float roll_rad, pitch_rad, yaw_rad;
 *     
 *     // Home position for recovery navigation
 *     int32_t home_lat, home_lon, home_alt_cm;
 *     
 *     // Fault analysis information
 *     uint32_t fault_addr;        // Fault address from processor
 *     uint32_t fault_icsr;        // Interrupt control state register
 *     uint32_t fault_lr;          // Link register at fault
 *     uint32_t internal_errors;   // Internal error flags
 *     uint16_t internal_error_count;     // Error occurrence count
 *     uint16_t internal_error_last_line; // Source line number
 *     
 *     // Communication statistics
 *     uint32_t spi_count;         // SPI transaction count
 *     uint32_t i2c_count;         // I2C transaction count
 *     uint32_t i2c_isr_count;     // I2C interrupt count
 *     
 *     // Mission and communication state
 *     uint16_t waypoint_num;      // Current waypoint number
 *     uint16_t last_mavlink_msgid; // Last MAVLink message ID
 *     uint16_t last_mavlink_cmd;    // Last MAVLink command
 *     uint16_t semaphore_line;      // Semaphore source line
 *     uint16_t fault_line;          // Fault source line
 *     
 *     // System state flags
 *     uint8_t fault_type;         // Fault classification
 *     uint8_t fault_thd_prio;     // Thread priority at fault
 *     char thread_name4[4];       // Thread name (4 chars max)
 *     int8_t scheduler_task;      // Active scheduler task
 *     bool armed;                 // Vehicle armed state
 *     enum safety_state safety_state; // Hardware safety switch state
 *     bool boot_to_dfu;          // DFU boot request flag
 * };
 * @endcode
 */
struct PersistentData persistent_data;
struct PersistentData last_persistent_data;
```

### Hardware Abstraction Services

#### Custom Directory Configuration

```cpp
/**
 * @brief Get custom log storage directory path
 * 
 * @details Platform-specific override for default log storage location.
 *          Enables custom log destinations for specific hardware platforms
 *          or deployment configurations.
 * 
 * @return Pointer to null-terminated path string, or nullptr for default
 * 
 * @note Default implementation returns nullptr (use system default)
 * @note Path must be valid for target filesystem
 * 
 * @code{.cpp}
 * const char* log_path = hal.util->get_custom_log_directory();
 * if (log_path != nullptr) {
 *     // Use custom log directory
 *     logger.set_log_directory(log_path);
 * }
 * @endcode
 */
virtual const char* get_custom_log_directory() const { return nullptr; }

/**
 * @brief Get custom terrain data directory path
 * 
 * @details Platform-specific override for terrain database storage location.
 *          Enables custom terrain data paths for offline mapping and
 *          terrain following operations.
 * 
 * @return Pointer to null-terminated path string, or nullptr for default
 * 
 * @note Used by terrain database for elevation data storage
 * @note Must have sufficient space for terrain tiles
 * 
 * @code{.cpp}
 * const char* terrain_path = hal.util->get_custom_terrain_directory();
 * if (terrain_path != nullptr) {
 *     terrain.set_data_directory(terrain_path);
 * }
 * @endcode
 */
virtual const char* get_custom_terrain_directory() const { return nullptr; }

/**
 * @brief Get custom general storage directory path
 * 
 * @details Platform-specific override for general file storage location.
 *          Used for mission files, parameter backups, and other
 *          configuration data requiring persistent storage.
 * 
 * @return Pointer to null-terminated path string, or nullptr for default
 * 
 * @note Used for non-log, non-terrain file storage
 * @note Directory must be writable by ArduPilot process
 * 
 * @code{.cpp}
 * const char* storage_path = hal.util->get_custom_storage_directory();
 * if (storage_path != nullptr) {
 *     mission.set_storage_directory(storage_path);
 * }
 * @endcode
 */
virtual const char *get_custom_storage_directory() const { return nullptr; }

/**
 * @brief Get custom parameter defaults file path
 * 
 * @details Platform-specific override for parameter defaults file location.
 *          Enables custom default parameter sets for specific vehicle
 *          configurations or deployment scenarios.
 * 
 * @return Pointer to null-terminated path string, defaults to HAL_PARAM_DEFAULTS_PATH
 * 
 * @note File must contain valid parameter format
 * @note Used during parameter system initialization
 * 
 * @code{.cpp}
 * const char* defaults_file = hal.util->get_custom_defaults_file();
 * param_system.load_defaults(defaults_file);
 * @endcode
 */
virtual const char* get_custom_defaults_file() const {
    return HAL_PARAM_DEFAULTS_PATH;
}
```

#### Real-Time Clock Management

```cpp
/**
 * @brief Set hardware real-time clock in UTC microseconds
 * 
 * @details Updates the hardware RTC with precise UTC time for accurate
 *          timestamping and GPS time synchronization. Critical for
 *          log correlation and navigation accuracy.
 * 
 * @param[in] time_utc_usec  UTC time in microseconds since Unix epoch
 * 
 * @note Pure virtual function requiring platform implementation
 * @note Used for GPS time synchronization and log timestamping
 * @warning Incorrect time affects GPS operation and log analysis
 * 
 * @code{.cpp}
 * // Synchronize RTC with GPS time
 * if (gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
 *     uint64_t gps_time_us = gps.time_epoch_usec();
 *     hal.util->set_hw_rtc(gps_time_us);
 * }
 * @endcode
 */
virtual void set_hw_rtc(uint64_t time_utc_usec) = 0;

/**
 * @brief Get hardware real-time clock in UTC microseconds
 * 
 * @details Retrieves current hardware RTC time with microsecond precision.
 *          Used for accurate timestamping of sensor data, logs, and
 *          telemetry messages.
 * 
 * @return Current UTC time in microseconds since Unix epoch
 * 
 * @note Pure virtual function requiring platform implementation
 * @note Precision depends on hardware RTC capabilities
 * @note May drift without GPS synchronization
 * 
 * @code{.cpp}
 * uint64_t current_time = hal.util->get_hw_rtc();
 * logger.write_timestamp(current_time);
 * @endcode
 */
virtual uint64_t get_hw_rtc() const = 0;
```

### System Diagnostics

#### Memory Management

```cpp
/**
 * @brief Allocate memory with specific characteristics
 * 
 * @details Allocates memory with platform-specific optimizations for
 *          different use cases. Enables DMA-safe allocation, fast access
 *          memory, or filesystem-optimized memory based on usage requirements.
 * 
 * @param[in] size      Number of bytes to allocate
 * @param[in] mem_type  Memory type specification (DMA_SAFE, FAST, FILESYSTEM)
 * 
 * @return Pointer to allocated memory, or nullptr on failure
 * 
 * @note Default implementation uses standard calloc()
 * @note DMA_SAFE ensures cache coherency for DMA operations
 * @note FAST optimizes for processor cache performance
 * @warning Must use matching free_type() call to release memory
 * 
 * @code{.cpp}
 * // Allocate DMA-coherent buffer for sensor data
 * uint8_t* dma_buffer = (uint8_t*)hal.util->malloc_type(1024, 
 *                                       AP_HAL::Util::MEM_DMA_SAFE);
 * if (dma_buffer != nullptr) {
 *     // Use buffer for DMA operations
 *     spi_transfer_dma(dma_buffer, 1024);
 * }
 * @endcode
 */
virtual void *malloc_type(size_t size, Memory_Type mem_type) { 
    return calloc(1, size); 
}

/**
 * @brief Free memory allocated by malloc_type()
 * 
 * @details Releases memory allocated by malloc_type() with proper cleanup
 *          for platform-specific memory types. Size parameter enables
 *          memory pool optimization on some platforms.
 * 
 * @param[in] ptr       Pointer to memory allocated by malloc_type()
 * @param[in] size      Size originally allocated (for optimization)
 * @param[in] mem_type  Memory type used in original allocation
 * 
 * @note Must match memory type from original malloc_type() call
 * @note Size parameter enables memory pool accounting
 * 
 * @code{.cpp}
 * hal.util->free_type(dma_buffer, 1024, AP_HAL::Util::MEM_DMA_SAFE);
 * dma_buffer = nullptr;
 * @endcode
 */
virtual void free_type(void *ptr, size_t size, Memory_Type mem_type) { 
    return free(ptr); 
}

/**
 * @brief Get available free memory in bytes
 * 
 * @details Returns estimate of available free memory for dynamic allocation.
 *          Critical for memory management in resource-constrained embedded
 *          systems. Used for adaptive behavior and out-of-memory detection.
 * 
 * @return Estimated free memory in bytes, minimum 4096 if unknown
 * 
 * @note Default implementation returns 4096 bytes
 * @note Value is estimate and may change rapidly
 * @note Used for memory pressure detection and logging
 * 
 * @code{.cpp}
 * uint32_t free_mem = hal.util->available_memory();
 * if (free_mem < 1024) {
 *     gcs().send_text(MAV_SEVERITY_WARNING, 
 *                    "Low memory: %u bytes free", free_mem);
 *     // Reduce memory usage
 *     reduce_logging_rate();
 * }
 * @endcode
 */
virtual uint32_t available_memory(void) { return 4096; }
```

#### System Information

```cpp
/**
 * @brief Get system identifier string
 * 
 * @details Retrieves formatted system identifier such as serial number
 *          or hardware revision. Used for unique vehicle identification
 *          and hardware tracking.
 * 
 * @param[out] buf  Buffer for null-terminated identifier string (50 bytes)
 * 
 * @return true if identifier available, false if not supported
 * 
 * @note Buffer must be exactly 50 bytes
 * @note String is null-terminated and printable
 * @note Used for unique vehicle identification
 * 
 * @code{.cpp}
 * char system_id[50];
 * if (hal.util->get_system_id(system_id)) {
 *     gcs().send_text(MAV_SEVERITY_INFO, "System ID: %s", system_id);
 * }
 * @endcode
 */
virtual bool get_system_id(char buf[50]) { return false; }

/**
 * @brief Get unformatted system identifier data
 * 
 * @details Retrieves raw binary system identifier data without formatting.
 *          Used for cryptographic operations or exact hardware identification
 *          where formatted strings are insufficient.
 * 
 * @param[out] buf  Buffer for binary identifier data
 * @param[out] len  Length of identifier data written to buffer
 * 
 * @return true if identifier available, false if not supported
 * 
 * @note Data format is platform-specific
 * @note Used for cryptographic key derivation
 * 
 * @code{.cpp}
 * uint8_t raw_id[32];
 * uint8_t id_len;
 * if (hal.util->get_system_id_unformatted(raw_id, id_len)) {
 *     // Use raw ID for cryptographic operations
 *     derive_crypto_key(raw_id, id_len);
 * }
 * @endcode
 */
virtual bool get_system_id_unformatted(uint8_t buf[], uint8_t &len) { 
    return false; 
}
```

#### Thread and Performance Diagnostics

```cpp
/**
 * @brief Request detailed thread information
 * 
 * @details Generates comprehensive thread status information including
 *          stack usage, CPU utilization, and thread states. Critical
 *          for performance analysis and debugging thread-related issues.
 * 
 * @param[out] str  ExpandingString for formatted thread information
 * 
 * @note Default implementation provides no information
 * @note Information format is platform-specific
 * @note Used for performance analysis and debugging
 * 
 * @code{.cpp}
 * ExpandingString thread_status;
 * hal.util->thread_info(thread_status);
 * gcs().send_text(MAV_SEVERITY_INFO, "Threads: %s", thread_status.get_string());
 * @endcode
 */
virtual void thread_info(ExpandingString &str) {}

/**
 * @brief Request DMA contention information
 * 
 * @details Provides detailed DMA controller usage statistics and contention
 *          analysis. Critical for optimizing high-speed sensor data acquisition
 *          and identifying performance bottlenecks.
 * 
 * @param[out] str  ExpandingString for formatted DMA information
 * 
 * @note Used for DMA performance optimization
 * @note Information includes channel usage and conflicts
 * 
 * @code{.cpp}
 * ExpandingString dma_status;
 * hal.util->dma_info(dma_status);
 * logger.Write_Message(dma_status.get_string());
 * @endcode
 */
virtual void dma_info(ExpandingString &str) {}

/**
 * @brief Request memory allocation information
 * 
 * @details Provides detailed memory allocation statistics including
 *          heap usage, fragmentation analysis, and allocation patterns.
 *          Essential for memory leak detection and optimization.
 * 
 * @param[out] str  ExpandingString for formatted memory information
 * 
 * @note Includes heap statistics and fragmentation info
 * @note Used for memory leak detection
 * 
 * @code{.cpp}
 * ExpandingString mem_status;
 * hal.util->mem_info(mem_status);
 * // Log memory status for analysis
 * @endcode
 */
virtual void mem_info(ExpandingString &str) {}

/**
 * @brief Request timer frequency information
 * 
 * @details Provides detailed timer configuration and frequency information
 *          for all system timers. Critical for timing analysis and
 *          real-time performance validation.
 * 
 * @param[out] str  ExpandingString for formatted timer information
 * 
 * @note Includes all timer frequencies and configurations
 * @note Used for real-time performance analysis
 * 
 * @code{.cpp}
 * ExpandingString timer_status;
 * hal.util->timer_info(timer_status);
 * // Verify timer configurations
 * @endcode
 */
virtual void timer_info(ExpandingString &str) {}

/**
 * @brief Log stack usage information
 * 
 * @details Records current stack usage statistics for all threads to
 *          data logger. Critical for stack overflow prevention and
 *          memory optimization in resource-constrained environments.
 * 
 * @note Information logged to flight data logger
 * @note Used for stack overflow prevention
 * @warning Stack overflow can cause system crashes
 * 
 * @code{.cpp}
 * // Periodic stack monitoring
 * static uint32_t last_stack_check = 0;
 * if (AP_HAL::millis() - last_stack_check > 10000) {
 *     hal.util->log_stack_info();
 *     last_stack_check = AP_HAL::millis();
 * }
 * @endcode
 */
virtual void log_stack_info(void) {}
```

### Hardware Features

#### Safety Switch Interface

```cpp
/**
 * @brief Get hardware safety switch state
 * 
 * @details Returns current state of hardware safety switch if present.
 *          Used to determine if vehicle is safe to arm and operate.
 *          Integrated with arming checks and failsafe systems.
 * 
 * @return Current safety switch state (NONE, DISARMED, ARMED)
 * 
 * @note Default implementation returns SAFETY_NONE
 * @note SAFETY_NONE indicates no hardware safety switch present
 * @note Used by arming system for safety validation
 * 
 * @code{.cpp}
 * enum safety_state {
 *     SAFETY_NONE,      // No safety switch present
 *     SAFETY_DISARMED,  // Safety switch prevents arming
 *     SAFETY_ARMED,     // Safety switch allows arming
 * };
 * 
 * if (hal.util->safety_switch_state() == SAFETY_DISARMED) {
 *     // Prevent vehicle arming
 *     arming_blocked = true;
 * }
 * @endcode
 */
virtual enum safety_state safety_switch_state(void) { return SAFETY_NONE; }
```

#### Tone Alarm System

```cpp
/**
 * @brief Initialize tone alarm system
 * 
 * @details Initializes buzzer/tone alarm hardware for audio notifications.
 *          Enables audio feedback for arming status, warnings, and alerts.
 * 
 * @param[in] types  Bitmask of supported tone types
 * 
 * @return true if initialization successful, false if not supported
 * 
 * @note Default implementation returns false (not supported)
 * @note Used for audio status notifications
 * 
 * @code{.cpp}
 * if (hal.util->toneAlarm_init(0xFF)) {
 *     // Tone alarm available for notifications
 *     tone_alarm_available = true;
 * }
 * @endcode
 */
virtual bool toneAlarm_init(uint8_t types) { return false; }

/**
 * @brief Set buzzer tone parameters
 * 
 * @details Configures buzzer output with specified frequency, volume,
 *          and duration for audio notifications and alerts.
 * 
 * @param[in] frequency    Tone frequency in Hz
 * @param[in] volume       Tone volume (0.0 to 1.0)
 * @param[in] duration_ms  Tone duration in milliseconds
 * 
 * @note Default implementation does nothing
 * @note Used for status notifications and alerts
 * 
 * @code{.cpp}
 * // Play arming tone
 * hal.util->toneAlarm_set_buzzer_tone(1000.0f, 0.5f, 200);
 * @endcode
 */
virtual void toneAlarm_set_buzzer_tone(float frequency, float volume, uint32_t duration_ms) {}
```

#### IMU Heating System

```cpp
/**
 * @brief Set current IMU temperature reading
 * 
 * @details Updates IMU heating controller with current temperature reading
 *          for precise temperature control. Critical for IMU bias stability
 *          in varying environmental conditions.
 * 
 * @param[in] current  Current IMU temperature in degrees Celsius
 * 
 * @note Used by IMU heating controller for temperature regulation
 * @note Improves IMU bias stability and accuracy
 * 
 * @code{.cpp}
 * float imu_temp = imu.get_temperature();
 * hal.util->set_imu_temp(imu_temp);
 * @endcode
 */
virtual void set_imu_temp(float current) {}

/**
 * @brief Set IMU target temperature
 * 
 * @details Configures target temperature for IMU heating system.
 *          Enables precise thermal management for optimal IMU performance
 *          across varying environmental conditions.
 * 
 * @param[in] target  Pointer to target temperature in degrees Celsius
 * 
 * @note Used for IMU thermal management
 * @note Improves sensor stability and reduces temperature-dependent bias
 * 
 * @code{.cpp}
 * int8_t target_temp = 60; // 60°C target
 * hal.util->set_imu_target_temp(&target_temp);
 * @endcode
 */
virtual void set_imu_target_temp(int8_t *target) {}
```

### Cryptographic Services

#### Random Number Generation

```cpp
/**
 * @brief Generate random values for cryptographic use
 * 
 * @details Generates cryptographically suitable random data using
 *          platform-specific entropy sources. Used for key generation,
 *          nonces, and security-critical randomization.
 * 
 * @param[out] data  Buffer for random data
 * @param[in]  size  Number of random bytes to generate
 * 
 * @return true if random data generated successfully, false if not available
 * 
 * @note Default implementation returns false
 * @note Quality depends on platform entropy sources
 * @warning Not suitable for security if returns false
 * 
 * @code{.cpp}
 * uint8_t random_key[32];
 * if (hal.util->get_random_vals(random_key, sizeof(random_key))) {
 *     // Use random key for cryptographic operations
 *     initialize_crypto(random_key);
 * }
 * @endcode
 */
virtual bool get_random_vals(uint8_t* data, size_t size) { return false; }

/**
 * @brief Generate true random values with entropy blocking
 * 
 * @details Generates high-quality random data by blocking until sufficient
 *          entropy is available. Provides cryptographically strong randomness
 *          suitable for key generation and security-critical operations.
 * 
 * @param[out] data        Buffer for random data
 * @param[in]  size        Number of random bytes to generate
 * @param[in]  timeout_us  Maximum time to wait for entropy in microseconds
 * 
 * @return true if high-quality random data generated, false on timeout/failure
 * 
 * @note Blocks until entropy available or timeout
 * @note Higher quality than get_random_vals()
 * @warning May block for extended periods on low-entropy systems
 * 
 * @code{.cpp}
 * uint8_t crypto_key[32];
 * if (hal.util->get_true_random_vals(crypto_key, sizeof(crypto_key), 5000000)) {
 *     // High-quality random key generated within 5 seconds
 *     setup_secure_communications(crypto_key);
 * }
 * @endcode
 */
virtual bool get_true_random_vals(uint8_t* data, size_t size, uint32_t timeout_us) { 
    return false; 
}
```

### Advanced System Features

#### Bootloader Management

```cpp
/**
 * @brief Flash new bootloader to hardware
 * 
 * @details Updates hardware bootloader with new version, typically from
 *          ROMFS embedded in firmware. Critical for hardware feature updates
 *          and security patches.
 * 
 * @return FlashBootloader result code indicating success or failure type
 * 
 * @note Default implementation returns NOT_AVAILABLE
 * @note Operation requires special hardware support
 * @warning Bootloader corruption can brick hardware
 * 
 * @code{.cpp}
 * enum class FlashBootloader {
 *     OK=0,                // Bootloader updated successfully
 *     NO_CHANGE=1,         // No update needed (same version)
 *     FAIL=2,              // Update failed
 *     NOT_AVAILABLE=3,     // Feature not supported
 *     NOT_SIGNED=4,        // Bootloader not properly signed
 * };
 * 
 * auto result = hal.util->flash_bootloader();
 * if (result == FlashBootloader::OK) {
 *     gcs().send_text(MAV_SEVERITY_INFO, "Bootloader updated");
 * }
 * @endcode
 */
virtual FlashBootloader flash_bootloader() { return FlashBootloader::NOT_AVAILABLE; }
```

#### Command Line Interface

```cpp
/**
 * @brief Get command line arguments
 * 
 * @details Retrieves command line arguments passed to ArduPilot process,
 *          typically used in SITL or Linux implementations for parameter
 *          override and configuration.
 * 
 * @param[out] argc  Number of command line arguments
 * @param[out] argv  Array of argument strings
 * 
 * @note Default implementation sets argc=0
 * @note Primarily used in SITL and Linux implementations
 * 
 * @code{.cpp}
 * uint8_t argc;
 * char * const *argv;
 * hal.util->commandline_arguments(argc, argv);
 * for (uint8_t i = 0; i < argc; i++) {
 *     process_argument(argv[i]);
 * }
 * @endcode
 */
virtual void commandline_arguments(uint8_t &argc, char * const *&argv) { argc = 0; }

/**
 * @brief Set command line parameters to EEPROM on startup
 * 
 * @details Processes command line parameter overrides and stores them
 *          to EEPROM for persistent configuration. Used primarily in
 *          development and testing environments.
 * 
 * @note Default implementation does nothing
 * @note Used for parameter override during development
 * 
 * @code{.cpp}
 * // Called during system initialization
 * hal.util->set_cmdline_parameters();
 * @endcode
 */
virtual void set_cmdline_parameters() {}
```

#### Persistent Parameter Management

```cpp
/**
 * @brief Load persistent parameters from bootloader sector
 * 
 * @details Loads parameters stored in bootloader-managed flash sector,
 *          enabling parameter persistence across firmware updates.
 *          Critical for maintaining configuration during upgrades.
 * 
 * @param[out] str  ExpandingString for status/error messages
 * 
 * @return true if parameters loaded successfully, false on failure
 * 
 * @note Used for parameter persistence across firmware updates
 * @note Default implementation returns false
 * 
 * @code{.cpp}
 * ExpandingString load_status;
 * if (hal.util->load_persistent_params(load_status)) {
 *     gcs().send_text(MAV_SEVERITY_INFO, "Persistent params loaded");
 * } else {
 *     gcs().send_text(MAV_SEVERITY_WARNING, "Load failed: %s", 
 *                    load_status.get_string());
 * }
 * @endcode
 */
virtual bool load_persistent_params(ExpandingString &str) const { return false; }

/**
 * @brief Get persistent parameter by name
 * 
 * @details Retrieves specific persistent parameter value by name from
 *          bootloader-managed storage. Enables selective parameter access
 *          without loading entire parameter set.
 * 
 * @param[in]     name   Parameter name to retrieve
 * @param[out]    value  Buffer for parameter value string
 * @param[in,out] len    Buffer size in, actual length out
 * 
 * @return true if parameter found and retrieved, false otherwise
 * 
 * @note Used for selective persistent parameter access
 * @note Default implementation returns false
 * 
 * @code{.cpp}
 * char param_value[64];
 * size_t value_len = sizeof(param_value);
 * if (hal.util->get_persistent_param_by_name("FRAME_CLASS", 
 *                                           param_value, value_len)) {
 *     // Use persistent parameter value
 *     configure_frame_class(param_value);
 * }
 * @endcode
 */
virtual bool get_persistent_param_by_name(const char *name, char* value, size_t& len) const {
    return false;
}
```

#### Debug and Development Support

```cpp
/**
 * @brief Attempt to trap processor for debugger
 * 
 * @details Attempts to halt processor execution to allow attached
 *          debugger to break in for debugging. Used during development
 *          and fault analysis.
 * 
 * @return true if trap successful, false if not supported
 * 
 * @note Default implementation returns false
 * @note Used for development debugging only
 * @warning Can halt system operation if debugger not attached
 * 
 * @code{.cpp}
 * if (debug_trap_requested) {
 *     if (hal.util->trap()) {
 *         // Debugger should break here
 *     }
 * }
 * @endcode
 */
virtual bool trap() const { return false; }
```

### Crash Dump and Recovery

#### Crash Dump Management

```cpp
/**
 * @brief Get size of last crash dump
 * 
 * @details Returns size of crash dump data from last system fault,
 *          enabling crash dump retrieval and analysis. Critical for
 *          post-crash debugging and reliability analysis.
 * 
 * @return Size of crash dump in bytes, 0 if no dump available
 * 
 * @note Only available if AP_CRASHDUMP_ENABLED is defined
 * @note Used for crash analysis and debugging
 * 
 * @code{.cpp}
 * #if AP_CRASHDUMP_ENABLED
 * size_t dump_size = hal.util->last_crash_dump_size();
 * if (dump_size > 0) {
 *     // Crash dump available for analysis
 *     process_crash_dump();
 * }
 * #endif
 * @endcode
 */
#if AP_CRASHDUMP_ENABLED
virtual size_t last_crash_dump_size() const { return 0; }

/**
 * @brief Get pointer to last crash dump data
 * 
 * @details Returns pointer to crash dump data from last system fault.
 *          Enables direct access to crash information for analysis
 *          and debugging purposes.
 * 
 * @return Pointer to crash dump data, nullptr if no dump available
 * 
 * @note Only available if AP_CRASHDUMP_ENABLED is defined
 * @note Data size available from last_crash_dump_size()
 * @warning Pointer may become invalid after system operations
 * 
 * @code{.cpp}
 * #if AP_CRASHDUMP_ENABLED
 * void* dump_ptr = hal.util->last_crash_dump_ptr();
 * size_t dump_size = hal.util->last_crash_dump_size();
 * if (dump_ptr != nullptr && dump_size > 0) {
 *     // Process crash dump data
 *     analyze_crash_dump(dump_ptr, dump_size);
 * }
 * #endif
 * @endcode
 */
virtual void* last_crash_dump_ptr() const { return nullptr; }
#endif
```

#### DFU Boot Control

```cpp
/**
 * @brief Reboot system into DFU (Device Firmware Update) mode
 * 
 * @details Initiates system reboot into DFU mode for firmware updates
 *          via USB. Enables field firmware updates without special
 *          hardware or bootloader activation sequences.
 * 
 * @note Only available if HAL_ENABLE_DFU_BOOT is defined
 * @note System will reboot immediately upon call
 * @warning All current operations will be terminated
 * 
 * @code{.cpp}
 * #if HAL_ENABLE_DFU_BOOT
 * if (dfu_update_requested) {
 *     gcs().send_text(MAV_SEVERITY_INFO, "Rebooting to DFU mode");
 *     hal.util->boot_to_dfu();
 *     // System reboots here
 * }
 * #endif
 * @endcode
 */
#if HAL_ENABLE_DFU_BOOT
virtual void boot_to_dfu(void) {}
#endif
```

### UART Communication Diagnostics

#### UART Statistics and Logging

```cpp
/**
 * @brief Request UART I/O statistics information
 * 
 * @details Provides detailed UART communication statistics including
 *          baud rates, error counts, buffer utilization, and throughput
 *          metrics. Critical for communication link analysis and optimization.
 * 
 * @param[out] str  ExpandingString for formatted UART information
 * 
 * @note Only available if HAL_UART_STATS_ENABLED is defined
 * @note Includes all configured UART ports
 * @note Used for communication link diagnostics
 * 
 * @code{.cpp}
 * #if HAL_UART_STATS_ENABLED
 * ExpandingString uart_status;
 * hal.util->uart_info(uart_status);
 * gcs().send_text(MAV_SEVERITY_INFO, "UART: %s", uart_status.get_string());
 * #endif
 * @endcode
 */
#if HAL_UART_STATS_ENABLED
virtual void uart_info(ExpandingString &str) {}

/**
 * @brief Log UART statistics to flight data logger
 * 
 * @details Records current UART communication statistics to flight data
 *          logger for post-flight analysis. Enables communication
 *          performance analysis and troubleshooting.
 * 
 * @note Only available if HAL_UART_STATS_ENABLED and HAL_LOGGING_ENABLED
 * @note Automatically logged to flight data
 * @note Used for communication performance analysis
 * 
 * @code{.cpp}
 * #if HAL_UART_STATS_ENABLED && HAL_LOGGING_ENABLED
 * // Periodic UART statistics logging
 * static uint32_t last_uart_log = 0;
 * if (AP_HAL::millis() - last_uart_log > 5000) {
 *     hal.util->uart_log();
 *     last_uart_log = AP_HAL::millis();
 * }
 * #endif
 * @endcode
 */
#if HAL_LOGGING_ENABLED
virtual void uart_log() {}
#endif
#endif // HAL_UART_STATS_ENABLED
```

## Error Handling and Safety

### Stack Overflow Protection

```cpp
/**
 * @brief Stack overflow error handler (C linkage)
 * 
 * @details Low-level RTOS callback for stack overflow detection.
 *          Records thread information and initiates appropriate
 *          recovery action based on vehicle arming state.
 * 
 * @param[in] thread_name  Name of thread that overflowed stack
 * 
 * @note Called automatically by RTOS on stack overflow detection
 * @note Records fault information in persistent_data
 * @warning Critical safety event requiring immediate attention
 * 
 * Source: libraries/AP_HAL/Util.cpp:87
 */
extern "C" void AP_stack_overflow(const char *thread_name);

/**
 * @brief Memory guard error handler (C linkage)
 * 
 * @details Memory guard violation callback for buffer overflow detection.
 *          Triggered by --enable-memory-guard build option to detect
 *          memory corruption and buffer overruns.
 * 
 * @param[in] size  Size of memory allocation that triggered guard error
 * 
 * @note Called automatically on memory guard violations
 * @note Used for memory corruption detection during development
 * @warning Indicates potential memory corruption bug
 * 
 * Source: libraries/AP_HAL/Util.cpp:109
 */
extern "C" void AP_memory_guard_error(uint32_t size);
```

## Memory Management Enumerations

### Memory_Type

```cpp
/**
 * @brief Memory allocation type specification
 * 
 * @details Defines memory allocation types for platform-specific
 *          optimization. Enables selection of appropriate memory
 *          regions based on usage requirements.
 */
enum Memory_Type {
    MEM_DMA_SAFE,    ///< DMA-coherent memory for hardware operations
    MEM_FAST,        ///< Fast access memory optimized for CPU cache
    MEM_FILESYSTEM   ///< Memory optimized for filesystem operations
};
```

### Safety State Enumeration

```cpp
/**
 * @brief Hardware safety switch state enumeration
 * 
 * @details Defines possible states of hardware safety switch used
 *          for vehicle arming control and safety validation.
 */
enum safety_state : uint8_t {
    SAFETY_NONE,      ///< No safety switch present on hardware
    SAFETY_DISARMED,  ///< Safety switch prevents vehicle arming
    SAFETY_ARMED,     ///< Safety switch allows vehicle arming
};
```

### Bootloader Flash Result

```cpp
/**
 * @brief Bootloader flash operation result codes
 * 
 * @details Return codes for bootloader update operations indicating
 *          success, failure reasons, and availability status.
 */
enum class FlashBootloader {
    OK=0,               ///< Bootloader updated successfully
    NO_CHANGE=1,        ///< No update needed (same version)
    FAIL=2,             ///< Update operation failed
    NOT_AVAILABLE=3,    ///< Feature not supported on platform
    NOT_SIGNED=4,       ///< Bootloader signature validation failed
};
```

## Usage Examples

### Basic System Initialization

```cpp
void system_init() {
    // Set up formatted output for debugging
    char debug_msg[128];
    hal.util->snprintf(debug_msg, sizeof(debug_msg), 
                      "ArduPilot starting on %s", hal.util->get_system_id_str());
    
    // Check for watchdog recovery
    if (hal.util->was_watchdog_reset()) {
        if (hal.util->was_watchdog_armed()) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "RECOVERED FROM WATCHDOG RESET WHILE ARMED");
            // Log persistent data for analysis
            log_persistent_data();
        }
        
        // Restore critical state from persistent data
        restore_vehicle_state();
    }
    
    // Initialize custom directories
    setup_custom_directories();
    
    // Synchronize RTC if GPS available
    sync_rtc_with_gps();
}

void setup_custom_directories() {
    const char* log_dir = hal.util->get_custom_log_directory();
    if (log_dir != nullptr) {
        logger.set_log_directory(log_dir);
    }
    
    const char* terrain_dir = hal.util->get_custom_terrain_directory();
    if (terrain_dir != nullptr) {
        terrain.set_data_directory(terrain_dir);
    }
}
```

### Safety State Management

```cpp
void handle_arming_request() {
    // Check hardware safety switch
    auto safety_state = hal.util->safety_switch_state();
    if (safety_state == AP_HAL::Util::SAFETY_DISARMED) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Arming blocked by safety switch");
        return;
    }
    
    // Perform comprehensive pre-flight checks
    if (preflight_checks_passed()) {
        // Arm the vehicle
        hal.util->set_soft_armed(true);
        
        // Log arming event with timestamp
        uint32_t arm_time = hal.util->get_last_armed_change();
        logger.Write_Event(LogEvent::ARMED, arm_time);
        
        // Audio notification if available
        if (hal.util->toneAlarm_init(0xFF)) {
            hal.util->toneAlarm_set_buzzer_tone(1000.0f, 0.5f, 500);
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, "Vehicle ARMED");
    } else {
        gcs().send_text(MAV_SEVERITY_WARNING, "Pre-flight checks failed");
    }
}

void monitor_armed_duration() {
    if (hal.util->get_soft_armed()) {
        uint32_t armed_duration = AP_HAL::millis() - hal.util->get_last_armed_change();
        
        // Warn if armed for extended period without movement
        if (armed_duration > 300000) { // 5 minutes
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Vehicle armed for %u minutes without flight", 
                           armed_duration / 60000);
        }
    }
}
```

### System Diagnostics

```cpp
void perform_system_diagnostics() {
    // Check available memory
    uint32_t free_mem = hal.util->available_memory();
    if (free_mem < 2048) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Low memory warning: %u bytes free", free_mem);
        
        // Enable memory conservation mode
        reduce_memory_usage();
    }
    
    // Generate comprehensive system status report
    ExpandingString system_report;
    
    // Thread information
    system_report.printf("=== THREAD INFO ===\n");
    hal.util->thread_info(system_report);
    
    // Memory information
    system_report.printf("\n=== MEMORY INFO ===\n");
    hal.util->mem_info(system_report);
    
    // DMA status
    system_report.printf("\n=== DMA INFO ===\n");
    hal.util->dma_info(system_report);
    
    // Timer configuration
    system_report.printf("\n=== TIMER INFO ===\n");
    hal.util->timer_info(system_report);
    
    #if HAL_UART_STATS_ENABLED
    // UART statistics
    system_report.printf("\n=== UART INFO ===\n");
    hal.util->uart_info(system_report);
    #endif
    
    // Log complete report
    logger.Write_Message(system_report.get_string());
    
    // Log stack usage for overflow prevention
    hal.util->log_stack_info();
}

void monitor_system_health() {
    static uint32_t last_health_check = 0;
    
    if (AP_HAL::millis() - last_health_check > 10000) { // Every 10 seconds
        // Check for persistent faults
        if (hal.util->persistent_data.internal_error_count > 0) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "System has %u internal errors", 
                           hal.util->persistent_data.internal_error_count);
        }
        
        // Monitor memory pressure
        uint32_t free_mem = hal.util->available_memory();
        logger.Write("MEM", "TimeUS,FreeMem", "QI", 
                    AP_HAL::micros64(), free_mem);
        
        last_health_check = AP_HAL::millis();
    }
}
```

### Hardware Abstraction Services

```cpp
void initialize_hardware_services() {
    // Get system identification
    char system_id[50];
    if (hal.util->get_system_id(system_id)) {
        gcs().send_text(MAV_SEVERITY_INFO, "System ID: %s", system_id);
        
        // Use for unique vehicle identification
        set_vehicle_id(system_id);
    }
    
    // Initialize IMU heating if supported
    int8_t target_temp = 60; // 60°C for optimal performance
    hal.util->set_imu_target_temp(&target_temp);
    
    // Set up RTC synchronization
    setup_rtc_sync();
    
    // Allocate DMA-safe buffers for high-speed operations
    setup_dma_buffers();
}

void setup_rtc_sync() {
    // Synchronize hardware RTC with GPS time when available
    if (gps.status() >= AP_GPS::GPS_OK_FIX_3D && gps.time_epoch_usec() > 0) {
        uint64_t gps_time = gps.time_epoch_usec();
        hal.util->set_hw_rtc(gps_time);
        
        gcs().send_text(MAV_SEVERITY_INFO, "RTC synchronized with GPS");
    }
}

void setup_dma_buffers() {
    // Allocate DMA-coherent buffer for sensor data
    sensor_dma_buffer = (uint8_t*)hal.util->malloc_type(4096, 
                                    AP_HAL::Util::MEM_DMA_SAFE);
    if (sensor_dma_buffer != nullptr) {
        // Buffer ready for DMA operations
        initialize_dma_transfers();
    }
    
    // Allocate fast access buffer for control calculations
    control_buffer = (float*)hal.util->malloc_type(1024 * sizeof(float), 
                                  AP_HAL::Util::MEM_FAST);
}
```

### Advanced Features

```cpp
void handle_firmware_update() {
    // Check if bootloader update available
    auto flash_result = hal.util->flash_bootloader();
    
    switch (flash_result) {
        case AP_HAL::Util::FlashBootloader::OK:
            gcs().send_text(MAV_SEVERITY_INFO, "Bootloader updated successfully");
            break;
            
        case AP_HAL::Util::FlashBootloader::NO_CHANGE:
            gcs().send_text(MAV_SEVERITY_INFO, "Bootloader already current");
            break;
            
        case AP_HAL::Util::FlashBootloader::NOT_SIGNED:
            gcs().send_text(MAV_SEVERITY_ERROR, "Bootloader signature invalid");
            break;
            
        case AP_HAL::Util::FlashBootloader::FAIL:
            gcs().send_text(MAV_SEVERITY_ERROR, "Bootloader update failed");
            break;
            
        case AP_HAL::Util::FlashBootloader::NOT_AVAILABLE:
            // Feature not supported on this platform
            break;
    }
}

void setup_cryptographic_services() {
    // Generate random key for secure communications
    uint8_t crypto_key[32];
    
    if (hal.util->get_true_random_vals(crypto_key, sizeof(crypto_key), 5000000)) {
        // High-quality random key generated
        initialize_secure_communications(crypto_key);
        gcs().send_text(MAV_SEVERITY_INFO, "Secure communications enabled");
    } else if (hal.util->get_random_vals(crypto_key, sizeof(crypto_key))) {
        // Standard random key fallback
        initialize_basic_security(crypto_key);
        gcs().send_text(MAV_SEVERITY_WARNING, "Using basic random key");
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "No random number generator available");
    }
}

#if AP_CRASHDUMP_ENABLED
void analyze_crash_dump() {
    size_t dump_size = hal.util->last_crash_dump_size();
    void* dump_ptr = hal.util->last_crash_dump_ptr();
    
    if (dump_size > 0 && dump_ptr != nullptr) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, 
                       "Crash dump available: %u bytes", dump_size);
        
        // Process crash dump for analysis
        process_crash_data(dump_ptr, dump_size);
        
        // Log crash information
        logger.Write_Event(LogEvent::CRASH_DUMP_AVAILABLE, dump_size);
    }
}
#endif
```

## Thread Safety and Synchronization

The AP_HAL::Util class is designed for safe concurrent access in multi-threaded environments:

- **Atomic Operations**: Simple state queries use atomic reads where supported
- **Persistent Data**: Protected by platform-specific synchronization mechanisms  
- **Memory Allocation**: Thread-safe allocation through platform HAL implementations
- **Diagnostic Functions**: Safe for concurrent access with internal synchronization

## Platform Compatibility

The Util class provides consistent interfaces across all supported ArduPilot platforms:

| Platform | Key Features | Limitations |
|----------|-------------|-------------|
| **ChibiOS/STM32** | Full feature support, hardware RTC, DMA memory | 76-byte persistent data limit |
| **Linux** | File system access, command line args, unlimited memory | No hardware-specific features |
| **Windows/macOS** | Development/SITL support, debugging features | Simulation environment only |
| **ESP32** | WiFi integration, flash storage | Limited memory and processing |

## Performance Considerations

- **Formatted Output**: Optimized for embedded systems with minimal heap usage
- **Memory Allocation**: Type-specific allocation reduces fragmentation
- **Diagnostic Functions**: Designed for periodic use, not high-frequency calls
- **Persistent Data**: Optimized for fast access during critical recovery scenarios

## Integration with ArduPilot Subsystems

The Util class integrates with core ArduPilot systems:

- **Parameter System**: Provides persistent storage and command-line override support
- **Logging System**: Enables custom log directories and diagnostic data collection
- **Safety Systems**: Manages arming state and safety switch integration
- **Navigation**: Supports custom terrain and storage directories
- **Communication**: Provides system identification and diagnostic reporting
- **Scheduler**: Supplies performance monitoring and thread analysis capabilities

## Conclusion

The AP_HAL::Util class serves as the foundation for cross-platform system services in ArduPilot, providing essential utilities for formatted output, safety state management, system diagnostics, and hardware abstraction. Its comprehensive interface enables robust, reliable operation across diverse autonomous vehicle platforms while maintaining the safety-critical requirements essential for autonomous flight operations.

This documentation covers the complete public interface with detailed explanations, usage examples, and safety considerations. The class's design prioritizes safety, reliability, and cross-platform compatibility while providing the essential services required for professional-grade autonomous vehicle control systems.

**Source References:**
- Header: `libraries/AP_HAL/Util.h`
- Implementation: `libraries/AP_HAL/Util.cpp`
- Platform Implementations: `libraries/AP_HAL_*/` directories