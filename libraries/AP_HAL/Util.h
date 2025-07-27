#pragma once

#include <stdarg.h>
#include <AP_Common/AP_Common.h> // for FMT_PRINTF
#include "AP_HAL_Namespace.h"
#include <AP_Logger/AP_Logger_config.h>

class ExpandingString;

/**
 * @brief Hardware Abstraction Layer Utility Interface
 * 
 * @details The AP_HAL::Util class provides an abstract interface for platform-specific
 *          utility functions including string formatting, memory allocation, system
 *          identification, diagnostic information, and safety state management.
 *          This class enables ArduPilot to maintain consistent behavior across
 *          different hardware platforms (ChibiOS, Linux, ESP32, etc.) while
 *          providing access to platform-specific capabilities.
 * 
 * Key responsibilities include:
 * - Safe string formatting with buffer overflow protection
 * - Memory allocation with DMA safety considerations
 * - System diagnostic information collection
 * - Persistent data management across reboots and watchdog resets
 * - Hardware RTC management and time synchronization
 * - Safety state tracking and arming control
 * - Platform-specific directory and file path management
 * 
 * This abstract base class must be implemented by each HAL backend to provide
 * platform-specific implementations of these utility functions.
 * 
 * @note All memory allocation functions should handle out-of-memory conditions gracefully
 * @warning Implementations must ensure thread-safety for concurrent access patterns
 */
class AP_HAL::Util {
public:
    /**
     * @brief Formatted string printing with buffer overflow protection
     * 
     * @details Provides safe string formatting similar to standard snprintf,
     *          with automatic buffer overflow protection and null termination
     *          guarantees. This method ensures consistent cross-platform
     *          behavior regardless of underlying C library implementation.
     * 
     * @param[out] str     Destination buffer for formatted string output
     * @param[in]  size    Maximum size of destination buffer including null terminator
     * @param[in]  format  Printf-style format string with conversion specifiers
     * @param[in]  ...     Variable arguments matching format specifiers
     * 
     * @return Number of characters that would be written (excluding null terminator)
     *         if the buffer were sufficiently large. Returns negative value on error.
     *         If return value >= size, output was truncated.
     * 
     * @note Output is always null-terminated when size > 0
     * @warning Buffer must be at least 'size' bytes allocated to prevent memory corruption
     */
    int snprintf(char* str, size_t size,
                 const char *format, ...) FMT_PRINTF(4, 5);

    /**
     * @brief Variable-argument formatted string printing with buffer overflow protection
     * 
     * @details Similar to snprintf but accepts a va_list for variable arguments,
     *          enabling wrapper functions to provide formatted string capabilities.
     *          Ensures consistent cross-platform behavior with buffer overflow protection.
     * 
     * @param[out] str     Destination buffer for formatted string output
     * @param[in]  size    Maximum size of destination buffer including null terminator
     * @param[in]  format  Printf-style format string with conversion specifiers
     * @param[in]  ap      Variable argument list prepared by va_start()
     * 
     * @return Number of characters that would be written (excluding null terminator)
     *         if the buffer were sufficiently large. Returns negative value on error.
     *         If return value >= size, output was truncated.
     * 
     * @note Output is always null-terminated when size > 0
     * @warning Caller must call va_start() before and va_end() after this function
     */
    int vsnprintf(char* str, size_t size,
                  const char *format, va_list ap);

    /**
     * @brief Set the software arming state of the vehicle
     * 
     * @details Controls the software arming state which gates actuator output
     *          to prevent unintended motor/servo activation during system startup
     *          or configuration. This is a critical safety mechanism that works
     *          in conjunction with hardware safety switches.
     * 
     * @param[in] b  true to enable software arming (allow actuator outputs),
     *               false to disable software arming (prevent actuator outputs)
     * 
     * @note Software arming state is independent of hardware safety switches
     * @warning Changing armed state affects all actuator outputs immediately
     * @warning Default state is disarmed to prevent accidental motor activation
     */
    virtual void set_soft_armed(const bool b);
    
    /**
     * @brief Get the current software arming state
     * 
     * @details Returns the current software arming state which determines
     *          whether actuator outputs are permitted. This state is used
     *          throughout the system to gate safety-critical operations.
     * 
     * @return true if software armed (actuators enabled), false if disarmed
     * 
     * @note This state is separate from hardware safety switch status
     */
    bool get_soft_armed() const { return soft_armed; }

    /**
     * @brief Get timestamp of last armed state change
     * 
     * @details Returns the system time in milliseconds when the armed state
     *          was last modified, useful for tracking arming duration and
     *          implementing time-based safety policies.
     * 
     * @return Timestamp in milliseconds since system boot when armed state last changed
     * 
     * @note Timestamp is updated on both arming and disarming transitions
     */
    uint32_t get_last_armed_change() const { return last_armed_change_ms; };

    /**
     * @brief Check if the current boot resulted from a watchdog reset
     * 
     * @details Determines whether the system was restarted due to a watchdog
     *          timeout, indicating a potential firmware hang or hardware fault.
     *          This information is critical for crash analysis and fault recovery.
     * 
     * @return true if this boot was caused by watchdog reset, false for normal boot
     * 
     * @note Persistent data is only valid when this method returns true
     * @warning False positives may occur on some platforms - verify with crash analysis
     */
    virtual bool was_watchdog_reset() const { return false; }

    /**
     * @brief Check if safety switch was armed during watchdog reset
     * 
     * @details Determines if the vehicle's safety switch was in the armed position
     *          when the watchdog reset occurred. This is critical information for
     *          understanding the vehicle's operational state during the fault.
     * 
     * @return true if watchdog reset occurred with safety switch armed, false otherwise
     * 
     * @note Only valid when was_watchdog_reset() returns true
     * @warning This indicates potential in-flight failure requiring immediate analysis
     */
    bool was_watchdog_safety_off() const {
        return was_watchdog_reset() && persistent_data.safety_state == SAFETY_ARMED;
    }

    /**
     * @brief Check if vehicle was software-armed during watchdog reset
     * 
     * @details Determines if the vehicle was in software-armed state (motors could
     *          be spinning) when the watchdog reset occurred. This is the most
     *          critical indicator of potential in-flight failure scenarios.
     * 
     * @return true if watchdog reset occurred while vehicle was armed, false otherwise
     * 
     * @note Only valid when was_watchdog_reset() returns true
     * @warning This strongly indicates in-flight failure requiring immediate investigation
     */
    bool was_watchdog_armed() const { return was_watchdog_reset() && persistent_data.armed; }

    /**
     * @brief Get custom directory path for log file storage
     * 
     * @details Returns platform-specific directory path for storing flight logs
     *          and diagnostic files. Used by the logging system to determine
     *          where to write .bin log files and crash dumps.
     * 
     * @return Pointer to null-terminated directory path string, or nullptr for default
     * 
     * @note Returned path must include trailing path separator if directory specific
     * @note Default behavior uses platform-standard logging directories
     * @note Path must be writable by the ArduPilot process for logging to function
     */
    virtual const char* get_custom_log_directory() const { return nullptr; }
    
    /**
     * @brief Get custom directory path for terrain database storage
     * 
     * @details Returns platform-specific directory path for caching terrain
     *          elevation data downloaded from external servers. Used by the
     *          terrain database system for offline terrain following.
     * 
     * @return Pointer to null-terminated directory path string, or nullptr for default
     * 
     * @note Returned path must include trailing path separator if directory specific
     * @note Directory should be persistent across reboots for terrain caching effectiveness
     * @note Path must allow both read and write access for terrain database operations
     */
    virtual const char* get_custom_terrain_directory() const { return nullptr;  }
    
    /**
     * @brief Get custom directory path for general storage operations
     * 
     * @details Returns platform-specific directory path for storing persistent
     *          data files including configuration backups, waypoint files,
     *          and other user data that should survive firmware updates.
     * 
     * @return Pointer to null-terminated directory path string, or nullptr for default
     * 
     * @note Returned path must include trailing path separator if directory specific
     * @note Directory should be accessible across firmware updates for data persistence
     * @note Path must support both read and write operations for full functionality
     */
    virtual const char *get_custom_storage_directory() const { return nullptr;  }

    /**
     * @brief Get path to custom parameter defaults file
     * 
     * @details Returns the file path containing default parameter values to be
     *          loaded during parameter system initialization. This allows
     *          platform-specific parameter presets and customization.
     * 
     * @return Pointer to null-terminated file path string
     * 
     * @note File must be readable by ArduPilot process during initialization
     * @note File format must match AP_Param defaults file specification
     * @note Defaults are only loaded if file exists and is accessible
     */
    virtual const char* get_custom_defaults_file() const {
        return HAL_PARAM_DEFAULTS_PATH;
    }

    /**
     * @brief Apply command line parameters to persistent storage
     * 
     * @details Processes command line arguments and applies specified parameter
     *          values to the EEPROM parameter storage during system startup.
     *          This enables runtime parameter customization without file modification.
     * 
     * @note Only called during system initialization before normal parameter loading
     * @note Parameters set via command line override defaults but not saved values
     * @warning Command line parameters may override safety-critical settings
     */
    virtual void set_cmdline_parameters() {};

    /**
     * @brief Hardware safety switch state enumeration
     * 
     * @details Defines the possible states of the hardware safety switch which
     *          provides an additional layer of protection beyond software arming.
     *          This switch is typically implemented as a physical button or switch
     *          on the flight controller that must be activated before motor outputs.
     */
    enum safety_state : uint8_t {
        SAFETY_NONE,      ///< No safety switch present or not configured
        SAFETY_DISARMED,  ///< Safety switch present and in disarmed (safe) position
        SAFETY_ARMED,     ///< Safety switch present and in armed (motors enabled) position
    };

    /**
     * @brief Persistent data structure for crash analysis and recovery
     * 
     * @details This structure contains critical system state information that is
     *          preserved across watchdog resets and system crashes. The data is
     *          stored in battery-backed RAM or other persistent storage to enable
     *          post-crash analysis and recovery operations.
     * 
     *          The structure captures the vehicle's state at the time of failure,
     *          including attitude, position, fault information, and operational
     *          context. This information is essential for diagnosing the root
     *          cause of system failures and implementing appropriate recovery actions.
     * 
     * @note This data is only valid when was_watchdog_reset() returns true
     * @note Structure size is platform-dependent; STM32 platforms limited to 76 bytes
     * @warning Data integrity depends on proper backup power and memory protection
     * @warning Do not modify structure size without verifying platform compatibility
     */
    struct PersistentData {
        float roll_rad, pitch_rad, yaw_rad;     ///< Vehicle attitude in radians at fault time
        int32_t home_lat, home_lon, home_alt_cm; ///< Home position in degrees*1e7 and cm
        uint32_t fault_addr;                     ///< Memory address where fault occurred
        uint32_t fault_icsr;                     ///< Interrupt Control and State Register at fault
        uint32_t fault_lr;                       ///< Link Register value at fault (return address)
        uint32_t internal_errors;                ///< Bitmask of internal error flags
        uint16_t internal_error_count;           ///< Total count of internal errors detected
        uint16_t internal_error_last_line;       ///< Source code line number of last internal error
        uint32_t spi_count;                      ///< Total SPI transaction count for bus analysis
        uint32_t i2c_count;                      ///< Total I2C transaction count for bus analysis
        uint32_t i2c_isr_count;                  ///< I2C interrupt service routine call count
        uint16_t waypoint_num;                   ///< Current mission waypoint number
        uint16_t last_mavlink_msgid;             ///< Last received MAVLink message ID
        uint16_t last_mavlink_cmd;               ///< Last executed MAVLink command
        uint16_t semaphore_line;                 ///< Source line where semaphore operation occurred
        uint16_t fault_line;                     ///< Source code line number where fault occurred
        uint8_t fault_type;                      ///< Type of fault that triggered reset (hardfault, etc.)
        uint8_t fault_thd_prio;                  ///< Thread priority when fault occurred
        char thread_name4[4];                    ///< First 4 characters of thread name where fault occurred
        int8_t scheduler_task;                   ///< Scheduler task ID that was running at fault
        bool armed;                              ///< true if vehicle was software-armed at fault time
        enum safety_state safety_state;         ///< Hardware safety switch state at fault time
        bool boot_to_dfu;                        ///< true if system should boot to DFU mode for recovery
    };
    /// Current persistent data being updated continuously during normal operation
    struct PersistentData persistent_data;
    
    /**
     * @brief Persistent data from last watchdog reset event
     * 
     * @details Contains the persistent data structure that was saved during the
     *          last watchdog reset event. This data is only populated and valid
     *          when was_watchdog_reset() returns true, providing crucial information
     *          for crash analysis and fault diagnosis.
     * 
     * @note Only valid after a watchdog reset - empty during normal operation
     * @warning Accessing this data when was_watchdog_reset() is false yields undefined results
     */
    struct PersistentData last_persistent_data;

    /**
     * @brief Get current hardware safety switch state
     * 
     * @details Returns the current state of the hardware safety switch, if present
     *          on the platform. The safety switch provides an additional physical
     *          interlock beyond software arming to prevent accidental motor activation.
     * 
     * @return Current safety switch state from safety_state enumeration
     * 
     * @note Return value SAFETY_NONE indicates no safety switch is present
     * @note Safety switch state is independent of software arming state
     * @warning SAFETY_ARMED does not guarantee motors will spin - software arming also required
     */
    virtual enum safety_state safety_switch_state(void) { return SAFETY_NONE; }

    /**
     * @brief Set hardware Real-Time Clock to UTC time
     * 
     * @details Updates the platform's hardware RTC with the specified UTC time
     *          in microseconds since Unix epoch. This is used to synchronize the
     *          system clock with external time sources such as GPS or NTP servers
     *          for accurate timestamping of logged data and telemetry.
     * 
     * @param[in] time_utc_usec  UTC time in microseconds since Unix epoch (Jan 1, 1970)
     * 
     * @note RTC synchronization is critical for accurate log analysis and GPS integration
     * @note Implementation must handle potential clock adjustments during operation
     * @warning Large time jumps may affect timing-sensitive systems and should be applied carefully
     */
    virtual void set_hw_rtc(uint64_t time_utc_usec) = 0;

    /**
     * @brief Get current hardware Real-Time Clock UTC time
     * 
     * @details Returns the current UTC time from the platform's hardware RTC
     *          in microseconds since Unix epoch. This provides high-resolution
     *          absolute time information for timestamping events, logs, and
     *          telemetry data.
     * 
     * @return Current UTC time in microseconds since Unix epoch (Jan 1, 1970)
     * 
     * @note Time accuracy depends on RTC calibration and external synchronization
     * @note Microsecond resolution may not be achievable on all platforms
     * @warning Time may drift if RTC is not periodically synchronized with external sources
     */
    virtual uint64_t get_hw_rtc() const = 0;

    /**
     * @brief Bootloader flashing operation result codes
     * 
     * @details Enumeration defining the possible outcomes when attempting to
     *          update the system bootloader. These codes indicate whether the
     *          operation succeeded, failed, or was not attempted due to various
     *          constraints or availability issues.
     */
    enum class FlashBootloader {
        OK=0,             ///< Bootloader successfully updated
        NO_CHANGE=1,      ///< No update needed - current bootloader is already correct version
        FAIL=2,           ///< Flash operation failed due to hardware or software error
        NOT_AVAILABLE=3,  ///< Bootloader flashing not supported on this platform
        NOT_SIGNED=4,     ///< Bootloader image lacks required cryptographic signature
    };

    /**
     * @brief Update system bootloader with new version
     * 
     * @details Attempts to update the system bootloader, typically with a version
     *          stored in ROMFS or provided via external update mechanism. This is
     *          a critical operation that can render the system unbootable if it fails.
     *          
     *          The operation includes verification of bootloader signatures,
     *          compatibility checking, and atomic update procedures to minimize
     *          the risk of corruption during the flash operation.
     * 
     * @return FlashBootloader result code indicating success, failure, or unavailability
     * 
     * @note Bootloader updates typically require system restart to take effect
     * @warning This operation can brick the device if interrupted or if incompatible bootloader is used
     * @warning Only attempt bootloader updates when system is stable and power is reliable
     * @warning Verify bootloader compatibility before attempting flash operation
     */
    virtual FlashBootloader flash_bootloader() { return FlashBootloader::NOT_AVAILABLE; }

    /**
     * @brief Get formatted system identifier string
     * 
     * @details Retrieves a human-readable system identifier such as serial number,
     *          UUID, or other unique hardware identifier. This is used for system
     *          identification in logs, telemetry, and diagnostic reporting.
     * 
     * @param[out] buf  Buffer to receive null-terminated identifier string
     *                  Must be at least 50 characters including null terminator
     * 
     * @return true if system identifier available and copied to buffer, false if unavailable
     * 
     * @note Buffer is always null-terminated when function returns true
     * @note Identifier format is platform-specific but should be human-readable
     * @warning Buffer must be at least 50 bytes to prevent overflow
     */
    virtual bool get_system_id(char buf[50]) { return false; }
    
    /**
     * @brief Get raw system identifier bytes
     * 
     * @details Retrieves the system identifier in its native binary format,
     *          useful for applications requiring the raw identifier data
     *          without string formatting overhead or character limitations.
     * 
     * @param[out] buf  Buffer to receive raw identifier bytes
     * @param[out] len  Number of bytes written to buffer (input: max buffer size)
     * 
     * @return true if system identifier available and copied to buffer, false if unavailable
     * 
     * @note Caller must provide buffer size in len parameter before calling
     * @note len is updated with actual bytes written on successful return
     * @warning Buffer must be large enough to hold platform-specific identifier length
     */
    virtual bool get_system_id_unformatted(uint8_t buf[], uint8_t &len) { return false; }

    /**
     * @brief Get command line arguments passed to application
     * 
     * @details Returns the command line arguments that were passed to the ArduPilot
     *          application at startup. This is primarily used on platforms that
     *          support command line execution such as Linux SITL.
     * 
     * @param[out] argc  Number of command line arguments available
     * @param[out] argv  Array of pointers to null-terminated argument strings
     * 
     * @note argc is set to 0 on platforms that do not support command line arguments
     * @note argv array and strings remain valid for lifetime of application
     */
    virtual void commandline_arguments(uint8_t &argc, char * const *&argv) { argc = 0; }

    /**
     * @brief Initialize tone alarm system
     * 
     * @details Initializes the platform's tone alarm/buzzer system for audio
     *          notifications and alerts. The types parameter specifies which
     *          alarm types to enable based on platform capabilities.
     * 
     * @param[in] types  Bitmask of alarm types to initialize
     * 
     * @return true if tone alarm system successfully initialized, false if unavailable
     * 
     * @note Some platforms may not support tone alarms
     */
    virtual bool toneAlarm_init(uint8_t types) { return false;}
    
    /**
     * @brief Generate tone on buzzer/alarm system
     * 
     * @details Generates an audio tone with specified frequency, volume, and duration
     *          for user notifications, warnings, and system status indication.
     * 
     * @param[in] frequency    Tone frequency in Hz (typically 100-4000 Hz range)
     * @param[in] volume       Volume level from 0.0 (silence) to 1.0 (maximum)
     * @param[in] duration_ms  Tone duration in milliseconds
     * 
     * @note Function may return immediately while tone plays asynchronously
     * @note Volume control may not be available on all platforms
     */
    virtual void toneAlarm_set_buzzer_tone(float frequency, float volume, uint32_t duration_ms) {}

    /**
     * @brief Set current IMU temperature for heating control
     * 
     * @details Reports the current IMU temperature to the heating control system
     *          for thermal management. The heating system uses this feedback to
     *          maintain optimal IMU operating temperature for improved sensor
     *          accuracy and stability.
     * 
     * @param[in] current  Current IMU temperature in degrees Celsius
     * 
     * @note IMU heating improves gyroscope and accelerometer stability
     * @note Temperature monitoring enables thermal compensation algorithms
     */
    virtual void set_imu_temp(float current) {}

    /**
     * @brief Set target temperature for IMU heating system
     * 
     * @details Configures the target temperature setpoint for the IMU heating
     *          system. The heater will attempt to maintain the IMU at this
     *          temperature to minimize thermal drift and improve sensor performance.
     * 
     * @param[in] target  Pointer to target temperature in degrees Celsius
     *                    (nullptr to disable heating)
     * 
     * @note Typical target temperatures range from 40-60°C depending on IMU type
     * @note Heating consumes additional power and should be considered in power budgets
     * @warning Excessive heating can damage IMU sensors - verify safe temperature limits
     */
    virtual void set_imu_target_temp(int8_t *target) {}
    
    /**
     * @brief Memory allocation type specifiers for performance optimization
     * 
     * @details Defines different memory types with specific characteristics for
     *          optimal performance in different usage scenarios. The memory type
     *          hint allows the allocator to choose appropriate memory regions
     *          based on intended usage patterns.
     */
    enum Memory_Type {
        MEM_DMA_SAFE,    ///< Memory safe for DMA operations (cache-coherent, aligned)
        MEM_FAST,        ///< Fastest available memory (may be cache-only or SRAM)
        MEM_FILESYSTEM   ///< Memory suitable for filesystem operations and large buffers
    };
    
    /**
     * @brief Allocate memory with specific performance characteristics
     * 
     * @details Allocates memory with characteristics optimized for the specified
     *          usage type. DMA-safe memory ensures cache coherency and proper
     *          alignment for hardware DMA operations. Fast memory prioritizes
     *          CPU access speed. Filesystem memory optimizes for large buffers.
     * 
     * @param[in] size      Number of bytes to allocate
     * @param[in] mem_type  Memory type specifying performance requirements
     * 
     * @return Pointer to allocated memory, or nullptr if allocation failed
     * 
     * @note Memory is zero-initialized similar to calloc() behavior
     * @note DMA-safe memory may be limited on some platforms
     * @warning Always check return value for nullptr before using allocated memory
     * @warning DMA operations on non-DMA-safe memory may cause data corruption
     */
    virtual void *malloc_type(size_t size, Memory_Type mem_type) { return calloc(1, size); }
    
    /**
     * @brief Free memory allocated with malloc_type
     * 
     * @details Frees memory that was previously allocated with malloc_type().
     *          The size and memory type parameters must match those used
     *          during allocation for proper memory management.
     * 
     * @param[in] ptr       Pointer to memory to free (returned by malloc_type)
     * @param[in] size      Size that was originally allocated
     * @param[in] mem_type  Memory type that was originally specified
     * 
     * @warning ptr must be a valid pointer returned by malloc_type() or nullptr
     * @warning size and mem_type must match the original allocation parameters
     * @warning Using freed memory results in undefined behavior
     */
    virtual void free_type(void *ptr, size_t size, Memory_Type mem_type) { return free(ptr); }

    /**
     * @brief Get available free memory in bytes
     * 
     * @details Returns the amount of free memory available for allocation.
     *          This includes both heap memory and any other allocatable memory
     *          regions. Used for memory pressure detection and allocation planning.
     * 
     * @return Number of bytes of free memory available, or 4096 if unknown
     * 
     * @note Return value is approximate and may change rapidly due to concurrent allocation
     * @note Some platforms may not support accurate memory measurement
     * @warning Low memory conditions can cause system instability and should be monitored
     */
    virtual uint32_t available_memory(void) { return 4096; }

    /**
     * @brief Attempt to trap processor for debugger attachment
     * 
     * @details Triggers a processor trap or breakpoint instruction to halt
     *          execution and allow debugger attachment. This is primarily used
     *          for development and debugging purposes when investigating
     *          system failures or performance issues.
     * 
     * @return true if trap was successfully triggered, false if not supported
     * 
     * @note This function may not return if trap is successful
     * @note Only effective when debugger is attached to the target
     * @warning Should not be used in production firmware builds
     */
    virtual bool trap() const { return false; }

    /**
     * @brief Generate diagnostic information about running threads
     * 
     * @details Collects and formats information about all currently running
     *          threads including their names, priorities, stack usage, and
     *          execution statistics. This information is critical for diagnosing
     *          performance issues and thread scheduling problems.
     * 
     * @param[out] str  ExpandingString to receive formatted thread information
     * 
     * Output format (one line per thread):
     * "THR:<name> pri=<priority> stack=<used>/<total> cpu=<percentage>%"
     * 
     * Example output:
     * "THR:main pri=255 stack=1024/4096 cpu=15.2%"
     * "THR:IO pri=181 stack=512/2048 cpu=8.7%"
     * 
     * @note Output format may vary between platforms based on available thread information
     * @note Stack usage shows current high-water mark usage vs total allocated
     * @note CPU percentage is approximate and averaged over recent time window
     */
    virtual void thread_info(ExpandingString &str) {}

    /**
     * @brief Generate diagnostic information about DMA channel usage
     * 
     * @details Collects and formats information about Direct Memory Access (DMA)
     *          channel allocation, usage patterns, and contention issues. This
     *          data is essential for optimizing I/O performance and diagnosing
     *          hardware interface problems.
     * 
     * @param[out] str  ExpandingString to receive formatted DMA information
     * 
     * Output format (one line per DMA channel):
     * "DMA<controller>:<channel> <device> <direction> <transfers> <errors>"
     * 
     * Example output:
     * "DMA1:0 SPI1_RX active 1024567 0"
     * "DMA1:1 SPI1_TX active 1024567 0"
     * "DMA2:0 UART1_RX idle 45123 2"
     * 
     * @note Contention information helps identify I/O bottlenecks
     * @note Error counts indicate hardware or timing issues
     */
    virtual void dma_info(ExpandingString &str) {}

    /**
     * @brief Generate diagnostic information about memory allocation
     * 
     * @details Collects and formats information about memory usage including
     *          heap statistics, allocation patterns, fragmentation analysis,
     *          and memory pool status. Critical for diagnosing memory leaks
     *          and optimizing memory usage patterns.
     * 
     * @param[out] str  ExpandingString to receive formatted memory information
     * 
     * Output format:
     * "MEM: heap=<used>/<total> largest=<size> fragments=<count>"
     * "MEM: pools: DMA=<used>/<total> FAST=<used>/<total>"
     * 
     * Example output:
     * "MEM: heap=45234/65536 largest=8192 fragments=23"
     * "MEM: pools: DMA=12288/16384 FAST=34567/49152"
     * 
     * @note Fragmentation information helps identify memory allocation inefficiencies
     * @note Pool usage shows specialized memory region utilization
     * @warning High fragmentation or low largest block size indicates memory pressure
     */
    virtual void mem_info(ExpandingString &str) {}

    /**
     * @brief Load persistent parameters from bootloader sector
     * 
     * @details Attempts to load parameter values that are stored in a special
     *          bootloader sector, typically used for factory defaults or
     *          parameters that should survive firmware updates. The loaded
     *          parameters are reported in the provided string.
     * 
     * @param[out] str  ExpandingString to receive parameter loading status and results
     * 
     * @return true if persistent parameters were successfully loaded, false if unavailable
     * 
     * @note Bootloader-stored parameters take precedence over normal parameter defaults
     * @note Loading status and any errors are appended to the str parameter
     * @warning Parameter validation is still required after loading from bootloader
     */
    virtual bool load_persistent_params(ExpandingString &str) const { return false; }

    /**
     * @brief Retrieve specific persistent parameter by name
     * 
     * @details Searches for and retrieves a specific parameter value from the
     *          bootloader's persistent parameter storage. This allows selective
     *          access to factory defaults or special configuration values.
     * 
     * @param[in]     name   Null-terminated parameter name to search for
     * @param[out]    value  Buffer to receive parameter value as string
     * @param[in,out] len    Input: maximum buffer size, Output: actual value length
     * 
     * @return true if parameter found and copied to value buffer, false if not found
     * 
     * @note len parameter is updated with actual string length on success
     * @note value buffer is null-terminated when function returns true
     * @warning Ensure value buffer is large enough to prevent overflow
     */
    virtual bool get_persistent_param_by_name(const char *name, char* value, size_t& len) const {
        return false;
    }

#if HAL_UART_STATS_ENABLED
    /**
     * @brief Generate diagnostic information about UART communication
     * 
     * @details Collects and formats statistics about all UART/serial port
     *          activity including data rates, error counts, buffer utilization,
     *          and protocol-specific information. Essential for diagnosing
     *          communication issues with external devices.
     * 
     * @param[out] str  ExpandingString to receive formatted UART information
     * 
     * Output format (one line per UART):
     * "UART<n>: <baud> tx=<bytes>/<errors> rx=<bytes>/<errors> buf=<used>/<total>"
     * 
     * Example output:
     * "UART0: 57600 tx=1234567/0 rx=987654/2 buf=45/1024"
     * "UART1: 115200 tx=456789/1 rx=345678/0 buf=12/512"
     * 
     * @note Statistics help identify communication bottlenecks and errors
     * @note Buffer utilization indicates potential data loss conditions
     */
    virtual void uart_info(ExpandingString &str) {}

#if HAL_LOGGING_ENABLED
    /**
     * @brief Log UART statistics to flight data logs
     * 
     * @details Generates and logs detailed UART statistics for each configured
     *          serial port to the flight data logging system. This provides
     *          a permanent record of communication performance for post-flight
     *          analysis and troubleshooting.
     * 
     * @note Logging frequency is controlled by the scheduler and logging configuration
     * @note Statistics are logged in binary format for efficient storage
     */
    virtual void uart_log() {};
#endif
#endif // HAL_UART_STATS_ENABLED

    /**
     * @brief Generate diagnostic information about system timer frequencies
     * 
     * @details Collects and formats information about hardware timer configurations
     *          including frequencies, prescaler values, and usage assignments.
     *          This data is crucial for diagnosing timing-sensitive issues and
     *          verifying correct timer setup for PWM output and input capture.
     * 
     * @param[out] str  ExpandingString to receive formatted timer information
     * 
     * Output format (one line per timer):
     * "TIM<n>: freq=<Hz> prescaler=<value> mode=<mode> usage=<function>"
     * 
     * Example output:
     * "TIM1: freq=84000000 prescaler=84 mode=PWM usage=motors"
     * "TIM2: freq=84000000 prescaler=1 mode=input_capture usage=RC_input"
     * 
     * @note Timer frequency information helps diagnose PWM resolution and timing accuracy
     * @note Usage field indicates which system is using each timer resource
     */
    virtual void timer_info(ExpandingString &str) {}

    /**
     * @brief Generate pseudo-random values
     * 
     * @details Fills the provided buffer with pseudo-random data suitable for
     *          non-cryptographic purposes such as noise generation, testing,
     *          or statistical analysis. Uses platform-specific random number
     *          generators which may be deterministic.
     * 
     * @param[out] data  Buffer to fill with random bytes
     * @param[in]  size  Number of random bytes to generate
     * 
     * @return true if random data was successfully generated, false if unavailable
     * 
     * @note Random quality may vary between platforms
     * @warning Not suitable for cryptographic purposes - use get_true_random_vals() instead
     */
    virtual bool get_random_vals(uint8_t* data, size_t size) { return false; }

    /**
     * @brief Generate cryptographically secure random values
     * 
     * @details Fills the provided buffer with high-quality random data suitable
     *          for cryptographic applications. This function may block until
     *          sufficient entropy is available from hardware random sources.
     * 
     * @param[out] data        Buffer to fill with cryptographically secure random bytes
     * @param[in]  size        Number of random bytes to generate
     * @param[in]  timeout_us  Maximum time to wait for entropy in microseconds
     * 
     * @return true if secure random data was successfully generated, false if failed or timeout
     * 
     * @note This function may block for extended periods while gathering entropy
     * @note Timeout prevents indefinite blocking when entropy sources are unavailable
     * @warning Use only when cryptographic security is required due to potential blocking
     */
    virtual bool get_true_random_vals(uint8_t* data, size_t size, uint32_t timeout_us) { return false; }

    /**
     * @brief Log stack usage information for all threads
     * 
     * @details Generates and logs stack usage statistics for all running threads
     *          to the flight data logging system. This information is critical
     *          for detecting stack overflow conditions and optimizing stack
     *          allocation to prevent crashes.
     * 
     * @note Stack high-water marks show maximum stack usage since thread creation
     * @note Regular monitoring helps identify stack growth trends and potential overflows
     * @warning Stack overflow can cause immediate system crash with no recovery
     */
    virtual void log_stack_info(void) {}

#if AP_CRASHDUMP_ENABLED
    /**
     * @brief Get size of last crash dump data
     * 
     * @details Returns the size in bytes of crash dump data from the last
     *          system failure, if available. This data includes register states,
     *          stack traces, and other debugging information captured during
     *          the crash for post-mortem analysis.
     * 
     * @return Size of crash dump data in bytes, or 0 if no dump available
     * 
     * @note Crash dump data persists across reboots for analysis
     * @note Size can be used to allocate appropriate buffer for dump retrieval
     */
    virtual size_t last_crash_dump_size() const { return 0; }
    
    /**
     * @brief Get pointer to last crash dump data
     * 
     * @details Returns a pointer to the crash dump data from the last system
     *          failure, if available. The dump contains detailed debugging
     *          information including processor state, stack traces, and
     *          memory contents for fault analysis.
     * 
     * @return Pointer to crash dump data, or nullptr if no dump available
     * 
     * @note Data remains valid until next crash or explicit clearing
     * @note Use last_crash_dump_size() to determine data length
     * @warning Do not modify data pointed to by return value
     */
    virtual void* last_crash_dump_ptr() const { return nullptr; }
#endif

#if HAL_ENABLE_DFU_BOOT
    /**
     * @brief Reboot system into Device Firmware Update (DFU) mode
     * 
     * @details Triggers a system reboot into DFU mode, which allows firmware
     *          updates via USB without requiring a separate bootloader activation
     *          method. This is typically used for recovery from firmware corruption
     *          or for field updates when normal update mechanisms are unavailable.
     * 
     * @note This function does not return - system reboots immediately
     * @note DFU mode allows low-level firmware recovery and update operations
     * @warning Only use when normal firmware update methods are unavailable
     * @warning System will not run normal ArduPilot firmware until DFU mode is exited
     */
    virtual void boot_to_dfu(void) {}
#endif
protected:
    /**
     * @brief Current software arming state
     * 
     * @details Controls whether actuator outputs are permitted. Initialized to false
     *          to prevent motors/servos from activating during system startup before
     *          the vehicle control code has completed initialization and safety checks.
     * 
     * @note Default false state prevents accidental motor activation during boot
     * @warning Changing this state directly bypasses normal arming safety checks
     */
    bool soft_armed = false;
    
    /**
     * @brief Timestamp of last arming state change
     * 
     * @details Records the system time in milliseconds when the armed state was
     *          last modified, used for tracking arming duration and implementing
     *          time-based safety policies such as automatic disarming timeouts.
     * 
     * @note Updated on both arm and disarm transitions
     */
    uint32_t last_armed_change_ms;
};

/**
 * @brief Stack overflow detection and reporting functions
 * 
 * @details External C functions called by the HAL when critical memory
 *          management errors are detected. These functions provide last-resort
 *          error reporting and recovery mechanisms when normal C++ exception
 *          handling may not be available.
 */
extern "C" {
    /**
     * @brief Handle stack overflow condition
     * 
     * @details Called when a stack overflow is detected in the specified thread.
     *          This is a critical error condition that typically results in
     *          immediate system restart to prevent memory corruption and
     *          unpredictable behavior.
     * 
     * @param[in] thread_name  Name of thread where stack overflow occurred
     * 
     * @warning Stack overflow typically indicates insufficient stack allocation
     * @warning System behavior is undefined after stack overflow - immediate restart required
     * @warning This function may not return depending on platform error handling
     */
    void AP_stack_overflow(const char *thread_name);
    
    /**
     * @brief Handle memory guard violation
     * 
     * @details Called when a memory guard or bounds check detects an invalid
     *          memory access attempt. This indicates potential buffer overflow,
     *          use-after-free, or other memory corruption issues that compromise
     *          system integrity.
     * 
     * @param[in] size  Size of the invalid memory access attempt in bytes
     * 
     * @warning Memory guard violations indicate serious software bugs
     * @warning Continued operation after memory corruption may cause data loss
     * @warning This function may not return depending on platform error handling
     */
    void AP_memory_guard_error(uint32_t size);
}
