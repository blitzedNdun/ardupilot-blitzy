/**
 * @file AP_Logger.cpp
 * @brief ArduPilot High-Performance Data Logging System Implementation
 * 
 * @details This file implements the core AP_Logger class, which provides comprehensive
 *          data logging functionality for the ArduPilot autopilot system. The logging
 *          architecture supports multiple concurrent backends (file, flash, MAVLink),
 *          real-time message formatting, and deterministic performance for safety-critical
 *          flight operations.
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * 
 * Source: /libraries/AP_Logger/AP_Logger.cpp
 */

#include "AP_Logger.h"

#if HAL_LOGGING_ENABLED

// Backend interface and implementations
#include "AP_Logger_Backend.h"

// Concrete backend implementations for different storage media
#include "AP_Logger_File.h"         ///< Filesystem-based logging (SD cards, LittleFS)
#include "AP_Logger_Flash_JEDEC.h"  ///< JEDEC-compliant SPI flash memory logging
#include "AP_Logger_W25NXX.h"       ///< Winbond W25NXX series flash memory logging
#include "AP_Logger_MAVLink.h"      ///< Real-time telemetry streaming via MAVLink

// Core ArduPilot dependencies for system integration
#include <AP_InternalError/AP_InternalError.h>  ///< Internal error reporting and diagnostics
#include <GCS_MAVLink/GCS.h>                    ///< Ground Control Station communication
#include <AP_BoardConfig/AP_BoardConfig.h>      ///< Hardware configuration management
#include <AP_Rally/AP_Rally.h>                  ///< Rally point management for logging
#include <AP_Vehicle/AP_Vehicle_Type.h>         ///< Vehicle type definitions

#if HAL_LOGGER_FENCE_ENABLED
    #include <AC_Fence/AC_Fence.h>              ///< Geofence system integration
#endif

/// Singleton instance pointer for the logger system
AP_Logger *AP_Logger::_singleton;

/// Hardware Abstraction Layer interface for cross-platform compatibility
extern const AP_HAL::HAL& hal;

/**
 * @brief File Backend Buffer Size Configuration (Kibibytes)
 * 
 * @details This macro defines the default buffer size for file and block backends
 *          based on available system memory. Buffer size directly impacts logging
 *          performance and memory usage:
 *          - Larger buffers reduce "gaps" in SD card logging but consume more RAM
 *          - Buffer size affects write burst performance and wear leveling
 *          - Insufficient buffer size can cause log message drops during high-rate periods
 * 
 * @note Memory classes correspond to available RAM:
 *       - CLASS_1000: >1MB RAM (e.g., Linux companion computers)
 *       - CLASS_500: 512KB-1MB RAM (e.g., STM32H7 series)
 *       - CLASS_300: 256KB-512KB RAM (e.g., STM32F7 series)
 *       - Default: <256KB RAM (e.g., STM32F4 series)
 * 
 * @warning Modifying buffer sizes affects real-time performance and memory constraints
 */
#ifndef HAL_LOGGING_FILE_BUFSIZE
#if HAL_MEM_CLASS >= HAL_MEM_CLASS_1000
#define HAL_LOGGING_FILE_BUFSIZE  200   ///< High-memory systems: 200KB buffer
#elif HAL_MEM_CLASS >= HAL_MEM_CLASS_500
#define HAL_LOGGING_FILE_BUFSIZE  80    ///< Medium-memory systems: 80KB buffer
#elif HAL_MEM_CLASS >= HAL_MEM_CLASS_300
#define HAL_LOGGING_FILE_BUFSIZE  50    ///< Low-memory systems: 50KB buffer
#else
#define HAL_LOGGING_FILE_BUFSIZE  16    ///< Minimal-memory systems: 16KB buffer
#endif
#endif

/**
 * @brief Default DataFlash Driver Selection
 * 
 * @details Selects the appropriate flash memory driver based on hardware configuration.
 *          The JEDEC driver provides standardized support for SPI flash chips following
 *          JEDEC standards, ensuring compatibility across multiple manufacturers.
 * 
 * @note This can be overridden in board-specific configuration files for
 *       optimized drivers (e.g., W25NXX for Winbond-specific features)
 */
#ifndef HAL_LOGGING_DATAFLASH_DRIVER
#define HAL_LOGGING_DATAFLASH_DRIVER AP_Logger_Flash_JEDEC
#endif

/**
 * @brief Logging Thread Stack Size (bytes)
 * 
 * @details Stack size for the dedicated logging I/O thread. This thread handles
 *          blocking SPI/SD card writes to prevent interference with real-time
 *          control loops. Stack size must accommodate:
 *          - Backend-specific write operations
 *          - File system operations
 *          - Error handling and recovery routines
 * 
 * @warning Insufficient stack size can cause thread crashes and system instability
 * @note 1580 bytes provides adequate headroom for most operations while conserving RAM
 */
#ifndef HAL_LOGGING_STACK_SIZE
#define HAL_LOGGING_STACK_SIZE 1580
#endif

/**
 * @brief MAVLink Backend Buffer Size (Kilobytes)
 * 
 * @details Buffer size for real-time telemetry streaming via MAVLink protocol.
 *          Smaller buffer reduces memory usage but may limit streaming rates
 *          during high-bandwidth periods.
 * 
 * @note 8KB provides balance between memory usage and streaming performance
 */
#ifndef HAL_LOGGING_MAV_BUFSIZE
#define HAL_LOGGING_MAV_BUFSIZE  8
#endif 

/**
 * @brief File Backend Write Timeout (seconds)
 * 
 * @details Maximum time to wait for file write operations before declaring failure.
 *          Prevents system lockup when storage media becomes unresponsive.
 *          Timeout triggers backend shutdown and error reporting.
 * 
 * @warning Short timeouts may cause premature backend failures on slow storage
 * @note 5 seconds accommodates most SD card write scenarios including wear leveling
 */
#ifndef HAL_LOGGING_FILE_TIMEOUT
#define HAL_LOGGING_FILE_TIMEOUT 5
#endif 

/**
 * @brief Post-Disarm Logging Persistence (seconds)
 * 
 * @details Duration to continue logging after vehicle disarming to capture
 *          post-flight events and diagnostics. Essential for:
 *          - Landing detection validation
 *          - Post-flight system shutdown sequences
 *          - Crash detection and recovery analysis
 * 
 * @note 15 seconds provides adequate coverage for most post-flight scenarios
 * @warning Shorter periods may miss critical post-flight events
 */
#ifndef HAL_LOGGER_ARM_PERSIST
#define HAL_LOGGER_ARM_PERSIST 15
#endif

/**
 * @brief Minimum Free Storage Space (Megabytes)
 * 
 * @details Minimum free space to maintain on storage media before stopping logging
 *          or rotating log files. Prevents storage exhaustion which could cause:
 *          - File system corruption
 *          - Boot failures
 *          - Loss of configuration data
 * 
 * @note Values vary based on storage type:
 *       - W25NXX flash: 10MB (aggressive space management for limited capacity)
 *       - LittleFS: 2MB (minimal overhead for embedded filesystems)
 *       - SD cards: 500MB (conservative approach for large capacity media)
 * 
 * @warning Insufficient free space can cause catastrophic storage failures
 */
#ifndef HAL_LOGGER_MIN_MB_FREE
#if AP_FILESYSTEM_LITTLEFS_ENABLED
#if AP_FILESYSTEM_LITTLEFS_FLASH_TYPE == AP_FILESYSTEM_FLASH_W25NXX
#define HAL_LOGGER_MIN_MB_FREE 10  ///< W25NXX flash chips: aggressive space management
#else
#define HAL_LOGGER_MIN_MB_FREE 2   ///< Other LittleFS: minimal overhead
#endif
#else
#define HAL_LOGGER_MIN_MB_FREE 500 ///< SD cards: conservative free space
#endif
#endif

/**
 * @brief Default Backend Selection Logic
 * 
 * @details Automatically selects the optimal logging backend based on hardware
 *          capabilities and build configuration. Backend selection follows priority:
 *          1. FILESYSTEM (SITL): Unlimited storage, ideal for simulation
 *          2. BLOCK (DataFlash): High-speed SPI flash, optimal for real-time logging
 *          3. FILESYSTEM (Hardware): SD cards, large capacity storage
 *          4. MAVLINK: Telemetry streaming, fallback when no storage available
 * 
 * @note Multiple backends can be enabled simultaneously via bitmask parameter
 * @warning Systems without any backend support cannot perform logging operations
 */
#ifndef HAL_LOGGING_BACKENDS_DEFAULT
# if HAL_LOGGING_FILESYSTEM_ENABLED && (CONFIG_HAL_BOARD == HAL_BOARD_SITL)
#  define HAL_LOGGING_BACKENDS_DEFAULT Backend_Type::FILESYSTEM  ///< SITL: Unlimited filesystem
# elif HAL_LOGGING_DATAFLASH_ENABLED
#  define HAL_LOGGING_BACKENDS_DEFAULT Backend_Type::BLOCK       ///< Real hardware: High-speed flash
# elif HAL_LOGGING_FILESYSTEM_ENABLED
#  define HAL_LOGGING_BACKENDS_DEFAULT Backend_Type::FILESYSTEM  ///< Hardware: SD card support
# elif HAL_LOGGING_MAVLINK_ENABLED
#  define HAL_LOGGING_BACKENDS_DEFAULT Backend_Type::MAVLINK     ///< Fallback: Telemetry only
# else
#  define HAL_LOGGING_BACKENDS_DEFAULT 0                         ///< No logging capability
# endif
#endif

/**
 * @brief Dynamic Message ID Allocation Starting Point
 * 
 * @details Defines the starting message ID for dynamically allocated log messages.
 *          Different values for replay vs. normal operation prevent ID conflicts:
 *          - Replay builds: Start after static replay message range
 *          - Normal builds: Start from 254 and count downward
 * 
 * @note Dynamic allocation enables user-defined log messages via scripting
 * @warning ID conflicts can cause log analysis tool failures
 */
#if APM_BUILD_TYPE(APM_BUILD_Replay)
#define LOGGING_FIRST_DYNAMIC_MSGID REPLAY_LOG_NEW_MSG_MAX  ///< Replay builds: After static range
#else
#define LOGGING_FIRST_DYNAMIC_MSGID 254                     ///< Normal builds: High-to-low allocation
#endif

/**
 * @brief Log File Management Limits
 * 
 * @details Defines the valid range for maximum log file count parameter.
 *          These limits prevent:
 *          - Storage exhaustion from excessive file counts
 *          - System instability from insufficient file management
 *          - File system performance degradation
 * 
 * @note File rotation prevents storage exhaustion while preserving flight history
 * @warning Values outside this range are automatically clamped for safety
 */
static constexpr uint16_t MAX_LOG_FILES = 500;  ///< Maximum files before rotation begins
static constexpr uint16_t MIN_LOG_FILES = 2;    ///< Minimum files for basic operation

/**
 * @brief Parameter System Configuration Table
 * 
 * @details Defines all configurable parameters for the AP_Logger system with
 *          comprehensive validation, range checking, and safety constraints.
 *          Parameters control logging behavior, performance tuning, and safety features.
 * 
 * @note Parameter changes may require system restart to take effect
 * @warning Invalid parameter values are automatically clamped to safe ranges
 */
const AP_Param::GroupInfo AP_Logger::var_info[] = {
    /**
     * @brief Backend Type Selection Bitmask
     * 
     * @details Controls which logging backends are active simultaneously:
     *          - Bit 0 (File): Filesystem-based logging (SD cards, internal storage)
     *          - Bit 1 (MAVLink): Real-time telemetry streaming to ground stations
     *          - Bit 2 (Block): SPI flash memory logging for high-speed data capture
     * 
     * Multiple backends can operate concurrently for redundancy and different
     * use cases (e.g., high-speed flash + telemetry streaming).
     * 
     * @note Default value determined by hardware capabilities and build configuration
     * @warning Disabling all backends prevents data logging and may affect safety analysis
     * 
     * @param[in] _BACKEND_TYPE Bitmask of enabled backend types (0-7)
     * @range 0-7 (all combinations of 3 backend types)
     * @default Hardware-dependent (see HAL_LOGGING_BACKENDS_DEFAULT)
     * @user Standard
     */
    // @Param: _BACKEND_TYPE
    // @DisplayName: AP_Logger Backend Storage type
    // @Description: Bitmap of what Logger backend types to enable. Block-based logging is available on SITL and boards with dataflash chips. Multiple backends can be selected.
    // @Bitmask: 0:File,1:MAVLink,2:Block
    // @User: Standard
    AP_GROUPINFO("_BACKEND_TYPE",  0, AP_Logger, _params.backend_types,       uint8_t(HAL_LOGGING_BACKENDS_DEFAULT)),

    /**
     * @brief File and Block Backend Buffer Size Configuration
     * 
     * @details Controls the memory buffer size used by File and Block backends
     *          for batching write operations. Buffer behavior and impact:
     * 
     *          **Performance Impact:**
     *          - Larger buffers: Fewer write operations, reduced "gaps" in logs
     *          - Smaller buffers: Lower memory usage, more frequent writes
     * 
     *          **Memory Management:**
     *          - Buffer allocation occurs at initialization
     *          - Memory is reserved from system heap
     *          - Large buffers may cause allocation failures on memory-constrained systems
     * 
     *          **Write Behavior:**
     *          - Buffer fills during high-rate logging periods
     *          - Background thread flushes buffer to storage asynchronously
     *          - Full buffers can cause message drops if write speed < data rate
     * 
     * @note Default value scales with available system memory (see HAL_LOGGING_FILE_BUFSIZE)
     * @warning Values below 4KB may cause excessive write overhead and storage wear
     * @warning Values above 200KB may cause memory allocation failures
     * 
     * @param[in] _FILE_BUFSIZE Buffer size in kibibytes (1024 bytes)
     * @range 4-200 KiB (validated at runtime with system memory constraints)
     * @units KiB (Kibibytes)
     * @default System memory class dependent (16-200 KiB)
     * @user Standard
     */
    // @Param: _FILE_BUFSIZE
    // @DisplayName: Logging File and Block Backend buffer size max (in kibibytes)
    // @Description: The File and Block backends use a buffer to store data before writing to the block device.  Raising this value may reduce "gaps" in your SD card logging but increases memory usage.  This buffer size may be reduced to free up available memory
    // @Units: KiB
    // @Range: 4 200
    // @User: Standard
    AP_GROUPINFO("_FILE_BUFSIZE",  1, AP_Logger, _params.file_bufsize,       HAL_LOGGING_FILE_BUFSIZE),

    /**
     * @brief Disarmed State Logging Control
     * 
     * @details Controls logging behavior when the vehicle is disarmed, with multiple
     *          modes to balance diagnostic capability with storage management:
     * 
     *          **Mode 0 (Disabled):**
     *          - No logging when disarmed
     *          - Minimal storage usage
     *          - May miss pre-arm diagnostics and EKF initialization data
     * 
     *          **Mode 1 (Enabled):**
     *          - Continuous logging regardless of arm state
     *          - Essential for EKF replay data collection
     *          - Required for comprehensive startup issue diagnosis
     *          - Can generate very large log files during ground operations
     * 
     *          **Mode 2 (Disabled on USB):**
     *          - Logs when disarmed but not during USB connection
     *          - Prevents unwanted logs during parameter changes/downloads
     *          - Ideal for flight operations while avoiding ground clutter
     * 
     *          **Mode 3 (Discard if never armed):**
     *          - Logs when disarmed but discards if vehicle never arms
     *          - Balances diagnostics with storage management
     *          - Automatically cleans up unused ground test logs
     * 
     * @note Mode 1 required for EKF replay functionality
     * @warning Mode 0 may prevent diagnosis of pre-arm failures
     * @warning Continuous logging (mode 1) can rapidly fill storage
     * 
     * @param[in] _DISARMED Disarmed logging mode selection
     * @range 0-3 (see mode descriptions above)
     * @default 0 (Disabled - conservative storage usage)
     * @user Standard
     */
    // @Param: _DISARMED
    // @DisplayName: Enable logging while disarmed
    // @Description: If LOG_DISARMED is set to 1 then logging will be enabled at all times including when disarmed. Logging before arming can make for very large logfiles but can help a lot when tracking down startup issues and is necessary if logging of EKF replay data is selected via the LOG_REPLAY parameter. If LOG_DISARMED is set to 2, then logging will be enabled when disarmed, but not if a USB connection is detected. This can be used to prevent unwanted data logs being generated when the vehicle is connected via USB for log downloading or parameter changes. If LOG_DISARMED is set to 3 then logging will happen while disarmed, but if the vehicle never arms then the logs using the filesystem backend will be discarded on the next boot.
    // @Values: 0:Disabled,1:Enabled,2:Disabled on USB connection,3:Discard log on reboot if never armed
    // @User: Standard
    AP_GROUPINFO("_DISARMED",  2, AP_Logger, _params.log_disarmed,       0),

    // @Param: _REPLAY
    // @DisplayName: Enable logging of information needed for Replay
    // @Description: If LOG_REPLAY is set to 1 then the EKF2 and EKF3 state estimators will log detailed information needed for diagnosing problems with the Kalman filter. LOG_DISARMED must be set to 1 or 2 or else the log will not contain the pre-flight data required for replay testing of the EKF's. It is suggested that you also raise LOG_FILE_BUFSIZE to give more buffer space for logging and use a high quality microSD card to ensure no sensor data is lost.
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("_REPLAY",  3, AP_Logger, _params.log_replay,       0),

    // @Param: _FILE_DSRMROT
    // @DisplayName: Stop logging to current file on disarm
    // @Description: When set, the current log file is closed when the vehicle is disarmed.  If LOG_DISARMED is set then a fresh log will be opened. Applies to the File and Block logging backends.
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("_FILE_DSRMROT",  4, AP_Logger, _params.file_disarm_rot,       0),

#if HAL_LOGGING_MAVLINK_ENABLED
    // @Param: _MAV_BUFSIZE
    // @DisplayName: Maximum AP_Logger MAVLink Backend buffer size
    // @Description: Maximum amount of memory to allocate to AP_Logger-over-mavlink
    // @User: Advanced
    // @Units: kB
    AP_GROUPINFO("_MAV_BUFSIZE",  5, AP_Logger, _params.mav_bufsize,       HAL_LOGGING_MAV_BUFSIZE),
#endif

    // @Param: _FILE_TIMEOUT
    // @DisplayName: Timeout before giving up on file writes
    // @Description: This controls the amount of time before failing writes to a log file cause the file to be closed and logging stopped.
    // @User: Standard
    // @Units: s
    AP_GROUPINFO("_FILE_TIMEOUT",  6, AP_Logger, _params.file_timeout,     HAL_LOGGING_FILE_TIMEOUT),

    // @Param: _FILE_MB_FREE
    // @DisplayName: Old logs on the SD card will be deleted to maintain this amount of free space
    // @Description: Set this such that the free space is larger than your largest typical flight log
    // @Units: MB
    // @Range: 2 1000
    // @User: Standard
    AP_GROUPINFO("_FILE_MB_FREE",  7, AP_Logger, _params.min_MB_free, HAL_LOGGER_MIN_MB_FREE),

    // @Param: _FILE_RATEMAX
    // @DisplayName: Maximum logging rate for file backend
    // @Description: This sets the maximum rate that streaming log messages will be logged to the file backend. A value of zero means that rate limiting is disabled.
    // @Units: Hz
    // @Range: 0 1000
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("_FILE_RATEMAX",  8, AP_Logger, _params.file_ratemax, 0),

#if HAL_LOGGING_MAVLINK_ENABLED
    // @Param: _MAV_RATEMAX
    // @DisplayName: Maximum logging rate for mavlink backend
    // @Description: This sets the maximum rate that streaming log messages will be logged to the mavlink backend. A value of zero means that rate limiting is disabled.
    // @Units: Hz
    // @Range: 0 1000
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("_MAV_RATEMAX",  9, AP_Logger, _params.mav_ratemax, 0),
#endif

#if HAL_LOGGING_BLOCK_ENABLED
    // @Param: _BLK_RATEMAX
    // @DisplayName: Maximum logging rate for block backend
    // @Description: This sets the maximum rate that streaming log messages will be logged to the block backend. A value of zero means that rate limiting is disabled.
    // @Units: Hz
    // @Range: 0 1000
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("_BLK_RATEMAX", 10, AP_Logger, _params.blk_ratemax, 0),
#endif

    // @Param: _DARM_RATEMAX
    // @DisplayName: Maximum logging rate when disarmed
    // @Description: This sets the maximum rate that streaming log messages will be logged to any backend when disarmed. A value of zero means that the normal backend rate limit is applied.
    // @Units: Hz
    // @Range: 0 1000
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("_DARM_RATEMAX",  11, AP_Logger, _params.disarm_ratemax, 0),

    // @Param: _MAX_FILES
    // @DisplayName: Maximum number of log files
    // @Description: This sets the maximum number of log file that will be written on dataflash or sd card before starting to rotate log number. Limit is capped at 500 logs.
    // @Range: 2 500
    // @Increment: 1
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("_MAX_FILES", 12, AP_Logger, _params.max_log_files, MAX_LOG_FILES),

    AP_GROUPEND
};

/// String equality macro for efficient string comparisons in log validation
#define streq(x, y) (!strcmp(x, y))

/**
 * @brief AP_Logger Constructor - Singleton Initialization
 * 
 * @details Initializes the AP_Logger singleton instance with default parameters
 *          and enforces singleton pattern for system-wide logging coordination.
 *          
 *          **Initialization Sequence:**
 *          1. Set up parameter system defaults from var_info table
 *          2. Enforce singleton pattern (panic if multiple instances attempted)
 *          3. Register this instance as the global singleton
 * 
 * @pre No previous AP_Logger instance exists
 * @post Singleton instance established and ready for init() call
 * 
 * @note Constructor does not perform hardware initialization - use init() for that
 * @warning Multiple instantiation attempts cause system panic for safety
 * 
 * @see init() for hardware initialization and backend setup
 */
AP_Logger::AP_Logger()
{
    // Initialize parameter system with default values from parameter table
    AP_Param::setup_object_defaults(this, var_info);
    
    // Enforce singleton pattern - multiple instances would cause system instability
    if (_singleton != nullptr) {
        AP_HAL::panic("AP_Logger must be singleton");
    }

    // Register this instance as the global singleton
    _singleton = this;
}

/**
 * @brief Initialize AP_Logger System - Core Initialization Algorithm
 * 
 * @details Performs comprehensive system initialization including backend probing,
 *          buffer allocation, thread spawning, and message validation. This is
 *          the primary entry point for setting up the logging subsystem.
 * 
 *          **Initialization Sequence:**
 *          1. Parameter system setup and validation
 *          2. Watchdog recovery handling for safety-critical scenarios
 *          3. Log structure validation (SITL builds only)
 *          4. Backend probing and instantiation
 *          5. Memory allocation for message writers
 *          6. Backend initialization with error handling
 *          7. I/O thread creation for asynchronous operations
 *          8. Write enable to begin logging operations
 * 
 * @param[in] log_bitmask Vehicle-specific logging bitmask controlling message types
 * @param[in] structures Array of predefined log message structures
 * @param[in] num_types Number of structures in the structures array
 * 
 * @pre AP_Logger constructor completed successfully
 * @post All enabled backends initialized and ready for logging
 * @post I/O thread running for asynchronous write operations
 * 
 * @note Backend selection based on _BACKEND_TYPE parameter and hardware capabilities
 * @warning Initialization failure causes system configuration error
 * @warning Memory allocation failures trigger allocation error panic
 * 
 * @see start_io_thread() for I/O thread implementation details
 * @see backend probe functions for hardware-specific initialization
 */
void AP_Logger::init(const AP_Int32 &log_bitmask, const struct LogStructure *structures, uint8_t num_types)
{
    // Store reference to vehicle's logging bitmask for message filtering
    _log_bitmask = &log_bitmask;

    /**
     * @brief Parameter Migration for Buffer Size
     * 
     * @details Converts legacy 8-bit buffer size parameter to 16-bit for
     *          extended range support. Migration ensures backward compatibility
     *          while enabling larger buffer sizes on high-memory systems.
     */
    _params.file_bufsize.convert_parameter_width(AP_PARAM_INT8);

    /**
     * @brief Watchdog Recovery Safety Handler
     * 
     * @details When system recovers from watchdog reset, force logging to
     *          capture diagnostic information about the failure. This is
     *          safety-critical for identifying causes of system lockups.
     * 
     * @warning Watchdog resets indicate serious system problems requiring analysis
     */
    if (hal.util->was_watchdog_armed()) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Forcing logging for watchdog reset");
        _params.log_disarmed.set(LogDisarmed::LOG_WHILE_DISARMED);
    }

    /**
     * @brief Log Structure Validation (SITL Only)
     * 
     * @details Comprehensive validation of log message structures in SITL builds
     *          to catch format errors during development. Validation includes:
     *          - Message ID uniqueness
     *          - Field count vs label count consistency
     *          - Format string vs calculated length matching
     *          - Unit and multiplier validity
     * 
     * @note Only enabled in SITL to avoid runtime overhead on flight hardware
     * @warning Structure validation failures cause configuration errors
     */
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    validate_structures(structures, num_types);
    dump_structures(structures, num_types);
#endif
    
    // Store structure information for runtime message processing
    _num_types = num_types;
    _structures = structures;

    /**
     * @brief Backend Probing and Instantiation Algorithm
     * 
     * @details Dynamically probes and initializes logging backends based on
     *          configuration and hardware availability. Backend ordering is
     *          critical for proper operation:
     * 
     *          **Backend Priority Order:**
     *          1. FILESYSTEM - File-based logging (highest priority for index 0)
     *          2. BLOCK - SPI flash logging (high-speed, deterministic)
     *          3. MAVLINK - Telemetry streaming (lowest priority)
     * 
     *          **Backend Selection Logic:**
     *          - Each backend type checked against parameter bitmask
     *          - Hardware availability verified through probe functions
     *          - Memory allocation performed for backend instances
     *          - Error handling prevents system instability
     * 
     * @note Index 0 backend handles primary operations (log listing, etc.)
     * @warning Backend probe failures may indicate hardware problems
     */
    // Backend configuration table defining probe functions and priorities
    // Order is critical: primary backend (index 0) must be first available
    static const struct {
        Backend_Type type;                                                      ///< Backend type identifier
        AP_Logger_Backend* (*probe_fn)(AP_Logger&, LoggerMessageWriter_DFLogStart*); ///< Hardware probe function
    } backend_configs[] {
#if HAL_LOGGING_FILESYSTEM_ENABLED
        { Backend_Type::FILESYSTEM, AP_Logger_File::probe },                   ///< File system backend (SD cards, etc.)
#endif
#if HAL_LOGGING_DATAFLASH_ENABLED
        { Backend_Type::BLOCK, HAL_LOGGING_DATAFLASH_DRIVER::probe },          ///< SPI flash memory backend
#endif
#if HAL_LOGGING_MAVLINK_ENABLED
        { Backend_Type::MAVLINK, AP_Logger_MAVLink::probe },                   ///< MAVLink telemetry backend
#endif
    };

    /**
     * @brief Backend Instantiation Loop with Safety Checks
     * 
     * @details Iterates through available backends, performing hardware probing
     *          and memory allocation with comprehensive error handling.
     */
    for (const auto &backend_config : backend_configs) {
        // Skip backends not enabled in parameter configuration
        if ((_params.backend_types & uint8_t(backend_config.type)) == 0) {
            continue;
        }
        
        // Prevent backend array overflow (safety check)
        if (_next_backend == LOGGER_MAX_BACKENDS) {
            AP_BoardConfig::config_error("Too many backends");
            return;
        }
        
        /**
         * @brief Message Writer Allocation
         * 
         * @details Allocates dedicated message writer for backend's log start messages.
         *          Each backend requires its own writer to prevent conflicts during
         *          concurrent logging operations.
         * 
         * @warning Allocation failure indicates severe memory constraints
         */
        LoggerMessageWriter_DFLogStart *message_writer =
            NEW_NOTHROW LoggerMessageWriter_DFLogStart();
        if (message_writer == nullptr)  {
            AP_BoardConfig::allocation_error("message writer");
        }
        
        /**
         * @brief Backend Hardware Probing
         * 
         * @details Attempts to initialize backend with hardware detection.
         *          Probe functions verify:
         *          - Hardware presence and accessibility
         *          - Storage capacity and format compatibility  
         *          - Interface functionality (SPI, I2C, filesystem)
         * 
         * @note Probe failure typically indicates hardware absence, not error
         * @warning Allocation failure during probe indicates memory exhaustion
         */
        backends[_next_backend] = backend_config.probe_fn(*this, message_writer);
        if (backends[_next_backend] == nullptr) {
            AP_BoardConfig::allocation_error("logger backend");
        }
        _next_backend++;
    }

    /**
     * @brief Backend Initialization Phase
     * 
     * @details Completes initialization for all successfully probed backends.
     *          Backend Init() calls perform:
     *          - Storage device formatting/validation
     *          - Buffer allocation and configuration
     *          - Hardware interface setup
     *          - Initial state establishment
     * 
     * @note Initialization occurs after all backends are probed to ensure consistency
     */
    for (uint8_t i=0; i<_next_backend; i++) {
        backends[i]->Init();
    }

    /**
     * @brief I/O Thread Spawning for Asynchronous Operations
     * 
     * @details Creates dedicated thread for blocking I/O operations to prevent
     *          interference with real-time control loops. Thread handles:
     *          - File system write operations
     *          - SPI flash programming cycles
     *          - Storage device maintenance
     * 
     * @warning Thread creation failure causes system panic due to criticality
     * @see io_thread() for thread implementation details
     */
    start_io_thread();

    /**
     * @brief Enable Logging Operations
     * 
     * @details Final step enabling write operations to all backends.
     *          Before this call, all write attempts are ignored for safety.
     * 
     * @post System ready for logging operations
     */
    EnableWrites(true);
}

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#include <stdio.h>

#define DEBUG_LOG_STRUCTURES 0

extern const AP_HAL::HAL& hal;
#define Debug(fmt, args ...)  do {::fprintf(stderr, "%s:%d: " fmt "\n", __FUNCTION__, __LINE__, ## args); } while(0)

/**
 * @brief Count Comma Separators in String
 * 
 * @details Utility function for validating log structure field definitions.
 *          Commas separate field labels, and the count must match the format
 *          string length for proper log parsing.
 * 
 * @param[in] string Input string to analyze
 * @return Number of comma characters found
 * 
 * @note Used primarily for log structure validation in SITL builds
 * @warning Assumes null-terminated string input
 */
static uint8_t count_commas(const char *string)
{
    uint8_t ret = 0;
    for (uint8_t i=0; i<strlen(string); i++) {
        if (string[i] == ',') {
            ret++;
        }
    }
    return ret;
}

/// return a unit name given its ID
const char* AP_Logger::unit_name(const uint8_t unit_id)
{
    for (uint8_t i=0; i<_num_units; i++) {
        if (_units[i].ID == unit_id) {
            return _units[i].unit;
        }
    }
    return nullptr;
}

/// return a multiplier value given its ID
double AP_Logger::multiplier_name(const uint8_t multiplier_id)
{
    for (uint8_t i=0; i<_num_multipliers; i++) {
        if (_multipliers[i].ID == multiplier_id) {
            return _multipliers[i].multiplier;
        }
    }
    // Should we abort here?
    return 1.0f;
}

/// pretty-print field information from a log structure
void AP_Logger::dump_structure_field(const struct LogStructure *logstructure, const char *label, const uint8_t fieldnum)
{
    ::fprintf(stderr, "  %s (%s)*(%f)\n", label, unit_name(logstructure->units[fieldnum]), multiplier_name(logstructure->multipliers[fieldnum]));
}

/// pretty-print log structures
/// @note structures MUST be well-formed
void AP_Logger::dump_structures(const struct LogStructure *logstructures, const uint8_t num_types)
{
#if DEBUG_LOG_STRUCTURES
    for (uint16_t i=0; i<num_types; i++) {
        const struct LogStructure *logstructure = &logstructures[i];
        ::fprintf(stderr, "%s\n", logstructure->name);
        char label[32] = { };
        uint8_t labeloffset = 0;
        int8_t fieldnum = 0;
        for (uint8_t j=0; j<strlen(logstructure->labels); j++) {
            char labelchar = logstructure->labels[j];
            if (labelchar == '\0') {
                break;
            }
            if (labelchar == ',') {
                dump_structure_field(logstructure, label, fieldnum);
                fieldnum++;
                labeloffset = 0;
                memset(label, '\0', 32);
            } else {
                label[labeloffset++] = labelchar;
            }
        }
        dump_structure_field(logstructure, label, fieldnum);
        ::fprintf(stderr, "\n"); // just add a CR to the output
    }
#endif
}

bool AP_Logger::labels_string_is_good(const char *labels) const
{
    bool passed = true;
    if (strlen(labels) >= LS_LABELS_SIZE) {
        Debug("Labels string too long (%u > %u)", unsigned(strlen(labels)), unsigned(LS_LABELS_SIZE));
        passed = false;
    }
    // This goes through and slices labels up into substrings by
    // changing commas to nulls - keeping references to each string in
    // label_offsets.
    char *label_offsets[LS_LABELS_SIZE];
    uint8_t label_offsets_offset = 0;
    char labels_copy[LS_LABELS_SIZE+1] {};
    strncpy(labels_copy, labels, LS_LABELS_SIZE);
    if (labels_copy[0] == ',') {
        Debug("Leading comma in (%s)", labels);
        passed = false;
    }
    label_offsets[label_offsets_offset++] = labels_copy;
    const uint8_t len = strnlen(labels_copy, LS_LABELS_SIZE);
    for (uint8_t i=0; i<len; i++) {
        if (labels_copy[i] == ',') {
            if (labels_copy[i+1] == '\0') {
                Debug("Trailing comma in (%s)", labels);
                passed = false;
                continue;
            }
            labels_copy[i] = '\0';
            label_offsets[label_offsets_offset++] = &labels_copy[i+1];
        }
    }
    for (uint8_t i=0; i<label_offsets_offset-1; i++) {
        for (uint8_t j=i+1; j<label_offsets_offset; j++) {
            if (!strcmp(label_offsets[i], label_offsets[j])) {
                Debug("Duplicate label (%s) in (%s)", label_offsets[i], labels);
                passed = false;
            }
        }
    }
    return passed;
}

/**
 * @brief Comprehensive Log Structure Validation Algorithm
 * 
 * @details Performs exhaustive validation of log message structure definitions
 *          to ensure data integrity and prevent log analysis tool failures.
 *          This is a safety-critical function for maintaining log format consistency.
 * 
 *          **Validation Categories:**
 *          1. String termination and length bounds checking
 *          2. Message ID uniqueness enforcement
 *          3. Field/label count consistency verification
 *          4. Message length calculation and validation
 *          5. Units and multipliers completeness checking
 *          6. Cross-reference validation against master tables
 * 
 * @param[in] logstructure Pointer to log structure to validate
 * @param[in] offset Structure position in array (for error reporting)
 * @return true if all validation checks pass, false otherwise
 * 
 * @pre logstructure points to valid LogStructure
 * @post Structure marked as validated in seen_ids tracking array
 * 
 * @note Only runs in SITL builds to avoid runtime overhead on flight hardware
 * @warning Validation failures indicate serious format definition errors
 * @warning Failed validation prevents system startup (config error)
 * 
 * @see LogStructure.h for structure field definitions and constraints
 */
bool AP_Logger::validate_structure(const struct LogStructure *logstructure, const int16_t offset)
{
    bool passed = true;

#if DEBUG_LOG_STRUCTURES
    Debug("offset=%d ID=%d NAME=%s", offset, logstructure->msg_type, logstructure->name);
#endif

    /**
     * @brief String Field Validation with Length Bounds Checking
     * 
     * @details Ensures all string fields are properly null-terminated and
     *          within defined length limits. This prevents buffer overflows
     *          during log processing and ensures compatibility with analysis tools.
     * 
     * @warning Non-terminated strings can cause crashes in log parsers
     */
    // Macro for consistent string field validation
#define CHECK_ENTRY(fieldname,fieldname_s,fieldlen)                     \
    do {                                                                \
        if (strnlen(logstructure->fieldname, fieldlen) > fieldlen-1) {  \
            Debug("  Message %s." fieldname_s " not NULL-terminated or too long", logstructure->name); \
            passed = false;                                             \
        }                                                               \
    } while (false)
    
    CHECK_ENTRY(name, "name", LS_NAME_SIZE);                           ///< Message name field validation
    CHECK_ENTRY(format, "format", LS_FORMAT_SIZE);                     ///< Format string validation
    CHECK_ENTRY(labels, "labels", LS_LABELS_SIZE);                     ///< Field labels validation
    CHECK_ENTRY(units, "units", LS_UNITS_SIZE);                        ///< Units string validation
    CHECK_ENTRY(multipliers, "multipliers", LS_MULTIPLIERS_SIZE);      ///< Multipliers string validation
#undef CHECK_ENTRY

    /**
     * @brief Message ID Uniqueness Enforcement
     * 
     * @details Prevents duplicate message IDs which would cause parsing
     *          conflicts in log analysis tools. Uses static tracking array
     *          to detect duplicates across all loaded structures.
     * 
     * @warning Duplicate IDs cause log parser confusion and data corruption
     */
    if (seen_ids[logstructure->msg_type]) {
        Debug("  ID %d used twice (LogStructure offset=%d)", logstructure->msg_type, offset);
        passed = false;
    }
    seen_ids[logstructure->msg_type] = true;

    /**
     * @brief Field Count vs Label Count Consistency Check
     * 
     * @details Verifies that the number of format characters matches the
     *          number of comma-separated labels. Mismatch indicates structure
     *          definition errors that would cause parsing failures.
     * 
     * @note Label count = comma count + 1 (commas separate labels)
     */
    uint8_t fieldcount = strlen(logstructure->format);
    uint8_t labelcount = count_commas(logstructure->labels)+1;
    if (fieldcount != labelcount) {
        Debug("  %s fieldcount=%u does not match labelcount=%u",
              logstructure->name, fieldcount, labelcount);
        passed = false;
    }

    /**
     * @brief Label String Quality Validation
     * 
     * @details Performs detailed validation of label string format including
     *          duplicate detection, leading/trailing comma checks, and format
     *          consistency verification.
     * 
     * @see labels_string_is_good() for detailed validation logic
     */
    if (!labels_string_is_good(logstructure->labels)) {
        passed = false;
    }

    /**
     * @brief Message Length Calculation and Verification
     * 
     * @details Calculates expected message length based on format string
     *          and compares with declared length. Prevents buffer overruns
     *          and ensures proper memory allocation for log messages.
     * 
     * @warning Length mismatches can cause memory corruption during logging
     */
    const int16_t msg_len = Write_calc_msg_len(logstructure->format);
    if (msg_len != logstructure->msg_len) {
        Debug("  Calculated message length for (%s) based on format field (%s) does not match structure size (%d != %u)", 
              logstructure->name, logstructure->format, msg_len, logstructure->msg_len);
        passed = false;
    }

    /**
     * @brief Units String Completeness Validation
     * 
     * @details Ensures every field has a corresponding unit character.
     *          Units enable proper scaling and interpretation in analysis tools.
     * 
     * @note Units string length must exactly match format string length
     */
    if (strlen(logstructure->units) != fieldcount) {
        Debug("  %s fieldcount=%u does not match unitcount=%u",
              logstructure->name, (unsigned)fieldcount, (unsigned)strlen(logstructure->units));
        passed = false;
    }

    /**
     * @brief Multipliers String Completeness Validation
     * 
     * @details Ensures every field has a corresponding multiplier character.
     *          Multipliers enable proper scaling during log analysis.
     * 
     * @note Multipliers string length must exactly match format string length
     */
    if (strlen(logstructure->multipliers) != fieldcount) {
        Debug("  %s fieldcount=%u does not match multipliercount=%u",
              logstructure->name, (unsigned)fieldcount, (unsigned)strlen(logstructure->multipliers));
        passed = false;
    }

    // ensure the FMTU messages reference valid units
    for (uint8_t j=0; j<strlen(logstructure->units); j++) {
        char logunit = logstructure->units[j];
        uint8_t k;
        for (k=0; k<_num_units; k++) {
            if (logunit == _units[k].ID) {
                // found this one
                break;
            }
        }
        if (k == _num_units) {
            Debug("  invalid unit=%c", logunit);
            passed = false;
        }
    }

    // ensure the FMTU messages reference valid multipliers
    for (uint8_t j=0; j<strlen(logstructure->multipliers); j++) {
        char logmultiplier = logstructure->multipliers[j];
        uint8_t k;
        for (k=0; k<_num_multipliers; k++) {
            if (logmultiplier == _multipliers[k].ID) {
                // found this one
                break;
            }
        }
        if (k == _num_multipliers) {
            Debug("  invalid multiplier=%c", logmultiplier);
            passed = false;
        }
    }

    // ensure any float has a multiplier of zero
    if (false && passed) {
        for (uint8_t j=0; j<strlen(logstructure->multipliers); j++) {
            const char fmt = logstructure->format[j];
            if (fmt != 'f' && fmt != 'd' && fmt != 'g') {
                continue;
            }
            const char logmultiplier = logstructure->multipliers[j];
            if (logmultiplier == '0' ||
                logmultiplier == '?' ||
                logmultiplier == '-') {
                continue;
            }
            Debug("  %s[%u] float with non-zero multiplier=%c",
                  logstructure->name,
                  j,
                  logmultiplier);
            passed = false;
        }
    }

    return passed;
}

void AP_Logger::validate_structures(const struct LogStructure *logstructures, const uint8_t num_types)
{
    Debug("Validating structures");
    bool passed = true;

    for (uint16_t i=0; i<num_types; i++) {
        const struct LogStructure *logstructure = &logstructures[i];
        passed = validate_structure(logstructure, i) && passed;
    }

    // ensure units are unique:
    for (uint16_t i=0; i<ARRAY_SIZE(log_Units); i++) {
        const struct UnitStructure &a = log_Units[i];
        for (uint16_t j=i+1; j<ARRAY_SIZE(log_Units); j++) {
            const struct UnitStructure &b = log_Units[j];
            if (a.ID == b.ID) {
                Debug("duplicate unit id=%c (%s/%s)", a.ID, a.unit, b.unit);
                passed = false;
            }
            if (streq(a.unit, b.unit)) {
                Debug("duplicate unit=%s (%c/%c)", a.unit, a.ID, b.ID);
                passed = false;
            }
        }
    }

    // ensure multipliers are unique:
    for (uint16_t i=0; i<ARRAY_SIZE(log_Multipliers); i++) {
        const struct MultiplierStructure &a = log_Multipliers[i];
        for (uint16_t j=i+1; j<ARRAY_SIZE(log_Multipliers); j++) {
            const struct MultiplierStructure &b = log_Multipliers[j];
            if (a.ID == b.ID) {
                Debug("duplicate multiplier id=%c (%f/%f)",
                      a.ID, a.multiplier, b.multiplier);
                passed = false;
            }
            if (is_equal(a.multiplier, b.multiplier)) {
                if (a.ID == '?' && b.ID == '0') {
                    // special case
                    continue;
                }
                Debug("duplicate multiplier=%f (%c/%c)",
                      a.multiplier, a.ID, b.ID);
                passed = false;
            }
        }
    }

    if (!passed) {
        AP_BoardConfig::config_error("See console: Log structures invalid");
    }
}

#endif // CONFIG_HAL_BOARD == HAL_BOARD_SITL

const struct LogStructure *AP_Logger::structure(uint16_t num) const
{
    return &_structures[num];
}

bool AP_Logger::logging_present() const
{
    return _next_backend != 0;
}
bool AP_Logger::logging_enabled() const
{
    if (_next_backend == 0) {
        return false;
    }
    for (uint8_t i=0; i<_next_backend; i++) {
        if (backends[i]->logging_enabled()) {
            return true;
        }
    }
    return false;
}
bool AP_Logger::logging_failed() const
{
    if (_next_backend < 1) {
        // we should not have been called!
        return true;
    }
    for (uint8_t i=0; i<_next_backend; i++) {
        if (backends[i]->logging_failed()) {
            return true;
        }
    }
    return false;
}

void AP_Logger::Write_MessageF(const char *fmt, ...)
{
    char msg[65] {}; // sizeof(log_Message.msg) + null-termination

    va_list ap;
    va_start(ap, fmt);
    hal.util->vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    Write_Message(msg);
}

void AP_Logger::backend_starting_new_log(const AP_Logger_Backend *backend)
{
    _log_start_count++;
}

/**
 * @brief Safety-Critical Log Message Filtering Algorithm
 * 
 * @details Implements comprehensive message filtering logic to determine whether
 *          a specific log message should be recorded. This function is called
 *          for every log message and must execute efficiently while enforcing
 *          all safety and operational constraints.
 * 
 *          **Filtering Criteria (evaluated in order):**
 *          1. Message type enabled in bitmask configuration
 *          2. Armed state vs disarmed logging policy
 *          3. Log download interference prevention
 *          4. Backend availability verification
 * 
 * @param[in] mask Message type bitmask to check against vehicle configuration
 * @return true if message should be logged, false if filtered out
 * 
 * @pre mask contains valid message type bits
 * @post Message filtering decision made efficiently
 * 
 * @note Called at high frequency - performance critical
 * @warning Improper filtering can cause storage exhaustion or miss critical data
 * 
 * @see log_while_disarmed() for disarmed state policy details
 * @see in_log_download() for download interference logic
 */
bool AP_Logger::should_log(const uint32_t mask) const
{
    // Cache armed state for efficiency and consistency
    bool armed = vehicle_is_armed();

    /**
     * @brief Message Type Bitmask Validation
     * 
     * @details Checks if the message type is enabled in the vehicle's
     *          logging configuration bitmask. This is the primary filter
     *          for controlling what gets logged based on user preferences.
     * 
     * @note Each bit corresponds to a LOG_* category (e.g., LOG_ATTITUDE_FAST)
     * @warning Disabled categories save storage but may limit diagnostic capability
     */
    if (!(mask & *_log_bitmask)) {
        return false;
    }
    
    /**
     * @brief Armed State and Disarmed Policy Enforcement
     * 
     * @details Applies disarmed logging policy when vehicle is not armed.
     *          Policy considers:
     *          - User-configured disarmed logging preference
     *          - USB connection state (for some policies)
     *          - Post-disarm persistence period
     *          - Watchdog recovery forcing
     * 
     * @note Disarmed logging can generate large files but is essential for diagnostics
     * @warning Strict policy may prevent capture of pre-arm failures
     * 
     * @see LogDisarmed enum for policy options
     */
    if (!armed && !log_while_disarmed()) {
        return false;
    }
    
    /**
     * @brief Log Download Interference Prevention
     * 
     * @details Prevents logging during log download operations to:
     *          - Avoid concurrent access to storage media
     *          - Prevent corruption during file transfers
     *          - Maintain consistent download performance
     * 
     * @note Block backends stop all logging during downloads
     * @note File backends only stop during active transfer
     * 
     * @warning Download interference can cause data corruption
     */
    if (in_log_download()) {
        return false;
    }
    
    /**
     * @brief Backend Availability Verification
     * 
     * @details Ensures at least one logging backend is available and
     *          operational. Without backends, logging is impossible and
     *          message processing should be skipped for efficiency.
     * 
     * @warning Zero backends indicates system initialization or configuration failure
     */
    if (_next_backend == 0) {
        return false;
    }
    
    // All filters passed - message should be logged
    return true;
}

/**
 * @brief Log Download Interference Detection Algorithm
 * 
 * @details Determines if log download operations are in progress that would
 *          interfere with logging operations. Different backend types have
 *          different interference characteristics due to storage access patterns.
 * 
 *          **Backend-Specific Interference Patterns:**
 *          
 *          **Block Backend (SPI Flash):**
 *          - Complete logging prevention during any transfer activity
 *          - Reason: Shared SPI bus prevents concurrent access
 *          - Activities: LISTING, SENDING (both cause interference)
 * 
 *          **File Backend (SD Card/Filesystem):**
 *          - Logging prevention only during active data transfer
 *          - Reason: File system supports concurrent read/write operations
 *          - Activities: Only SENDING causes interference
 * 
 * @return true if download activity should prevent logging, false otherwise
 * 
 * @pre transfer_activity accurately reflects current download state
 * @post Consistent interference detection across backend types
 * 
 * @note Called by should_log() for every message - must be efficient
 * @warning Incorrect detection can cause data corruption or logging gaps
 * 
 * @see TransferActivity enum for activity state definitions
 * @see should_log() for usage in message filtering
 */
bool AP_Logger::in_log_download() const
{
    /**
     * @brief Block Backend Interference Logic
     * 
     * @details Block backends (SPI flash) require exclusive bus access
     *          for both read and write operations. Any transfer activity
     *          must prevent logging to avoid bus conflicts and data corruption.
     * 
     * @warning SPI bus conflicts can cause data corruption in both operations
     */
    if (uint8_t(_params.backend_types) & uint8_t(Backend_Type::BLOCK)) {
        // Block backend: any transfer activity prevents logging
        return transfer_activity != TransferActivity::IDLE;
    }
    
    /**
     * @brief File Backend Interference Logic
     * 
     * @details File backends can support concurrent operations due to
     *          filesystem-level coordination. Only active data sending
     *          causes sufficient resource contention to interfere with logging.
     * 
     * @note File listing operations don't prevent logging due to minimal resource impact
     */
    // File backend: only active sending interferes with logging
    return transfer_activity == TransferActivity::SENDING;
}

const struct UnitStructure *AP_Logger::unit(uint16_t num) const
{
    return &_units[num];
}

const struct MultiplierStructure *AP_Logger::multiplier(uint16_t num) const
{
    return &log_Multipliers[num];
}

#define FOR_EACH_BACKEND(methodcall)              \
    do {                                          \
        for (uint8_t i=0; i<_next_backend; i++) { \
            backends[i]->methodcall;              \
        }                                         \
    } while (0)

void AP_Logger::PrepForArming()
{
    FOR_EACH_BACKEND(PrepForArming());
}

void AP_Logger::setVehicle_Startup_Writer(vehicle_startup_message_Writer writer)
{
    _vehicle_messages = writer;
}

void AP_Logger::set_vehicle_armed(const bool armed_state)
{
    if (armed_state == _armed) {
        // no change in status
        return;
    }
    _armed = armed_state;

    if (_armed) {
         // went from disarmed to armed
#if HAL_LOGGER_FILE_CONTENTS_ENABLED
        // get a set of @SYS files logged:
        file_content_prepare_for_arming = true;
#endif
    } else {
        // went from armed to disarmed
        FOR_EACH_BACKEND(vehicle_was_disarmed());
    }
}

#if APM_BUILD_TYPE(APM_BUILD_Replay)
/*
  remember formats for replay. This allows WriteV() to work within
  replay
*/
void AP_Logger::save_format_Replay(const void *pBuffer)
{
    if (((uint8_t *)pBuffer)[2] == LOG_FORMAT_MSG) {
        struct log_Format *fmt = (struct log_Format *)pBuffer;
        struct log_write_fmt *f = NEW_NOTHROW log_write_fmt;
        f->msg_type = fmt->type;
        f->msg_len = fmt->length;
        f->name = strndup(fmt->name, sizeof(fmt->name));
        f->fmt = strndup(fmt->format, sizeof(fmt->format));
        f->labels = strndup(fmt->labels, sizeof(fmt->labels));
        f->next = log_write_fmts;
        log_write_fmts = f;
    }
}
#endif


// start functions pass straight through to backend:
void AP_Logger::WriteBlock(const void *pBuffer, uint16_t size) {
#if APM_BUILD_TYPE(APM_BUILD_Replay)
    save_format_Replay(pBuffer);
#endif
    FOR_EACH_BACKEND(WriteBlock(pBuffer, size));
}

// only the first backend write need succeed for us to be successful
bool AP_Logger::WriteBlock_first_succeed(const void *pBuffer, uint16_t size) 
{
    if (_next_backend == 0) {
        return false;
    }
    
    for (uint8_t i=1; i<_next_backend; i++) {
        backends[i]->WriteBlock(pBuffer, size);
    }

    return backends[0]->WriteBlock(pBuffer, size);
}

// write a replay block. This differs from other as it returns false if a backend doesn't
// have space for the msg
bool AP_Logger::WriteReplayBlock(uint8_t msg_id, const void *pBuffer, uint16_t size) {
    bool ret = true;
    if (log_replay()) {
        uint8_t buf[3+size];
        buf[0] = HEAD_BYTE1;
        buf[1] = HEAD_BYTE2;
        buf[2] = msg_id;
        memcpy(&buf[3], pBuffer, size);
        for (uint8_t i=0; i<_next_backend; i++) {
            if (!backends[i]->WritePrioritisedBlock(buf, sizeof(buf), true)) {
                ret = false;
            }
        }
    }
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // things will almost certainly go sour.  However, if we are not
    // logging while disarmed then the EKF can be started and trying
    // to log things even 'though the backends might be saying "no".
    if (!ret && log_while_disarmed()) {
        AP_HAL::panic("Failed to log replay block");
    }
#endif
    return ret;
}

void AP_Logger::WriteCriticalBlock(const void *pBuffer, uint16_t size) {
    FOR_EACH_BACKEND(WriteCriticalBlock(pBuffer, size));
}

void AP_Logger::WritePrioritisedBlock(const void *pBuffer, uint16_t size, bool is_critical) {
    FOR_EACH_BACKEND(WritePrioritisedBlock(pBuffer, size, is_critical));
}

// change me to "DoTimeConsumingPreparations"?
void AP_Logger::EraseAll() {
    FOR_EACH_BACKEND(EraseAll());
}
// change me to "LoggingAvailable"?
bool AP_Logger::CardInserted(void) {
    for (uint8_t i=0; i< _next_backend; i++) {
        if (backends[i]->CardInserted()) {
            return true;
        }
    }
    return false;
}

void AP_Logger::StopLogging()
{
    FOR_EACH_BACKEND(stop_logging());
}

uint16_t AP_Logger::find_last_log() const {
    if (_next_backend == 0) {
        return 0;
    }
    return backends[0]->find_last_log();
}
void AP_Logger::get_log_boundaries(uint16_t log_num, uint32_t & start_page, uint32_t & end_page) {
    if (_next_backend == 0) {
        return;
    }
    backends[0]->get_log_boundaries(log_num, start_page, end_page);
}
void AP_Logger::get_log_info(uint16_t log_num, uint32_t &size, uint32_t &time_utc) {
    if (_next_backend == 0) {
        return;
    }
    backends[0]->get_log_info(log_num, size, time_utc);
}
int16_t AP_Logger::get_log_data(uint16_t log_num, uint16_t page, uint32_t offset, uint16_t len, uint8_t *data) {
    if (_next_backend == 0) {
        return 0;
    }
    return backends[0]->get_log_data(log_num, page, offset, len, data);
}
uint16_t AP_Logger::get_num_logs(void) {
    if (_next_backend == 0) {
        return 0;
    }
    return backends[0]->get_num_logs();
}

uint16_t AP_Logger::get_max_num_logs() {
    const auto max_logs = constrain_uint16(_params.max_log_files.get(), MIN_LOG_FILES, MAX_LOG_FILES);
    if (_params.max_log_files.get() != max_logs) {
        _params.max_log_files.set_and_save_ifchanged(static_cast<int16_t>(max_logs));
    }
    return static_cast<uint16_t>(_params.max_log_files.get());
}

/* we're started if any of the backends are started */
bool AP_Logger::logging_started(void) const {
    for (uint8_t i=0; i< _next_backend; i++) {
        if (backends[i]->logging_started()) {
            return true;
        }
    }
    return false;
}

void AP_Logger::handle_mavlink_msg(GCS_MAVLINK &link, const mavlink_message_t &msg)
{
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_REMOTE_LOG_BLOCK_STATUS:
        FOR_EACH_BACKEND(remote_log_block_status_msg(link, msg));
        break;
    case MAVLINK_MSG_ID_LOG_REQUEST_LIST:
        FALLTHROUGH;
    case MAVLINK_MSG_ID_LOG_REQUEST_DATA:
        FALLTHROUGH;
    case MAVLINK_MSG_ID_LOG_ERASE:
        FALLTHROUGH;
    case MAVLINK_MSG_ID_LOG_REQUEST_END:
        handle_log_message(link, msg);
        break;
    }
}

void AP_Logger::periodic_tasks() {
#ifndef HAL_BUILD_AP_PERIPH
    handle_log_send();
#endif
    FOR_EACH_BACKEND(periodic_tasks());
}

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX
    // currently only AP_Logger_File support this:
void AP_Logger::flush(void) {
     FOR_EACH_BACKEND(flush());
}
#endif


void AP_Logger::Write_EntireMission()
{
    FOR_EACH_BACKEND(Write_EntireMission());
}

void AP_Logger::Write_Message(const char *message)
{
    FOR_EACH_BACKEND(Write_Message(message));
}

void AP_Logger::Write_Mode(uint8_t mode, const ModeReason reason)
{
    FOR_EACH_BACKEND(Write_Mode(mode, reason));
}

void AP_Logger::Write_Parameter(const char *name, float value)
{
    FOR_EACH_BACKEND(Write_Parameter(name, value, quiet_nanf()));
}

void AP_Logger::Write_Mission_Cmd(const AP_Mission &mission,
                                  const AP_Mission::Mission_Command &cmd,
                                  LogMessages id)
{
    FOR_EACH_BACKEND(Write_Mission_Cmd(mission, cmd, id));
}

#if HAL_RALLY_ENABLED
void AP_Logger::Write_RallyPoint(uint8_t total,
                                 uint8_t sequence,
                                 const RallyLocation &rally_point)
{
    FOR_EACH_BACKEND(Write_RallyPoint(total, sequence, rally_point));
}

void AP_Logger::Write_Rally()
{
    FOR_EACH_BACKEND(Write_Rally());
}
#endif

#if HAL_LOGGER_FENCE_ENABLED
void AP_Logger::Write_Fence()
{
    FOR_EACH_BACKEND(Write_Fence());
}
#endif

void AP_Logger::Write_NamedValueFloat(const char *name, float value)
{
    WriteStreaming(
        "NVF",
        "TimeUS,Name,Value",
        "s#-",
        "F--",
        "QNf",
        AP_HAL::micros(),
        name,
        value
        );
}

// output a FMT message for each backend if not already done so
void AP_Logger::Safe_Write_Emit_FMT(log_write_fmt *f)
{
    for (uint8_t i=0; i<_next_backend; i++) {
        backends[i]->Safe_Write_Emit_FMT(f->msg_type);
    }
}

uint32_t AP_Logger::num_dropped() const
{
    if (_next_backend == 0) {
        return 0;
    }
    return backends[0]->num_dropped();
}


// end functions pass straight through to backend

/* Write support */
void AP_Logger::Write(const char *name, const char *labels, const char *fmt, ...)
{
    va_list arg_list;

    va_start(arg_list, fmt);
    WriteV(name, labels, nullptr, nullptr, fmt, arg_list);
    va_end(arg_list);
}

void AP_Logger::Write(const char *name, const char *labels, const char *units, const char *mults, const char *fmt, ...)
{
    va_list arg_list;

    va_start(arg_list, fmt);
    WriteV(name, labels, units, mults, fmt, arg_list);
    va_end(arg_list);
}

void AP_Logger::WriteStreaming(const char *name, const char *labels, const char *fmt, ...)
{
    va_list arg_list;

    va_start(arg_list, fmt);
    WriteV(name, labels, nullptr, nullptr, fmt, arg_list, false, true);
    va_end(arg_list);
}

void AP_Logger::WriteStreaming(const char *name, const char *labels, const char *units, const char *mults, const char *fmt, ...)
{
    va_list arg_list;

    va_start(arg_list, fmt);
    WriteV(name, labels, units, mults, fmt, arg_list, false, true);
    va_end(arg_list);
}

void AP_Logger::WriteCritical(const char *name, const char *labels, const char *fmt, ...)
{
    va_list arg_list;

    va_start(arg_list, fmt);
    WriteV(name, labels, nullptr, nullptr, fmt, arg_list, true);
    va_end(arg_list);
}

void AP_Logger::WriteCritical(const char *name, const char *labels, const char *units, const char *mults, const char *fmt, ...)
{
    va_list arg_list;

    va_start(arg_list, fmt);
    WriteV(name, labels, units, mults, fmt, arg_list, true);
    va_end(arg_list);
}

void AP_Logger::WriteV(const char *name, const char *labels, const char *units, const char *mults, const char *fmt, va_list arg_list,
                       bool is_critical, bool is_streaming)
{
    // WriteV is not safe in replay as we can re-use IDs
    const bool direct_comp = APM_BUILD_TYPE(APM_BUILD_Replay);
    struct log_write_fmt *f = msg_fmt_for_name(name, labels, units, mults, fmt, direct_comp);
    if (f == nullptr) {
        // unable to map name to a messagetype; could be out of
        // msgtypes, could be out of slots, ...
#if !APM_BUILD_TYPE(APM_BUILD_Replay)
        INTERNAL_ERROR(AP_InternalError::error_t::logger_mapfailure);
#endif
        return;
    }

    for (uint8_t i=0; i<_next_backend; i++) {
        va_list arg_copy;
        va_copy(arg_copy, arg_list);
        backends[i]->Write(f->msg_type, arg_copy, is_critical, is_streaming);
        va_end(arg_copy);
    }
}

/*
  when we are doing replay logging we want to delay start of the EKF
  until after the headers are out so that on replay all parameter
  values are available
 */
bool AP_Logger::allow_start_ekf() const
{
    if (!log_replay() || !log_while_disarmed()) {
        return true;
    }

    for (uint8_t i=0; i<_next_backend; i++) {
        if (!backends[i]->allow_start_ekf()) {
            return false;
        }
    }

    return true;
}

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
bool AP_Logger::assert_same_fmt_for_name(const AP_Logger::log_write_fmt *f,
                                               const char *name,
                                               const char *labels,
                                               const char *units,
                                               const char *mults,
                                               const char *fmt) const
{
    bool passed = true;
    if (!streq(f->name, name)) {
        // why exactly were we called?!
        Debug("format names differ (%s) != (%s)", f->name, name);
        passed = false;
    }
    if (!streq(f->labels, labels)) {
        Debug("format labels differ (%s) vs (%s)", f->labels, labels);
        passed = false;
    }
    if (!streq(f->fmt, fmt)) {
        Debug("format fmt differ (%s) vs (%s)",
              (f->fmt ? f->fmt : "nullptr"),
              (fmt ? fmt : "nullptr"));
        passed = false;
    }
#if !APM_BUILD_TYPE(APM_BUILD_Replay)
    if ((f->units != nullptr && units == nullptr) ||
        (f->units == nullptr && units != nullptr) ||
        (units !=nullptr && !streq(f->units, units))) {
        Debug("format units differ (%s) vs (%s)",
              (f->units ? f->units : "nullptr"),
              (units ? units : "nullptr"));
        passed = false;
    }
    if ((f->mults != nullptr && mults == nullptr) ||
        (f->mults == nullptr && mults != nullptr) ||
        (mults != nullptr && !streq(f->mults, mults))) {
        Debug("format mults differ (%s) vs (%s)",
              (f->mults ? f->mults : "nullptr"),
              (mults ? mults : "nullptr"));
        passed = false;
    }
    if (!passed) {
        AP_BoardConfig::config_error("See console: Format definition must be consistent for every call of Write");
    }
#endif
    return passed;
}
#endif

AP_Logger::log_write_fmt *AP_Logger::msg_fmt_for_name(const char *name, const char *labels, const char *units, const char *mults, const char *fmt, const bool direct_comp, const bool copy_strings)
{
    WITH_SEMAPHORE(log_write_fmts_sem);
    struct log_write_fmt *f;
    for (f = log_write_fmts; f; f=f->next) {
        if (!direct_comp) {
            if (f->name == name) { // ptr comparison
                // already have an ID for this name:
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
                if (!assert_same_fmt_for_name(f, name, labels, units, mults, fmt)) {
                    return nullptr;
                }
#endif
                return f;
            }
        } else {
            // direct comparison used from scripting where pointer is not maintained
            if (strcmp(f->name,name) == 0) {
                // already have an ID for this name:
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
                if (!assert_same_fmt_for_name(f, name, labels, units, mults, fmt)) {
                    return nullptr;
                }
#endif
                return f;
            }
        }
    }

    f = (struct log_write_fmt *)calloc(1, sizeof(*f));
    if (f == nullptr) {
        // out of memory
        return nullptr;
    }
    // no message type allocated for this name.  Try to allocate one:
    int16_t msg_type = find_free_msg_type();
    if (msg_type == -1) {
        free(f);
        return nullptr;
    }
    f->msg_type = msg_type;

    if (copy_strings) {
        // cannot use pointers to memory that might move, must allocate and copy
        struct log_write_fmt_strings *ls_copy = (struct log_write_fmt_strings*)malloc(sizeof(log_write_fmt_strings));
        if (ls_copy == nullptr) {
            free(f);
            return nullptr;
        }

        strncpy_noterm(ls_copy->name, name, sizeof(ls_copy->name));
        strncpy_noterm(ls_copy->format, fmt, sizeof(ls_copy->format));
        strncpy_noterm(ls_copy->labels, labels, sizeof(ls_copy->labels));

        f->name = ls_copy->name;
        f->fmt = ls_copy->format;
        f->labels = ls_copy->labels;

        if (units != nullptr) {
            strncpy_noterm(ls_copy->units, units, sizeof(ls_copy->units));
            f->units = ls_copy->units;
        }

        if (mults != nullptr) {
            strncpy_noterm(ls_copy->multipliers, mults, sizeof(ls_copy->multipliers));
            f->mults = ls_copy->multipliers;
        }

    } else {
        f->name = name;
        f->fmt = fmt;
        f->labels = labels;
        f->units = units;
        f->mults = mults;
    }

    int16_t tmp = Write_calc_msg_len(fmt);
    if (tmp == -1) {
        free(f);
        return nullptr;
    }

    f->msg_len = tmp;

    // add direct_comp formats to start of list, otherwise add to the end, this minimises the number of string comparisons when walking the list in future calls
    if (direct_comp || (log_write_fmts == nullptr)) {
        f->next = log_write_fmts;
        log_write_fmts = f;
    } else {
        struct log_write_fmt *list_end = log_write_fmts;
        while (list_end->next) {
            list_end=list_end->next;
        }
        list_end->next = f;
    }

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    struct log_write_fmt_strings ls_strings = {};
    struct LogStructure ls = {
        f->msg_type,
        f->msg_len,
        ls_strings.name,
        ls_strings.format,
        ls_strings.labels,
        ls_strings.units,
        ls_strings.multipliers
    };
    memcpy((char*)ls_strings.name, f->name, MIN(sizeof(ls_strings.name), strlen(f->name)));
    memcpy((char*)ls_strings.format, f->fmt, MIN(sizeof(ls_strings.format), strlen(f->fmt)));
    memcpy((char*)ls_strings.labels, f->labels, MIN(sizeof(ls_strings.labels), strlen(f->labels)));
    if (f->units != nullptr) {
        memcpy((char*)ls_strings.units, f->units, MIN(sizeof(ls_strings.units), strlen(f->units)));
    } else {
        memset((char*)ls_strings.units, '?', MIN(sizeof(ls_strings.format), strlen(f->fmt)));
    }
    if (f->mults != nullptr) {
        memcpy((char*)ls_strings.multipliers, f->mults, MIN(sizeof(ls_strings.multipliers), strlen(f->mults)));
    } else {
        memset((char*)ls_strings.multipliers, '?', MIN(sizeof(ls_strings.format), strlen(f->fmt)));
    }
    if (!validate_structure(&ls, (int16_t)-1)) {
        AP_BoardConfig::config_error("See console: Log structure invalid");
    }
#endif

    return f;
}

const struct LogStructure *AP_Logger::structure_for_msg_type(const uint8_t msg_type) const
{
    for (uint16_t i=0; i<_num_types;i++) {
        const struct LogStructure *s = structure(i);
        if (s->msg_type == msg_type) {
            // in use
            return s;
        }
    }
    return nullptr;
}

const struct AP_Logger::log_write_fmt *AP_Logger::log_write_fmt_for_msg_type(const uint8_t msg_type) const
{
    struct log_write_fmt *f;
    for (f = log_write_fmts; f; f=f->next) {
        if (f->msg_type == msg_type) {
            return f;
        }
    }
    return nullptr;
}


// returns true if the msg_type is already taken
bool AP_Logger::msg_type_in_use(const uint8_t msg_type) const
{
    // check static list of messages (e.g. from LOG_COMMON_STRUCTURES)
    // check the write format types to see if we've used this one
    for (uint16_t i=0; i<_num_types;i++) {
        if (structure(i)->msg_type == msg_type) {
            // in use
            return true;
        }
    }

    struct log_write_fmt *f;
    for (f = log_write_fmts; f; f=f->next) {
        if (f->msg_type == msg_type) {
            return true;
        }
    }
    return false;
}

// find a free message type
int16_t AP_Logger::find_free_msg_type() const
{
    const uint8_t start = LOGGING_FIRST_DYNAMIC_MSGID;
    // avoid using 255 here; perhaps we want to use it to extend things later
    for (uint16_t msg_type=start; msg_type>0; msg_type--) { // more likely to be free at end
        if (! msg_type_in_use(msg_type)) {
            return msg_type;
        }
    }
    return -1;
}

/*
 * It is assumed that logstruct's char* variables are valid strings of
 * maximum lengths for those fields (given in LogStructure.h e.g. LS_NAME_SIZE)
 */
bool AP_Logger::fill_logstructure(struct LogStructure &logstruct, const uint8_t msg_type) const
{
    // check the static lists first...
    const LogStructure *found = structure_for_msg_type(msg_type);
    if (found != nullptr) {
        logstruct = *found;
        return true;
    }

    // find log structure information corresponding to msg_type:
    struct log_write_fmt *f;
    for (f = log_write_fmts; f; f=f->next) {
        if (f->msg_type == msg_type) {
            break;
        }
    }

    if (!f) {
        return false;
    }

    logstruct.msg_type = msg_type;
    strncpy((char*)logstruct.name, f->name, LS_NAME_SIZE);
    strncpy((char*)logstruct.format, f->fmt, LS_FORMAT_SIZE);
    strncpy((char*)logstruct.labels, f->labels, LS_LABELS_SIZE);
    if (f->units != nullptr) {
        strncpy((char*)logstruct.units, f->units, LS_UNITS_SIZE);
    } else {
        memset((char*)logstruct.units, '\0', LS_UNITS_SIZE);
        memset((char*)logstruct.units, '?', MIN(LS_UNITS_SIZE,strlen(logstruct.format)));
    }
    if (f->mults != nullptr) {
        strncpy((char*)logstruct.multipliers, f->mults, LS_MULTIPLIERS_SIZE);
    } else {
        memset((char*)logstruct.multipliers, '\0', LS_MULTIPLIERS_SIZE);
        memset((char*)logstruct.multipliers, '?', MIN(LS_MULTIPLIERS_SIZE, strlen(logstruct.format)));
        // special magic to set units/mults for TimeUS, by far and
        // away the most common first field
        if (!strncmp(logstruct.labels, "TimeUS,", MIN(LS_LABELS_SIZE, strlen("TimeUS,")))) {
            ((char*)(logstruct.units))[0] = 's';
            ((char*)(logstruct.multipliers))[0] = 'F';
        }
    }
    logstruct.msg_len = f->msg_len;
    return true;
}

/* calculate the length of output of a format string.  Note that this
 * returns an int16_t; if it returns -1 then an error has occurred.
 * This was mechanically converted from init_field_types in
 * Tools/Replay/MsgHandler.cpp */
int16_t AP_Logger::Write_calc_msg_len(const char *fmt) const
{
    uint8_t len =  LOG_PACKET_HEADER_LEN;
    for (uint8_t i=0; i<strlen(fmt); i++) {
        switch(fmt[i]) {
        case 'a' : len += sizeof(int16_t[32]); break;
        case 'b' : len += sizeof(int8_t); break;
        case 'c' : len += sizeof(int16_t); break;
        case 'd' : len += sizeof(double); break;
        case 'e' : len += sizeof(int32_t); break;
        case 'f' : len += sizeof(float); break;
        case 'g' : len += sizeof(float16_s); break;
        case 'h' : len += sizeof(int16_t); break;
        case 'i' : len += sizeof(int32_t); break;
        case 'n' : len += sizeof(char[4]); break;
        case 'B' : len += sizeof(uint8_t); break;
        case 'C' : len += sizeof(uint16_t); break;
        case 'E' : len += sizeof(uint32_t); break;
        case 'H' : len += sizeof(uint16_t); break;
        case 'I' : len += sizeof(uint32_t); break;
        case 'L' : len += sizeof(int32_t); break;
        case 'M' : len += sizeof(uint8_t); break;
        case 'N' : len += sizeof(char[16]); break;
        case 'Z' : len += sizeof(char[64]); break;
        case 'q' : len += sizeof(int64_t); break;
        case 'Q' : len += sizeof(uint64_t); break;
        default:
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
            AP_HAL::panic("Unknown format specifier (%c)", fmt[i]);
#endif
            return -1;
        }
    }
    return len;
}

/**
 * @brief Safety-Critical Crash Dump Preservation Algorithm
 * 
 * @details Handles automatic preservation of crash dump files from previous
 *          system failures. This is essential for post-crash analysis and
 *          maintaining flight safety through failure investigation.
 * 
 *          **Operation Sequence:**
 *          1. Check for crash dump in volatile @SYS filesystem
 *          2. Attempt to open destination on persistent storage (SD card)
 *          3. Copy crash dump data with buffered transfer
 *          4. Confirm successful preservation with user notification
 *          5. Handle delayed SD card mounting gracefully
 * 
 * @return true if no crash dump exists OR dump successfully saved
 * @return false if dump exists but couldn't be saved (retry required)
 * 
 * @pre @SYS filesystem accessible for crash dump detection
 * @post Crash dump preserved on persistent storage if available
 * 
 * @note Called continuously by I/O thread until successful completion
 * @warning Failed preservation results in loss of critical diagnostic data
 * @warning SD card unavailability requires retry mechanism
 * 
 * @see io_thread() for calling context and retry logic
 */
bool AP_Logger::check_crash_dump_save(void)
{
    /**
     * @brief Crash Dump Detection in System Filesystem
     * 
     * @details Attempts to open crash dump from volatile system storage.
     *          The @SYS filesystem provides access to system-generated
     *          diagnostic files including crash dumps from watchdog resets,
     *          stack overflows, and other system failures.
     * 
     * @note @SYS filesystem returns -1 for non-existent or empty files
     * @warning Crash dumps are volatile and lost on power cycle
     */
    int fd = AP::FS().open("@SYS/crash_dump.bin", O_RDONLY);
    if (fd == -1) {
        // No crash dump available - normal operation
        return true;
    }
    
    /**
     * @brief Persistent Storage Access for Crash Dump Preservation
     * 
     * @details Opens destination file on SD card for crash dump preservation.
     *          Uses truncate mode to ensure clean file creation and prevent
     *          partial data from previous attempts.
     * 
     * @note APM/ directory is standard location for ArduPilot files on SD card
     * @warning SD card may not be mounted immediately after boot
     */
    int fd2 = AP::FS().open("APM/crash_dump.bin", O_WRONLY|O_CREAT|O_TRUNC);
    if (fd2 == -1) {
        // SD card not ready - close source and retry later
        AP::FS().close(fd);
        return false;
    }
    
    /**
     * @brief Buffered Crash Dump Copy Operation
     * 
     * @details Performs efficient buffered copy of crash dump data from
     *          volatile to persistent storage. Buffer size balances memory
     *          usage with copy performance.
     * 
     * @note 128-byte buffer provides good performance without excessive RAM usage
     * @warning Copy must complete fully to prevent corruption
     */
    uint8_t buf[128];  // Transfer buffer for efficient copying
    int32_t n;
    while ((n = AP::FS().read(fd, buf, sizeof(buf))) > 0) {
        AP::FS().write(fd2, buf, n);
    }
    
    /**
     * @brief File Closure and Success Notification
     * 
     * @details Properly closes both files and notifies ground control
     *          station of successful crash dump preservation. Notification
     *          alerts operators to investigate the crash.
     * 
     * @warning File closure essential to ensure data integrity
     */
    AP::FS().close(fd2);
    AP::FS().close(fd);
    GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Saved crash_dump.bin");
    return true;
}

/**
 * @brief Dedicated I/O Thread for Asynchronous Logging Operations
 * 
 * @details Implements deterministic I/O processing thread that handles blocking
 *          storage operations without interfering with real-time control loops.
 *          This separation is critical for maintaining flight control timing
 *          constraints while providing high-performance data logging.
 * 
 *          **Thread Responsibilities:**
 *          - SPI flash write operations (DMA-based, blocking)
 *          - SD card file system operations
 *          - Stack usage monitoring and diagnostics
 *          - Crash dump file management
 *          - System file content logging
 * 
 *          **Performance Characteristics:**
 *          - Minimum execution interval: 1ms (1000µs)
 *          - Default delay: 250µs for responsive operation
 *          - Stack monitoring: 100ms intervals
 *          - Crash dump checks: 5-second intervals
 * 
 * @pre I/O thread successfully created with adequate stack size
 * @post Thread runs continuously until system shutdown
 * 
 * @note Thread priority set to PRIORITY_IO for balanced performance
 * @warning Blocking I/O operations are isolated from control threads
 * @warning Thread failure would prevent all asynchronous logging operations
 * 
 * @see start_io_thread() for thread creation details
 * @see HAL_LOGGING_STACK_SIZE for stack size configuration
 */
void AP_Logger::io_thread(void)
{
    // Initialize timing tracking for deterministic execution
    uint32_t last_run_us = AP_HAL::micros();        ///< Last main loop execution time
    uint32_t last_stack_us = last_run_us;           ///< Last stack usage check time
    uint32_t last_crash_check_us = last_run_us;     ///< Last crash dump check time
    bool done_crash_dump_save = false;              ///< Crash dump processing complete flag

    // Main thread loop - runs continuously until system shutdown
    while (true) {
        uint32_t now = AP_HAL::micros();

        /**
         * @brief Deterministic Timing Control
         * 
         * @details Maintains consistent execution intervals while allowing
         *          responsive operation. Timing constraints:
         *          - Minimum interval: 1000µs (1ms) for deterministic behavior
         *          - Base delay: 250µs for responsive I/O processing
         *          - Dynamic adjustment based on execution timing
         * 
         * @note Timing precision critical for real-time performance
         */
        uint32_t delay = 250U; // Base delay for responsive operation
        if (now - last_run_us < 1000) {
            // Ensure minimum 1ms interval for deterministic behavior
            delay = MAX(1000 - (now - last_run_us), delay);
        }
        hal.scheduler->delay_microseconds(delay);

        last_run_us = AP_HAL::micros();

        /**
         * @brief Backend I/O Timer Processing
         * 
         * @details Calls io_timer() for each active backend to perform:
         *          - Buffer flushing to storage media
         *          - SPI flash write completion polling
         *          - File system sync operations
         *          - Error detection and recovery
         * 
         * @note FOR_EACH_BACKEND macro ensures all backends processed
         * @warning Backend failures are handled individually to prevent cascading failures
         */
        FOR_EACH_BACKEND(io_timer());

        /**
         * @brief Stack Usage Monitoring (100ms intervals)
         * 
         * @details Monitors thread stack usage to detect potential overflow
         *          conditions before they cause system instability. Stack
         *          information is logged for diagnostic purposes.
         * 
         * @warning Stack overflow would cause thread crashes and system instability
         */
        if (now - last_stack_us > 100000U) {
            last_stack_us = now;
            hal.util->log_stack_info();
        }

        /**
         * @brief Crash Dump File Management (5-second intervals)
         * 
         * @details Checks for and saves crash dump files from previous system
         *          failures. This is safety-critical for post-crash analysis:
         *          - Detects presence of crash dump in @SYS filesystem
         *          - Copies dump to SD card for preservation
         *          - Handles delayed SD card mounting gracefully
         * 
         * @note One-time operation that completes when dump is saved
         * @warning Crash dumps contain critical failure information
         */
        if (!done_crash_dump_save &&
            now - last_crash_check_us > 5000000U) {
            last_crash_check_us = now;
            done_crash_dump_save = check_crash_dump_save();
        }

        /**
         * @brief System File Content Logging (Conditional)
         * 
         * @details Updates file content logging for system diagnostic files
         *          when HAL_LOGGER_FILE_CONTENTS_ENABLED. Logs system state
         *          files for comprehensive diagnostics.
         * 
         * @see file_content_update() for detailed implementation
         */
#if HAL_LOGGER_FILE_CONTENTS_ENABLED
        file_content_update();
#endif
    }
}

/**
 * @brief I/O Thread Creation and Spawning Algorithm
 * 
 * @details Creates and starts the dedicated I/O thread for asynchronous logging
 *          operations. Thread spawning is safety-critical - failure causes
 *          system panic due to the essential nature of logging for flight safety.
 * 
 *          **Thread Configuration:**
 *          - Name: "log_io" for system identification
 *          - Stack Size: HAL_LOGGING_STACK_SIZE (1580 bytes default)
 *          - Priority: PRIORITY_IO (balanced with other system threads)
 *          - CPU Core: Core 1 (if multi-core system available)
 * 
 *          **Safety Mechanisms:**
 *          - Semaphore protection prevents multiple creation attempts
 *          - Status tracking prevents duplicate thread creation
 *          - Panic on failure ensures system doesn't operate without logging
 * 
 * @pre Scheduler subsystem initialized and operational
 * @post I/O thread running and ready for logging operations
 * 
 * @note Called during init() after backend initialization
 * @warning Thread creation failure causes system panic (safety-critical)
 * @warning Multiple calls are safe due to status tracking
 * 
 * @see io_thread() for thread implementation details
 * @see HAL_LOGGING_STACK_SIZE for stack configuration
 */
void AP_Logger::start_io_thread(void)
{
    /**
     * @brief Thread Creation Mutual Exclusion
     * 
     * @details Semaphore protection ensures thread creation is atomic
     *          and prevents race conditions during initialization.
     */
    WITH_SEMAPHORE(_log_send_sem);

    /**
     * @brief Duplicate Creation Prevention
     * 
     * @details Status flag prevents multiple thread creation attempts
     *          which could cause resource leaks or system instability.
     */
    if (_io_thread_started) {
        return;
    }

    /**
     * @brief Thread Creation with Comprehensive Configuration
     * 
     * @details Creates thread with optimal configuration for logging I/O:
     *          - Function binding: io_thread() member function
     *          - Thread name: "log_io" for identification in debugging
     *          - Stack size: Configured for worst-case I/O operations
     *          - Priority: PRIORITY_IO for balanced real-time performance
     *          - CPU affinity: Core 1 (separates from control thread on core 0)
     * 
     * @warning Failure indicates severe system resource constraints
     * @warning Panic ensures system doesn't operate in degraded state
     */
    if (!hal.scheduler->thread_create(
            FUNCTOR_BIND_MEMBER(&AP_Logger::io_thread, void),  // Thread function binding
            "log_io",                                          // Thread name for debugging
            HAL_LOGGING_STACK_SIZE,                           // Stack size (bytes)
            AP_HAL::Scheduler::PRIORITY_IO,                   // Thread priority
            1)) {                                             // CPU core affinity
        AP_HAL::panic("Failed to start Logger IO thread");
    }

    /**
     * @brief Thread Creation Success Confirmation
     * 
     * @details Marks thread as successfully started to prevent future
     *          creation attempts and confirm system state.
     */
    _io_thread_started = true;
    return;
}

/* End of Write support */

#undef FOR_EACH_BACKEND

// Wrote an event packet
void AP_Logger::Write_Event(LogEvent id)
{
    const struct log_Event pkt{
        LOG_PACKET_HEADER_INIT(LOG_EVENT_MSG),
        time_us  : AP_HAL::micros64(),
        id       : (uint8_t)id
    };
    WriteCriticalBlock(&pkt, sizeof(pkt));
}

// Write an error packet
void AP_Logger::Write_Error(LogErrorSubsystem sub_system,
                            LogErrorCode error_code)
{
  const struct log_Error pkt{
      LOG_PACKET_HEADER_INIT(LOG_ERROR_MSG),
      time_us       : AP_HAL::micros64(),
      sub_system    : uint8_t(sub_system),
      error_code    : uint8_t(error_code),
  };
  WriteCriticalBlock(&pkt, sizeof(pkt));
}

/*
  return true if we are in a logging persistance state, where we keep
  logging after a disarm or an arming failure
 */
bool AP_Logger::in_log_persistance(void) const
{
    uint32_t now = AP_HAL::millis();
    uint32_t persist_ms = HAL_LOGGER_ARM_PERSIST*1000U;
    if (_force_long_log_persist) {
        // log for 10x longer than default
        persist_ms *= 10U;
    }

    // keep logging for HAL_LOGGER_ARM_PERSIST seconds after disarming
    const uint32_t arm_change_ms = hal.util->get_last_armed_change();
    if (!hal.util->get_soft_armed() && arm_change_ms != 0 && now - arm_change_ms < persist_ms) {
        return true;
    }

    // keep logging for HAL_LOGGER_ARM_PERSIST seconds after an arming failure
    if (_last_arming_failure_ms && now - _last_arming_failure_ms < persist_ms) {
        return true;
    }

    return false;
}


/*
  return true if we should log while disarmed
 */
bool AP_Logger::log_while_disarmed(void) const
{
    if (_force_log_disarmed) {
        return true;
    }
    if (_params.log_disarmed == LogDisarmed::LOG_WHILE_DISARMED ||
        _params.log_disarmed == LogDisarmed::LOG_WHILE_DISARMED_DISCARD ||
        (_params.log_disarmed == LogDisarmed::LOG_WHILE_DISARMED_NOT_USB && !hal.gpio->usb_connected())) {
        return true;
    }

    return in_log_persistance();
}

#if HAL_LOGGER_FILE_CONTENTS_ENABLED
void AP_Logger::prepare_at_arming_sys_file_logging()
{
    // free existing content:
    at_arm_file_content.reset();

    /*
      log files useful for diagnostics on arming. We log on arming as
      with LOG_DISARMED we don't want to log the statistics at boot or
      we wouldn't get a realistic idea of key system values
      Note that some of these files may not exist, in that case they
      are ignored
     */
    static const char *log_content_filenames[] = {
        "@SYS/uarts.txt",
#ifdef HAL_DEBUG_BUILD
        // logging dma.txt has a performance impact
        "@SYS/dma.txt",
#endif
        "@SYS/memory.txt",
        "@SYS/threads.txt",
        "@SYS/timers.txt",
        "@ROMFS/hwdef.dat",
        "@SYS/storage.bin",
        "@SYS/crash_dump.bin",
        "@ROMFS/defaults.parm",
    };
    for (const auto *name : log_content_filenames) {
        log_file_content(at_arm_file_content, name);
    }
}

void AP_Logger::FileContent::reset()
{
    WITH_SEMAPHORE(sem);
    file_list *next = nullptr;
    for (auto *c = head; c != nullptr; c = next) {
        next = c->next;
        delete [] c->filename;
        delete c;
    }
    head = nullptr;
    tail = nullptr;
    if (fd != -1) {
        AP::FS().close(fd);
        fd = -1;
    }
    counter = 0;
    fast = false;
    offset = 0;
}

// removes victim from FileContent ***and delete()s it***
void AP_Logger::FileContent::remove_and_free(file_list *victim)
{
    WITH_SEMAPHORE(sem);

    file_list *prev = nullptr;
    for (auto *c = head; c != nullptr; prev = c, c = c->next) {
        if (c != victim) {
            continue;
        }

        // found the item to remove; remove it and return
        if (prev == nullptr) {
            head = victim->next;
        } else {
            prev->next = victim->next;
        }
        delete [] victim->filename;
        delete victim;
        return;
    }
}


/*
  log the content of a file in FILE log messages
 */
void AP_Logger::log_file_content(const char *filename)
{
    log_file_content(normal_file_content, filename);
}

void AP_Logger::log_file_content(FileContent &file_content, const char *filename)
{
    WITH_SEMAPHORE(file_content.sem);
    auto *file = NEW_NOTHROW file_list;
    if (file == nullptr) {
        return;
    }
    // make copy to allow original to go out of scope
    const size_t len = strlen(filename)+1;
    char * tmp_filename = NEW_NOTHROW char[len];
    if (tmp_filename == nullptr) {
        delete file;
        return;
    }
    strncpy(tmp_filename, filename, len);
    file->filename = tmp_filename;
    // Remove directory if whole file name will not fit
    const char * name = strrchr(file->filename, '/');
    if ((len-1 > sizeof(file->log_filename)) && (name != nullptr)) {
        strncpy_noterm(file->log_filename, name+1, sizeof(file->log_filename));
    } else {
        strncpy_noterm(file->log_filename, file->filename, sizeof(file->log_filename));
    }
    if (file_content.head == nullptr) {
        file_content.tail = file_content.head = file;
        file_content.fd = -1;
    } else {
        file_content.tail->next = file;
        file_content.tail = file;
    }
}

/*
  periodic call to log file content
 */
void AP_Logger::file_content_update(void)
{
    if (file_content_prepare_for_arming) {
        file_content_prepare_for_arming = false;
        prepare_at_arming_sys_file_logging();
    }

    file_content_update(at_arm_file_content);
    file_content_update(normal_file_content);
}

void AP_Logger::file_content_update(FileContent &file_content)
{
    auto *file = file_content.head;
    if (file == nullptr) {
        return;
    }

    /* this function is called at around 100Hz on average (tested on
       400Hz copter). We don't want to saturate the logging with file
       data, so we reduce the frequency of 64 byte file writes by a
       factor of 10. For the file crash_dump.bin we dump 10x faster so
       we get it in a reasonable time (full dump of 450k in about 1
       minute)
    */
    file_content.counter++;
    const uint8_t frequency = file_content.fast?1:10;
    if (file_content.counter % frequency != 0) {
        return;
    }

    if (file_content.fd == -1) {
        // open a new file
        file_content.fd  = AP::FS().open(file->filename, O_RDONLY);
        file_content.fast = strncmp(file->filename, "@SYS/crash_dump", 15) == 0;
        if (file_content.fd == -1) {
            file_content.remove_and_free(file);
            return;
        }
        file_content.offset = 0;
        if (file_content.fast) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Logging %s", file->filename);
        }
    }

    struct log_File pkt {
        LOG_PACKET_HEADER_INIT(LOG_FILE_MSG),
    };
    memcpy(pkt.filename, file->log_filename, sizeof(pkt.filename));
    const auto length = AP::FS().read(file_content.fd, pkt.data, sizeof(pkt.data));
    if (length <= 0) {
        AP::FS().close(file_content.fd);
        file_content.fd = -1;
        file_content.remove_and_free(file);
        return;
    }
    pkt.offset = file_content.offset;
    pkt.length = length;
    if (WriteBlock_first_succeed(&pkt, sizeof(pkt))) {
        file_content.offset += length;
    } else {
        // seek back ready for another try
        AP::FS().lseek(file_content.fd, file_content.offset, SEEK_SET);
    }
}
#endif // HAL_LOGGER_FILE_CONTENTS_ENABLED

namespace AP {

AP_Logger &logger()
{
    return *AP_Logger::get_singleton();
}

};

#endif // HAL_LOGGING_ENABLED
