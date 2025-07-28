#pragma once

#include "AP_Logger_Backend.h"
#include <AP_Rally/AP_Rally.h>

/**
 * @brief Abstract base class for staged message emission in ArduPilot logging system
 * 
 * @details The LoggerMessageWriter framework implements a time-budgeted, staged approach
 *          to writing complex log message sequences without blocking critical flight control
 *          loops. Each writer manages its own state machine and execution timing to ensure
 *          deterministic real-time performance while logging comprehensive system data.
 * 
 *          The staged emission system operates by breaking large logging operations into
 *          small, time-bounded chunks that execute across multiple scheduler cycles. This
 *          prevents logging operations from exceeding the strict timing constraints required
 *          for 400-8000Hz control loop execution.
 * 
 * @note This class operates at scheduler task priority and must complete operations within
 *       the allocated time budget to maintain real-time guarantees
 * 
 * @warning Implementations must never block or perform operations that could exceed the
 *          time budget, as this would compromise flight control loop timing and vehicle safety
 * 
 * Source: libraries/AP_Logger/LoggerMessageWriter.h
 */
class LoggerMessageWriter {
public:

    /**
     * @brief Reset the writer to initial state for a new logging sequence
     * 
     * @details Initializes the state machine to its starting state and prepares for
     *          a new sequence of message emission. This is typically called when
     *          starting a new log file or when restarting the logging process.
     * 
     * @note Must be called before process() to ensure proper state initialization
     */
    virtual void reset() = 0;

    /**
     * @brief Execute one time-budgeted iteration of the message writing process
     * 
     * @details Performs one step in the staged message emission process, respecting
     *          timing constraints to prevent interference with critical control loops.
     *          The implementation should check out_of_time_for_writing_messages() and
     *          yield control when the time budget is exhausted.
     * 
     * @note Called repeatedly by the scheduler until finished() returns true
     * @warning Must respect time budget constraints - typically 100-200 microseconds per call
     */
    virtual void process() = 0;

    /**
     * @brief Check if the message writing sequence has completed
     * 
     * @return true if all messages have been successfully written
     * @return false if more process() calls are needed to complete the sequence
     * 
     * @note Used by the scheduler to determine when to stop calling process()
     */
    bool finished() const { return _finished; }

    /**
     * @brief Set the logger backend for message output operations
     * 
     * @param[in] backend Pointer to the active AP_Logger_Backend instance
     * 
     * @details Configures the writer to use the specified backend for actual
     *          message output. The backend handles the physical storage mechanism
     *          (DataFlash, SD card, MAVLink streaming, etc.).
     * 
     * @note Backend must remain valid for the lifetime of the writer instance
     */
    virtual void set_logger_backend(class AP_Logger_Backend *backend) {
        _logger_backend = backend;
    }

    /**
     * @brief Check if the current scheduler cycle has exceeded the time budget for logging
     * 
     * @return true if time budget exhausted, writer should yield control
     * @return false if more time is available for continued processing
     * 
     * @details Implements time-budgeted execution to prevent logging operations from
     *          interfering with critical flight control loops. Writers should check
     *          this frequently during process() and return early when time is exhausted.
     * 
     * @note Typical time budget is 100-200 microseconds per scheduler cycle
     * @warning Ignoring this check can cause control loop timing violations
     */
    bool out_of_time_for_writing_messages() const;

protected:
    /** @brief Flag indicating whether the message writing sequence is complete */
    bool _finished = false;
    
    /** @brief Pointer to the active logger backend for message output operations */
    AP_Logger_Backend *_logger_backend = nullptr;
};


/**
 * @brief Writer for system information messages during log startup sequence
 * 
 * @details Implements staged emission of comprehensive system identification and
 *          configuration data at the beginning of each log file. This information
 *          is critical for log analysis, debugging, and system identification.
 * 
 *          The writer progresses through multiple stages in sequence:
 *          1. FIRMWARE_STRING - ArduPilot version and build information
 *          2. GIT_VERSIONS - Source code version control information
 *          3. VER - Vehicle identification and capability message
 *          4. SYSTEM_ID - MAVLink system and component identifiers
 *          5. PARAM_SPACE_USED - Parameter storage utilization statistics
 *          6. RC_PROTOCOL - RC receiver protocol and configuration
 *          7. RC_OUTPUT - Servo and motor output configuration
 * 
 * @note Each stage writes one message per process() call to maintain time budgets
 * @warning System info must be written before flight data to ensure proper log parsing
 * 
 * Source: libraries/AP_Logger/LoggerMessageWriter.h
 */
class LoggerMessageWriter_WriteSysInfo : public LoggerMessageWriter {
public:

    /**
     * @brief Reset system info writer to initial state
     * 
     * @details Initializes the stage machine to FIRMWARE_STRING and prepares
     *          for a complete system information logging sequence.
     */
    void reset() override;

    /**
     * @brief Process one stage of system information logging
     * 
     * @details Executes the current stage of system info emission, writes the
     *          corresponding message to the log, and advances to the next stage.
     *          Respects time budgets by processing only one message per call.
     * 
     * @note Automatically sets _finished when all stages are complete
     */
    void process() override;

private:
    /**
     * @brief Enumeration of system information logging stages
     * 
     * @details Defines the sequential order of system information messages
     *          written during log startup. Each stage corresponds to a specific
     *          message type that provides essential system identification data.
     */
    enum class Stage : uint8_t {
        FIRMWARE_STRING = 0,    ///< ArduPilot firmware version and build timestamp
        GIT_VERSIONS,           ///< Git commit hashes for source version tracking
        VER,                    ///< Vehicle type, capabilities, and board identification
        SYSTEM_ID,              ///< MAVLink system and component ID configuration
        PARAM_SPACE_USED,       ///< Parameter storage utilization and capacity
        RC_PROTOCOL,            ///< RC receiver protocol type and configuration
        RC_OUTPUT,              ///< Servo and motor output channel configuration
    };
    
    /** @brief Current stage in the system information logging sequence */
    Stage stage;
};

/**
 * @brief Writer for complete mission waypoint data during log startup
 * 
 * @details Implements staged emission of the entire active mission waypoint list
 *          to provide complete context for autonomous flight operations. Mission
 *          data is essential for post-flight analysis and understanding vehicle
 *          behavior during autonomous missions.
 * 
 *          The writer operates in three stages:
 *          1. WRITE_NEW_MISSION_MESSAGE - Emits mission metadata and initialization
 *          2. WRITE_MISSION_ITEMS - Iteratively writes each waypoint in sequence
 *          3. DONE - Mission logging complete, ready for flight data
 * 
 *          Mission items are written one per process() call to maintain real-time
 *          constraints while handling missions with hundreds of waypoints.
 * 
 * @note Mission data must be logged before flight execution for proper analysis
 * @warning Large missions (>100 waypoints) may require multiple scheduler cycles
 * 
 * Source: libraries/AP_Logger/LoggerMessageWriter.h
 */
class LoggerMessageWriter_WriteEntireMission : public LoggerMessageWriter {
public:

    /**
     * @brief Reset mission writer to initial state
     * 
     * @details Initializes the stage machine to WRITE_NEW_MISSION_MESSAGE and
     *          prepares for complete mission waypoint logging sequence.
     *          Resets waypoint counter to begin from mission item 0.
     */
    void reset() override;

    /**
     * @brief Process one stage of mission data logging
     * 
     * @details Executes the current stage of mission emission:
     *          - Writes mission header message during first stage
     *          - Writes individual waypoint data during second stage
     *          - Advances through waypoints one per call to respect time budgets
     * 
     * @note Automatically advances _mission_number_to_send and updates stage
     * @note Sets _finished when all mission items have been written
     */
    void process() override;

private:
    /**
     * @brief Enumeration of mission logging stages
     * 
     * @details Defines the sequential process for logging complete mission data
     *          while maintaining time budget constraints through staged execution.
     */
    enum class Stage {
        WRITE_NEW_MISSION_MESSAGE = 0,  ///< Write mission header and metadata
        WRITE_MISSION_ITEMS,            ///< Write individual waypoint data sequentially
        DONE                            ///< Mission logging sequence complete
    };

    /** @brief Index of the next mission item to write (0 to mission.num_commands()) */
    uint16_t _mission_number_to_send;
    
    /** @brief Current stage in the mission logging sequence */
    Stage stage;
};

/**
 * @brief Writer for complete rally point configuration data during log startup
 * 
 * @details Implements staged emission of all configured rally points to provide
 *          context for failsafe and emergency procedures. Rally points define
 *          alternative landing locations used when GPS return-to-launch (RTL)
 *          operations are triggered by failsafe conditions.
 * 
 *          The writer operates in three stages:
 *          1. WRITE_NEW_RALLY_MESSAGE - Emits rally point system metadata
 *          2. WRITE_ALL_RALLY_POINTS - Iteratively writes each rally point location
 *          3. DONE - Rally point logging complete
 * 
 *          Rally points are written one per process() call to maintain time budgets
 *          while ensuring complete emergency procedure documentation in logs.
 * 
 * @note Rally points are critical for understanding failsafe behavior in logs
 * @warning Rally point data must be accurate for emergency procedure analysis
 * 
 * Source: libraries/AP_Logger/LoggerMessageWriter.h
 */
class LoggerMessageWriter_WriteAllRallyPoints : public LoggerMessageWriter {
public:

    /**
     * @brief Reset rally point writer to initial state
     * 
     * @details Initializes the stage machine to WRITE_NEW_RALLY_MESSAGE and
     *          prepares for complete rally point logging sequence.
     *          Resets rally point counter to begin from index 0.
     */
    void reset() override;

    /**
     * @brief Process one stage of rally point data logging
     * 
     * @details Executes the current stage of rally point emission:
     *          - Writes rally system header message during first stage
     *          - Writes individual rally point coordinates during second stage
     *          - Advances through rally points one per call to respect time budgets
     * 
     * @note Automatically advances _rally_number_to_send and updates stage
     * @note Sets _finished when all rally points have been written
     */
    void process() override;

private:
    /**
     * @brief Enumeration of rally point logging stages
     * 
     * @details Defines the sequential process for logging complete rally point
     *          configuration while maintaining time budget constraints through
     *          staged execution.
     */
    enum class Stage {
        WRITE_NEW_RALLY_MESSAGE = 0,    ///< Write rally point system header and metadata
        WRITE_ALL_RALLY_POINTS,         ///< Write individual rally point coordinates sequentially
        DONE                            ///< Rally point logging sequence complete
    };

    /** @brief Index of the next rally point to write (0 to rally.get_rally_total()) */
    uint16_t _rally_number_to_send;
    
    /** @brief Current stage in the rally point logging sequence */
    Stage stage = Stage::WRITE_NEW_RALLY_MESSAGE;
};

#if HAL_LOGGER_FENCE_ENABLED
/**
 * @brief Writer for complete geofence polygon data during log startup
 * 
 * @details Implements staged emission of all configured geofence polygons to provide
 * 
 *          context for boundary enforcement and safety procedures. Geofence data
 *          defines the operational boundaries that trigger failsafe actions when
 *          breached, making it essential for understanding vehicle behavior during
 *          boundary violations.
 * 
 *          The writer operates in three stages:
 *          1. WRITE_NEW_FENCE_MESSAGE - Emits geofence system metadata and configuration
 *          2. WRITE_FENCE_ITEMS - Iteratively writes each fence vertex and boundary definition
 *          3. DONE - Geofence logging complete
 * 
 *          Fence vertices are written one per process() call to maintain time budgets
 *          while ensuring complete boundary definition documentation in logs.
 * 
 * @note Geofence data is critical for understanding boundary violation failsafes
 * @warning Accurate fence logging is essential for post-incident analysis
 * @note Only compiled when HAL_LOGGER_FENCE_ENABLED is defined
 * 
 * Source: libraries/AP_Logger/LoggerMessageWriter.h
 */
class LoggerMessageWriter_Write_Polyfence : public LoggerMessageWriter {
public:

    /**
     * @brief Reset geofence writer to initial state
     * 
     * @details Initializes the stage machine to WRITE_NEW_FENCE_MESSAGE and
     *          prepares for complete geofence polygon logging sequence.
     *          Resets fence item counter to begin from index 0.
     */
    void reset() override;

    /**
     * @brief Process one stage of geofence data logging
     * 
     * @details Executes the current stage of geofence emission:
     *          - Writes fence system header message during first stage
     *          - Writes individual fence vertices and boundaries during second stage
     *          - Advances through fence items one per call to respect time budgets
     * 
     * @note Automatically advances _fence_number_to_send and updates stage
     * @note Sets _finished when all fence items have been written
     */
    void process() override;

private:
    /**
     * @brief Enumeration of geofence logging stages
     * 
     * @details Defines the sequential process for logging complete geofence
     *          configuration while maintaining time budget constraints through
     *          staged execution.
     */
    enum class Stage {
        WRITE_NEW_FENCE_MESSAGE = 0,    ///< Write geofence system header and metadata
        WRITE_FENCE_ITEMS,              ///< Write individual fence vertices and boundaries sequentially
        DONE                            ///< Geofence logging sequence complete
    };

    /** @brief Index of the next fence item to write (0 to fence.total_fence_points()) */
    uint16_t _fence_number_to_send;
    
    /** @brief Current stage in the geofence logging sequence */
    Stage stage;
};
#endif // HAL_LOGGER_FENCE_ENABLED

/**
 * @brief Master coordinator for complete DataFlash log startup message sequence
 * 
 * @details Implements the comprehensive startup logging sequence that writes all
 *          essential system information, configuration data, and structural metadata
 *          required for proper log file interpretation and analysis. This is the
 *          most complex writer in the system, coordinating multiple sub-writers
 *          while maintaining strict time budget constraints.
 * 
 *          The complete startup sequence includes:
 *          1. FORMATS - Log message structure definitions (FMT messages)
 *          2. UNITS - Physical unit definitions for scaled parameters
 *          3. MULTIPLIERS - Scaling factor definitions for compressed data
 *          4. FORMAT_UNITS - Unit assignments for each message field
 *          5. PARMS - All system parameters with current values
 *          6. VEHICLE_MESSAGES - Vehicle-specific startup information
 *          7. RUNNING_SUBWRITERS - System info, mission, rally, and fence data
 *          8. DONE - Startup sequence complete, ready for flight data
 * 
 *          Each stage executes in time-budgeted chunks across multiple scheduler
 *          cycles to prevent interference with critical flight control loops.
 *          The entire sequence may take several seconds to complete for complex
 *          configurations with hundreds of parameters and waypoints.
 * 
 * @note This writer must complete before flight data logging begins
 * @warning Startup sequence interruption results in unusable log files
 * @warning Time budget violations can compromise flight control loop timing
 * 
 * Source: libraries/AP_Logger/LoggerMessageWriter.h
 */
class LoggerMessageWriter_DFLogStart : public LoggerMessageWriter {
public:
    /**
     * @brief Construct the master startup writer with all sub-writers
     * 
     * @details Initializes all conditional sub-writers based on enabled features.
     *          Sub-writers are constructed inline to avoid dynamic allocation
     *          and ensure deterministic memory usage.
     */
    LoggerMessageWriter_DFLogStart() :
        _writesysinfo()
#if AP_MISSION_ENABLED
        , _writeentiremission()
#endif
#if HAL_RALLY_ENABLED
        , _writeallrallypoints()
#endif
#if HAL_LOGGER_FENCE_ENABLED
        , _writeallpolyfence()
#endif
        {
        }

    /**
     * @brief Configure logger backend for master writer and all sub-writers
     * 
     * @param[in] backend Pointer to the active AP_Logger_Backend instance
     * 
     * @details Propagates backend configuration to all sub-writers to ensure
     *          consistent output destination. This is the single point where
     *          all writers are configured for coordinated operation.
     * 
     * @note Backend must remain valid for the lifetime of all writers
     * @note Marked final to prevent override in derived classes
     */
    void set_logger_backend(class AP_Logger_Backend *backend) override final {
        LoggerMessageWriter::set_logger_backend(backend);
        _writesysinfo.set_logger_backend(backend);
#if AP_MISSION_ENABLED
        _writeentiremission.set_logger_backend(backend);
#endif
#if HAL_RALLY_ENABLED
        _writeallrallypoints.set_logger_backend(backend);
#endif
#if HAL_LOGGER_FENCE_ENABLED
        _writeallpolyfence.set_logger_backend(backend);
#endif
    }

    /**
     * @brief Check time budget with DataFlash-specific timing constraints
     * 
     * @return true if time budget exhausted for current scheduler cycle
     * @return false if more processing time is available
     * 
     * @details Implements stricter time budgeting for DataFlash operations
     *          which may have different timing characteristics than other
     *          logger backends (SD card, MAVLink, etc.).
     * 
     * @note Used internally during startup sequence execution
     */
    bool out_of_time_for_writing_messages_df() const;

    /**
     * @brief Reset master writer and all sub-writers to initial state
     * 
     * @details Initializes the complete startup sequence state machine and
     *          resets all sub-writers for a new logging session. This prepares
     *          the system for writing a complete, properly structured log file.
     */
    void reset() override;

    /**
     * @brief Execute one time-budgeted iteration of the startup sequence
     * 
     * @details Processes the current stage of the master startup sequence,
     *          which may involve format definition, parameter logging, or
     *          coordinating sub-writer execution. Each call respects time
     *          budgets to maintain real-time system performance.
     * 
     * @note May delegate to sub-writers during RUNNING_SUBWRITERS stage
     * @warning Must complete all stages before flight data logging begins
     */
    void process() override;

    /**
     * @brief Check if format definition stage has completed
     * 
     * @return true if all FMT, UNIT, MULT, and FMTU messages have been written
     * @return false if format definition is still in progress
     * 
     * @note Used to determine when message structure definitions are available for parsing
     */
    bool fmt_done() const { return _fmt_done; }

    /**
     * @brief Check if parameter logging stage has completed
     * 
     * @return true if all system parameters have been written to the log
     * @return false if parameter logging is still in progress
     * 
     * @note Used to determine when complete system configuration is available in log
     */
    bool params_done() const { return _params_done; }

    // Dynamic sub-writer control functions for runtime log updates
    // Will only work if the main writer is in DONE state

#if AP_MISSION_ENABLED
    /**
     * @brief Trigger mission data re-logging during flight
     * 
     * @return true if mission writer was successfully reset and activated
     * @return false if main writer is not in DONE state
     * 
     * @details Allows mission data to be re-logged when waypoints are updated
     *          during flight operations. Only functions when the main startup
     *          sequence is complete.
     * 
     * @note Useful for mission uploads or modifications during flight
     * @warning Only call when main writer is in DONE state
     */
    bool writeentiremission();
#endif

#if HAL_RALLY_ENABLED
    /**
     * @brief Trigger rally point data re-logging during flight
     * 
     * @return true if rally point writer was successfully reset and activated
     * @return false if main writer is not in DONE state
     * 
     * @details Allows rally point data to be re-logged when points are updated
     *          during flight operations. Only functions when the main startup
     *          sequence is complete.
     * 
     * @note Useful for rally point updates or emergency landing site changes
     * @warning Only call when main writer is in DONE state
     */
    bool writeallrallypoints();
#endif

#if HAL_LOGGER_FENCE_ENABLED
    /**
     * @brief Trigger geofence data re-logging during flight
     * 
     * @return true if geofence writer was successfully reset and activated
     * @return false if main writer is not in DONE state
     * 
     * @details Allows geofence data to be re-logged when boundaries are updated
     *          during flight operations. Only functions when the main startup
     *          sequence is complete.
     * 
     * @note Useful for dynamic geofence updates or boundary modifications
     * @warning Only call when main writer is in DONE state
     */
    bool writeallfence();
#endif

private:

    /**
     * @brief Check if processing time limit has been exceeded for current cycle
     * 
     * @param[in] start_us Microsecond timestamp when processing began
     * @return true if time limit exceeded, should yield control
     * @return false if more processing time is available
     * 
     * @details Implements centralized time budget enforcement across all stages
     *          of the startup sequence. Prevents any single operation from
     *          consuming excessive scheduler time that could interfere with
     *          critical flight control loops.
     * 
     * @note Typical time limit is 100-200 microseconds per scheduler cycle
     * @warning Used by all process() implementations to maintain real-time guarantees
     */
    static bool check_process_limit(uint32_t start_us);

    /**
     * @brief Master state machine stages for complete startup logging sequence
     * 
     * @details Defines the precise order of startup message emission to ensure
     *          log files contain all necessary structural and configuration data
     *          before flight data begins. The sequence is designed for optimal
     *          parsing and analysis by ground station software.
     * 
     * @note RUNNING_SUBWRITERS must be the last operational stage to allow
     *       dynamic sub-writer restarts during flight
     */
    enum class Stage {
        FORMATS = 0,        ///< Write FMT messages defining all log message structures
        UNITS,              ///< Write UNIT messages defining physical units (m/s, degrees, etc.)
        MULTIPLIERS,        ///< Write MULT messages defining scaling factors for compressed data
        FORMAT_UNITS,       ///< Write FMTU messages linking message fields to physical units
        PARMS,              ///< Write PARM messages with all system parameters and current values
        VEHICLE_MESSAGES,   ///< Write vehicle-specific startup messages via callback
        RUNNING_SUBWRITERS, ///< Execute coordinated sub-writers for system/mission/rally/fence data
        DONE,               ///< Startup sequence complete, ready for flight data logging
    };

    /** @brief Flag indicating format definition stages (FMT/UNIT/MULT/FMTU) are complete */
    bool _fmt_done;
    
    /** @brief Flag indicating parameter logging stage (PARM) is complete */
    bool _params_done;

    /** @brief Current stage in the master startup sequence state machine */
    Stage stage;

    /** @brief Index of next log message format to emit during FORMATS stage (0 to num_msg_types) */
    uint16_t next_format_to_send;

    /** @brief Index of next physical unit definition to emit during UNITS stage */
    uint8_t _next_unit_to_send;
    
    /** @brief Index of next format-unit association to emit during FORMAT_UNITS stage */
    uint8_t _next_format_unit_to_send;
    
    /** @brief Index of next data scaling multiplier to emit during MULTIPLIERS stage */
    uint8_t _next_multiplier_to_send;

    // Parameter iteration state for PARMS stage
    /** @brief AP_Param system token for iterating through all system parameters */
    AP_Param::ParamToken token;
    
    /** @brief Pointer to current parameter being processed during PARMS stage */
    AP_Param *ap;
    
    /** @brief Default value of current parameter for logging with PARM message */
    float param_default;
    
    /** @brief Data type of current parameter (AP_PARAM_FLOAT, AP_PARAM_INT32, etc.) */
    enum ap_var_type type;

    // Sub-writer instances for coordinated startup data emission
    /** @brief System information writer for firmware version, capabilities, and configuration */
    LoggerMessageWriter_WriteSysInfo _writesysinfo;
    
#if AP_MISSION_ENABLED
    /** @brief Mission waypoint writer for complete autonomous flight plan */
    LoggerMessageWriter_WriteEntireMission _writeentiremission;
#endif

#if HAL_RALLY_ENABLED
    /** @brief Rally point writer for alternative landing locations */
    LoggerMessageWriter_WriteAllRallyPoints _writeallrallypoints;
#endif

#if HAL_LOGGER_FENCE_ENABLED
    /** @brief Geofence writer for operational boundary definitions */
    LoggerMessageWriter_Write_Polyfence _writeallpolyfence;
#endif
};
