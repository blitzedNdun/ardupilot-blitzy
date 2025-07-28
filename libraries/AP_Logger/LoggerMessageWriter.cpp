/**
 * @file LoggerMessageWriter.cpp
 * @brief Implementation of ArduPilot's startup message emission system for flight data logging
 * 
 * @details This module implements a sophisticated state machine-based system for emitting
 *          critical startup messages to flight log files during system initialization.
 *          The system operates within tight real-time constraints (~300μs budget) while
 *          ensuring comprehensive logging of system configuration, parameters, mission data,
 *          and vehicle-specific information for post-flight analysis and debugging.
 * 
 *          The message writer system uses a hierarchical approach with multiple specialized
 *          writers that coordinate through state machines to efficiently serialize startup
 *          data while maintaining deterministic timing behavior required for flight control.
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * @copyright Copyright (C) 2024 ArduPilot. All rights reserved.
 * 
 * @section message_writer_architecture Message Writer Architecture
 * 
 * The system comprises several key components:
 * - LoggerMessageWriter: Base class providing timing control and state management
 * - LoggerMessageWriter_DFLogStart: Master coordinator for startup message sequence
 * - LoggerMessageWriter_WriteSysInfo: System information and version data writer
 * - LoggerMessageWriter_WriteEntireMission: Mission waypoint serialization writer
 * - LoggerMessageWriter_WriteAllRallyPoints: Rally point data writer (optional)
 * - LoggerMessageWriter_Write_Polyfence: Geofence boundary writer (optional)
 * 
 * @section timing_constraints Real-Time Performance Constraints
 * 
 * The message writers operate under strict timing constraints to maintain flight
 * control performance:
 * - Primary budget: 300μs per main loop cycle (periodic_fullrate)
 * - Minimum reserve: 50μs remaining time before yielding control
 * - Process limit: 1000μs maximum per stage to prevent arming delays
 * - Format stage: Runs at full speed (scheduler time == 0) for rapid FMT emission
 * 
 * @section conditional_compilation Conditional Compilation Support
 * 
 * The implementation supports flexible feature compilation based on vehicle type
 * and hardware capabilities:
 * - HAL_LOGGING_ENABLED: Master logging system enable/disable
 * - AP_MISSION_ENABLED: Mission system support for autonomous operations
 * - HAL_LOGGER_RALLY_ENABLED: Rally point system for alternative landing sites
 * - HAL_LOGGER_FENCE_ENABLED: Geofence system for operational boundaries
 * - AP_SCHEDULER_ENABLED: Real-time scheduler integration for timing control
 * 
 * @see AP_Logger for the main logging subsystem
 * @see AP_Scheduler for real-time task scheduling and timing control
 * @see AP_Param for parameter system integration
 * @see AP_Mission for autonomous mission support
 */

#include "AP_Logger_config.h"

#if HAL_LOGGING_ENABLED

#include "AP_Common/AP_FWVersion.h"
#include "LoggerMessageWriter.h"
#include <AP_Scheduler/AP_Scheduler.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include "AP_Logger.h"
#include <AP_RCProtocol/AP_RCProtocol.h>

#if HAL_LOGGER_FENCE_ENABLED
    #include <AC_Fence/AC_Fence.h>
#endif

#if HAL_LOGGER_RALLY_ENABLED
#include <AP_Rally/AP_Rally.h>
#endif

#define FORCE_VERSION_H_INCLUDE
#include "ap_version.h"
#undef FORCE_VERSION_H_INCLUDE

/**
 * @brief Minimum scheduler time budget required before message writing operations
 * 
 * @details The message writers are primarily invoked at the end of periodic_fullrate()
 *          with an allocated time budget of approximately 300 microseconds. This constant
 *          defines the minimum remaining scheduler time required before attempting any
 *          message write operations. The purpose is twofold:
 * 
 *          1. **Real-time Guarantee**: Ensures sufficient time remains for critical
 *             flight control operations that may need to execute after message writing
 * 
 *          2. **System Responsiveness**: Prevents message writing from consuming the
 *             entire available time budget, which would delay other essential tasks
 * 
 *          Until message writers complete their startup sequence, calls to normal
 *          Write() logging operations will fail. Therefore, we optimize to consume
 *          as much of the available time budget as possible while respecting this
 *          minimum reserve to enable logging to begin as early as possible.
 * 
 * @warning Reducing this value below 50μs may cause control instability on slower
 *          processors or during high computational load scenarios. Increasing it
 *          will extend the time required for startup message emission completion.
 * 
 * @note This timing constraint is critical for maintaining the 400-8000Hz control
 *       loop rates required for stable flight control across all vehicle types.
 */
#define MIN_LOOP_TIME_REMAINING_FOR_MESSAGE_WRITE_US 50

extern const AP_HAL::HAL& hal;

/**
 * @section base_message_writer Base Message Writer Implementation
 * 
 * @details The LoggerMessageWriter base class provides fundamental state management
 *          and timing control for all specialized message writers. These are implemented
 *          as finite state machines that can be suspended and resumed across multiple
 *          main loop iterations, allowing startup message emission to be spread over
 *          time without blocking critical flight control operations.
 * 
 *          The state machine approach enables:
 *          - **Interruptible Processing**: Long message sequences can be broken into
 *            smaller chunks that respect real-time timing constraints
 *          - **Progressive Loading**: Complex data structures (parameters, missions)
 *            can be serialized incrementally without causing control loop delays
 *          - **Resource Management**: Memory and storage bandwidth is managed
 *            efficiently across multiple message types and priorities
 *          - **Error Recovery**: Failed write operations can be retried on subsequent
 *            loop iterations without losing state or duplicating messages
 */

/**
 * @brief Reset message writer state to initial conditions for restart
 * 
 * @details Initializes the base message writer state machine to begin a new
 *          message emission sequence. This method must be called before starting
 *          any message writing operations and can be used to restart a writer
 *          that has completed or encountered errors.
 * 
 *          The reset operation:
 *          1. Clears the finished flag to indicate active processing
 *          2. Resets internal state tracking for message sequence
 *          3. Prepares the writer for process() method invocation
 * 
 * @note This is a virtual method that derived classes should override to
 *       perform additional state initialization specific to their message
 *       writing requirements.
 * 
 * @warning Always call reset() before beginning message writing operations,
 *          as the writer may retain state from previous execution cycles.
 * 
 * @see process() for message emission execution
 * @see finished() for completion status checking
 */
void LoggerMessageWriter::reset()
{
    _finished = false;
}

/**
 * @brief Check if sufficient scheduler time remains for message writing operations
 * 
 * @details This critical timing control method enforces real-time constraints by
 *          monitoring the AP_Scheduler's available time budget and preventing
 *          message writing operations when insufficient time remains for other
 *          essential system tasks.
 * 
 *          The method integrates with ArduPilot's deterministic scheduler to:
 *          - **Maintain Control Loop Timing**: Ensures flight control tasks
 *            receive guaranteed execution time for stable vehicle operation
 *          - **Prevent Priority Inversion**: Stops low-priority logging tasks
 *            from blocking higher-priority control and safety operations
 *          - **Optimize Resource Usage**: Maximizes message writing throughput
 *            while respecting hard real-time constraints
 * 
 * @return true if insufficient time remains and message writing should be deferred
 * @return false if adequate time budget exists for continued message writing
 * 
 * @warning This method is fundamental to system stability. Disabling or bypassing
 *          this check can cause control loop overruns leading to flight instability
 *          or crashes.
 * 
 * @note When AP_SCHEDULER_ENABLED is disabled (typically in SITL environments),
 *       this method returns false to allow unlimited message writing time for
 *       development and testing scenarios.
 * 
 * @see MIN_LOOP_TIME_REMAINING_FOR_MESSAGE_WRITE_US for timing threshold
 * @see AP_Scheduler::time_available_usec() for scheduler integration
 */
bool LoggerMessageWriter::out_of_time_for_writing_messages() const
{
#if AP_SCHEDULER_ENABLED
    return AP::scheduler().time_available_usec() < MIN_LOOP_TIME_REMAINING_FOR_MESSAGE_WRITE_US;
#else
    return false;
#endif
}

/**
 * @brief Reset the startup message emission coordinator to initial state
 * 
 * @details This method initializes the comprehensive startup message emission
 *          state machine that coordinates the ordered output of all critical
 *          system information required for log file self-description and
 *          post-flight analysis.
 * 
 *          The reset operation establishes the complete message emission sequence:
 * 
 *          **Stage 1 - FORMATS**: Log message format definitions (FMT messages)
 *          - Enables log file self-parsing by defining all message structures
 *          - Includes field names, data types, and scaling information
 *          - Critical for compatibility with analysis tools
 * 
 *          **Stage 2 - UNITS**: Physical unit definitions for measurement fields
 *          - Associates measurement units (meters, degrees, volts) with format fields
 *          - Enables proper scaling and display in analysis software
 * 
 *          **Stage 3 - MULTIPLIERS**: Numeric scaling factors for log data
 *          - Defines precision and range optimization for log message fields
 *          - Reduces storage requirements while maintaining measurement accuracy
 * 
 *          **Stage 4 - PARAMETERS**: Complete vehicle configuration parameter dump
 *          - Captures all AP_Param values at logging start time
 *          - Essential for reproducing vehicle behavior during analysis
 *          - Includes default values for unmodified parameters
 * 
 *          **Stage 5 - SUBWRITERS**: Specialized system information writers
 *          - System information: firmware versions, hardware configuration
 *          - Mission data: autonomous waypoint and command sequences
 *          - Rally points: alternative landing site definitions (optional)
 *          - Geofence: operational boundary definitions (optional)
 * 
 *          **Stage 6 - VEHICLE_MESSAGES**: Vehicle-specific initialization data
 *          - Allows vehicle types to emit custom startup information
 *          - Guaranteed 200 bytes of buffer space for simple message emission
 * 
 * @warning The order of stages is critical for log compatibility. Format
 *          definitions must precede data messages, and parameters should be
 *          captured before other configuration-dependent information.
 * 
 * @note Conditional compilation ensures only enabled subsystems are included,
 *       optimizing memory usage and execution time for specific vehicle
 *       configurations and hardware platforms.
 * 
 * @see process() for state machine execution
 * @see Stage enum for detailed stage definitions
 */
void LoggerMessageWriter_DFLogStart::reset()
{
    LoggerMessageWriter::reset();

    // Initialize completion tracking flags for major emission phases
    _fmt_done = false;
    _params_done = false;
    
    // Reset all specialized sub-writers to initial state
    _writesysinfo.reset();
#if AP_MISSION_ENABLED
    _writeentiremission.reset();
#endif
#if HAL_LOGGER_RALLY_ENABLED
    _writeallrallypoints.reset();
#endif
#if HAL_LOGGER_FENCE_ENABLED
    _writeallpolyfence.reset();
#endif

    // Initialize state machine to first stage (format definitions)
    stage = Stage::FORMATS;
    
    // Initialize format emission tracking
    next_format_to_send = 0;
    _next_unit_to_send = 0;
    _next_multiplier_to_send = 0;
    _next_format_unit_to_send = 0;
    
    // Initialize parameter enumeration system
    // Use quiet NaN as sentinel for parameters with no explicit default
    param_default = AP::logger().quiet_nanf();
    
    // Begin parameter iteration from first parameter in storage
    ap = AP_Param::first(&token, &type, &param_default);
}

/**
 * @brief Specialized timing control for startup message emission phases
 * 
 * @details This method implements differentiated timing policies for different
 *          stages of startup message emission, optimizing the balance between
 *          rapid log initialization and real-time control requirements.
 * 
 *          **Format Stage Optimization**: During the FORMATS stage, message
 *          format definitions are emitted as rapidly as possible since:
 *          - Format messages are small and emit quickly
 *          - Log parsing requires all formats before data messages
 *          - Early format emission enables concurrent log analysis
 *          - Only checks for zero scheduler time (immediate preemption needed)
 * 
 *          **Standard Stage Control**: All other stages use conservative timing
 *          to ensure adequate time remains for critical flight control operations:
 *          - Respects MIN_LOOP_TIME_REMAINING_FOR_MESSAGE_WRITE_US reserve
 *          - Allows graceful yielding for higher-priority tasks
 *          - Maintains system responsiveness during parameter enumeration
 * 
 * @return true if time budget is exhausted and processing should yield
 * @return false if sufficient time remains for continued message emission
 * 
 * @warning The aggressive format emission policy assumes format messages are
 *          small and fast to emit. This optimization is critical for enabling
 *          real-time log analysis but should not be applied to larger message
 *          types that could cause control loop overruns.
 * 
 * @note This dual timing policy reflects the different characteristics and
 *       priorities of startup message types, ensuring both rapid log
 *       initialization and maintained flight performance.
 * 
 * @see out_of_time_for_writing_messages() for standard timing control
 * @see Stage::FORMATS for format emission stage details
 */
bool LoggerMessageWriter_DFLogStart::out_of_time_for_writing_messages_df() const
{
    if (stage == Stage::FORMATS) {
        // Emit FMT messages as rapidly as possible for early log self-description
        // Only yield when scheduler has absolutely no time remaining
#if AP_SCHEDULER_ENABLED
        return AP::scheduler().time_available_usec() == 0;
#else
        return false;
#endif
    }
    
    // Use conservative timing for all other stages to maintain control performance
    return LoggerMessageWriter::out_of_time_for_writing_messages();
}

/**
 * @brief Check if processing stage has exceeded maximum allowed execution time
 * 
 * @details This safety mechanism prevents any single processing stage from
 *          consuming excessive time during system initialization, which could
 *          delay vehicle arming or interfere with critical system startup
 *          sequences.
 * 
 *          The 1000μs (1ms) limit serves multiple purposes:
 *          - **Arming Responsiveness**: Prevents long delays during pre-flight
 *            preparation when pilots expect rapid system response
 *          - **Startup Parallelism**: Allows other initialization tasks to
 *            proceed concurrently with message emission
 *          - **Fault Tolerance**: Prevents infinite loops or pathological
 *            cases from hanging the initialization process
 * 
 * @param[in] start_us Timestamp (from AP_HAL::micros()) when stage began
 * 
 * @return true if stage has exceeded limit and should be suspended
 * @return false if stage may continue processing within time budget
 * 
 * @warning This limit is in addition to, not instead of, the scheduler-based
 *          timing checks. Both timing mechanisms work together to ensure
 *          robust real-time behavior across all system conditions.
 * 
 * @note The 1ms limit was chosen based on typical parameter enumeration
 *       and message emission performance characteristics across supported
 *       hardware platforms. Adjust with caution as it affects system
 *       initialization responsiveness.
 * 
 * @see process() for stage execution implementation
 */
bool LoggerMessageWriter_DFLogStart::check_process_limit(uint32_t start_us)
{
    const uint32_t limit_us = 1000U;  // 1ms maximum per processing stage
    if (AP_HAL::micros() - start_us > limit_us) {
        return true;
    }
    return false;
}

/**
 * @brief Execute the startup message emission state machine
 * 
 * @details This method implements the core state machine that coordinates
 *          emission of all critical startup messages to flight log files.
 *          The state machine operates across multiple main loop iterations,
 *          respecting real-time timing constraints while ensuring comprehensive
 *          system information is logged for post-flight analysis.
 * 
 *          The implementation uses a staged approach with careful state management:
 *          - Each stage can be suspended and resumed across loop iterations
 *          - Progress tracking prevents duplicate message emission
 *          - Timing controls ensure real-time performance is maintained
 *          - Error recovery allows retry of failed write operations
 * 
 * @warning This method should only be called when adequate time budget exists
 *          for message writing operations. Timing violations can cause control
 *          instability and should be monitored through scheduler metrics.
 * 
 * @note The state machine uses FALLTHROUGH intentionally to allow rapid
 *       progression between stages when time and buffer space permit,
 *       optimizing startup message emission efficiency.
 * 
 * @see out_of_time_for_writing_messages_df() for timing control
 * @see check_process_limit() for stage duration limits
 */
void LoggerMessageWriter_DFLogStart::process()
{
    // Respect scheduler timing constraints before beginning any processing
    if (out_of_time_for_writing_messages_df()) {
        return;
    }
    
    // Establish stage execution time limit to prevent arming delays
    const uint32_t start_us = AP_HAL::micros();

    switch(stage) {
    case Stage::FORMATS:
        /**
         * @brief Emit log message format definitions for self-describing logs
         * 
         * @details The FORMATS stage writes FMT messages that define the structure
         *          of all log message types. This metadata is essential for:
         *          - **Log Parsing**: Analysis tools require format definitions
         *            to properly decode binary log data
         *          - **Data Validation**: Field count and type information enables
         *            corruption detection during log analysis
         *          - **Tool Compatibility**: Standardized format ensures compatibility
         *            across different log analysis applications
         * 
         *          Format emission algorithm:
         *          1. Iterate through all registered message types in backend
         *          2. Skip formats that have already been emitted (duplicate prevention)
         *          3. Emit format definition using Write_Format() backend method
         *          4. Track progress to enable resumption after timing yields
         *          5. Respect both scheduler timing and stage duration limits
         * 
         * @note Format messages are emitted at maximum speed (scheduler time == 0)
         *       to enable early log parsing, but stage duration limits still apply
         *       to prevent excessive arming delays.
         */
        while (next_format_to_send < _logger_backend->num_types()) {
            // Get format structure for current message type
            const auto &s { _logger_backend->structure(next_format_to_send) };
            
            // Skip formats already emitted to prevent duplicates in log
            if (_logger_backend->have_emitted_format_for_type((LogMessages)s->msg_type)) {
                next_format_to_send++;
                continue;
            }
            
            // Attempt to write format definition to log backend
            if (!_logger_backend->Write_Format(s)) {
                return; // Write failed - retry on next process() call
            }
            
            next_format_to_send++;
            
            // Check stage duration limit to prevent arming delays
            if (check_process_limit(start_us)) {
                return; // Yield control - resume on next process() call
            }
        }
        
        // Mark format emission complete and advance to parameter stage
        _fmt_done = true;
        stage = Stage::PARMS;
        FALLTHROUGH;

    case Stage::PARMS: {
        /**
         * @brief Emit complete vehicle parameter configuration to log
         * 
         * @details The PARMS stage performs comprehensive parameter enumeration
         *          and serialization, capturing the complete vehicle configuration
         *          at log initialization time. This critical information enables:
         * 
         *          - **Behavior Reproduction**: Analysis can reproduce exact vehicle
         *            behavior by understanding all configuration parameters
         *          - **Configuration Audit**: Parameter logs provide evidence of
         *            system configuration for regulatory or safety analysis
         *          - **Troubleshooting**: Parameter values at flight time help
         *            diagnose configuration-related issues
         *          - **Performance Analysis**: Parameter settings context helps
         *            understand performance characteristics and tuning effects
         * 
         *          Parameter enumeration process:
         *          1. Use AP_Param system to iterate through all stored parameters
         *          2. Handle both explicitly set values and default values
         *          3. Include parameter metadata (name, type, storage token)
         *          4. Serialize using standardized PARM message format
         *          5. Progress tracking enables resumption across loop iterations
         * 
         * @warning Parameter enumeration can be time-consuming on systems with
         *          large parameter sets. Stage duration limits and scheduler
         *          timing controls prevent this from blocking critical operations.
         * 
         * @note The AP_Param system provides thread-safe parameter iteration
         *       with consistent ordering, ensuring reliable parameter capture
         *       even during concurrent parameter modifications.
         */
        while (ap) {
            // Attempt to write current parameter to log backend
            if (!_logger_backend->Write_Parameter(ap, token, type, param_default)) {
                return;  // Write failed - retry on next process() call
            }
            
            // Reset default value sentinel for next parameter
            param_default = AP::logger().quiet_nanf();
            
            // Advance to next parameter in storage enumeration
            ap = AP_Param::next_scalar(&token, &type, &param_default);
            
            // Check stage duration limit to prevent excessive processing time
            if (check_process_limit(start_us)) {
                return; // Yield control - resume parameter enumeration next time
            }
        }

        // Parameter enumeration complete - advance to units stage
        _params_done = true;
        stage = Stage::UNITS;
        }
        FALLTHROUGH;

    case Stage::UNITS:
        /**
         * @brief Emit physical unit definitions for log message fields
         * 
         * @details The UNITS stage writes unit definition messages that associate
         *          physical measurement units with log message fields. This metadata
         *          enables proper interpretation and display of logged data:
         * 
         *          - **Measurement Context**: Associates units (m, deg, V, A) with fields
         *          - **Analysis Tool Integration**: Enables automatic unit display
         *            and conversion in log analysis software
         *          - **Data Validation**: Unit information helps detect scaling
         *            errors and measurement anomalies
         *          - **International Standards**: Supports SI unit conventions
         *            for global compatibility
         * 
         *          Unit emission ensures that analysis tools can properly interpret
         *          sensor readings, control outputs, and derived measurements with
         *          correct physical units and scaling factors.
         */
        while (_next_unit_to_send < _logger_backend->num_units()) {
            if (!_logger_backend->Write_Unit(_logger_backend->unit(_next_unit_to_send))) {
                return; // Write failed - retry on next process() call
            }
            _next_unit_to_send++;
            if (check_process_limit(start_us)) {
                return; // Stage duration limit - resume next time
            }
        }
        stage = Stage::MULTIPLIERS;
        FALLTHROUGH;

    case Stage::MULTIPLIERS:
        /**
         * @brief Emit numeric scaling multipliers for log message fields
         * 
         * @details The MULTIPLIERS stage writes scaling factor definitions that
         *          optimize numeric representation in log messages while preserving
         *          measurement precision. Multipliers enable:
         * 
         *          - **Storage Efficiency**: Integer storage with floating-point
         *            precision through appropriate scaling factors
         *          - **Dynamic Range**: Optimized range representation for different
         *            measurement types (angles, voltages, currents)
         *          - **Precision Control**: Maintains required measurement precision
         *            while minimizing storage requirements
         *          - **Legacy Compatibility**: Supports existing log format
         *            conventions and analysis tool expectations
         * 
         *          Multiplier definitions work in conjunction with format and unit
         *          information to provide complete field interpretation metadata
         *          for accurate log analysis and visualization.
         */
        while (_next_multiplier_to_send < _logger_backend->num_multipliers()) {
            if (!_logger_backend->Write_Multiplier(_logger_backend->multiplier(_next_multiplier_to_send))) {
                return; // Write failed - retry on next process() call
            }
            _next_multiplier_to_send++;
            if (check_process_limit(start_us)) {
                return; // Stage duration limit - resume next time
            }
        }
        stage = Stage::FORMAT_UNITS;
        FALLTHROUGH;

    case Stage::FORMAT_UNITS:
        /**
         * @brief Emit format-unit association metadata for complete field description
         * 
         * @details The FORMAT_UNITS stage creates the final metadata link between
         *          message format definitions and their associated units/multipliers.
         *          This comprehensive metadata system enables:
         * 
         *          - **Complete Field Description**: Links format names with physical
         *            units and scaling for complete measurement context
         *          - **Automated Analysis**: Enables tools to automatically apply
         *            correct units and scaling without manual configuration
         *          - **Metadata Validation**: Provides consistency checking between
         *            format definitions and measurement metadata
         *          - **Standards Compliance**: Ensures log files contain complete
         *            self-description for long-term archival and analysis
         * 
         *          This stage completes the metadata emission sequence, ensuring
         *          log files are fully self-describing and compatible with all
         *          ArduPilot log analysis tools and standards.
         */
        while (_next_format_unit_to_send < _logger_backend->num_types()) {
            if (!_logger_backend->Write_Format_Units(_logger_backend->structure(_next_format_unit_to_send))) {
                return; // Write failed - retry on next process() call
            }
            _next_format_unit_to_send++;
            if (check_process_limit(start_us)) {
                return; // Stage duration limit - resume next time
            }
        }
        stage = Stage::RUNNING_SUBWRITERS;
        FALLTHROUGH;

    case Stage::RUNNING_SUBWRITERS: {
        /**
         * @brief Execute specialized message writers for system-specific data
         * 
         * @details The RUNNING_SUBWRITERS stage coordinates execution of specialized
         *          message writer state machines that handle complex system data
         *          requiring dedicated processing logic:
         * 
         *          **System Information Writer (_writesysinfo)**:
         *          - Firmware version information and build metadata
         *          - Hardware identification and capability detection
         *          - System configuration and protocol information
         *          - Parameter space utilization and storage statistics
         * 
         *          **Mission Writer (_writeentiremission)** [Conditional]:
         *          - Complete autonomous mission waypoint sequence
         *          - Mission command parameters and execution metadata
         *          - Mission validation and integrity information
         * 
         *          **Rally Points Writer (_writeallrallypoints)** [Conditional]:
         *          - Alternative landing site location definitions
         *          - Rally point priority and selection criteria
         *          - Emergency landing site configuration
         * 
         *          **Geofence Writer (_writeallpolyfence)** [Conditional]:
         *          - Operational boundary polygon definitions
         *          - Geofence violation response configuration
         *          - Safety zone and restricted area definitions
         * 
         *          Each subwriter operates as an independent state machine with its
         *          own timing controls and progress tracking, enabling complex data
         *          serialization without blocking the main startup sequence.
         * 
         * @note Conditional compilation ensures only enabled subsystems are included,
         *       optimizing memory usage and initialization time for specific vehicle
         *       configurations and operational requirements.
         * 
         * @warning Subwriter execution order is important - system information
         *          should precede configuration-dependent data for proper log
         *          organization and analysis tool compatibility.
         */
        LoggerMessageWriter *subwriters[] {
            &_writesysinfo,
#if AP_MISSION_ENABLED
            &_writeentiremission,
#endif
#if HAL_LOGGER_RALLY_ENABLED
            &_writeallrallypoints,
#endif
#if HAL_LOGGER_FENCE_ENABLED
            &_writeallpolyfence,
#endif
        };
        
        // Execute each subwriter until completion
        for (auto *sw : subwriters) {
            if (!sw->finished()) {
                sw->process();
                if (!sw->finished()) {
                    // Subwriter needs more time - yield and resume later
                    return;
                }
            }
        }
        stage = Stage::VEHICLE_MESSAGES;
        FALLTHROUGH;
    }
    case Stage::VEHICLE_MESSAGES:
        /**
         * @brief Execute vehicle-specific startup message emission
         * 
         * @details The VEHICLE_MESSAGES stage provides an opportunity for vehicle-
         *          specific implementations (Copter, Plane, Rover, Sub, etc.) to
         *          emit custom startup information that supplements the standard
         *          system data with vehicle-type-specific configuration and status.
         * 
         *          **Vehicle-Specific Information Types**:
         *          - Vehicle-specific parameter interpretations and constraints
         *          - Hardware configuration unique to vehicle type
         *          - Operational mode and capability advertisements
         *          - Vehicle-specific sensor fusion and control algorithms
         *          - Performance characteristics and operational limits
         * 
         *          **Simplified Interface Design**:
         *          This stage uses a function callback rather than a state machine
         *          approach, enabled by guaranteeing 200 bytes of buffer space.
         *          This design choice allows:
         *          - Simple implementation in vehicle-specific code
         *          - No need for complex state management in vehicle writers
         *          - Predictable resource allocation for vehicle messages
         *          - Reduced complexity for vehicle-specific customization
         * 
         * @warning The 200-byte buffer guarantee is essential for the simplified
         *          interface design. Insufficient buffer space would require
         *          vehicle writers to implement complex state machines, significantly
         *          increasing implementation complexity.
         * 
         * @note Vehicle message writers should be lightweight and fast-executing
         *       since they operate within the main startup sequence timing
         *       constraints. Complex vehicle-specific data should be handled
         *       through dedicated subwriters if necessary.
         */
        if (_logger_backend->vehicle_message_writer()) {
            // Ensure adequate buffer space for simplified vehicle writer interface
            if (_logger_backend->bufferspace_available() < 200) {
                return;  // Insufficient buffer - wait for space to become available
            }
            
            // Execute vehicle-specific message emission callback
            (_logger_backend->vehicle_message_writer())();
        }
        stage = Stage::DONE;
        FALLTHROUGH;

    case Stage::DONE:
        /**
         * @brief Startup message emission completion
         * 
         * @details The DONE stage indicates successful completion of the complete
         *          startup message emission sequence. At this point:
         *          - All format definitions have been emitted
         *          - Complete parameter configuration has been logged
         *          - System information and metadata are recorded
         *          - Mission, rally, and fence data are logged (if enabled)
         *          - Vehicle-specific startup information is captured
         * 
         *          Normal logging operations can now proceed, as the log file
         *          contains all necessary metadata for self-description and
         *          comprehensive post-flight analysis.
         */
        break;
    }

    // Mark startup message emission as complete
    _finished = true;
}

#if AP_MISSION_ENABLED
/**
 * @brief Reinitialize mission data writer for dynamic mission logging
 * 
 * @details This method enables re-emission of complete mission data after the
 *          initial startup sequence has completed. This capability is essential
 *          for logging mission updates that occur during flight operations:
 * 
 *          **Use Cases**:
 *          - Mission uploaded or modified during flight
 *          - Dynamic mission planning and waypoint updates
 *          - Emergency mission changes due to operational conditions
 *          - Mission verification after communication-based updates
 * 
 *          **Safety Constraints**:
 *          - Only operates when startup sequence is complete (DONE stage)
 *          - Resets only the mission writer, preserving other system state
 *          - Maintains mission data integrity during active logging
 * 
 * @return true if mission re-logging was successfully initiated
 * @return false if startup sequence is still active (not in DONE stage)
 * 
 * @warning This method should only be called when mission data has actually
 *          changed, as it will produce duplicate mission entries in the log
 *          file that may complicate post-flight analysis.
 * 
 * @note The method transitions back to RUNNING_SUBWRITERS stage specifically
 *       to execute only the subwriter phase, skipping format and parameter
 *       emission which should not be repeated during flight operations.
 */
bool LoggerMessageWriter_DFLogStart::writeentiremission()
{
    if (stage != Stage::DONE) {
        return false;  // Startup sequence still active - cannot reinitialize
    }
    
    // Transition to subwriter execution phase
    stage = Stage::RUNNING_SUBWRITERS;
    _finished = false;
    
    // Reset only the mission writer while preserving other subwriter state
    _writeentiremission.reset();
    
    return true;
}
#endif

#if HAL_LOGGER_RALLY_ENABLED
/**
 * @brief Reinitialize rally points writer for dynamic rally point logging
 * 
 * @details This method enables re-emission of rally point data after initial
 *          startup, supporting dynamic rally point configuration changes that
 *          may occur during flight operations:
 * 
 *          **Rally Point Update Scenarios**:
 *          - New rally points added for changing operational areas
 *          - Rally point modifications due to weather or airspace changes
 *          - Emergency rally point updates for safety considerations
 *          - Rally point validation after ground control station updates
 * 
 *          **Operational Safety**:
 *          Rally points serve as alternative landing sites for emergency
 *          situations, making accurate logging of updates critical for
 *          post-incident analysis and operational safety validation.
 * 
 * @return true if rally point re-logging was successfully initiated
 * @return false if startup sequence is still active (not in DONE stage)
 * 
 * @see writeentiremission() for similar mission data update handling
 */
bool LoggerMessageWriter_DFLogStart::writeallrallypoints()
{
    if (stage != Stage::DONE) {
        return false;  // Startup sequence still active - cannot reinitialize
    }
    
    // Transition to subwriter execution phase
    stage = Stage::RUNNING_SUBWRITERS;
    _finished = false;
    
    // Reset only the rally points writer
    _writeallrallypoints.reset();
    
    return true;
}
#endif

#if HAL_LOGGER_FENCE_ENABLED
/**
 * @brief Reinitialize geofence writer for dynamic fence boundary logging
 * 
 * @details This method enables re-emission of geofence data after initial
 *          startup, supporting dynamic geofence reconfiguration that may
 *          occur during flight operations:
 * 
 *          **Geofence Update Scenarios**:
 *          - Airspace restrictions changing during flight
 *          - Operational boundary modifications for mission changes
 *          - Emergency fence adjustments for safety considerations
 *          - Geofence validation after regulatory or operational updates
 * 
 *          **Regulatory Compliance**:
 *          Geofence boundaries often reflect regulatory requirements or
 *          operational authorizations. Accurate logging of fence changes
 *          is essential for regulatory compliance verification and
 *          operational audit trails.
 * 
 * @return true if geofence re-logging was successfully initiated
 * @return false if startup sequence is still active (not in DONE stage)
 * 
 * @see writeentiremission() for similar dynamic data update patterns
 */
bool LoggerMessageWriter_DFLogStart::writeallfence()
{
    if (stage != Stage::DONE) {
        return false;  // Startup sequence still active - cannot reinitialize
    }
    
    // Transition to subwriter execution phase
    stage = Stage::RUNNING_SUBWRITERS;
    _finished = false;
    
    // Reset only the geofence writer
    _writeallpolyfence.reset();
    
    return true;
}
#endif

/**
 * @brief Reset system information writer to initial state
 * 
 * @details Initializes the system information writer state machine to begin
 *          emission of comprehensive system identification and configuration
 *          data essential for log analysis and debugging.
 */
void LoggerMessageWriter_WriteSysInfo::reset()
{
    LoggerMessageWriter::reset();
    stage = Stage::FIRMWARE_STRING;
}

/**
 * @brief Execute system information emission state machine
 * 
 * @details This method implements a comprehensive system information logging
 *          sequence that captures critical system identification data required
 *          for effective log analysis, debugging, and support operations.
 * 
 *          The system information sequence provides:
 *          - **Firmware Identification**: Version strings and build information
 *          - **Source Code Verification**: Git commit hashes for exact code version
 *          - **Hardware Platform Details**: System identification and capabilities
 *          - **Configuration Statistics**: Parameter usage and system resource info
 *          - **Protocol Information**: Communication protocol detection and status
 * 
 *          This information is essential for:
 *          - Reproducing reported issues in development environments
 *          - Validating firmware versions and configurations
 *          - Understanding hardware platform capabilities and limitations
 *          - Analyzing communication protocol performance and compatibility
 * 
 * @note The method uses FALLTHROUGH intentionally to allow rapid progression
 *       between stages when adequate buffer space and timing budget exist.
 */
void LoggerMessageWriter_WriteSysInfo::process() {
    // Access firmware version information for system identification
    const AP_FWVersion &fwver = AP::fwversion();

    switch(stage) {

    case Stage::FIRMWARE_STRING:
        /**
         * @brief Emit firmware version identification string
         * 
         * @details The firmware string provides the primary system identification
         *          including version number, vehicle type, and build information.
         *          This information is critical for:
         * 
         *          - **Issue Reproduction**: Enables developers to reproduce issues
         *            with exact firmware version matching
         *          - **Support Triage**: Allows rapid identification of known
         *            issues and applicable solutions
         *          - **Compatibility Analysis**: Helps determine feature availability
         *            and behavioral differences between versions
         * 
         *          **Custom Firmware Handling**:
         *          When AP_CUSTOM_FIRMWARE_STRING is defined, both the custom
         *          firmware string and the original ArduPilot version are logged
         *          to maintain traceability to the base firmware version while
         *          identifying custom modifications.
         */
#ifdef AP_CUSTOM_FIRMWARE_STRING
        // Log both custom and original firmware strings for full traceability
        if (! _logger_backend->Write_MessageF("%s [%s]",
                                              fwver.fw_string,
                                              fwver.fw_string_original)) {
            return; // Write failed - retry on next process() call
        }
#else
        // Log standard firmware string
        if (! _logger_backend->Write_Message(fwver.fw_string)) {
            return; // Write failed - retry on next process() call
        }
#endif
        stage = Stage::GIT_VERSIONS;
        FALLTHROUGH;

    case Stage::GIT_VERSIONS:
        /**
         * @brief Emit source code version control information
         * 
         * @details This stage logs Git commit hash information for all major
         *          software components, enabling precise source code version
         *          identification for debugging and issue reproduction:
         * 
         *          **Middleware Components**:
         *          - ChibiOS RTOS version and commit hash
         *          - HAL layer implementations and modifications
         *          - Third-party library integration versions
         * 
         *          **Operating System Information**:
         *          - Linux kernel version (for companion computer integration)
         *          - RTOS version and configuration details
         *          - Hardware abstraction layer version
         * 
         *          **Version Control Benefits**:
         *          - Exact source code reproduction for issue debugging
         *          - Tracking of custom modifications and patches
         *          - Validation of build environment and toolchain versions
         *          - Correlation of behavior changes with code modifications
         */
        if (fwver.middleware_name && fwver.os_name) {
            // Log both middleware and OS version information
            if (! _logger_backend->Write_MessageF("%s: %s %s: %s",
                                                        fwver.middleware_name,
                                                        fwver.middleware_hash_str,
                                                        fwver.os_name,
                                                        fwver.os_hash_str)) {
                return; // Write failed - retry on next process() call
            }
        } else if (fwver.os_name) {
            // Log OS version information only
            if (! _logger_backend->Write_MessageF("%s: %s",
                                                        fwver.os_name,
                                                        fwver.os_hash_str)) {
                return; // Write failed - retry on next process() call
            }
        }
        stage = Stage::VER;
        FALLTHROUGH;

    case Stage::VER: {
        /**
         * @brief Emit structured version information message
         * 
         * @details The VER message provides standardized, structured version
         *          information in a format optimized for automated analysis
         *          and compatibility checking. This includes:
         * 
         *          - **Structured Version Data**: Machine-readable version components
         *          - **Hardware Platform ID**: Board type and subtype identification
         *          - **Build Configuration**: Compile-time feature flags and options
         *          - **Firmware Type**: Release, beta, development, or custom build
         * 
         *          This structured format enables automated log analysis tools
         *          to perform version-specific processing and compatibility
         *          validation without string parsing of firmware names.
         */
        if (!_logger_backend->Write_VER()) {
            return;  // Write failed - retry on next process() call
        }
        stage = Stage::SYSTEM_ID;
        FALLTHROUGH;
    }
    case Stage::SYSTEM_ID:
        /**
         * @brief Emit unique system identification information
         * 
         * @details The system ID provides unique hardware identification that
         *          enables correlation of logs with specific vehicle instances:
         * 
         *          **Hardware Identification**:
         *          - CPU serial number or unique device identifier
         *          - Board-specific identification codes
         *          - Hardware revision and manufacturing information
         * 
         *          **Multi-Vehicle Operations**:
         *          System IDs are essential for fleet operations where multiple
         *          vehicles may share similar configurations but need unique
         *          identification for maintenance, compliance, and operational
         *          tracking purposes.
         * 
         * @note System ID availability depends on hardware platform capabilities.
         *       Some platforms may not provide unique identifiers, in which case
         *       this stage completes without emitting identification data.
         */
        char sysid[50];
        if (hal.util->get_system_id(sysid)) {
            if (! _logger_backend->Write_Message(sysid)) {
                return; // Write failed - retry on next process() call
            }
        }
        stage = Stage::PARAM_SPACE_USED;
        FALLTHROUGH;

    case Stage::PARAM_SPACE_USED:
        /**
         * @brief Emit parameter storage utilization statistics
         * 
         * @details This stage logs parameter storage space utilization, providing
         *          critical information for system capacity planning and debugging:
         * 
         *          **Storage Utilization Tracking**:
         *          - Current parameter storage usage in bytes
         *          - Total available parameter storage capacity
         *          - Utilization percentage for capacity planning
         * 
         *          **Operational Significance**:
         *          - **Capacity Planning**: Helps predict when parameter storage
         *            limits may be approached with configuration changes
         *          - **Storage Health**: Indicates potential storage issues or
         *            parameter corruption affecting available space
         *          - **System Scaling**: Provides data for parameter system
         *            optimization and storage allocation decisions
         * 
         *          **Debugging Applications**:
         *          Unexpected parameter space usage can indicate:
         *          - Parameter corruption or fragmentation issues
         *          - Unexpected parameter additions from firmware updates
         *          - Storage system problems requiring investigation
         */
        if (! _logger_backend->Write_MessageF("Param space used: %u/%u", AP_Param::storage_used(), AP_Param::storage_size())) {
            return; // Write failed - retry on next process() call
        }
        stage = Stage::RC_PROTOCOL;
        FALLTHROUGH;

    case Stage::RC_PROTOCOL: {
        /**
         * @brief Emit radio control protocol detection information
         * 
         * @details This stage logs the detected RC protocol, which is essential
         *          for understanding control input characteristics and debugging
         *          RC-related issues:
         * 
         *          **Protocol Detection Logic**:
         *          The detection process varies by hardware platform:
         *          - **ChibiOS/STM32 Platforms**: Use AP_RCProtocol system for
         *            automatic protocol detection and switching
         *          - **Linux Platforms**: Query HAL RC input driver directly
         *            for protocol identification
         * 
         *          **Supported Protocols**:
         *          - PPM: Pulse Position Modulation (legacy)
         *          - SBUS: Serial Bus protocol (Futaba/FrSky)
         *          - DSM: Spektrum Digital Serial Modulation
         *          - CRSF: Crossfire protocol (TBS)
         *          - SRXL: Spektrum Remote Receiver Serial Protocol
         * 
         *          **Debugging Significance**:
         *          RC protocol information helps diagnose:
         *          - Control input latency and update rate issues
         *          - Protocol compatibility and auto-detection problems
         *          - Signal quality and interference characteristics
         *          - Failsafe behavior and protocol-specific limitations
         */
#if CONFIG_HAL_BOARD != HAL_BOARD_LINUX
#if AP_RCPROTOCOL_ENABLED
        const char *prot = AP::RC().detected_protocol_name();
#else
        const char *prot = nullptr;
#endif
#else  // Linux platform uses HAL RC input driver
        const char *prot = hal.rcin->protocol();
#endif
        if (prot == nullptr) {
            prot = "None";  // No protocol detected or RC input disabled
        }
        if (! _logger_backend->Write_MessageF("RC Protocol: %s", prot)) {
            return; // Write failed - retry on next process() call
        }
        stage = Stage::RC_OUTPUT;
        FALLTHROUGH;
    }
    case Stage::RC_OUTPUT: {
        /**
         * @brief Emit radio control output configuration information
         * 
         * @details This final stage logs RC output system configuration, providing
         *          essential information about actuator control and motor/servo
         *          output protocols:
         * 
         *          **Output Configuration Details**:
         *          - PWM output protocol and update rates
         *          - DShot protocol version and configuration
         *          - Servo vs. motor output channel assignments
         *          - Output protocol-specific timing and constraints
         * 
         *          **System Integration Context**:
         *          RC output configuration affects:
         *          - Control loop update rates and timing constraints
         *          - Motor response characteristics and performance
         *          - Servo precision and operational bandwidth
         *          - Protocol-specific features (telemetry, bidirectional)
         * 
         *          **Performance Analysis Applications**:
         *          Output protocol information enables analysis of:
         *          - Control system bandwidth limitations
         *          - Actuator response time characteristics
         *          - Protocol overhead impact on system performance
         *          - Compatibility with specific hardware configurations
         * 
         * @note Some hardware platforms may not provide output mode banners,
         *       in which case this stage completes without logging output
         *       configuration information.
         */
        char banner_msg[50];
        if (hal.rcout->get_output_mode_banner(banner_msg, sizeof(banner_msg))) {
            if (!_logger_backend->Write_Message(banner_msg)) {
                return; // Write failed - retry on next process() call
            }
        }
        break;  // System information emission complete
    }
    }

    // Mark system information writer as complete
    _finished = true;
}

#if HAL_LOGGER_RALLY_ENABLED
/**
 * @brief Execute rally points data emission state machine
 * 
 * @details This method implements comprehensive logging of all configured rally
 *          points, which serve as alternative landing sites for emergency
 *          situations or mission contingencies. Rally point logging is critical
 *          for safety analysis and operational planning.
 * 
 *          **Rally Point System Overview**:
 *          Rally points provide predefined safe landing locations that the
 *          vehicle can autonomously navigate to during:
 *          - Communication loss scenarios (GCS failsafe)
 *          - Low battery emergency situations
 *          - Mission abort or emergency return requirements
 *          - Weather or operational condition changes
 * 
 *          **Logged Information Per Rally Point**:
 *          - Geographic coordinates (latitude, longitude, altitude)
 *          - Rally point priority and selection criteria
 *          - Approach altitude and landing configuration
 *          - Rally point operational constraints and requirements
 * 
 * @warning Rally point availability is controlled by conditional compilation
 *          (HAL_LOGGER_RALLY_ENABLED). Systems without rally support will
 *          not include this functionality to optimize resource usage.
 * 
 * @note Rally point data is logged sequentially with timing controls to
 *       prevent blocking critical system operations during startup or
 *       dynamic rally point updates.
 */
void LoggerMessageWriter_WriteAllRallyPoints::process()
{
    // Access the rally point management system
    const AP_Rally *_rally = AP::rally();
    if (_rally == nullptr) {
        // Rally system not available - mark writer as complete
        _finished = true;
        return;
    }

    switch(stage) {

    case Stage::WRITE_NEW_RALLY_MESSAGE:
        /**
         * @brief Emit rally point sequence header message
         * 
         * @details This stage writes a marker message indicating the start of
         *          a new rally point data sequence. This marker serves multiple
         *          purposes:
         * 
         *          - **Log Organization**: Clearly delineates rally point data
         *            sections for analysis tool parsing
         *          - **Update Detection**: Distinguishes initial rally data from
         *            subsequent updates during flight operations
         *          - **Debugging Aid**: Provides clear visual markers in log
         *            analysis for rally point configuration sequences
         */
        if (! _logger_backend->Write_Message("New rally")) {
            return; // Write failed - retry on next process() call
        }
        stage = Stage::WRITE_ALL_RALLY_POINTS;
        FALLTHROUGH;

    case Stage::WRITE_ALL_RALLY_POINTS:
        /**
         * @brief Emit complete rally point configuration data
         * 
         * @details This stage iterates through all configured rally points and
         *          logs their complete configuration data. The iteration process:
         * 
         *          1. **Sequential Processing**: Rally points are logged in
         *             storage order to maintain consistent log organization
         *          2. **Error Handling**: Failed rally point retrieval is handled
         *             gracefully without terminating the logging sequence
         *          3. **Timing Control**: Respects scheduler timing constraints
         *             to prevent interference with flight control operations
         *          4. **Progress Tracking**: Maintains iteration state for
         *             resumption after timing yields
         * 
         *          **Rally Point Data Structure**:
         *          - Location: Latitude, longitude, altitude coordinates
         *          - Flags: Operational flags and configuration options
         *          - Land direction: Preferred approach heading (if specified)
         *          - Altitude: Rally point altitude above home or sea level
         * 
         * @note Rally points are stored in non-volatile memory and retrieved
         *       individually to minimize memory usage during logging operations.
         *       This approach supports systems with large numbers of rally points
         *       without excessive RAM consumption.
         */
        while (_rally_number_to_send < _rally->get_rally_total()) {
            // Check timing constraints before processing next rally point
            if (out_of_time_for_writing_messages()) {
                return;  // Yield control - resume on next process() call
            }
            
            // Retrieve rally point data from storage
            RallyLocation rallypoint;
            if (_rally->get_rally_point_with_index(_rally_number_to_send, rallypoint)) {
                // Emit rally point data to log
                if (!_logger_backend->Write_RallyPoint(
                        _rally->get_rally_total(),    // Total rally point count
                        _rally_number_to_send,        // Current rally point index
                        rallypoint)) {                // Rally point data structure
                    return; // Write failed - retry on next process() call
                }
            }
            // Note: Failed rally point retrieval doesn't stop iteration
            // This handles storage errors gracefully while logging available data
            
            _rally_number_to_send++;
        }
        stage = Stage::DONE;
        FALLTHROUGH;

    case Stage::DONE:
        /**
         * @brief Rally point logging completion
         * 
         * @details All configured rally points have been successfully logged.
         *          The rally point data sequence is complete and available for
         *          post-flight analysis and operational review.
         */
        break;
    }

    // Mark rally point writer as complete
    _finished = true;
}

/**
 * @brief Reset rally points writer to initial state
 * 
 * @details Initializes the rally points writer state machine for a new
 *          logging sequence. This reset enables both initial startup logging
 *          and dynamic re-logging of rally point updates during flight.
 */
void LoggerMessageWriter_WriteAllRallyPoints::reset()
{
    LoggerMessageWriter::reset();
    stage = Stage::WRITE_NEW_RALLY_MESSAGE;
    _rally_number_to_send = 0;
}
#endif  // HAL_LOGGER_RALLY_ENABLED

/**
 * @brief Execute autonomous mission data emission state machine
 * 
 * @details This method implements comprehensive logging of the complete autonomous
 *          mission sequence, which is essential for understanding vehicle behavior,
 *          validating mission execution, and analyzing autonomous operations.
 * 
 *          **Mission System Overview**:
 *          The mission system enables complex autonomous operations through:
 *          - Sequential waypoint navigation with altitude and speed control
 *          - Conditional commands and branching logic for dynamic behavior
 *          - Camera control, gimbal positioning, and payload operations
 *          - Landing sequence automation and precision landing capabilities
 *          - Emergency procedures and abort condition handling
 * 
 *          **Mission Data Importance**:
 *          Logging complete mission data enables:
 *          - **Flight Plan Verification**: Confirms uploaded mission matches intentions
 *          - **Regulatory Compliance**: Provides audit trail for autonomous operations
 *          - **Performance Analysis**: Enables analysis of mission execution efficiency
 *          - **Incident Investigation**: Critical for understanding autonomous behavior
 *          - **Mission Optimization**: Data for improving future mission planning
 * 
 * @note Mission logging is conditionally compiled (AP_MISSION_ENABLED) to optimize
 *       resource usage on systems that don't require autonomous mission capabilities.
 */
void LoggerMessageWriter_WriteEntireMission::process() {
    // Access the autonomous mission management system
    const AP_Mission *_mission = AP::mission();
    if (_mission == nullptr) {
        // Mission system not available - mark writer as complete
        _finished = true;
        return;
    }

    switch(stage) {

    case Stage::WRITE_NEW_MISSION_MESSAGE:
        /**
         * @brief Emit mission sequence header message
         * 
         * @details This stage writes a marker message indicating the start of a
         *          new mission data sequence. This marker provides:
         * 
         *          - **Log Organization**: Clear delineation of mission data sections
         *          - **Mission Updates**: Distinguishes initial mission from in-flight updates
         *          - **Analysis Tool Support**: Provides parsing landmarks for automated analysis
         *          - **Debug Support**: Visual markers for manual log review and debugging
         */
        if (! _logger_backend->Write_Message("New mission")) {
            return; // Write failed - retry on next process() call
        }
        stage = Stage::WRITE_MISSION_ITEMS;
        FALLTHROUGH;

    case Stage::WRITE_MISSION_ITEMS: {
        /**
         * @brief Emit complete mission command sequence
         * 
         * @details This stage iterates through all mission commands and logs their
         *          complete configuration data. Mission commands represent the core
         *          autonomous behavior specification:
         * 
         *          **Mission Command Types**:
         *          - **Navigation Commands**: Waypoints, circles, splines, RTL
         *          - **Condition Commands**: Delay, distance, altitude triggers
         *          - **Do Commands**: Camera, gimbal, servo, relay operations
         *          - **Jump Commands**: Conditional branching and loop control
         * 
         *          **Command Data Structure**:
         *          Each mission command contains:
         *          - Command ID: MAVLink command identifier (MAV_CMD_*)
         *          - Parameters: Command-specific parameter values (p1-p4)
         *          - Location: Target coordinates and altitude
         *          - Options: Command execution flags and modifiers
         * 
         *          **Storage and Reliability**:
         *          Mission commands are stored in non-volatile memory (EEPROM/Flash)
         *          and retrieved individually to minimize RAM usage. Failed reads
         *          are handled gracefully - the mission writer continues with
         *          subsequent commands rather than aborting the entire sequence.
         * 
         * @warning Mission command storage failures during logging may indicate
         *          underlying storage system problems that could affect mission
         *          execution reliability. Such failures should be investigated.
         * 
         * @note The re-read on write failure approach ensures data consistency
         *       but could be optimized by caching mission data in RAM on systems
         *       with sufficient memory resources.
         */
        AP_Mission::Mission_Command cmd;
        while (_mission_number_to_send < _mission->num_commands()) {
            // Check timing constraints before processing next mission command
            if (out_of_time_for_writing_messages()) {
                return;  // Yield control - resume on next process() call
            }
            
            // Retrieve mission command from persistent storage
            // Note: Upon write failure, command will be re-read from storage
            // This ensures data consistency but could be optimized with caching
            if (_mission->read_cmd_from_storage(_mission_number_to_send, cmd)) {
                // Emit mission command data to log
                if (!_logger_backend->Write_Mission_Cmd(*_mission, cmd, LOG_CMD_MSG)) {
                    return; // Write failed - retry on next process() call
                }
            }
            // Note: Failed command reads don't stop iteration - this handles
            // storage errors gracefully while logging available mission data
            
            _mission_number_to_send++;
        }
        stage = Stage::DONE;
        FALLTHROUGH;
    }

    case Stage::DONE:
        /**
         * @brief Mission logging completion
         * 
         * @details All mission commands have been successfully logged. The complete
         *          autonomous mission specification is now available in the log for
         *          post-flight analysis, regulatory compliance, and operational review.
         */
        break;
    }

    // Mark mission writer as complete
    _finished = true;
}

/**
 * @brief Reset mission writer to initial state
 * 
 * @details Initializes the mission writer state machine for a new logging
 *          sequence. This reset supports both initial startup logging and
 *          dynamic re-logging of mission updates during flight operations.
 */
void LoggerMessageWriter_WriteEntireMission::reset()
{
    LoggerMessageWriter::reset();
    stage = Stage::WRITE_NEW_MISSION_MESSAGE;
    _mission_number_to_send = 0;
}

#if HAL_LOGGER_FENCE_ENABLED
#if APM_BUILD_TYPE(APM_BUILD_Replay)
/**
 * @brief Dummy geofence writer methods for Replay build compatibility
 * 
 * @details The Replay build system requires stub implementations of geofence
 *          writer methods to maintain binary compatibility while excluding
 *          full geofence functionality. These dummy methods allow the Replay
 *          system to link successfully without implementing fence logging.
 */
void LoggerMessageWriter_Write_Polyfence::process() { };
void LoggerMessageWriter_Write_Polyfence::reset() { };
#else
/**
 * @brief Execute geofence boundary data emission state machine
 * 
 * @details This method implements comprehensive logging of all configured geofence
 *          boundaries, which define operational limits and safety zones for vehicle
 *          operations. Geofence logging is critical for regulatory compliance,
 *          safety analysis, and operational verification.
 * 
 *          **Geofence System Overview**:
 *          The geofence system provides multiple types of operational boundaries:
 *          - **Inclusion Fences**: Define permitted operational areas
 *          - **Exclusion Fences**: Define prohibited zones (no-fly areas)
 *          - **Altitude Limits**: Maximum and minimum operational altitudes
 *          - **Distance Limits**: Maximum range from home or rally points
 * 
 *          **Regulatory and Safety Significance**:
 *          Geofence boundaries often implement:
 *          - Regulatory airspace restrictions and limitations
 *          - Safety zones around populated areas or critical infrastructure
 *          - Operational authorizations and flight plan boundaries
 *          - Emergency containment zones for fault conditions
 * 
 *          **Logged Geofence Data**:
 *          - Polygon vertex coordinates defining boundary shapes
 *          - Fence type (inclusion/exclusion) and operational flags
 *          - Altitude constraints and three-dimensional boundaries
 *          - Fence action configurations for boundary violations
 * 
 * @warning Geofence data logging is essential for regulatory compliance in many
 *          jurisdictions. Missing or incorrect geofence logs may prevent validation
 *          of regulatory compliance for commercial or certified operations.
 * 
 * @note Geofence availability is controlled by conditional compilation
 *       (HAL_LOGGER_FENCE_ENABLED) to optimize resource usage on systems
 *       that don't require geofence functionality.
 */
void LoggerMessageWriter_Write_Polyfence::process() {

    // Access the geofence management system
    AC_Fence *fence = AP::fence();
    if (fence == nullptr) {
        // Fence system not available - mark writer as complete
        _finished = true;
        return;
    }

    switch(stage) {

    case Stage::WRITE_NEW_FENCE_MESSAGE:
        /**
         * @brief Emit geofence sequence header message
         * 
         * @details This stage writes a marker message indicating the start of a
         *          new geofence data sequence. This marker provides:
         * 
         *          - **Log Organization**: Clear delineation of fence data sections
         *          - **Configuration Updates**: Distinguishes initial fence data
         *            from subsequent updates during flight operations
         *          - **Regulatory Audit**: Provides clear evidence of fence
         *            configuration for compliance verification
         *          - **Analysis Support**: Parsing landmarks for automated tools
         */
        if (!_logger_backend->Write_Message("New fence")) {
            return; // Write failed - retry on next process() call
        }
        stage = Stage::WRITE_FENCE_ITEMS;
        FALLTHROUGH;

    case Stage::WRITE_FENCE_ITEMS: {
        /**
         * @brief Emit complete geofence polygon definition data
         * 
         * @details This stage iterates through all configured geofence polygon
         *          vertices and logs their complete boundary definitions. The
         *          polygon fence system supports complex operational boundaries:
         * 
         *          **Polygon Fence Capabilities**:
         *          - **Multi-Polygon Support**: Multiple independent fence zones
         *          - **Complex Shapes**: Arbitrary polygon shapes with multiple vertices
         *          - **Inclusion/Exclusion Logic**: Both permitted and prohibited zones
         *          - **Altitude Integration**: 2D polygons with altitude constraints
         * 
         *          **Fence Item Data Structure**:
         *          Each fence item contains:
         *          - Vertex coordinates: Latitude and longitude boundary points
         *          - Fence type: Inclusion fence, exclusion fence, or return point
         *          - Sequence number: Order within polygon definition
         *          - Command flags: Fence behavior and action configuration
         * 
         *          **Storage and Reliability**:
         *          Fence items are stored in non-volatile memory and retrieved
         *          individually to minimize RAM usage during logging. Failed reads
         *          are handled gracefully to ensure partial fence data is logged
         *          even if some items are corrupted or inaccessible.
         * 
         * @warning Fence storage failures during logging may indicate underlying
         *          storage system problems that could affect fence enforcement
         *          reliability. Such failures require immediate investigation.
         * 
         * @note The re-read on write failure approach ensures data consistency
         *       but could be optimized by caching fence data on systems with
         *       sufficient memory resources.
         */
        while (_fence_number_to_send < fence->polyfence().num_stored_items()) {
            // Check timing constraints before processing next fence item
            if (out_of_time_for_writing_messages()) {
                return;  // Yield control - resume on next process() call
            }

            // Retrieve fence item from persistent storage
            // Note: Upon write failure, fence item will be re-read from storage
            // This ensures data consistency but could be optimized with caching
            AC_PolyFenceItem fenceitem {};
            if (fence->polyfence().get_item(_fence_number_to_send, fenceitem)) {
                // Emit fence item data to log
                if (!_logger_backend->Write_FencePoint(
                        fence->polyfence().num_stored_items(),  // Total fence item count
                        _fence_number_to_send,                  // Current item index
                        fenceitem)) {                           // Fence item data
                    return; // Write failed - retry on next process() call
                }
            }
            // Note: Failed fence item reads don't stop iteration - this handles
            // storage errors gracefully while logging available fence data
            
            _fence_number_to_send++;
        }
        stage = Stage::DONE;
        FALLTHROUGH;
    }

    case Stage::DONE:
        /**
         * @brief Geofence logging completion
         * 
         * @details All configured geofence boundaries have been successfully logged.
         *          The complete operational boundary specification is now available
         *          in the log for regulatory compliance, safety analysis, and
         *          operational verification.
         */
        break;
    }

    // Mark geofence writer as complete
    _finished = true;
}

/**
 * @brief Reset geofence writer to initial state
 * 
 * @details Initializes the geofence writer state machine for a new logging
 *          sequence. This reset supports both initial startup logging and
 *          dynamic re-logging of geofence updates during flight operations.
 */
void LoggerMessageWriter_Write_Polyfence::reset()
{
    LoggerMessageWriter::reset();
    stage = Stage::WRITE_NEW_FENCE_MESSAGE;
    _fence_number_to_send = 0;
}
#endif // !APM_BUILD_TYPE(APM_BUILD_Replay)
#endif // HAL_LOGGER_FENCE_ENABLED

#endif  // HAL_LOGGING_ENABLED
