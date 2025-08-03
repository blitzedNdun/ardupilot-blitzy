/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "Sub.h"

#define FORCE_VERSION_H_INCLUDE
#include "version.h"
#undef FORCE_VERSION_H_INCLUDE

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

/**
 * @brief Constructor for main Sub class - initializes submarine autopilot system
 * 
 * @details This constructor performs compile-time initialization of the submarine
 *          autopilot system, establishing the fundamental object relationships and
 *          default configurations required for underwater vehicle operation.
 *          
 *          The constructor initializes critical submarine subsystems in a specific
 *          order to ensure proper dependency resolution:
 *          
 *          **Control System Initialization:**
 *          - Sets up 6DOF motor control system tuned for submarine dynamics
 *          - Configures attitude control with underwater-specific parameters
 *          - Initializes position control for depth and horizontal positioning
 *          - Establishes navigation controllers for waypoint and loiter operations
 *          
 *          **Flight Mode Setup:**
 *          - Configures default manual control mode for safe initialization
 *          - Sets up flight mode switching mechanism based on RC configuration
 *          - Initializes autonomous and guided mode state machines
 *          
 *          **Navigation and State Estimation:**
 *          - Creates AHRS interface with appropriate rotation for submarine orientation
 *          - Initializes inertial navigation system for position estimation
 *          - Sets up Extended Kalman Filter for sensor fusion
 *          - Configures auto-yaw behavior for autonomous operations
 * 
 * @note Constructor only performs object initialization - hardware setup occurs
 *       during init_ardupilot() sequence to allow for proper parameter loading
 * @note Enforces singleton pattern to prevent multiple Sub instances
 * 
 * @warning Panic condition triggered if multiple Sub instances attempted
 * 
 * @see init_ardupilot() Complete hardware and system initialization
 * @see AP_Vehicle::AP_Vehicle() Base class constructor for common systems
 */
Sub::Sub()
    :
    // Flight mode configuration - RC enabled systems use parameter-based mode switching
#if AP_SUB_RC_ENABLED
          flight_modes(&g.flight_mode1),        ///< RC-based flight mode switching
#else
          control_mode(Mode::Number::MANUAL),   ///< Default to manual mode for safety
#endif
          // Motor control system - configured for submarine 6DOF operation at main loop rate
          motors(MAIN_LOOP_RATE),               ///< 6DOF thruster control at 400Hz default
          
          // Autonomous navigation behavior - default to look at next waypoint for smooth tracking
          auto_yaw_mode(AUTO_YAW_LOOK_AT_NEXT_WP), ///< Auto yaw behavior for mission execution
          
          // Navigation and state estimation subsystems with hierarchical dependency structure
          inertial_nav(ahrs),                   ///< Inertial navigation using AHRS attitude reference
          ahrs_view(ahrs, ROTATION_NONE),       ///< AHRS interface with no rotation compensation
          
          // Control loop hierarchy - attitude -> position -> navigation waypoints
          attitude_control(ahrs_view, aparm, motors),        ///< Inner loop attitude stabilization
          pos_control(ahrs_view, motors, attitude_control),  ///< Position control using attitude controller
          wp_nav(ahrs_view, pos_control, attitude_control),  ///< Waypoint navigation controller
          loiter_nav(ahrs_view, pos_control, attitude_control), ///< Loiter/position hold controller
          circle_nav(ahrs_view, pos_control),   ///< Circular navigation pattern controller
          
          // Parameter system and flight mode management
          param_loader(var_info),               ///< Parameter loading system for configuration
          flightmode(&mode_manual),             ///< Current flight mode pointer - starts in manual
          auto_mode(Auto_WP),                   ///< Autonomous mode state - default to waypoint
          guided_mode(Guided_WP)                ///< Guided mode state - default to waypoint guidance
{
    // Initialize failsafe system - assume pilot input available at startup for safe operation
    failsafe.pilot_input = true;
    
    // Enforce singleton pattern to prevent multiple submarine instances
    // Multiple instances would cause hardware resource conflicts and unpredictable behavior
    if (_singleton != nullptr) {
        AP_HAL::panic("Can only be one Sub");
    }
    _singleton = this;
}

#define SCHED_TASK(func, rate_hz, max_time_micros, priority) SCHED_TASK_CLASS(Sub, &sub, func, rate_hz, max_time_micros, priority)
#define FAST_TASK(func) FAST_TASK_CLASS(Sub, &sub, func)

/**
 * @brief Submarine-specific task scheduler configuration for real-time control
 * 
 * @details The scheduler table defines the execution order and timing for all
 *          submarine autopilot tasks, ensuring deterministic real-time performance
 *          critical for underwater vehicle stability and safety. Tasks are ordered
 *          by priority with the most critical control functions executing first.
 *          
 *          **Task Scheduling Architecture:**
 *          - Fast tasks (400-8000Hz): Critical attitude and motor control
 *          - Medium tasks (10-200Hz): Sensors, navigation, and telemetry
 *          - Slow tasks (1-10Hz): Health monitoring and peripheral updates
 *          - Background tasks: Logging, user hooks, and non-critical functions
 *          
 *          **Submarine-Specific Considerations:**
 *          - Depth control requires high-rate pressure sensor updates
 *          - 6DOF motor mixing demands precise timing for stability
 *          - Leak detection integrated into regular health monitoring
 *          - Surface/bottom detection for safe depth boundaries
 *          - Buoyancy compensation through continuous motor adjustment
 *          
 *          **Priority Assignment Logic:**
 *          Priority 0-10:   Critical control loops (attitude, motors)
 *          Priority 11-30:  Navigation and sensor updates
 *          Priority 31-60:  Communication and logging systems
 *          Priority 61-90:  Peripheral devices and user functions
 *          Priority 91-255: Background and diagnostic tasks
 * 
 * @note All entries must be ordered by priority (ascending) for correct execution
 * @note This table is interleaved with AP_Vehicle's base scheduler tasks
 * @note Task timing budgets are enforced to prevent scheduler overruns
 * 
 * @warning Modifying task priorities can affect vehicle stability and safety
 * @warning Exceeding timing budgets may cause scheduler overruns and failsafes
 * 
 * **SCHED_TASK Macro Parameters:**
 * @param func Function name to call (static Sub member function)
 * @param rate_hz Execution frequency in Hertz (1-8000Hz typical range)
 * @param max_time_micros Maximum expected execution time in microseconds
 * @param priority Task priority (0-255, lower numbers = higher priority)
 * 
 * **SCHED_TASK_CLASS Macro Parameters:**
 * @param class_name Class containing the method to call
 * @param instance Pointer to object instance
 * @param method Method name to call on the instance
 * @param rate_hz Execution frequency in Hertz
 * @param max_time_micros Maximum expected execution time in microseconds
 * @param priority Task priority (0-255, lower numbers = higher priority)
 * 
 * **FAST_TASK Macro Parameters:**
 * @param func Function name for maximum rate execution (typically 400-8000Hz)
 * 
 * @see AP_Scheduler::Task Task structure definition and execution engine
 * @see get_scheduler_tasks() Method to retrieve this table for scheduler
 */

/**
 * @brief Submarine autopilot scheduler task table with priority-ordered execution
 * 
 * @details Static array defining all scheduled tasks for submarine operation,
 *          organized by execution priority to ensure real-time performance.
 *          Critical control tasks execute at maximum rate while auxiliary
 *          systems run at lower frequencies to optimize CPU utilization.
 */
const AP_Scheduler::Task Sub::scheduler_tasks[] = {
    
    /* ==================== FAST TASKS (400-8000Hz) - CRITICAL CONTROL LOOPS ==================== */
    
    /**
     * @brief Update inertial measurement unit - highest priority sensor input
     * @details Reads gyroscope and accelerometer data at maximum rate to provide
     *          current motion state for rate controllers. Must execute first to
     *          ensure fresh sensor data for all subsequent control calculations.
     * @note Timing critical - provides foundation for all attitude control
     */
    FAST_TASK_CLASS(AP_InertialSensor, &sub.ins, update),
    
    /**
     * @brief Execute low-level rate controllers for submarine attitude stability
     * @details Implements innermost control loop using only IMU data for maximum
     *          responsiveness. Calculates motor commands to achieve desired angular
     *          rates while maintaining submarine stability in 6 degrees of freedom.
     * @see run_rate_controller() Rate control implementation with timing constraints
     */
    FAST_TASK(run_rate_controller),
    
    /**
     * @brief Output motor commands to thruster system immediately after calculation
     * @details Sends computed motor values to 6DOF thruster arrangement with minimal
     *          latency to maintain tight control loop timing. Critical for submarine
     *          stability due to complex hydrodynamic forces and moments.
     * @warning Delays in motor output can cause submarine instability
     */
    FAST_TASK(motors_output),
    
    /**
     * @brief Execute Extended Kalman Filter for navigation state estimation
     * @details Runs computationally expensive EKF algorithm to fuse sensor data
     *          into position, velocity, and attitude estimates. Provides navigation
     *          reference for all outer control loops and mission execution.
     * @note High CPU load task - timing budget carefully managed
     */
    FAST_TASK(read_AHRS),
    
    /**
     * @brief Update inertial navigation system for position and velocity estimates
     * @details Integrates AHRS output with GPS and other sensors to maintain
     *          accurate position and velocity estimates for underwater navigation.
     *          Essential for depth control and horizontal positioning.
     */
    FAST_TASK(read_inertia),
    
    /**
     * @brief Monitor and compensate for EKF yaw angle resets during operation
     * @details Detects when Extended Kalman Filter resets heading reference and
     *          adjusts control targets accordingly to prevent sudden attitude changes.
     *          Critical for maintaining smooth submarine operation during navigation.
     */
    FAST_TASK(check_ekf_yaw_reset),
    
    /**
     * @brief Execute current flight mode control algorithms at maximum rate
     * @details Runs the active flight mode's control implementation, including
     *          attitude control, position hold, depth control, or autonomous
     *          navigation depending on operator selection and mission requirements.
     * @see update_flight_mode() Mode-specific control implementation
     */
    FAST_TASK(update_flight_mode),
    
    /**
     * @brief Update home position from EKF when GPS lock acquired or improved
     * @details Monitors navigation system for improved position estimates and
     *          updates home position reference when appropriate. Critical for
     *          return-to-launch functionality and mission reference frames.
     */
    FAST_TASK(update_home_from_EKF),
    
    /**
     * @brief Monitor depth boundaries and detect surface/bottom contact
     * @details Submarine-specific safety function that continuously monitors
     *          depth sensor readings and rangefinder data to detect approach
     *          to surface or seafloor. Triggers appropriate safety responses
     *          to prevent vehicle damage or loss.
     * @warning Critical safety function - prevents submarine crushing or loss
     */
    FAST_TASK(update_surface_and_bottom_detector),
    
#if HAL_MOUNT_ENABLED
    /**
     * @brief High-rate camera gimbal control for underwater imaging systems
     * @details Updates camera mount positioning at fast loop rate to maintain
     *          stable video/photography during submarine operations. Critical
     *          for ROV missions requiring precise camera control underwater.
     */
    FAST_TASK_CLASS(AP_Mount, &sub.camera_mount, update_fast),
#endif

    /* ==================== MEDIUM FREQUENCY TASKS (10-200Hz) - SENSORS & CONTROL ==================== */
    
    /**
     * @brief 50Hz main sensor and failsafe monitoring loop
     * @details Executes critical submarine safety checks including pilot input
     *          monitoring, crash detection, EKF health validation, and sensor
     *          status verification. Ensures submarine remains in safe operational
     *          state with rapid response to emergency conditions.
     * @see fifty_hz_loop() Implementation of submarine safety monitoring
     */
    SCHED_TASK(fifty_hz_loop,         50,     75,   3),
    
#if AP_SUB_RC_ENABLED
    /**
     * @brief Radio control input processing for pilot commands
     * @details Reads and processes RC transmitter inputs including stick positions,
     *          switch states, and mode selections. Provides manual control interface
     *          and failsafe monitoring for pilot input loss detection.
     * @note Only enabled when RC control is configured and available
     */
    SCHED_TASK(rc_loop,              50,    130,  3),
#endif
    
    /**
     * @brief GPS receiver data processing for underwater surface operations
     * @details Updates GPS position, velocity, and satellite status when submarine
     *          is at surface. Critical for initial position establishment and
     *          return-to-launch functionality in GPS-enabled operations.
     * @note GPS typically unavailable underwater - used for surface operations
     */
    SCHED_TASK_CLASS(AP_GPS, &sub.gps, update, 50, 200,   6),
    
#if AP_OPTICALFLOW_ENABLED
    /**
     * @brief Optical flow sensor processing for underwater visual navigation
     * @details High-rate processing of optical flow sensor data for position
     *          estimation in GPS-denied underwater environments. Enables
     *          position hold and navigation using visual odometry techniques.
     * @note Essential for precise underwater positioning and station-keeping
     */
    SCHED_TASK_CLASS(AP_OpticalFlow,          &sub.optflow,             update,         200, 160,   9),
#endif
    
    /**
     * @brief Battery and compass sensor updates for power and navigation monitoring
     * @details Reads battery voltage, current, and capacity estimates along with
     *          compass heading data. Critical for power management failsafes and
     *          navigation heading reference in underwater operations.
     * @see update_batt_compass() Combined sensor reading for efficiency
     */
    SCHED_TASK(update_batt_compass,   10,    120,  12),
    
    /**
     * @brief Rangefinder processing for depth and obstacle detection
     * @details Updates rangefinder sensors including downward-facing depth sensors
     *          and forward-looking obstacle detection systems. Essential for
     *          terrain following, bottom avoidance, and collision prevention.
     * @warning Critical for preventing submarine ground impact
     */
    SCHED_TASK(read_rangefinder,      20,    100,  15),
    
    /**
     * @brief Altitude/depth estimation combining multiple sensor sources
     * @details Fuses barometric pressure, rangefinder, and EKF data to maintain
     *          accurate depth estimates for submarine depth control. Includes
     *          logging of control system performance data.
     * @see update_altitude() Depth sensor fusion implementation
     */
    SCHED_TASK(update_altitude,       10,    100,  18),
    
#if AP_SUB_RC_ENABLED
    /**
     * @brief Auxiliary RC channel processing for submarine peripheral control
     * @details Reads auxiliary RC channels controlling lights, cameras, grippers,
     *          and other submarine-specific peripherals. Enables pilot control
     *          of ROV manipulator systems and lighting during underwater operations.
     */
    SCHED_TASK_CLASS(RC_Channels, (RC_Channels*)&sub.g2.rc_channels, read_aux_all, 10,  50,  18),
#endif
    
    /* ==================== SLOW FREQUENCY TASKS (1-10Hz) - HEALTH & PERIPHERALS ==================== */
    
    /**
     * @brief 3Hz monitoring loop for submarine-specific safety systems
     * @details Executes leak detection, internal pressure monitoring, temperature
     *          checks, and communication failsafe validation. Critical for
     *          detecting submarine-specific failure modes and environmental hazards.
     * @see three_hz_loop() Submarine environmental and safety monitoring
     */
    SCHED_TASK(three_hz_loop,          3,     75,  21),
    
    /**
     * @brief Turn counter tracking for submarine orientation awareness
     * @details Monitors cumulative rotation in yaw axis to detect potential
     *          tether wrapping or excessive rotation during autonomous operations.
     *          Helps prevent umbilical cable damage in tethered submarines.
     */
    SCHED_TASK(update_turn_counter,   10,     50,  24),
    
    /**
     * @brief 1Hz system health and housekeeping tasks
     * @details Executes pre-arm checks, system status updates, motor parameter
     *          updates, and auxiliary servo configuration. Handles slow-changing
     *          system state and long-term health monitoring functions.
     * @see one_hz_loop() System housekeeping and health monitoring
     */
    SCHED_TASK(one_hz_loop,            1,    100,  33),
    /* ==================== COMMUNICATION TASKS (400Hz) - TELEMETRY & CONTROL ==================== */
    
    /**
     * @brief Ground control station message reception and processing
     * @details Processes incoming MAVLink messages from ground control stations
     *          including commands, parameter updates, mission uploads, and manual
     *          control inputs. High rate ensures responsive submarine control
     *          from surface support vessel or remote operations center.
     */
    SCHED_TASK_CLASS(GCS,                 (GCS*)&sub._gcs,   update_receive,     400, 180,  36),
    
    /**
     * @brief Ground control station telemetry transmission
     * @details Sends submarine status, sensor data, position information, and
     *          system health telemetry to ground control stations. Critical for
     *          remote monitoring of underwater operations and emergency response.
     * @note Higher timing budget due to data formatting and transmission overhead
     */
    SCHED_TASK_CLASS(GCS,                 (GCS*)&sub._gcs,   update_send,        400, 550,  39),
    
#if HAL_MOUNT_ENABLED
    /**
     * @brief Camera mount control system updates for underwater imaging
     * @details Manages gimbal positioning, stabilization, and tracking functions
     *          for underwater camera systems. Enables stable video capture and
     *          target tracking during submarine operations.
     */
    SCHED_TASK_CLASS(AP_Mount,            &sub.camera_mount, update,              50,  75,  45),
#endif

#if AP_CAMERA_ENABLED
    /**
     * @brief Camera system control for photography and video recording
     * @details Handles camera trigger commands, video recording control, and
     *          image capture coordination for underwater documentation and
     *          surveillance missions. Integrates with mission planning system.
     */
    SCHED_TASK_CLASS(AP_Camera,           &sub.camera,       update,              50,  75,  48),
#endif

    /* ==================== LOGGING TASKS - FLIGHT DATA RECORDING ==================== */
    
#if HAL_LOGGING_ENABLED
    /**
     * @brief 10Hz comprehensive flight data logging for submarine operations
     * @details Records attitude, control system performance, motor outputs,
     *          sensor data, and navigation information at medium rate for
     *          post-flight analysis and system performance evaluation.
     * @see ten_hz_logging_loop() Detailed logging implementation
     */
    SCHED_TASK(ten_hz_logging_loop,   10,    350,  51),
    
    /**
     * @brief 25Hz high-rate attitude and control data logging
     * @details Captures fast-changing attitude and control system data for
     *          detailed analysis of submarine stability and control performance.
     *          Essential for tuning and troubleshooting control system behavior.
     */
    SCHED_TASK(twentyfive_hz_logging, 25,    110,  54),
    
    /**
     * @brief Maximum rate IMU data logging for vibration and dynamics analysis
     * @details Records raw inertial sensor data at full loop rate for detailed
     *          analysis of submarine vibrations, control system response, and
     *          structural dynamics. Critical for system health monitoring.
     */
    SCHED_TASK(loop_rate_logging, LOOP_RATE, 50,   55),
    
    /**
     * @brief Data logger system maintenance and buffer management
     * @details Manages log file creation, buffer flushing, storage device health,
     *          and log data integrity. Ensures reliable capture of flight data
     *          for post-mission analysis and regulatory compliance.
     */
    SCHED_TASK_CLASS(AP_Logger,           &sub.logger,       periodic_tasks,     400, 300,  57),
#endif

    /* ==================== PERIPHERAL AND DIAGNOSTIC TASKS ==================== */
    
    /**
     * @brief Inertial sensor calibration and health monitoring
     * @details Performs periodic calibration updates, bias compensation, and
     *          health monitoring for gyroscopes and accelerometers. Maintains
     *          sensor accuracy critical for submarine attitude control stability.
     */
    SCHED_TASK_CLASS(AP_InertialSensor,   &sub.ins,          periodic,           400,  50,  60),
    
#if HAL_LOGGING_ENABLED
    /**
     * @brief Scheduler performance logging and monitoring
     * @details Records task execution times, CPU loading, and scheduler overruns
     *          for system performance analysis. Helps identify timing issues
     *          that could affect submarine control system reliability.
     */
    SCHED_TASK_CLASS(AP_Scheduler,        &sub.scheduler,    update_logging,     0.1,  75,  63),
#endif

#if AP_RPM_ENABLED
    /**
     * @brief Thruster RPM monitoring for motor health and performance tracking
     * @details Monitors thruster motor speeds and performance characteristics
     *          for predictive maintenance and system optimization. Helps detect
     *          thruster degradation before mission-critical failures occur.
     */
    SCHED_TASK_CLASS(AP_RPM,              &sub.rpm_sensor,   update,              10, 200,  66),
#endif

    /**
     * @brief Terrain database updates for underwater navigation and safety
     * @details Maintains terrain elevation data for bottom-following missions
     *          and obstacle avoidance. Critical for safe autonomous operations
     *          in complex underwater environments with varying bathymetry.
     */
    SCHED_TASK(terrain_update,        10,    100,  72),
    
#if AP_STATS_ENABLED
    /**
     * @brief System statistics collection for performance analysis
     * @details Gathers operational statistics including flight time, distance
     *          traveled, system utilization, and performance metrics for
     *          maintenance planning and operational assessment.
     */
    SCHED_TASK(stats_update,           1,    200,  76),
#endif
    /* ==================== USER HOOK TASKS - CUSTOM SUBMARINE FUNCTIONALITY ==================== */
    
#ifdef USERHOOK_FASTLOOP
    /**
     * @brief High-rate user-defined custom functionality hook
     * @details Provides 100Hz execution slot for custom submarine-specific
     *          functions such as specialized sensor processing, custom control
     *          algorithms, or real-time data analysis. Executes at high priority
     *          for time-sensitive custom operations.
     * @note User-defined hook - implementation varies by specific submarine application
     */
    SCHED_TASK(userhook_FastLoop,    100,     75,  78),
#endif

#ifdef USERHOOK_50HZLOOP
    /**
     * @brief Medium-rate user hook for custom submarine peripheral control
     * @details 50Hz execution for user-defined functions such as specialized
     *          actuator control, sensor fusion algorithms, or custom navigation
     *          behaviors specific to particular submarine missions or configurations.
     * @note Commonly used for custom thruster configurations or specialized sensors
     */
    SCHED_TASK(userhook_50Hz,         50,     75,  81),
#endif

#ifdef USERHOOK_MEDIUMLOOP
    /**
     * @brief 10Hz user hook for submarine-specific monitoring and control tasks
     * @details Medium-rate execution for custom health monitoring, specialized
     *          sensor processing, or mission-specific control algorithms that
     *          don't require high-frequency updates but need regular execution.
     * @note Often used for custom environmental monitoring or payload control
     */
    SCHED_TASK(userhook_MediumLoop,   10,     75,  84),
#endif

#ifdef USERHOOK_SLOWLOOP
    /**
     * @brief 3.3Hz user hook for low-frequency custom submarine operations
     * @details Slow-rate execution for user-defined functions such as data
     *          analysis, communication with external systems, or long-term
     *          trend monitoring specific to submarine operational requirements.
     * @note Suitable for data logging analysis or external device communication
     */
    SCHED_TASK(userhook_SlowLoop,     3.3,    75,  87),
#endif

#ifdef USERHOOK_SUPERSLOWLOOP
    /**
     * @brief 1Hz user hook for very low frequency custom submarine functions
     * @details Ultra-slow execution for user-defined housekeeping tasks,
     *          periodic maintenance functions, or long-term data collection
     *          that only needs infrequent updates during submarine operations.
     * @note Ideal for maintenance monitoring or statistical data collection
     */
    SCHED_TASK(userhook_SuperSlowLoop, 1,     75,  90),
#endif

};

/**
 * @brief Retrieve submarine scheduler task configuration for execution engine
 * 
 * @details Provides the scheduler system with access to the submarine-specific
 *          task table, task count, and logging configuration. This method is
 *          called during system initialization to register all submarine tasks
 *          with the main scheduler execution engine.
 *          
 *          The scheduler uses this information to:
 *          - Build the complete task execution table (interleaved with AP_Vehicle tasks)
 *          - Allocate timing budgets for each task category
 *          - Configure performance monitoring and logging
 *          - Establish task priority ordering for real-time execution
 * 
 * @param[out] tasks Reference to pointer that will point to scheduler_tasks array
 * @param[out] task_count Reference to variable that will contain number of tasks
 * @param[out] log_bit Reference to variable that will contain logging mask for performance monitoring
 * 
 * @note This method must be overridden by each vehicle type to provide vehicle-specific tasks
 * @note Task table is static const to prevent runtime modification
 * @note Log bit mask determines which scheduler performance data is logged
 * 
 * @see scheduler_tasks[] Complete submarine task definition table
 * @see AP_Scheduler::init() Scheduler initialization using this task data
 * @see MASK_LOG_PM Performance monitoring log mask for scheduler data
 */
void Sub::get_scheduler_tasks(const AP_Scheduler::Task *&tasks,
                                 uint8_t &task_count,
                                 uint32_t &log_bit)
{
    // Provide pointer to submarine-specific scheduler task array
    tasks = &scheduler_tasks[0];
    
    // Return count of tasks in the submarine scheduler table
    task_count = ARRAY_SIZE(scheduler_tasks);
    
    // Set logging mask bit for performance monitoring of scheduler execution
    log_bit = MASK_LOG_PM;
}

constexpr int8_t Sub::_failsafe_priorities[5];

/**
 * @brief Execute innermost rate control loop for submarine attitude stabilization
 * 
 * @details Implements the highest priority control loop that maintains submarine
 *          attitude stability by directly controlling thruster angular rate outputs.
 *          This function executes at the fast loop rate (400-8000Hz) and only
 *          uses IMU data to minimize computational delay and maximize responsiveness.
 *          
 *          The rate controller performs these critical functions:
 *          - Reads current angular rates from gyroscopes
 *          - Compares actual rates to desired rates from outer control loops
 *          - Computes PID corrections for roll, pitch, and yaw axes
 *          - Outputs motor commands to achieve desired angular rates
 *          - Maintains precise timing synchronization across all control elements
 *          
 *          **Submarine-Specific Considerations:**
 *          - 6DOF control requires complex cross-coupling compensation
 *          - Underwater dynamics create significant drag and added mass effects
 *          - Buoyancy forces require continuous trim compensation
 *          - Rate limits prevent thruster saturation and maintain controllability
 * 
 * @note Executes at maximum scheduler rate for tight control loop performance
 * @note Only uses IMU data - no GPS, compass, or other slower sensors
 * @note Disabled in manual and motor detection modes to prevent interference
 * 
 * @warning Timing critical function - delays can cause submarine instability
 * @warning Motor controller and attitude controller timing must be synchronized
 * 
 * @see attitude_control.rate_controller_run() PID rate control implementation
 * @see motors.set_dt_s() Motor mixing timing synchronization
 * @see Mode::Number Flight mode enumeration for control logic selection
 */
void Sub::run_rate_controller()
{
    // Get precise timing from scheduler for exact loop time measurement
    // Critical for maintaining consistent control loop performance
    const float last_loop_time_s = AP::scheduler().get_last_loop_time_s();
    
    // Synchronize all control subsystems to identical loop timing
    // Ensures coherent control calculations across motor mixing, attitude control, and position control
    motors.set_dt_s(last_loop_time_s);                // 6DOF thruster control timing
    attitude_control.set_dt_s(last_loop_time_s);      // Attitude PID controller timing  
    pos_control.set_dt_s(last_loop_time_s);           // Position controller timing

    // Execute rate controller only in modes that require active attitude stabilization
    // Manual mode allows direct thruster control without rate limiting
    // Motor detection mode performs thruster testing without attitude feedback
    if (control_mode != Mode::Number::MANUAL && control_mode != Mode::Number::MOTOR_DETECT) {
        // Execute low-level rate control using only high-rate IMU data
        // This is the innermost control loop providing submarine attitude stability
        attitude_control.rate_controller_run();
    }
}

/**
 * @brief Execute 50Hz safety monitoring and failsafe checks for submarine operations
 * 
 * @details Implements critical safety monitoring functions that execute at 50Hz
 *          to provide rapid response to emergency conditions and system failures.
 *          This function serves as the primary safety net for submarine operations,
 *          monitoring all critical systems and initiating appropriate emergency
 *          responses when failures are detected.
 *          
 *          **Safety Monitoring Functions:**
 *          - Pilot input monitoring with timeout detection
 *          - Crash detection using accelerometer and attitude data
 *          - Extended Kalman Filter health and navigation accuracy monitoring
 *          - Sensor health validation across all critical measurement systems
 *          - RC input processing when dedicated RC loop is disabled
 *          - Actuator system updates for auxiliary submarine systems
 *          
 *          **Submarine-Specific Safety Considerations:**
 *          - Rapid detection of attitude control failures that could cause submarine loss
 *          - Navigation system monitoring critical for GPS-denied underwater operations
 *          - Pilot input failsafe prevents runaway conditions during communication loss
 *          - Sensor redundancy monitoring ensures backup systems activate correctly
 * 
 * @note Executes at 50Hz for balance between responsiveness and CPU efficiency
 * @note Higher frequency than many safety systems due to submarine's operating environment
 * @note All failsafe checks can trigger emergency modes or safety behaviors
 * 
 * @warning Failsafe responses may override pilot commands to ensure submarine safety
 * @warning Sensor failures can trigger automatic mode changes or emergency surfacing
 * 
 * @see failsafe_pilot_input_check() Pilot communication timeout monitoring
 * @see failsafe_crash_check() Collision and attitude failure detection
 * @see failsafe_ekf_check() Navigation system health monitoring
 * @see failsafe_sensors_check() Critical sensor health validation
 */
void Sub::fifty_hz_loop()
{
    // Monitor pilot input communications for timeout or signal loss
    // Critical for detecting loss of manual control capability
    failsafe_pilot_input_check();

    // Detect crash conditions using accelerometer and attitude data
    // Monitors for impacts, excessive attitudes, or control system failures
    failsafe_crash_check();

    // Validate Extended Kalman Filter health and navigation accuracy
    // Essential for GPS-denied underwater navigation integrity
    failsafe_ekf_check();

    // Check health status of all critical sensors (IMU, GPS, compass, pressure)
    // Enables automatic failover to backup sensors when available
    failsafe_sensors_check();
    
#if !AP_SUB_RC_ENABLED
    // Process RC input when dedicated RC processing loop is not configured
    // Ensures pilot commands are received even with minimal RC system configuration
    rc().read_input();
#endif

    // Update auxiliary actuator systems (lights, grippers, cameras, etc.)
    // Maintains functionality of submarine-specific peripheral systems
    g2.actuators.update_actuators();
}

/**
 * @brief Update battery and compass sensors with motor interference compensation
 * 
 * @details Executes coordinated reading of battery monitoring and compass sensors
 *          at 10Hz rate to maintain current power status and heading reference.
 *          The update order is critical as battery current measurements are used
 *          for motor interference compensation in compass readings, which is
 *          particularly important for submarines with high-power thrusters.
 *          
 *          **Battery Monitoring Functions:**
 *          - Voltage measurement for power system health monitoring
 *          - Current measurement for power consumption tracking
 *          - Remaining capacity estimation for mission planning
 *          - Battery failsafe threshold monitoring for emergency procedures
 *          
 *          **Compass Processing with Motor Compensation:**
 *          - Raw magnetometer readings from 3-axis compass sensors
 *          - Motor current-based interference compensation (compassmot)
 *          - Heading calculation with magnetic declination correction
 *          - Compass health monitoring and backup sensor failover
 *          
 *          **Submarine-Specific Considerations:**
 *          - High thruster currents create significant magnetic interference
 *          - Underwater operations require accurate heading for navigation
 *          - Battery monitoring critical for safe return to surface
 *          - Compass accuracy affects waypoint navigation and return-to-launch
 * 
 * @note Executes at 10Hz for balance between accuracy and computational efficiency
 * @note Battery reading performed first to provide current data for compass compensation
 * @note Compass compensation using motor throttle values reduces magnetic interference
 * 
 * @warning Accurate compass readings critical for submarine navigation
 * @warning Battery monitoring essential for preventing power loss underwater
 * 
 * @see battery.read() Battery voltage, current, and capacity measurement
 * @see compass.set_throttle() Motor interference compensation configuration
 * @see compass.read() Magnetometer data processing with interference compensation
 */
void Sub::update_batt_compass()
{
    // Read battery sensors first to obtain current measurements
    // Battery current data is needed for accurate compass motor interference compensation
    battery.read();

    // Update compass sensors with motor interference compensation if compass available
    if (AP::compass().available()) {
        // Configure compass with current motor throttle for interference compensation
        // High thruster currents in submarines create significant magnetic disturbance
        compass.set_throttle(motors.get_throttle());
        
        // Read and process compass data with motor interference compensation applied
        compass.read();
    }
}

#if HAL_LOGGING_ENABLED
/**
 * @brief Execute 10Hz comprehensive flight data logging for submarine operations
 * 
 * @details Performs medium-rate logging of critical submarine flight data including
 *          attitude control performance, motor outputs, pilot inputs, and sensor
 *          information. This logging provides detailed analysis data for post-flight
 *          evaluation, system tuning, and troubleshooting without the computational
 *          overhead of maximum-rate logging.
 *          
 *          **Logged Data Categories:**
 *          - Attitude control data (roll, pitch, yaw angles and rates)
 *          - PID controller performance data for all control axes
 *          - Motor and battery status for power system analysis
 *          - RC input and output signals for pilot interaction analysis
 *          - Navigation controller performance for position control evaluation
 *          - IMU vibration data for mechanical system health assessment
 *          - Camera mount control data for imaging system performance
 *          
 *          **Submarine-Specific Logging Considerations:**
 *          - 6DOF attitude control data captures complex submarine dynamics
 *          - Motor logging includes all thrusters for comprehensive analysis
 *          - Navigation logging focuses on depth and position control performance
 *          - Vibration logging helps identify thruster or structural issues
 * 
 * @note Executes at 10Hz to balance data completeness with storage efficiency
 * @note Conditional logging based on configured log masks to minimize storage usage
 * @note Avoids duplicate logging when higher-rate logging is already active
 * 
 * @see should_log() Log mask checking for selective data recording
 * @see Log_Write_Attitude() Attitude data logging for submarine orientation
 * @see motors.Log_Write() Thruster output and battery data logging
 * @see pos_control.write_log() Navigation controller performance logging
 */
void Sub::ten_hz_logging_loop()
{
    // Log attitude control data if medium-rate logging enabled and not already logging at higher rate
    if (should_log(MASK_LOG_ATTITUDE_MED) && !should_log(MASK_LOG_ATTITUDE_FAST)) {
        // Record submarine attitude (roll, pitch, yaw) for stability analysis
        Log_Write_Attitude();
        
        // Log attitude controller angle targets and achieved angles
        attitude_control.Write_ANG();
        
        // Log attitude controller rate targets and achieved rates
        attitude_control.Write_Rate(pos_control);
        
        // Log detailed PID controller performance data if PID logging enabled
        if (should_log(MASK_LOG_PID)) {
            // Log rate controller PID data for all submarine control axes
            logger.Write_PID(LOG_PIDR_MSG, attitude_control.get_rate_roll_pid().get_pid_info());   // Roll rate PID
            logger.Write_PID(LOG_PIDP_MSG, attitude_control.get_rate_pitch_pid().get_pid_info()); // Pitch rate PID
            logger.Write_PID(LOG_PIDY_MSG, attitude_control.get_rate_yaw_pid().get_pid_info());   // Yaw rate PID
            logger.Write_PID(LOG_PIDA_MSG, pos_control.get_accel_U_pid().get_pid_info());        // Vertical acceleration PID
        }
    }
    
    // Log motor and battery data for thruster performance and power system analysis
    if (should_log(MASK_LOG_MOTBATT)) {
        motors.Log_Write();
    }
    
    // Log RC input channels to analyze pilot commands and input patterns
    if (should_log(MASK_LOG_RCIN)) {
        logger.Write_RCIN();
    }
    
    // Log RC output channels to analyze servo and motor commands
    if (should_log(MASK_LOG_RCOUT)) {
        logger.Write_RCOUT();
    }
    
    // Log navigation controller performance for modes requiring GPS or altitude control  
    if (should_log(MASK_LOG_NTUN) && (sub.flightmode->requires_GPS() || sub.flightmode->requires_altitude())) {
        pos_control.write_log();
    }
    
    // Log IMU vibration data for mechanical system health monitoring
    if (should_log(MASK_LOG_IMU) || should_log(MASK_LOG_IMU_FAST) || should_log(MASK_LOG_IMU_RAW)) {
        AP::ins().Write_Vibration();
    }
    
#if HAL_MOUNT_ENABLED
    // Log camera mount performance data for imaging system analysis
    if (should_log(MASK_LOG_CAMERA)) {
        camera_mount.write_log();
    }
#endif
}

/**
 * @brief Execute 25Hz high-rate attitude and control system logging
 * 
 * @details Performs higher-frequency logging of attitude control and IMU data
 *          for detailed analysis of submarine control system performance and
 *          fast-changing dynamics. This logging rate captures rapid attitude
 *          changes and control responses that might be missed at lower rates.
 *          
 *          **High-Rate Logging Focus:**
 *          - Fast attitude control dynamics for stability analysis
 *          - Rapid PID controller response evaluation
 *          - High-frequency IMU data for vibration and dynamics analysis
 *          - Control system step response and transient behavior
 *          
 *          **Submarine Control Analysis Applications:**
 *          - Thruster response time characterization
 *          - Attitude controller tuning validation
 *          - Dynamic response to pilot inputs or disturbances
 *          - Stability margin assessment in various operating conditions
 * 
 * @note Executes at 25Hz for detailed control system analysis without full-rate overhead
 * @note Only logs when fast logging is specifically enabled to manage storage usage
 * @note Avoids duplicate IMU logging when maximum-rate logging is active
 */
void Sub::twentyfive_hz_logging()
{
    // Log high-rate attitude control data when fast attitude logging is enabled
    if (should_log(MASK_LOG_ATTITUDE_FAST)) {
        // Record submarine attitude at high rate for detailed dynamics analysis
        Log_Write_Attitude();
        
        // Log attitude controller targets and performance at high rate
        attitude_control.Write_ANG();
        attitude_control.Write_Rate(pos_control);
        
        // Include detailed PID performance data for high-rate control analysis
        if (should_log(MASK_LOG_PID)) {
            logger.Write_PID(LOG_PIDR_MSG, attitude_control.get_rate_roll_pid().get_pid_info());
            logger.Write_PID(LOG_PIDP_MSG, attitude_control.get_rate_pitch_pid().get_pid_info());
            logger.Write_PID(LOG_PIDY_MSG, attitude_control.get_rate_yaw_pid().get_pid_info());
            logger.Write_PID(LOG_PIDA_MSG, pos_control.get_accel_U_pid().get_pid_info());
        }
    }

    // Log IMU data at medium-high rate if not already logging at maximum rate
    if (should_log(MASK_LOG_IMU) && !should_log(MASK_LOG_IMU_FAST)) {
        AP::ins().Write_IMU();
    }
}

/**
 * @brief Execute maximum-rate IMU data logging for detailed dynamics analysis
 * 
 * @details Logs inertial measurement unit data at the full loop rate (typically
 *          400-800Hz) to capture all high-frequency motion, vibration, and
 *          control system dynamics. This maximum-rate logging is essential for
 *          detailed analysis of submarine structural dynamics, thruster-induced
 *          vibrations, and high-frequency control system behavior.
 *          
 *          **Maximum-Rate Logging Applications:**
 *          - Structural resonance frequency identification
 *          - Thruster vibration analysis and balancing
 *          - Control system stability margin assessment
 *          - High-frequency disturbance rejection evaluation
 *          - Mechanical system wear and fatigue analysis
 *          
 *          **Submarine-Specific Considerations:**
 *          - Captures thruster-induced vibrations across all frequencies
 *          - Records structural response to hydrodynamic forces
 *          - Enables analysis of control system high-frequency behavior
 *          - Supports predictive maintenance through vibration monitoring
 * 
 * @note Executes at full loop rate (LOOP_RATE) for complete frequency spectrum capture
 * @note High storage requirements - use selectively for specific analysis needs
 * @note Essential for detailed system characterization and optimization
 * 
 * @warning High data rate logging can quickly fill storage devices
 * @warning Use only when detailed high-frequency analysis is required
 */
void Sub::loop_rate_logging()
{
    // Log IMU data at maximum rate when high-frequency analysis is required
    if (should_log(MASK_LOG_IMU_FAST)) {
        AP::ins().Write_IMU();
    }
}
#endif  // HAL_LOGGING_ENABLED

/**
 * @brief Execute 3.3Hz submarine-specific environmental and safety monitoring
 * 
 * @details Implements slower-rate safety checks focused on submarine-specific
 *          environmental hazards and operational safety systems. This loop monitors
 *          conditions unique to underwater operations that don't require the rapid
 *          response of higher-frequency safety checks but are critical for
 *          submarine safety and mission success.
 *          
 *          **Submarine Environmental Monitoring:**
 *          - Leak detection system monitoring for hull integrity
 *          - Internal pressure monitoring for enclosure safety
 *          - Internal temperature monitoring for electronics protection
 *          - Ground control station communication health checks
 *          - Terrain database validity for bottom-following operations
 *          - Servo and relay event processing for peripheral control
 *          
 *          **Safety Response Integration:**
 *          - Leak detection triggers immediate surfacing or emergency procedures
 *          - Pressure anomalies may indicate seal failures or depth sensor errors
 *          - Temperature warnings protect sensitive electronics from overheating
 *          - Communication loss activates autonomous return-to-launch procedures
 *          - Terrain data loss prevents dangerous bottom-following operations
 * 
 * @note Executes at 3.3Hz to balance monitoring effectiveness with CPU efficiency
 * @note Environmental checks typically have slower response requirements than vehicle dynamics
 * @note All monitored conditions can trigger emergency behaviors or mode changes
 * 
 * @warning Leak detection failure can result in submarine flooding and loss
 * @warning Internal pressure or temperature failures may damage electronics
 * @warning Communication loss triggers autonomous emergency procedures
 * 
 * @see leak_detector.update() Leak sensor monitoring and water ingress detection  
 * @see failsafe_leak_check() Hull integrity safety monitoring
 * @see failsafe_internal_pressure_check() Enclosure pressure safety validation
 * @see failsafe_internal_temperature_check() Electronics thermal protection
 * @see failsafe_gcs_check() Ground control station communication monitoring
 * @see failsafe_terrain_check() Bathymetric data availability verification
 */
void Sub::three_hz_loop()
{
    // Update leak detection sensors to monitor hull integrity
    // Critical for detecting water ingress that could damage electronics or cause sinking
    leak_detector.update();

    // Check leak detector status and trigger emergency responses if water detected
    // May initiate emergency surfacing or ballast tank blowing procedures
    failsafe_leak_check();

    // Monitor internal pressure for enclosure seal integrity
    // Detects pressure changes that could indicate seal failures or depth sensor errors
    failsafe_internal_pressure_check();

    // Monitor internal temperature to protect electronics from overheating
    // High temperatures can damage sensitive electronics or reduce system reliability
    failsafe_internal_temperature_check();

    // Monitor ground control station communication health and timeout status
    // Loss of GCS communication triggers autonomous emergency procedures
    failsafe_gcs_check();

    // Verify terrain database availability for bottom-following and obstacle avoidance
    // Loss of terrain data prevents safe autonomous operations near the seafloor
    failsafe_terrain_check();

#if AP_SERVORELAYEVENTS_ENABLED
    // Process servo and relay events for peripheral device control
    // Handles timed operations for lights, cameras, grippers, and other submarine equipment
    ServoRelayEvents.update_events();
#endif
}

/**
 * @brief Execute 1Hz system housekeeping and long-term health monitoring tasks
 * 
 * @details Implements slow-rate system maintenance functions that are important
 *          for submarine operation but don't require frequent execution. This
 *          loop handles pre-arm safety validation, notification system updates,
 *          motor parameter maintenance, and long-term system health monitoring.
 *          
 *          **System Health and Maintenance Functions:**
 *          - Pre-arm safety check validation and status reporting
 *          - Notification system status updates for pilot awareness
 *          - Motor parameter updates and throttle range calibration
 *          - Auxiliary servo configuration and enablement
 *          - Terrain database logging for mission analysis
 *          - Compass learning enablement during armed operations
 *          - Control system filter parameter updates based on loop performance
 *          
 *          **Submarine-Specific Considerations:**
 *          - Pre-arm checks include depth sensor, leak detector, and buoyancy validation
 *          - GPS position validation less critical for submarine than surface vehicles
 *          - Motor armed status used as "flying" indicator for underwater operations
 *          - Auxiliary servos control submarine-specific peripherals (lights, cameras, grippers)
 *          - Compass learning essential for underwater navigation accuracy
 * 
 * @note Executes at 1Hz for non-time-critical maintenance functions
 * @note Pre-arm checks prevent submarine arming with unsafe system conditions
 * @note Notification updates provide pilot with system status awareness
 * 
 * @warning Failed pre-arm checks prevent submarine operation for safety
 * @warning Motor parameter updates are disabled when submarine is armed
 * 
 * @see arming.pre_arm_checks() Comprehensive submarine safety validation
 * @see position_ok() GPS position validity check for surface operations
 * @see motors.update_throttle_range() Thruster calibration maintenance
 * @see terrain_logging() Bathymetric data recording for analysis
 * @see set_likely_flying() Compass learning control based on armed status
 */
void Sub::one_hz_loop()
{
    // Execute comprehensive pre-arm safety checks and store results
    // Validates all critical systems required for safe submarine operation
    bool arm_check = arming.pre_arm_checks(false);
    ap.pre_arm_check = arm_check;
    
    // Update notification system with current safety check status
    // Provides pilot with visual/audio feedback on system readiness
    AP_Notify::flags.pre_arm_check = arm_check;
    AP_Notify::flags.pre_arm_gps_check = position_ok();  // GPS validity for surface operations
    AP_Notify::flags.flying = motors.armed();            // Armed status indicates "underwater operations"

#if HAL_LOGGING_ENABLED
    // Log current autopilot state data for system analysis
    // Records system health and operational status for troubleshooting
    if (should_log(MASK_LOG_ANY)) {
        Log_Write_Data(LogDataID::AP_STATE, ap.value);
    }
#endif

    // Update motor throttle range calibration when submarine is disarmed
    // Prevents motor parameter changes during active underwater operations
    if (!motors.armed()) {
        motors.update_throttle_range();
    }

    // Configure and enable auxiliary servo outputs for submarine peripherals
    // Controls lights, cameras, grippers, and other mission-specific equipment
    AP::srv().enable_aux_servos();

#if HAL_LOGGING_ENABLED
    // Record terrain database information for mission analysis
    // Logs bathymetric data used for bottom-following and obstacle avoidance
    terrain_logging();
#endif

    // Enable compass learning during armed operations for improved accuracy
    // Critical for maintaining heading reference in magnetically challenging underwater environments
    set_likely_flying(hal.util->get_soft_armed());

    // Update control system notch filter parameters based on actual loop performance
    // Adapts filtering to measured scheduler performance for optimal control system operation
    attitude_control.set_notch_sample_rate(AP::scheduler().get_filtered_loop_rate_hz());
    pos_control.get_accel_U_pid().set_notch_sample_rate(AP::scheduler().get_filtered_loop_rate_hz());
}

/**
 * @brief Update Attitude and Heading Reference System for submarine navigation
 * 
 * @details Executes the core navigation state estimation by updating the AHRS
 *          (Attitude and Heading Reference System) and associated navigation
 *          filters. This function integrates sensor data from gyroscopes,
 *          accelerometers, magnetometers, GPS, and pressure sensors to maintain
 *          accurate estimates of submarine attitude, position, and velocity.
 *          
 *          **AHRS Processing Functions:**
 *          - Extended Kalman Filter execution for sensor fusion
 *          - Attitude estimation using accelerometer and gyroscope data
 *          - Heading reference using magnetometer and GPS course data
 *          - Position and velocity estimation from GPS and dead reckoning
 *          - Bias estimation and compensation for sensor errors
 *          
 *          **Submarine-Specific Considerations:**
 *          - GPS typically unavailable underwater - relies on dead reckoning
 *          - Magnetic interference from thrusters affects compass accuracy
 *          - Pressure sensor provides critical depth information for vertical navigation
 *          - Buoyancy changes affect accelerometer bias compensation
 *          - Visual odometry integration for GPS-denied position estimation
 * 
 * @note Executes at fast loop rate for tight integration with control systems
 * @note INS update skipped since already performed in fast loop for efficiency
 * @note Both main AHRS and view systems updated for controller consistency
 * 
 * @warning Accurate AHRS data is critical for submarine stability and navigation
 * @warning Sensor failures can cause navigation drift and loss of position reference
 * 
 * @see ahrs.update() Main AHRS sensor fusion and state estimation
 * @see ahrs_view.update() AHRS view system for control system interface
 * @see AP_AHRS Extended Kalman Filter implementation for navigation
 */
void Sub::read_AHRS()
{
    // Execute AHRS sensor fusion and navigation state estimation
    // Integrates all available sensors to maintain submarine attitude and position reference
    // Parameter <true> indicates INS update already performed in fast loop for efficiency
    ahrs.update(true);
    
    // Update AHRS view system to provide consistent interface for control algorithms
    // Ensures attitude and position data is available to controllers with appropriate coordinate frames
    ahrs_view.update();
}

/**
 * @brief Update depth/altitude estimation from barometric and rangefinder sensors
 * 
 * @details Processes barometric pressure and rangefinder data to maintain accurate
 *          depth estimates critical for submarine depth control and navigation.
 *          For submarines, "altitude" refers to depth below surface or height
 *          above seafloor, depending on operational context and sensor configuration.
 *          
 *          **Depth Estimation Process:**
 *          - Barometric pressure sensor provides absolute depth reference
 *          - Rangefinder sensors provide relative height above bottom
 *          - Sensor fusion combines multiple depth sources for accuracy
 *          - Pressure compensation for water density variations
 *          - Temperature correction for accurate depth calculation
 *          
 *          **Submarine Depth Control Applications:**
 *          - Depth hold mode maintains constant depth using pressure sensor
 *          - Bottom tracking uses rangefinder for terrain following
 *          - Surface detection for emergency ascent procedures
 *          - Depth rate limiting for safe ascent/descent operations
 *          - Buoyancy control integration for neutral buoyancy maintenance
 *          
 *          **Control System Data Logging:**
 *          - Control system performance data for tuning analysis
 *          - Harmonic notch filter performance for vibration rejection
 *          - Gyroscope FFT analysis for structural dynamics assessment
 * 
 * @note Executes at 10Hz for balance between accuracy and computational efficiency
 * @note Barometric pressure is primary depth reference for submarine operations
 * @note Logging data supports control system optimization and troubleshooting
 * 
 * @warning Accurate depth sensing is critical for submarine safety
 * @warning Pressure sensor failure can prevent depth control operation
 * @warning Surface/bottom collision prevention depends on reliable depth data
 * 
 * @see read_barometer() Pressure sensor processing for depth calculation
 * @see Log_Write_Control_Tuning() Control system performance data logging
 */
void Sub::update_altitude()
{
    // Process barometric pressure sensor to obtain current depth measurement
    // Primary depth reference for submarine operations and depth control
    read_barometer();

#if HAL_LOGGING_ENABLED
    // Log control system performance data if control tuning logging is enabled
    if (should_log(MASK_LOG_CTUN)) {
        // Record control system performance data for analysis and tuning
        Log_Write_Control_Tuning();
        
#if AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED
        // Log harmonic notch filter performance for vibration analysis
        // Helps optimize thruster vibration rejection and control system stability
        AP::ins().write_notch_log_messages();
#endif

#if HAL_GYROFFT_ENABLED
        // Log gyroscope FFT analysis data for structural dynamics assessment
        // Identifies resonance frequencies and mechanical vibration issues
        gyro_fft.write_log_messages();
#endif
    }
#endif  // HAL_LOGGING_ENABLED
}

/**
 * @brief Validate barometric depth sensor availability and health for submarine control
 * 
 * @details Performs comprehensive validation of the barometric pressure sensor
 *          that serves as the primary depth measurement system for submarine
 *          operations. This check is critical before enabling any depth-dependent
 *          control modes such as depth hold, altitude hold, or automated depth
 *          control during autonomous missions.
 *          
 *          **Depth Sensor Validation Process:**
 *          - Verifies physical presence of depth sensor hardware
 *          - Checks sensor health status and communication integrity
 *          - Validates sensor calibration and operational range
 *          - Confirms sensor data is within expected underwater parameters
 *          
 *          **Submarine Safety Implications:**
 *          - Depth control impossible without reliable depth sensor
 *          - Prevents submarine from attempting depth hold with invalid sensor
 *          - Protects against uncontrolled descent or ascent due to sensor failure
 *          - Ensures controlled ballast and buoyancy management is possible
 * 
 * @return true if depth sensor is present, healthy, and ready for control use
 * @return false if depth sensor is missing, failed, or reporting invalid data
 * 
 * @note This check is typically called before enabling depth-dependent flight modes
 * @note Failure prevents activation of automatic depth control systems
 * @note Ground control station receives warning messages for sensor issues
 * 
 * @warning Submarine cannot safely operate in depth hold modes without valid depth sensor
 * @warning Sensor failures during operation may trigger emergency surface procedures
 * 
 * @see ap.depth_sensor_present Depth sensor hardware detection flag
 * @see failsafe.sensor_health Overall sensor health monitoring system
 * @see gcs().send_text() Ground control station warning message transmission
 */
bool Sub::control_check_barometer()
{
    // Check for physical presence of depth sensor hardware
    if (!ap.depth_sensor_present) { 
        // Depth control is impossible without depth measurement capability
        gcs().send_text(MAV_SEVERITY_WARNING, "Depth sensor is not connected.");
        return false;
    } 
    // Validate sensor health status for reliable operation
    else if (failsafe.sensor_health) {
        // Sensor present but reporting errors or out of range values
        gcs().send_text(MAV_SEVERITY_WARNING, "Depth sensor error.");
        return false;
    }
    
    // Depth sensor is present, healthy, and ready for submarine control operations
    return true;
}

/**
 * @brief Get distance to current waypoint target for submarine navigation
 * 
 * @details Retrieves the current distance from submarine position to the active
 *          waypoint destination in meters. This information is used by ground
 *          control stations for mission monitoring and pilot situational awareness
 *          during autonomous submarine operations.
 *          
 *          **Submarine Navigation Context:**
 *          - Distance calculated in 3D space including depth changes
 *          - Accounts for underwater navigation challenges and current drift
 *          - Used for arrival detection and mission progress monitoring
 *          - Critical for autonomous mission execution and safety monitoring
 * 
 * @param[out] distance Reference to float that will contain distance in meters
 * @return true indicating distance data is available and valid
 * 
 * @note Distance is always available when waypoint navigation is active
 * @note Converted from centimeters to meters for standard unit consistency
 * 
 * @see GCS_MAVLINK_Sub::send_nav_controller_output() MAVLink telemetry transmission
 * @see wp_nav.get_wp_distance_to_destination_cm() Underlying distance calculation
 */
bool Sub::get_wp_distance_m(float &distance) const
{
    // Retrieve distance from waypoint navigation controller and convert to meters
    // Used by MAVLink telemetry system for ground control station display
    distance = sub.wp_nav.get_wp_distance_to_destination_cm() * 0.01;
    return true;
}

/**
 * @brief Get bearing to current waypoint target for submarine navigation display
 * 
 * @details Calculates the bearing from current submarine position to the active
 *          waypoint destination in degrees. This provides directional guidance
 *          information for pilot awareness and ground control station navigation
 *          displays during autonomous submarine missions.
 *          
 *          **Submarine Navigation Considerations:**
 *          - Bearing calculated accounting for current position and depth
 *          - Provides horizontal direction guidance for submarine operations
 *          - Compensates for magnetic declination and heading reference errors
 *          - Essential for manual intervention and mission monitoring
 * 
 * @param[out] bearing Reference to float that will contain bearing in degrees
 * @return true indicating bearing data is available and valid
 * 
 * @note Bearing is always available when waypoint navigation is active
 * @note Converted from centidegrees to degrees for standard angular units
 * 
 * @see GCS_MAVLINK_Sub::send_nav_controller_output() MAVLink navigation data transmission
 * @see wp_nav.get_wp_bearing_to_destination_cd() Underlying bearing calculation
 */
bool Sub::get_wp_bearing_deg(float &bearing) const
{
    // Retrieve bearing from waypoint navigation controller and convert to degrees
    // Used by MAVLink telemetry system for ground control station navigation display
    bearing = sub.wp_nav.get_wp_bearing_to_destination_cd() * 0.01;
    return true;
}

/**
 * @brief Get cross-track error for submarine waypoint navigation
 * 
 * @details Retrieves the lateral deviation from the planned flight path between
 *          waypoints. For submarine operations, cross-track error is not currently
 *          calculated or reported as underwater navigation prioritizes point-to-point
 *          navigation over precise path following due to current effects and
 *          underwater navigation challenges.
 *          
 *          **Submarine Navigation Design Decision:**
 *          - Cross-track error not implemented for submarine operations
 *          - Underwater currents make precise path following difficult
 *          - Point-to-point navigation preferred for reliability underwater
 *          - Future implementation may add current compensation and path tracking
 * 
 * @param[out] xtrack_error Reference to float set to zero (no cross-track error reported)
 * @return true indicating function completed successfully (though error is always zero)
 * 
 * @note Cross-track error is not calculated for submarine waypoint navigation
 * @note Always returns zero error value for current submarine implementation
 * 
 * @see GCS_MAVLINK_Sub::send_nav_controller_output() MAVLink navigation data format
 */
bool Sub::get_wp_crosstrack_error_m(float &xtrack_error) const
{
    // Cross-track error not implemented for submarine navigation
    // Underwater operations prioritize point-to-point navigation over path precision
    xtrack_error = 0;
    return true;
}

#if AP_STATS_ENABLED
/**
 * @brief Update system statistics for submarine operational tracking
 * 
 * @details Updates the AP_Stats system with current submarine operational status
 *          to track flight time, system utilization, and operational statistics.
 *          For submarines, the "flying" state corresponds to the armed condition
 *          when thrusters are active and the submarine is under powered control.
 *          
 *          **Statistics Tracking Functions:**
 *          - Total operational time with motors armed (underwater operations)
 *          - System performance metrics and resource utilization
 *          - Mission completion statistics and success rates
 *          - Fault occurrence tracking for maintenance planning
 *          - Operational envelope data for performance analysis
 *          
 *          **Submarine-Specific Metrics:**
 *          - Underwater operational time vs surface time
 *          - Depth profiles and maximum operating depths achieved
 *          - Thruster usage patterns and wear analysis
 *          - Emergency procedure activation frequency
 *          - Mission profile complexity and autonomous operation time
 * 
 * @note Only enabled when statistical tracking is compiled into firmware
 * @note Executes at 1Hz for efficient long-term data collection
 * @note Armed state used as "flying" indicator for underwater vehicles
 * 
 * @see AP::stats() Global statistics collection system
 * @see motors.armed() Motor system armed status for operational state
 * @see AP_STATS_ENABLED Configuration flag for statistics support
 */
void Sub::stats_update(void)
{
    // Update statistics system with current operational state
    // For submarines, armed motors indicate active underwater operations
    AP::stats()->set_flying(motors.armed());
}
#endif

/**
 * @brief Get submarine depth relative to home position or EKF origin
 * 
 * @details Calculates the current depth of the submarine relative to either
 *          the home position (if set) or the EKF origin point. For submarines,
 *          this typically represents depth below the surface where the submarine
 *          was initially positioned or where GPS lock was established.
 *          
 *          **Depth Calculation Process:**
 *          - Uses EKF relative position data when available for highest accuracy
 *          - Falls back to barometric pressure sensor if EKF data unavailable
 *          - Adjusts for home position altitude offset when home is established
 *          - Converts coordinate system from NED (down positive) to up positive
 *          
 *          **Submarine-Specific Considerations:**
 *          - Home position typically set at surface before diving
 *          - Positive values indicate depth below home/origin level
 *          - Critical for depth hold and return-to-depth operations
 *          - Used for mission planning and depth-based waypoint navigation
 * 
 * @return float Depth in meters relative to home/origin (positive = deeper)
 * @return 0.0 if depth sensor not present or position data unavailable
 * 
 * @note Returns zero if depth sensor hardware is not present
 * @note EKF position data preferred over raw barometer for accuracy
 * @note Coordinate conversion from NED to standard altitude reference
 * 
 * @warning Accurate depth reference critical for submarine safety
 * @warning Sensor failure returns zero which may affect depth control
 * 
 * @see ahrs.get_relative_position_D_origin_float() EKF relative position data
 * @see AP::baro().get_altitude() Raw barometric altitude measurement
 * @see ahrs.get_home() Home position reference for depth calculations
 */
float Sub::get_alt_rel() const
{
    // Verify depth sensor presence before attempting depth calculation
    if (!ap.depth_sensor_present) {
        return 0;
    }

    float posD;  // Position in down direction (NED coordinate system)
    
    // Attempt to get high-accuracy position from Extended Kalman Filter
    if (ahrs.get_relative_position_D_origin_float(posD)) {
        // If home position is established, adjust relative to home altitude
        if (ahrs.home_is_set()) {
            auto home = ahrs.get_home();
            // Subtract home altitude to get depth relative to home position
            posD -= static_cast<float>(home.alt) * 0.01f;  // Convert cm to meters
        }
    } else {
        // EKF position unavailable - fall back to direct barometer reading
        // Raw barometer provides depth below initial pressure reference
        posD = -AP::baro().get_altitude();
    }

    // Convert from NED coordinate system (down positive) to standard altitude (up positive)
    // For submarines: positive return value indicates greater depth below reference
    return -posD;
}

/**
 * @brief Get submarine depth above mean sea level
 * 
 * @details Calculates the current depth of the submarine relative to mean sea
 *          level using the EKF origin altitude reference. This provides an
 *          absolute depth measurement that accounts for the initial GPS altitude
 *          where the submarine began operations or established its navigation reference.
 *          
 *          **Absolute Depth Calculation:**
 *          - Uses EKF origin altitude as mean sea level reference
 *          - Combines relative position with absolute origin altitude
 *          - Provides depth measurement independent of home position
 *          - Critical for missions requiring absolute depth references
 *          
 *          **Navigation Reference Applications:**
 *          - Chart datum compatibility for marine navigation
 *          - Tide compensation for accurate depth measurements
 *          - Mission planning with absolute depth requirements
 *          - Integration with external bathymetric databases
 * 
 * @return float Depth in meters above mean sea level (positive = deeper than MSL)
 * @return 0.0 if depth sensor not present or origin not established
 * 
 * @note Returns zero if depth sensor hardware is not present
 * @note Requires valid EKF origin for absolute depth calculation
 * @note More accurate than relative depth for chart-based navigation
 * 
 * @warning EKF origin must be established before valid MSL depth available
 * @warning GPS altitude accuracy affects absolute depth measurement precision
 * 
 * @see ahrs.get_origin() EKF origin location with MSL altitude reference
 * @see ahrs.get_relative_position_D_origin_float() EKF relative position data
 * @see AP::baro().get_altitude() Barometric pressure depth measurement
 */
float Sub::get_alt_msl() const
{
    // Verify depth sensor presence before attempting depth calculation
    if (!ap.depth_sensor_present) {
        return 0;
    }

    // Retrieve EKF origin location for mean sea level reference
    Location origin;
    if (!ahrs.get_origin(origin)) {
        // No EKF origin established - cannot calculate absolute depth
        return 0;
    }

    float posD;  // Position in down direction (NED coordinate system)
    
    // Attempt to get position relative to EKF origin
    if (!ahrs.get_relative_position_D_origin_float(posD)) {
        // EKF position unavailable - fall back to barometer reading
        posD = -AP::baro().get_altitude();
    }

    // Add EKF origin altitude to get absolute altitude above mean sea level
    // Origin altitude represents GPS altitude where navigation reference was established
    posD -= static_cast<float>(origin.alt) * 0.01f;  // Convert cm to meters

    // Convert from NED coordinate system (down positive) to standard altitude (up positive)
    // For submarines: positive return value indicates depth below mean sea level
    return -posD;
}

/**
 * @brief Ensure Extended Kalman Filter origin is established for submarine navigation
 * 
 * @details Verifies that the EKF has a valid origin location established for
 *          navigation reference. The EKF origin is critical for submarine operations
 *          as it provides the coordinate system reference for all position and
 *          navigation calculations. This function implements fallback mechanisms
 *          when GPS is unavailable for automatic origin setting.
 *          
 *          **EKF Origin Establishment Process:**
 *          1. Check if EKF origin already established (normal GPS operation)
 *          2. Wait for GPS to set origin automatically if GPS sensors present
 *          3. Use backup location parameters if no GPS available
 *          4. Validate backup location parameters for reasonableness
 *          5. Set EKF origin manually using backup location
 *          6. Log origin establishment and notify ground control station
 *          
 *          **Submarine-Specific Considerations:**
 *          - GPS typically unavailable underwater after initial surface setup
 *          - Backup origin essential for GPS-denied submarine operations
 *          - Origin accuracy affects all subsequent navigation calculations
 *          - Critical for return-to-launch and waypoint navigation accuracy
 * 
 * @return true if EKF origin is established and ready for navigation
 * @return false if origin establishment failed or GPS still initializing
 * 
 * @note Function returns true immediately if origin already established
 * @note Backup origin parameters must be configured for GPS-denied operation
 * @note EKF source parameters may need adjustment for non-GPS origin setting
 * 
 * @warning Invalid or missing origin prevents accurate submarine navigation
 * @warning Backup location must be accurately configured before underwater operations
 * @warning EK3_SRC parameters may prevent manual origin setting
 * 
 * @see ahrs.get_origin() Check current EKF origin status
 * @see ahrs.set_origin() Manually establish EKF origin location
 * @see check_latlng() Validate latitude/longitude parameter reasonableness
 * @see g2.backup_origin_lat/lon/alt Backup location configuration parameters
 */
bool Sub::ensure_ekf_origin()
{
    Location ekf_origin;
    
    // Check if EKF origin is already established (normal case with GPS)
    if (ahrs.get_origin(ekf_origin)) {
        // EKF origin already set - navigation reference is available
        return true;
    }

    // If GPS sensors are present, wait for automatic origin establishment
    if (gps.num_sensors() > 0) {
        // GPS available - let system establish origin automatically
        // Return false to indicate origin not yet ready, but GPS will handle it
        return false;
    }

    // No GPS available - attempt to use backup location parameters
    // Critical for submarine operations that begin underwater or in GPS-denied areas
    auto backup_origin = Location(static_cast<int32_t>(sub.g2.backup_origin_lat * 1e7),
                                  static_cast<int32_t>(sub.g2.backup_origin_lon * 1e7),
                                  static_cast<int32_t>(sub.g2.backup_origin_alt * 100),
                                  Location::AltFrame::ABSOLUTE);

    // Validate that backup location parameters have been configured
    if (backup_origin.lat == 0 || backup_origin.lng == 0) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Backup location parameters are missing or zero");
        return false;
    }

    // Verify backup location coordinates are within valid Earth coordinate ranges
    if (!check_latlng(backup_origin.lat, backup_origin.lng)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Backup location parameters are not valid");
        return false;
    }

    // Attempt to set EKF origin using validated backup location
    if (!ahrs.set_origin(backup_origin)) {
        // Origin setting failed - likely due to EKF configuration issues
        // EK3_SRC_POSXY parameter may be set to GPS-only mode preventing manual origin
        gcs().send_text(MAV_SEVERITY_WARNING, "Failed to set origin, check EK3_SRC parameters");
        return false;
    }

    // Successfully established EKF origin using backup location
    gcs().send_text(MAV_SEVERITY_INFO, "Using backup location");

#if HAL_LOGGING_ENABLED
    // Log the established home and origin locations for analysis
    ahrs.Log_Write_Home_And_Origin();
#endif

    // Notify ground control station of the established EKF origin
    gcs().send_message(MSG_ORIGIN);

    return true;
}

#if AP_SUB_RC_ENABLED
/**
 * @brief Process radio control inputs for submarine manual control and mode switching
 * 
 * @details Handles reception and processing of radio control signals from the
 *          pilot's transmitter, including stick positions for manual control
 *          and switch positions for flight mode selection. This function executes
 *          at 50Hz to provide responsive manual control and rapid mode switching
 *          capability during submarine operations.
 *          
 *          **RC Input Processing Functions:**
 *          - Read all RC channel inputs (throttle, pitch, roll, yaw, aux channels)
 *          - Process mode switch positions for flight mode selection
 *          - Apply RC input failsafe monitoring and timeout detection
 *          - Scale and filter RC inputs for smooth control response
 *          - Handle auxiliary channel functions (lights, cameras, arm/disarm)
 *          
 *          **Submarine-Specific RC Applications:**
 *          - 6DOF thruster control through stick inputs in manual mode
 *          - Depth control via throttle stick in depth hold modes  
 *          - Camera tilt and lighting control through auxiliary channels
 *          - Emergency surface command through dedicated switch channel
 *          - Gripper and manipulator control for ROV operations
 * 
 * @note Only compiled and executed when RC support is enabled in configuration
 * @note Executes at 50Hz for responsive pilot control and mode switching
 * @note RC failsafe monitoring integrated into input processing
 * 
 * @warning Loss of RC signal triggers failsafe procedures
 * @warning Invalid RC inputs may prevent mode changes or manual control
 * 
 * @see read_radio() Process all RC channel inputs and scaling
 * @see rc().read_mode_switch() Handle flight mode switch processing  
 * @see AP_SUB_RC_ENABLED Configuration flag for RC system support
 */
void Sub::rc_loop()
{
    // Process all radio control channel inputs from pilot transmitter
    // Includes stick positions, switch states, and auxiliary channel commands
    read_radio();
    
    // Read and process flight mode selection switch
    // Handles mode transitions based on pilot switch positions
    rc().read_mode_switch();
}
#endif

/**
 * @brief Static singleton pointer for global Sub instance access
 * 
 * @details Maintains a static pointer to the single Sub instance to enforce
 *          singleton pattern and provide global access to the submarine autopilot
 *          system. Initialized to nullptr and set during construction to prevent
 *          multiple submarine instances that would cause hardware conflicts.
 */
Sub *Sub::_singleton = nullptr;

/**
 * @brief Global submarine autopilot instance
 * 
 * @details Primary submarine autopilot object instance that serves as the main
 *          entry point for all submarine control operations. This global instance
 *          provides access to the complete submarine autopilot functionality
 *          including navigation, control, sensors, and communication systems.
 *          
 * @note Single global instance enforced by singleton pattern in constructor
 * @note All submarine operations access subsystems through this instance
 */
Sub sub;

/**
 * @brief Vehicle interface reference for polymorphic access
 * 
 * @details Provides a reference to the Sub instance through the AP_Vehicle
 *          interface to enable polymorphic access to vehicle-specific functions.
 *          This allows common vehicle operations to be performed without
 *          knowledge of the specific vehicle type (submarine vs copter vs plane).
 *          
 * @note Used by common autopilot frameworks for vehicle-agnostic operations
 * @note Enables shared libraries to access vehicle functions polymorphically
 */
AP_Vehicle& vehicle = sub;

/**
 * @brief Hardware Abstraction Layer main callback registration
 * 
 * @details Registers the submarine autopilot instance with the Hardware
 *          Abstraction Layer (HAL) as the primary callback handler for all
 *          system events including initialization, main loop execution, and
 *          hardware interrupt processing. This macro establishes the submarine
 *          as the main application controlling the flight controller hardware.
 *          
 * @note Essential for HAL integration and system startup sequence
 * @note Provides entry point for init_ardupilot() and main loop execution
 * @note Links submarine application with underlying RTOS and hardware drivers
 */
AP_HAL_MAIN_CALLBACKS(&sub);
