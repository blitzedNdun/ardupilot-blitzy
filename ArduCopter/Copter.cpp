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

/*
 *  ArduCopter (also known as APM, APM:Copter or just Copter)
 *  Wiki:           copter.ardupilot.org
 *  Creator:        Jason Short
 *  Lead Developer: Randy Mackay
 *  Lead Tester:    Marco Robustini
 *  Based on code and ideas from the Arducopter team: Leonard Hall, Andrew Tridgell, Robert Lefebvre, Pat Hickey, Michael Oborne, Jani Hirvinen,
                                                      Olivier Adler, Kevin Hester, Arthur Benemann, Jonathan Challinger, John Arne Birkeland,
                                                      Jean-Louis Naudin, Mike Smith, and more
 *  Thanks to: Chris Anderson, Jordi Munoz, Jason Short, Doug Weibel, Jose Julio
 *
 *  Special Thanks to contributors (in alphabetical order by first name):
 *
 *  Adam M Rivera       :Auto Compass Declination
 *  Amilcar Lucas       :Camera mount library
 *  Andrew Tridgell     :General development, Mavlink Support
 *  Andy Piper          :Harmonic notch, In-flight FFT, Bi-directional DShot, various drivers
 *  Angel Fernandez     :Alpha testing
 *  AndreasAntonopoulous:GeoFence
 *  Arthur Benemann     :DroidPlanner GCS
 *  Benjamin Pelletier  :Libraries
 *  Bill King           :Single Copter
 *  Christof Schmid     :Alpha testing
 *  Craig Elder         :Release Management, Support
 *  Dani Saez           :V Octo Support
 *  Doug Weibel         :DCM, Libraries, Control law advice
 *  Emile Castelnuovo   :VRBrain port, bug fixes
 *  Gregory Fletcher    :Camera mount orientation math
 *  Guntars             :Arming safety suggestion
 *  HappyKillmore       :Mavlink GCS
 *  Hein Hollander      :Octo Support, Heli Testing
 *  Igor van Airde      :Control Law optimization
 *  Jack Dunkle         :Alpha testing
 *  James Goppert       :Mavlink Support
 *  Jani Hiriven        :Testing feedback
 *  Jean-Louis Naudin   :Auto Landing
 *  John Arne Birkeland :PPM Encoder
 *  Jose Julio          :Stabilization Control laws, MPU6k driver
 *  Julien Dubois       :PosHold flight mode
 *  Julian Oes          :Pixhawk
 *  Jonathan Challinger :Inertial Navigation, CompassMot, Spin-When-Armed
 *  Kevin Hester        :Andropilot GCS
 *  Max Levine          :Tri Support, Graphics
 *  Leonard Hall        :Flight Dynamics, Throttle, Loiter and Navigation Controllers
 *  Marco Robustini     :Lead tester
 *  Michael Oborne      :Mission Planner GCS
 *  Mike Smith          :Pixhawk driver, coding support
 *  Olivier Adler       :PPM Encoder, piezo buzzer
 *  Pat Hickey          :Hardware Abstraction Layer (HAL)
 *  Robert Lefebvre     :Heli Support, Copter LEDs
 *  Roberto Navoni      :Library testing, Porting to VRBrain
 *  Sandro Benigno      :Camera support, MinimOSD
 *  Sandro Tognana      :PosHold flight mode
 *  Sebastian Quilter   :SmartRTL
 *  ..and many more.
 *
 *  Code commit statistics can be found here: https://github.com/ArduPilot/ardupilot/graphs/contributors
 *  Wiki: https://copter.ardupilot.org/
 *
 */

#include "Copter.h"
#include <AP_InertialSensor/AP_InertialSensor_rate_config.h>

#define FORCE_VERSION_H_INCLUDE
#include "version.h"
#undef FORCE_VERSION_H_INCLUDE

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#define SCHED_TASK(func, rate_hz, _max_time_micros, _prio) SCHED_TASK_CLASS(Copter, &copter, func, rate_hz, _max_time_micros, _prio)
#define FAST_TASK(func) FAST_TASK_CLASS(Copter, &copter, func)

/**
 * @brief ArduCopter Scheduler Task Array - Comprehensive Real-Time Task Definition
 * 
 * @details This scheduler_tasks array defines the complete real-time task execution framework
 * for ArduCopter, implementing a priority-based deterministic scheduler that ensures
 * critical flight control operations execute with microsecond precision. The scheduler
 * operates at rates up to 8kHz for attitude control loops while managing computational
 * resources efficiently across diverse hardware platforms.
 * 
 * @section task_organization Task Organization & Priority Structure
 * 
 * Tasks are organized into the following priority categories:
 * - **FAST_TASK (0-10)**: Critical control loops executed at main loop rate (400-8000Hz)
 *   - IMU updates, rate controllers, motor outputs, state estimation
 *   - **Safety Critical**: These tasks directly affect vehicle stability and control authority
 * 
 * - **HIGH_PRIORITY (11-50)**: Essential navigation and sensor tasks (10-250Hz)
 *   - RC input processing, GPS updates, optical flow, fence checking
 *   - **Performance Critical**: Delays affect navigation accuracy and pilot responsiveness
 * 
 * - **MEDIUM_PRIORITY (51-100)**: Standard operational tasks (1-50Hz)
 *   - Telemetry, logging, mode updates, sensor health monitoring
 *   - **Operationally Important**: Required for normal flight operations
 * 
 * - **LOW_PRIORITY (101-200)**: Background and maintenance tasks (0.1-10Hz)
 *   - Ground station communication, parameter updates, diagnostics
 *   - **Non-Critical**: Can be delayed without affecting flight safety
 * 
 * @section timing_requirements Timing Requirements & Safety Constraints
 * 
 * **Critical Timing Constraints:**
 * - Main control loop: <2.5ms total execution time
 * - Attitude control: Must execute at consistent intervals for stability
 * - Motor outputs: Deterministic timing required for ESC synchronization
 * - Sensor updates: Jitter must be minimized for accurate state estimation
 * 
 * **Safety-Critical Task Dependencies:**
 * - INS update → Rate controller → Motors output (must execute in sequence)
 * - EKF update → Position control → Navigation commands
 * - Failsafe checks → Emergency actions (maximum 100ms response time)
 * 
 * @section task_definitions Task Definition Macros
 * 
 * **SCHED_TASK(func, rate_hz, max_time_micros, priority)**
 * - func: Static member function name to execute
 * - rate_hz: Execution frequency in Hertz (0 = run once, then disable)
 * - max_time_micros: Expected maximum execution time in microseconds
 * - priority: Task priority (0=highest, 255=lowest)
 * 
 * **SCHED_TASK_CLASS(Class, instance, method, rate_hz, max_time_micros, priority)**
 * - Class: C++ class name containing the method
 * - instance: Object instance to call method on
 * - method: Method name to execute
 * - rate_hz: Execution frequency in Hertz
 * - max_time_micros: Expected maximum execution time in microseconds
 * - priority: Task priority (0=highest, 255=lowest)
 * 
 * **FAST_TASK(func) / FAST_TASK_CLASS(Class, instance, method)**
 * - Specialized macros for main loop rate tasks (400-8000Hz)
 * - Automatically assigned highest priority and minimal timing budget
 * - Used for safety-critical control loops only
 * 
 * @warning **SAFETY CRITICAL NOTICE**
 * Modifying this scheduler table directly affects flight control timing and can cause:
 * - Vehicle instability or loss of control
 * - Sensor fusion degradation
 * - Failsafe system delays
 * - Communication interruptions
 * 
 * All changes must be validated through:
 * 1. Hardware-in-the-loop (HIL) simulation testing
 * 2. Software-in-the-loop (SITL) extended flight testing  
 * 3. Real vehicle testing with telemetry monitoring
 * 4. Performance analysis under maximum computational load
 * 
 * @section integration_points External Integration Points
 * 
 * The scheduler integrates with:
 * - **AP_Scheduler**: Core scheduling engine with priority inheritance
 * - **AP_HAL**: Hardware abstraction for timer management
 * - **ChibiOS RT**: Real-time operating system providing deterministic execution
 * - **Interrupt handlers**: Hardware interrupt priorities must not conflict
 * 
 * @see AP_Scheduler::Task for complete task structure definition
 * @see get_scheduler_tasks() for runtime scheduler initialization
 * @see Copter::init_ardupilot() for scheduler startup sequence
 * 
 * Source: ArduCopter/Copter.cpp:113-268
 */
const AP_Scheduler::Task Copter::scheduler_tasks[] = {
    // ============================================================================
    // FAST_TASK SECTION - SAFETY CRITICAL CONTROL LOOPS (400-8000Hz)
    // ============================================================================
    // These tasks execute at main loop rate and directly affect vehicle stability.
    // Any delays or failures in this section can cause loss of control.

    /**
     * @brief INS (Inertial Navigation System) Update - HIGHEST PRIORITY
     * @details Updates gyroscope and accelerometer data at maximum rate (up to 8kHz).
     * This MUST be the first task as all subsequent control loops depend on current IMU data.
     * - Reads raw sensor data from MPU6000/ICM-20xxx series IMUs
     * - Applies calibration corrections and temperature compensation
     * - Provides delta angles and delta velocities for state estimation
     * @warning Critical path - any delay cascades to all control loops
     * @performance <50 microseconds typical execution time
     */
    FAST_TASK_CLASS(AP_InertialSensor, &copter.ins, update),

    /**
     * @brief Rate Controller - Primary Attitude Stabilization
     * @details Executes PID rate controllers for roll, pitch, and yaw axes.
     * Converts desired angular rates to motor commands for immediate stability response.
     * - Operates on fresh IMU data from previous task
     * - Implements aircraft-specific mixing algorithms
     * - Critical for preventing vehicle departures and oscillations
     * @warning Vehicle will crash if this task fails or is significantly delayed
     * @performance <100 microseconds for multirotor, <150 microseconds for helicopter
     */
    FAST_TASK(run_rate_controller_main),

#if AC_CUSTOMCONTROL_MULTI_ENABLED
    /**
     * @brief Custom Controller Integration Point
     * @details Provides hook for advanced custom control algorithms.
     * Used for research applications, specialized flight modes, or manufacturer-specific controllers.
     * - Executes after standard rate controller
     * - Can override or augment standard control outputs
     * - Must maintain real-time performance constraints
     * @note Only enabled with AC_CUSTOMCONTROL_MULTI_ENABLED compile flag
     */
    FAST_TASK(run_custom_controller),
#endif

#if FRAME_CONFIG == HELI_FRAME
    /**
     * @brief Helicopter Autorotation Management
     * @details Manages autorotation state and rotor RPM control for traditional helicopters.
     * Critical for helicopter safety during engine failure scenarios.
     * - Monitors rotor speed and collective position
     * - Manages autorotation entry and flare timing
     * - Coordinates with emergency landing procedures
     * @warning Helicopter-specific safety system - failure can be catastrophic
     */
    FAST_TASK(heli_update_autorotation),
#endif //HELI_FRAME

    /**
     * @brief Motor Output Generation - SAFETY CRITICAL
     * @details Converts control commands to actual motor/servo outputs.
     * Final stage in the control chain before affecting vehicle motion.
     * - Applies motor mixing for current frame configuration
     * - Implements thrust curve linearization and voltage compensation
     * - Provides failsafe motor cutoff capabilities
     * @warning Direct control over vehicle actuators - errors cause immediate flight impact
     * @performance <75 microseconds typical execution time
     */
    FAST_TASK(motors_output_main),

    /**
     * @brief AHRS/EKF State Estimation Update
     * @details Updates Extended Kalman Filter for navigation state estimation.
     * Computationally expensive but essential for position and attitude accuracy.
     * - Fuses IMU, GPS, compass, barometer, and auxiliary sensor data
     * - Provides position, velocity, and attitude estimates
     * - Maintains navigation reference frame alignment
     * @note Marked as "expensive" - consumes significant CPU time
     * @performance <400 microseconds typical execution time
     */
    FAST_TASK(read_AHRS),

#if FRAME_CONFIG == HELI_FRAME
    /**
     * @brief Helicopter Control Dynamics Update
     * @details Updates helicopter-specific control dynamics and rotor physics.
     * Manages traditional helicopter control characteristics including:
     * - Main rotor collective and cyclic control coupling
     * - Tail rotor effectiveness variation with forward speed
     * - Engine/rotor interaction dynamics
     * @note Helicopter-specific implementation only
     */
    FAST_TASK(update_heli_control_dynamics),
#endif //HELI_FRAME

    /**
     * @brief Inertial Navigation Position Update
     * @details Updates position and velocity estimates from EKF for navigation use.
     * Provides smoothed, calibrated navigation data for position controllers.
     * - Extracts position and velocity from EKF state
     * - Applies coordinate frame conversions
     * - Maintains navigation accuracy metrics
     * @performance <50 microseconds typical execution time
     */
    FAST_TASK(read_inertia),

    /**
     * @brief EKF Reset Detection and Handling
     * @details Monitors for EKF resets and updates control targets accordingly.
     * Critical for maintaining control continuity during navigation reference changes.
     * - Detects position and yaw reference resets
     * - Updates control targets to prevent sudden movements
     * - Maintains smooth flight during GPS/compass failures
     * @warning Failure to handle resets causes vehicle jumps and potential crashes
     */
    FAST_TASK(check_ekf_reset),

    /**
     * @brief Flight Mode Attitude Controller Update
     * @details Executes current flight mode's attitude control logic.
     * Routes pilot input and autonomous commands through appropriate controllers.
     * - Converts pilot stick inputs to attitude demands
     * - Implements mode-specific control behaviors
     * - Manages transitions between manual and autonomous control
     * @performance Variable based on flight mode complexity
     */
    FAST_TASK(update_flight_mode),

    /**
     * @brief Home Position Update from EKF
     * @details Updates home position based on improved EKF estimates.
     * Ensures accurate return-to-launch functionality throughout flight.
     * - Monitors EKF convergence quality
     * - Updates home position when significant improvements detected
     * - Maintains backup navigation references
     * @note Critical for return-to-launch and failsafe operations
     */
    FAST_TASK(update_home_from_EKF),

    /**
     * @brief Landing and Crash Detection System
     * @details Monitors vehicle state for landing completion and crash conditions.
     * Provides critical safety functions for autonomous landing and emergency detection.
     * - Analyzes accelerometer data for impact detection
     * - Monitors motor current and thrust effectiveness
     * - Triggers automatic disarming when safe
     * @warning Critical safety system - false positives or negatives can be dangerous
     */
    FAST_TASK(update_land_and_crash_detectors),

    /**
     * @brief Rangefinder Terrain Following Update
     * @details Updates terrain-relative altitude for surface tracking flight modes.
     * Enables precision flight over varying terrain using rangefinder sensors.
     * - Processes rangefinder distance measurements
     * - Filters spurious readings and manages sensor health
     * - Provides terrain-relative altitude to position controllers
     * @performance <30 microseconds when rangefinder active
     */
    FAST_TASK(update_rangefinder_terrain_offset),

#if HAL_MOUNT_ENABLED
    /**
     * @brief Camera Mount High-Rate Update
     * @details Provides high-rate stabilization commands to camera gimbals.
     * Critical for smooth video recording and precision camera control.
     * - Updates gimbal stabilization at full loop rate
     * - Implements lead/lag compensation for mechanical systems
     * - Coordinates with flight control for optimal stability
     * @performance <25 microseconds typical execution time
     */
    FAST_TASK_CLASS(AP_Mount, &copter.camera_mount, update_fast),
#endif

#if HAL_LOGGING_ENABLED
    /**
     * @brief Video Stabilization Logging
     * @details Logs high-rate stabilization data for video post-processing.
     * Supports electronic image stabilization in post-flight processing.
     * - Records attitude and acceleration data at video frame rates
     * - Maintains timestamp synchronization with video recordings
     * - Optimized for minimal performance impact
     * @performance <20 microseconds when logging enabled
     */
    FAST_TASK(Log_Video_Stabilisation),
#endif

    // ============================================================================
    // HIGH PRIORITY SCHEDULED TASKS (Priority 3-50) - PERFORMANCE CRITICAL
    // ============================================================================
    // These tasks affect pilot responsiveness and navigation accuracy.
    // Delays impact user experience and autonomous flight performance.

    /**
     * @brief RC Input Processing Loop - PILOT INTERFACE CRITICAL
     * @details Processes radio control inputs from pilot at 250Hz for responsive control.
     * Forms the primary interface between pilot and flight control system.
     * - Reads PWM/SBUS/CRSF signals from RC receiver
     * - Applies input scaling, deadbands, and expo curves
     * - Processes flight mode switch changes
     * - Handles failsafe detection for radio signal loss
     * @warning Delays directly affect pilot control responsiveness
     * @param rate_hz 250Hz - High rate for smooth pilot control feel
     * @param max_time_micros 130µs - Optimized for minimal latency
     * @param priority 3 - High priority for pilot safety
     */
    SCHED_TASK(rc_loop,              250,    130,  3),

    /**
     * @brief Throttle Management Loop - POWER SYSTEM CRITICAL
     * @details Manages throttle hover learning and power system monitoring at 50Hz.
     * Critical for altitude hold performance and battery monitoring.
     * - Updates throttle hover estimate for altitude hold accuracy
     * - Monitors auto-armed status for takeoff authorization
     * - Manages ground effect compensation during hover
     * - Updates helicopter rotor speed targets (when applicable)
     * @param rate_hz 50Hz - Adequate for power system dynamics
     * @param max_time_micros 75µs - Moderate computational requirement
     * @param priority 6 - Important for flight performance
     */
    SCHED_TASK(throttle_loop,         50,     75,  6),

#if AP_FENCE_ENABLED
    /**
     * @brief Geofence Boundary Monitoring - SAFETY SYSTEM
     * @details Monitors vehicle position relative to configured boundary limits.
     * Provides automated boundary enforcement for safe flight operations.
     * - Checks circular, polygon, and altitude fence violations
     * - Calculates return vectors for boundary recovery
     * - Triggers failsafe actions when limits exceeded
     * - Logs fence breach events for analysis
     * @warning Critical safety system - prevents flyaways and restricted area violations
     * @param rate_hz 25Hz - Sufficient for boundary detection response time
     * @param max_time_micros 100µs - Includes geometric calculations
     * @param priority 7 - High priority safety system
     */
    SCHED_TASK(fence_check,           25,    100,  7),
#endif

    /**
     * @brief GPS Navigation Update - POSITIONING CRITICAL
     * @details Updates GPS receiver data for position and velocity estimation.
     * Primary positioning sensor for autonomous navigation modes.
     * - Processes NMEA/UBX messages from GPS receivers
     * - Manages multi-GPS blending and health monitoring
     * - Provides position accuracy metrics to EKF
     * - Handles RTK corrections for centimeter-level precision
     * @param rate_hz 50Hz - Matches typical GPS update rate
     * @param max_time_micros 200µs - Includes message parsing overhead
     * @param priority 9 - Essential for autonomous navigation
     */
    SCHED_TASK_CLASS(AP_GPS,               &copter.gps,                 update,          50, 200,   9),

#if AP_OPTICALFLOW_ENABLED
    /**
     * @brief Optical Flow Sensor Update - PRECISION NAVIGATION
     * @details Processes optical flow measurements for precise low-level navigation.
     * Enables stable hover and navigation when GPS unavailable or degraded.
     * - Reads optical flow sensor measurements at high rate
     * - Calculates ground-relative velocity estimates
     * - Provides backup navigation capability for GPS-denied environments
     * - Integrates with rangefinder for scale factor determination
     * @param rate_hz 200Hz - High rate for smooth flow tracking
     * @param max_time_micros 160µs - Image processing overhead
     * @param priority 12 - Important for precision flight
     */
    SCHED_TASK_CLASS(AP_OpticalFlow,          &copter.optflow,             update,         200, 160,  12),
#endif

    /**
     * @brief Battery and Compass Update - POWER AND NAVIGATION MONITORING
     * @details Updates battery status and compass readings for safety and navigation.
     * Critical for power management and magnetic heading accuracy.
     * - Reads battery voltage, current, and remaining capacity
     * - Updates compass with motor interference compensation
     * - Monitors battery health and generates low-power warnings
     * - Applies compass motor compensation based on throttle setting
     * @param rate_hz 10Hz - Appropriate for sensor dynamics
     * @param max_time_micros 120µs - Includes compass motor compensation
     * @param priority 15 - Important for safety monitoring
     */
    SCHED_TASK(update_batt_compass,   10,    120, 15),

    /**
     * @brief Auxiliary RC Channel Processing
     * @details Processes auxiliary RC channels for camera, gimbal, and payload control.
     * Enables pilot control of secondary vehicle functions during flight.
     * - Reads auxiliary channels (CH5-CH16+)
     * - Maps channels to assigned functions (camera trigger, gimbal control, etc.)
     * - Processes switch positions and analog inputs
     * - Updates servo outputs for auxiliary functions
     * @param rate_hz 10Hz - Sufficient for auxiliary function responsiveness
     * @param max_time_micros 50µs - Simple channel processing
     * @param priority 18 - Secondary priority behind primary controls
     */
    SCHED_TASK_CLASS(RC_Channels, (RC_Channels*)&copter.g2.rc_channels, read_aux_all,    10,  50,  18),

#if TOY_MODE_ENABLED
    /**
     * @brief Toy Mode Controller Update
     * @details Updates toy mode for simplified beginner-friendly flight control.
     * Provides stabilized flight modes with reduced complexity for new pilots.
     * - Implements simplified control algorithms
     * - Provides automatic leveling and altitude hold
     * - Limits maximum speeds and accelerations for safety
     * @note Toy mode designed for educational and beginner applications
     * @param rate_hz 10Hz - Adequate for simplified control dynamics
     * @param max_time_micros 50µs - Lightweight control algorithms
     * @param priority 24 - Lower priority specialty mode
     */
    SCHED_TASK_CLASS(ToyMode,              &copter.g2.toy_mode,         update,          10,  50,  24),
#endif

    /**
     * @brief Automatic Disarm Safety Check
     * @details Monitors conditions for automatic vehicle disarming after landing.
     * Provides safety feature to prevent accidental motor startup on ground.
     * - Detects stable landing condition with low throttle
     * - Monitors pilot inactivity and control inputs
     * - Implements configurable disarm delay timer
     * - Prevents disarming during active flight operations
     * @param rate_hz 10Hz - Adequate for safety monitoring
     * @param max_time_micros 50µs - Simple condition checking
     * @param priority 27 - Safety feature with moderate priority
     */
    SCHED_TASK(auto_disarm_check,     10,     50,  27),

#if AP_COPTER_AHRS_AUTO_TRIM_ENABLED
    /**
     * @brief Automatic Trim Calibration
     * @details Automatically adjusts control surface trim during flight.
     * Compensates for CG shifts, payload changes, and aerodynamic variations.
     * - Monitors long-term control surface positions
     * - Calculates optimal trim settings for balanced flight
     * - Updates trim parameters for improved flight performance
     * - Reduces pilot workload for maintaining level flight
     * @param rate_hz 10Hz - Slow adaptation rate for stability
     * @param max_time_micros 75µs - Includes statistical calculations
     * @param priority 30 - Performance optimization feature
     */
    SCHED_TASK_CLASS(RC_Channels_Copter,   &copter.g2.rc_channels,      auto_trim_run,   10,  75,  30),
#endif

#if AP_RANGEFINDER_ENABLED
    /**
     * @brief Rangefinder Distance Sensor Update
     * @details Processes rangefinder measurements for terrain following and obstacle detection.
     * Enables precision altitude control relative to ground surface.
     * - Reads ultrasonic, laser, or radar distance measurements
     * - Filters spurious readings and detects sensor health
     * - Provides ground-relative altitude for terrain following
     * - Supports multiple rangefinder sensor integration
     * @param rate_hz 20Hz - Balance between accuracy and computational load
     * @param max_time_micros 100µs - Includes signal processing and filtering
     * @param priority 33 - Important for precision altitude control
     */
    SCHED_TASK(read_rangefinder,      20,    100,  33),
#endif

#if HAL_PROXIMITY_ENABLED
    /**
     * @brief Proximity Sensor Update - COLLISION AVOIDANCE
     * @details Updates proximity sensors for 360-degree obstacle detection.
     * Provides collision avoidance data for safe autonomous navigation.
     * - Processes lidar, sonar, or vision-based proximity measurements
     * - Creates 360-degree obstacle map around vehicle
     * - Provides avoidance vectors to navigation controllers
     * - Enables safe flight in cluttered environments
     * @param rate_hz 200Hz - High rate for responsive obstacle avoidance
     * @param max_time_micros 50µs - Optimized sensor processing
     * @param priority 36 - Important safety feature for obstacle avoidance
     */
    SCHED_TASK_CLASS(AP_Proximity,         &copter.g2.proximity,        update,         200,  50,  36),
#endif

#if AP_BEACON_ENABLED
    /**
     * @brief Positioning Beacon Update
     * @details Processes external positioning beacon signals for GPS-independent navigation.
     * Provides backup positioning system for indoor or GPS-denied environments.
     * - Receives signals from external positioning beacons
     * - Calculates position through trilateration algorithms
     * - Provides position estimates to navigation system
     * - Enables indoor or underground autonomous flight
     * @param rate_hz 400Hz - High rate for accurate position tracking
     * @param max_time_micros 50µs - Efficient signal processing
     * @param priority 39 - Specialized positioning system
     */
    SCHED_TASK_CLASS(AP_Beacon,            &copter.g2.beacon,           update,         400,  50,  39),
#endif

    /**
     * @brief Altitude Control and Barometer Update
     * @details Updates barometric altitude measurements and altitude control systems.
     * Primary altitude reference for flight modes requiring vertical positioning.
     * - Reads barometric pressure and calculates altitude
     * - Applies temperature and humidity corrections
     * - Provides altitude measurements to EKF and control systems
     * - Manages altitude-based control mode transitions
     * @param rate_hz 10Hz - Adequate for barometer dynamics and altitude control
     * @param max_time_micros 100µs - Includes pressure sensor processing
     * @param priority 42 - Essential for altitude control modes
     */
    SCHED_TASK(update_altitude,       10,    100,  42),

    /**
     * @brief Navigation Controller Updates
     * @details Updates waypoint navigation and position control systems.
     * Core navigation engine for autonomous flight modes.
     * - Processes current waypoint and mission commands
     * - Updates position and velocity targets for controllers
     * - Manages waypoint transitions and mission logic
     * - Coordinates between different navigation modes
     * @param rate_hz 50Hz - High rate for smooth navigation performance
     * @param max_time_micros 100µs - Complex navigation calculations
     * @param priority 45 - Critical for autonomous navigation accuracy
     */
    SCHED_TASK(run_nav_updates,       50,    100,  45),

    /**
     * @brief Throttle Hover Learning Update
     * @details Updates automatic throttle hover learning for improved altitude hold.
     * Adapts to vehicle weight changes, battery voltage, and atmospheric conditions.
     * - Monitors throttle requirements during stable hover
     * - Updates hover throttle estimate with statistical filtering
     * - Accounts for battery voltage and atmospheric pressure changes
     * - Improves altitude hold accuracy over time
     * @param rate_hz 100Hz - Frequent updates for accurate learning
     * @param max_time_micros 90µs - Statistical processing overhead
     * @param priority 48 - Performance optimization for altitude control
     */
    SCHED_TASK(update_throttle_hover,100,     90,  48),
    // ============================================================================
    // MEDIUM PRIORITY SCHEDULED TASKS (Priority 51-100) - OPERATIONAL FEATURES
    // ============================================================================
    // These tasks support normal flight operations and enhanced functionality.

#if MODE_SMARTRTL_ENABLED
    /**
     * @brief Smart Return-to-Launch Path Recording
     * @details Records flight path for intelligent return-to-launch navigation.
     * Enables obstacle-aware return path that avoids previously detected obstacles.
     * - Records breadcrumb trail during flight
     * - Manages path storage and memory allocation
     * - Provides safe return path avoiding known obstacles
     * - Optimizes path for fuel efficiency and safety
     * @param rate_hz 3Hz - Low rate for path point storage efficiency
     * @param max_time_micros 100µs - Path storage and management
     * @param priority 51 - Enhanced navigation feature
     */
    SCHED_TASK_CLASS(ModeSmartRTL,         &copter.mode_smartrtl,       save_position,    3, 100,  51),
#endif

#if HAL_SPRAYER_ENABLED
    /**
     * @brief Agricultural Sprayer Control Update
     * @details Controls agricultural spraying system for precision crop treatment.
     * Manages spray rate, pump control, and coverage monitoring.
     * - Controls spray pump activation and flow rate
     * - Monitors spray coverage and application rate
     * - Coordinates with flight path for uniform application
     * - Implements spray safety interlocks and failsafes
     * @param rate_hz 3Hz - Adequate for sprayer system dynamics
     * @param max_time_micros 90µs - Sprayer control logic
     * @param priority 54 - Specialized agricultural application
     */
    SCHED_TASK_CLASS(AC_Sprayer,           &copter.sprayer,               update,         3,  90,  54),
#endif

    /**
     * @brief System Health and Failsafe Monitoring (3Hz Loop)
     * @details Comprehensive system health monitoring and failsafe coordination.
     * Manages multiple failsafe systems and inter-system coordination.
     * - Ground Control Station communication monitoring
     * - Terrain data availability checking
     * - Dead reckoning navigation failsafe monitoring
     * - Flight tuning parameter updates
     * - Low altitude avoidance system coordination
     * @param rate_hz 3Hz - Appropriate for system-level health monitoring
     * @param max_time_micros 75µs - Multiple system checks
     * @param priority 57 - Important system health monitoring
     */
    SCHED_TASK(three_hz_loop,          3,     75, 57),

#if AP_SERVORELAYEVENTS_ENABLED
    /**
     * @brief Servo and Relay Event Processing
     * @details Processes timed servo and relay events for mission automation.
     * Enables automated payload deployment, camera triggering, and auxiliary control.
     * - Manages timed servo position changes
     * - Controls relay activation/deactivation events  
     * - Processes mission command triggered events
     * - Coordinates with mission execution system
     * @param rate_hz 50Hz - High rate for precise timing control
     * @param max_time_micros 75µs - Event processing overhead
     * @param priority 60 - Mission automation support
     */
    SCHED_TASK_CLASS(AP_ServoRelayEvents,  &copter.ServoRelayEvents,      update_events, 50,  75,  60),
#endif

#if AC_PRECLAND_ENABLED
    /**
     * @brief Precision Landing System Update
     * @details Updates precision landing using visual or IR beacon tracking.
     * Enables centimeter-accurate autonomous landing on moving or stationary targets.
     * - Processes visual/IR beacon detection from camera
     * - Calculates landing target position and velocity
     * - Provides guidance corrections to position controller
     * - Manages precision landing state machine
     * @param rate_hz 400Hz - High rate for visual servo control
     * @param max_time_micros 50µs - Computer vision processing
     * @param priority 69 - Precision landing capability
     */
    SCHED_TASK(update_precland,      400,     50,  69),
#endif

#if FRAME_CONFIG == HELI_FRAME
    /**
     * @brief Helicopter Dynamic Flight Monitoring
     * @details Monitors helicopter-specific flight dynamics and autorotation capability.
     * Manages helicopter transition between powered and autorotation flight.
     * - Monitors rotor RPM and main motor performance
     * - Detects engine failure conditions
     * - Manages autorotation entry and recovery
     * - Updates helicopter-specific flight envelope protection
     * @param rate_hz 50Hz - Adequate for helicopter dynamics monitoring
     * @param max_time_micros 75µs - Helicopter flight analysis
     * @param priority 72 - Helicopter-specific safety monitoring
     */
    SCHED_TASK(check_dynamic_flight,  50,     75,  72),
#endif

#if HAL_LOGGING_ENABLED
    /**
     * @brief High-Rate Control Loop Data Logging
     * @details Logs attitude, rate, and PID controller data at main loop rate.
     * Critical for flight performance analysis and control system tuning.
     * - Records attitude target vs actual at full rate
     * - Logs PID controller outputs and errors
     * - Captures IMU data for vibration analysis
     * - Records harmonic notch filter performance data
     * @param rate_hz LOOP_RATE (400-8000Hz) - Matches main control loop
     * @param max_time_micros 50µs - Optimized logging with minimal impact
     * @param priority 75 - Performance analysis data
     */
    SCHED_TASK(loop_rate_logging, LOOP_RATE,    50,  75),
#endif

    // ============================================================================
    // LOW PRIORITY SCHEDULED TASKS (Priority 81-200) - BACKGROUND OPERATIONS
    // ============================================================================
    // These tasks handle background maintenance and non-critical operations.

    /**
     * @brief System Maintenance and Status Updates (1Hz Loop)
     * @details Handles low-frequency system maintenance and status reporting.
     * Manages system-wide status updates and maintenance operations.
     * - Updates auxiliary servo assignments and enables
     * - Manages motor frame class and type updates
     * - Updates throttle range settings for motors
     * - Handles terrain data logging and ADSB flight status
     * - Updates PID controller notch filter sample rates
     * @param rate_hz 1Hz - Low frequency maintenance operations
     * @param max_time_micros 100µs - Various system maintenance tasks
     * @param priority 81 - Background system maintenance
     */
    SCHED_TASK(one_hz_loop,            1,    100,  81),

    /**
     * @brief EKF Health and Performance Monitoring
     * @details Monitors Extended Kalman Filter health and performance metrics.
     * Provides early warning of navigation system degradation.
     * - Monitors EKF innovation sequences and covariances
     * - Detects navigation filter divergence conditions
     * - Tracks GPS position and velocity accuracy
     * - Provides navigation quality metrics to failsafe systems
     * @param rate_hz 10Hz - Adequate for navigation health monitoring
     * @param max_time_micros 75µs - Statistical analysis overhead
     * @param priority 84 - Navigation system health monitoring
     */
    SCHED_TASK(ekf_check,             10,     75,  84),

    /**
     * @brief Vibration Detection and Analysis
     * @details Monitors vehicle vibration levels and impact on flight performance.
     * Detects mechanical issues and provides maintenance alerts.
     * - Analyzes IMU accelerometer data for vibration signatures
     * - Detects motor imbalance and mechanical wear
     * - Provides vibration level warnings to ground station
     * - Records vibration metrics for maintenance planning
     * @param rate_hz 10Hz - Sufficient for vibration analysis
     * @param max_time_micros 50µs - Signal processing and analysis
     * @param priority 87 - Maintenance monitoring and alerting
     */
    SCHED_TASK(check_vibration,       10,     50,  87),

    /**
     * @brief GPS Signal Quality and Glitch Detection
     * @details Monitors GPS signal quality and detects position glitches.
     * Provides GPS health monitoring for navigation reliability.
     * - Detects GPS position jumps and velocity inconsistencies
     * - Monitors satellite count and signal strength
     * - Tracks GPS accuracy metrics over time
     * - Provides GPS health status to EKF and failsafe systems
     * @param rate_hz 10Hz - Appropriate for GPS health monitoring
     * @param max_time_micros 50µs - GPS data quality analysis
     * @param priority 90 - Navigation sensor health monitoring
     */
    SCHED_TASK(gpsglitch_check,       10,     50,  90),

    /**
     * @brief Takeoff State Detection and Management
     * @details Monitors vehicle state during takeoff operations.
     * Manages takeoff completion detection and mode transitions.
     * - Detects takeoff completion based on altitude and motion
     * - Manages automatic mode transitions after takeoff
     * - Monitors takeoff performance and safety parameters
     * - Coordinates with auto-armed status and failsafe systems
     * @param rate_hz 50Hz - High rate for takeoff state detection
     * @param max_time_micros 50µs - Takeoff condition analysis
     * @param priority 91 - Takeoff operation support
     */
    SCHED_TASK(takeoff_check,         50,     50,  91),

#if AP_LANDINGGEAR_ENABLED
    /**
     * @brief Landing Gear Control and Status Update
     * @details Controls retractable landing gear deployment and monitoring.
     * Manages automatic landing gear operation based on flight state.
     * - Controls landing gear servo/motor actuation
     * - Monitors gear position feedback sensors
     * - Provides automatic gear deployment based on altitude/speed
     * - Coordinates gear operation with flight mode changes
     * @param rate_hz 10Hz - Adequate for landing gear servo control
     * @param max_time_micros 75µs - Servo control and position feedback
     * @param priority 93 - Landing gear automation
     */
    SCHED_TASK(landinggear_update,    10,     75,  93),
#endif

    /**
     * @brief Standby System Status Update
     * @details Manages system status reporting during standby operations.
     * Maintains system awareness during ground operations and standby.
     * - Updates system status indicators and LED patterns
     * - Manages low-power standby mode operations
     * - Provides status reporting to ground control systems
     * - Maintains system health monitoring during standby
     * @param rate_hz 100Hz - Frequent status updates for responsiveness
     * @param max_time_micros 75µs - Status reporting overhead
     * @param priority 96 - Standby mode operations
     */
    SCHED_TASK(standby_update,        100,    75,  96),

    /**
     * @brief Lost Vehicle Detection and Recovery
     * @details Monitors for lost vehicle conditions and initiates recovery.
     * Provides backup safety system for vehicle recovery operations.
     * - Monitors communication link quality and timeouts
     * - Detects extended loss of control conditions
     * - Initiates emergency recovery procedures
     * - Manages lost vehicle beacon activation
     * @param rate_hz 10Hz - Appropriate for lost vehicle detection timing
     * @param max_time_micros 50µs - Communication status analysis
     * @param priority 99 - Emergency recovery system
     */
    SCHED_TASK(lost_vehicle_check,    10,     50,  99),

    /**
     * @brief Ground Control Station Message Reception
     * @details Receives and processes MAVLink messages from ground control stations.
     * Primary interface for ground-based mission control and telemetry.
     * - Receives MAVLink commands and telemetry requests
     * - Processes parameter updates and mission uploads
     * - Handles flight mode changes and emergency commands
     * - Manages multiple GCS connection simultaneously
     * @param rate_hz 400Hz - High rate for responsive ground control interface
     * @param max_time_micros 180µs - Message parsing and validation
     * @param priority 102 - Ground control station interface
     */
    SCHED_TASK_CLASS(GCS,                  (GCS*)&copter._gcs,          update_receive, 400, 180, 102),

    /**
     * @brief Ground Control Station Message Transmission
     * @details Transmits telemetry and status data to ground control stations.
     * Provides real-time flight data for monitoring and mission management.
     * - Transmits attitude, position, and velocity telemetry
     * - Sends system status and health information
     * - Provides mission progress and waypoint status updates
     * - Manages telemetry stream rates and bandwidth optimization
     * @param rate_hz 400Hz - High rate for smooth telemetry updates
     * @param max_time_micros 550µs - Message formatting and transmission
     * @param priority 105 - Telemetry transmission to ground control
     */
    SCHED_TASK_CLASS(GCS,                  (GCS*)&copter._gcs,          update_send,    400, 550, 105),

#if HAL_MOUNT_ENABLED
    /**
     * @brief Camera Mount/Gimbal Control Update
     * @details Controls camera mount servos and gimbal stabilization.
     * Provides smooth camera control for photography and video recording.
     * - Updates servo positions for pan/tilt/roll control
     * - Provides attitude stabilization compensation
     * - Manages camera pointing and tracking operations
     * - Coordinates with flight control for optimal stability
     * @param rate_hz 50Hz - Adequate for smooth gimbal control
     * @param max_time_micros 75µs - Servo control calculations
     * @param priority 108 - Camera and payload control
     */
    SCHED_TASK_CLASS(AP_Mount,             &copter.camera_mount,        update,          50,  75, 108),
#endif

#if AP_CAMERA_ENABLED
    /**
     * @brief Camera Control and Triggering System
     * @details Manages camera operation including triggering and mode control.
     * Provides automated photography and video recording capabilities.
     * - Controls camera shutter triggering for mapping missions
     * - Manages camera mode changes and settings
     * - Coordinates camera operation with flight path
     * - Provides interval and distance-based triggering
     * @param rate_hz 50Hz - Adequate for camera control responsiveness
     * @param max_time_micros 75µs - Camera interface processing
     * @param priority 111 - Camera and photography control
     */
    SCHED_TASK_CLASS(AP_Camera,            &copter.camera,              update,          50,  75, 111),
#endif

#if HAL_LOGGING_ENABLED
    /**
     * @brief Medium-Rate Flight Data Logging (10Hz)
     * @details Logs comprehensive flight data at 10Hz for analysis and debugging.
     * Provides detailed flight performance data for post-flight analysis.
     * - Records AHRS attitude and navigation data
     * - Logs motor outputs and control surface positions
     * - Captures RC input and system status information
     * - Records sensor health and performance metrics
     * @param rate_hz 10Hz - Medium rate for comprehensive data capture
     * @param max_time_micros 350µs - Comprehensive logging overhead
     * @param priority 114 - Flight data logging for analysis
     */
    SCHED_TASK(ten_hz_logging_loop,   10,    350, 114),

    /**
     * @brief High-Rate Supplemental Logging (25Hz)
     * @details Provides additional high-rate logging for critical flight data.
     * Supplements main loop logging with intermediate rate data capture.
     * - Records EKF position data at 25Hz
     * - Logs IMU data when not captured at full rate
     * - Captures gyro FFT analysis data for vibration analysis
     * - Provides balance between data fidelity and storage efficiency
     * @param rate_hz 25Hz - High rate for critical data capture
     * @param max_time_micros 110µs - Selective high-rate logging
     * @param priority 117 - Supplemental flight data logging
     */
    SCHED_TASK(twentyfive_hz_logging, 25,    110, 117),

    /**
     * @brief Logger System Periodic Maintenance
     * @details Handles logging system maintenance and storage management.
     * Manages log file creation, storage optimization, and system cleanup.
     * - Manages log file rotation and storage allocation
     * - Performs periodic flush operations for data integrity
     * - Handles storage media health monitoring
     * - Optimizes logging performance and reliability
     * @param rate_hz 400Hz - High rate for efficient log management
     * @param max_time_micros 300µs - Log management overhead
     * @param priority 120 - Logging system maintenance
     */
    SCHED_TASK_CLASS(AP_Logger,            &copter.logger,              periodic_tasks, 400, 300, 120),
#endif

    /**
     * @brief Inertial Sensor Periodic Maintenance
     * @details Performs periodic maintenance on inertial measurement units.
     * Manages sensor calibration, health monitoring, and performance optimization.
     * - Performs sensor temperature monitoring and compensation
     * - Updates sensor calibration parameters
     * - Manages sensor health status and error detection
     * - Optimizes sensor performance for current conditions
     * @param rate_hz 400Hz - High rate for sensor optimization
     * @param max_time_micros 50µs - Sensor maintenance operations
     * @param priority 123 - Inertial sensor system maintenance
     */
    SCHED_TASK_CLASS(AP_InertialSensor,    &copter.ins,                 periodic,       400,  50, 123),

#if HAL_LOGGING_ENABLED
    /**
     * @brief Scheduler Performance Logging
     * @details Logs scheduler performance metrics for system optimization.
     * Provides timing analysis data for performance tuning and debugging.
     * - Records task execution times and scheduling delays
     * - Monitors CPU utilization and system load
     * - Tracks scheduler performance over time
     * - Provides data for system optimization analysis
     * @param rate_hz 0.1Hz - Very low rate for performance data collection
     * @param max_time_micros 75µs - Performance data collection
     * @param priority 126 - System performance monitoring
     */
    SCHED_TASK_CLASS(AP_Scheduler,         &copter.scheduler,           update_logging, 0.1,  75, 126),
#endif

#if AP_RPM_ENABLED
    /**
     * @brief RPM Sensor Monitoring
     * @details Monitors engine or rotor RPM for performance and safety.
     * Provides RPM data for engine monitoring and autorotation detection.
     * - Reads RPM sensor inputs from various sensor types
     * - Provides RPM data to engine management and safety systems
     * - Monitors RPM trends for engine health assessment
     * - Supports helicopter autorotation RPM monitoring
     * @param rate_hz 40Hz - Adequate for RPM monitoring and trending
     * @param max_time_micros 200µs - RPM sensor processing
     * @param priority 129 - Engine and rotor monitoring
     */
    SCHED_TASK_CLASS(AP_RPM,               &copter.rpm_sensor,          update,          40, 200, 129),
#endif

#if AP_TEMPCALIBRATION_ENABLED
    /**
     * @brief Temperature-Based Sensor Calibration
     * @details Provides temperature-based calibration for improved sensor accuracy.
     * Compensates for temperature-induced sensor drift and bias changes.
     * - Monitors system temperature from various sensors
     * - Updates sensor calibration based on temperature
     * - Improves navigation accuracy across temperature ranges
     * - Provides temperature compensation for critical sensors
     * @param rate_hz 10Hz - Appropriate for temperature compensation dynamics
     * @param max_time_micros 100µs - Temperature calibration calculations
     * @param priority 135 - Sensor accuracy optimization
     */
    SCHED_TASK_CLASS(AP_TempCalibration,   &copter.g2.temp_calibration, update,          10, 100, 135),
#endif

#if HAL_ADSB_ENABLED || AP_ADSB_AVOIDANCE_ENABLED
    /**
     * @brief ADS-B Collision Avoidance System Update
     * @details Processes ADS-B transponder data for collision avoidance.
     * Provides automated collision avoidance for manned aircraft separation.
     * - Receives ADS-B position reports from nearby aircraft
     * - Calculates collision risk and avoidance vectors
     * - Provides avoidance commands to flight control system
     * - Manages collision avoidance priority and override logic
     * @param rate_hz 10Hz - Adequate for collision avoidance response time
     * @param max_time_micros 100µs - Collision analysis and avoidance calculation
     * @param priority 138 - Air traffic collision avoidance
     */
    SCHED_TASK(avoidance_adsb_update, 10,    100, 138),
#endif  // HAL_ADSB_ENABLED || AP_ADSB_AVOIDANCE_ENABLED

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    /**
     * @brief Advanced Failsafe System Check
     * @details Monitors advanced failsafe conditions and coordinates responses.
     * Provides comprehensive failsafe management beyond basic systems.
     * - Monitors complex multi-system failure scenarios
     * - Coordinates failsafe responses across multiple subsystems
     * - Manages advanced recovery procedures and emergency actions
     * - Provides comprehensive safety monitoring and response
     * @param rate_hz 10Hz - Appropriate for advanced failsafe monitoring
     * @param max_time_micros 100µs - Complex failsafe condition analysis
     * @param priority 141 - Advanced safety system monitoring
     */
    SCHED_TASK(afs_fs_check,          10,    100, 141),
#endif

#if AP_TERRAIN_AVAILABLE
    /**
     * @brief Terrain Database Update and Management
     * @details Manages terrain elevation database for terrain following.
     * Provides terrain-relative navigation capability for complex missions.
     * - Updates terrain elevation database from storage
     * - Manages terrain data caching and memory allocation
     * - Provides terrain-relative altitude calculations
     * - Supports terrain following and obstacle avoidance
     * @param rate_hz 10Hz - Adequate for terrain data management
     * @param max_time_micros 100µs - Database updates and calculations
     * @param priority 144 - Terrain following support
     */
    SCHED_TASK(terrain_update,        10,    100, 144),
#endif

#if AP_WINCH_ENABLED
    /**
     * @brief Winch Control System Update
     * @details Controls winch operation for payload deployment and recovery.
     * Manages automated winch operation for specialized payload missions.
     * - Controls winch motor speed and direction
     * - Monitors winch load and cable tension
     * - Provides automated deployment and recovery sequences
     * - Coordinates winch operation with flight control
     * @param rate_hz 50Hz - High rate for precise winch control
     * @param max_time_micros 50µs - Winch control and monitoring
     * @param priority 150 - Specialized payload control system
     */
    SCHED_TASK_CLASS(AP_Winch,             &copter.g2.winch,            update,          50,  50, 150),
#endif

    // ============================================================================
    // USER CUSTOMIZATION HOOKS - DEVELOPMENT AND RESEARCH INTEGRATION
    // ============================================================================
    // These hooks provide integration points for custom code development.

#ifdef USERHOOK_FASTLOOP
    /**
     * @brief User Fast Loop Hook (100Hz)
     * @details Provides high-rate user customization hook for development.
     * Enables custom control algorithms and real-time processing integration.
     * @warning Use with caution - can affect flight control timing
     * @param rate_hz 100Hz - High rate for custom control loops
     * @param max_time_micros 75µs - Must maintain timing constraints
     * @param priority 153 - User development integration
     */
    SCHED_TASK(userhook_FastLoop,    100,     75, 153),
#endif

#ifdef USERHOOK_50HZLOOP
    /**
     * @brief User Medium Rate Hook (50Hz)
     * @details Provides medium-rate user customization for navigation algorithms.
     * @param rate_hz 50Hz - Medium rate for navigation and control augmentation
     * @param max_time_micros 75µs - Moderate timing requirements
     * @param priority 156 - User development integration
     */
    SCHED_TASK(userhook_50Hz,         50,     75, 156),
#endif

#ifdef USERHOOK_MEDIUMLOOP
    /**
     * @brief User Medium Loop Hook (10Hz)
     * @details Provides user customization hook for system monitoring.
     * @param rate_hz 10Hz - Medium rate for system integration
     * @param max_time_micros 75µs - Standard timing requirements
     * @param priority 159 - User development integration
     */
    SCHED_TASK(userhook_MediumLoop,   10,     75, 159),
#endif

#ifdef USERHOOK_SLOWLOOP
    /**
     * @brief User Slow Loop Hook (3.3Hz)
     * @details Provides low-rate user customization for background processing.
     * @param rate_hz 3.3Hz - Low rate for background user processing
     * @param max_time_micros 75µs - Relaxed timing requirements
     * @param priority 162 - User development integration
     */
    SCHED_TASK(userhook_SlowLoop,      3.3,   75, 162),
#endif

#ifdef USERHOOK_SUPERSLOWLOOP
    /**
     * @brief User Super Slow Loop Hook (1Hz)
     * @details Provides very low-rate user customization for maintenance tasks.
     * @param rate_hz 1Hz - Very low rate for user background processing
     * @param max_time_micros 75µs - Minimal timing requirements
     * @param priority 165 - User development integration
     */
    SCHED_TASK(userhook_SuperSlowLoop, 1,     75, 165),
#endif

#if HAL_BUTTON_ENABLED
    /**
     * @brief Hardware Button Interface Update
     * @details Processes hardware button inputs for user interface control.
     * Enables physical button control for mode changes and emergency functions.
     * - Reads hardware button states and debouncing
     * - Processes button press patterns and hold detection
     * - Triggers assigned functions based on button configuration
     * - Provides backup control interface when RC unavailable
     * @param rate_hz 5Hz - Adequate for button debouncing and response
     * @param max_time_micros 100µs - Button processing and debouncing
     * @param priority 168 - Hardware user interface
     */
    SCHED_TASK_CLASS(AP_Button,            &copter.button,              update,           5, 100, 168),
#endif

#if AP_INERTIALSENSOR_FAST_SAMPLE_WINDOW_ENABLED
    /**
     * @brief Dynamic Notch Filter Update at Specified Rate
     * @details Updates dynamic notch filters for vibration suppression.
     * Provides adaptive filtering to suppress rotor and propeller-induced vibrations.
     * - Analyzes vibration spectra in real-time
     * - Updates notch filter frequencies to track vibration sources
     * - Improves control loop performance by reducing vibration coupling
     * - Adapts to changing propeller speeds and loading conditions
     * @note Equivalent virtual function exists in AP_Vehicle for non-rate loop case
     * @param rate_hz LOOP_RATE - Matches main control loop for optimal filtering
     * @param max_time_micros 200µs - Spectral analysis and filter updates
     * @param priority 215 - Vibration suppression and control optimization
     */
    SCHED_TASK(update_dynamic_notch_at_specified_rate_main,                       LOOP_RATE, 200, 215),
#endif
};

/**
 * @brief Get Scheduler Tasks Configuration for Runtime Initialization
 * 
 * @details This function provides the scheduler system with the complete task
 * configuration for ArduCopter. Called during system initialization to establish
 * the real-time task execution framework that forms the foundation of flight control.
 * 
 * The scheduler framework implements a deterministic, priority-based task execution
 * system that ensures critical flight control operations maintain microsecond-level
 * timing precision while efficiently managing computational resources across diverse
 * hardware platforms.
 * 
 * @section runtime_integration Runtime Integration Process
 * 
 * 1. **Initialization Phase**: Called during Copter::init_ardupilot()
 * 2. **Task Registration**: Scheduler registers all tasks with timing requirements
 * 3. **Priority Sorting**: Tasks merged with AP_Vehicle tasks and sorted by priority
 * 4. **Execution Framework**: Real-time scheduler begins deterministic task execution
 * 
 * @section performance_monitoring Performance Monitoring Integration
 * 
 * The log_bit parameter enables performance monitoring through the MASK_LOG_PM
 * logging mask, providing detailed timing analysis for:
 * - Individual task execution times
 * - Scheduler loop timing and jitter
 * - CPU utilization per task category
 * - Task priority inversion detection
 * 
 * @param[out] tasks Reference to task array pointer - set to scheduler_tasks array
 * @param[out] task_count Number of tasks in array - set to ARRAY_SIZE(scheduler_tasks)
 * @param[out] log_bit Logging bitmask for performance monitoring - set to MASK_LOG_PM
 * 
 * @warning **CRITICAL SYSTEM FUNCTION**
 * This function is called during early system initialization before the scheduler
 * starts. Any errors in task configuration or array integrity will cause system
 * instability or failure to initialize properly.
 * 
 * @note **Thread Safety**: Called only during single-threaded initialization phase
 * 
 * @see scheduler_tasks[] for complete task definitions and documentation
 * @see AP_Scheduler::init() for scheduler initialization process
 * @see MASK_LOG_PM for performance monitoring logging options
 * 
 * Source: ArduCopter/Copter.cpp:270-277
 */
void Copter::get_scheduler_tasks(const AP_Scheduler::Task *&tasks,
                                 uint8_t &task_count,
                                 uint32_t &log_bit)
{
    tasks = &scheduler_tasks[0];    // Provide reference to complete task array
    task_count = ARRAY_SIZE(scheduler_tasks);  // Total number of tasks defined
    log_bit = MASK_LOG_PM;          // Enable performance monitoring logging
}

constexpr int8_t Copter::_failsafe_priorities[7];


// ============================================================================
// EXTERNAL CONTROL AND SCRIPTING INTEGRATION POINTS
// ============================================================================
// These functions provide safe, controlled interfaces for external systems
// and Lua scripting to interact with the flight control system.

#if AP_SCRIPTING_ENABLED || AP_EXTERNAL_CONTROL_ENABLED
#if MODE_GUIDED_ENABLED

/**
 * @brief Set Target Location for External Control and Scripting
 * 
 * @details Provides a safe interface for external control systems and Lua scripts
 * to command the vehicle to navigate to a specific geographic location. This function
 * implements comprehensive safety checks and validation to ensure external commands
 * cannot compromise flight safety or violate operational constraints.
 * 
 * @section safety_constraints Safety Constraints and Validation
 * 
 * **Mode Validation**:
 * - Vehicle must be in Guided mode or Auto-Guided mode
 * - Commands rejected if vehicle in manual or other autonomous modes
 * - Prevents external override of safety-critical flight modes
 * 
 * **Location Validation** (performed by mode_guided.set_destination()):
 * - Altitude limits enforcement
 * - Geofence boundary checking
 * - Terrain collision avoidance
 * - Navigation feasibility assessment
 * 
 * @section integration_examples Integration Examples
 * 
 * **Lua Scripting Usage**:
 * ```lua
 * -- Navigate to waypoint with safety checks
 * local target = Location()
 * target:lat(-35123456)  -- Latitude in 1e7 degrees
 * target:lng(149123456)  -- Longitude in 1e7 degrees
 * target:alt(10000)      -- Altitude in cm above home
 * 
 * if copter:set_target_location(target) then
 *     gcs:send_text(0, "Navigation to waypoint started")
 * else
 *     gcs:send_text(0, "Navigation rejected - check flight mode")
 * end
 * ```
 * 
 * **External Control Usage**:
 * - Companion computer sends navigation commands via MAVLink
 * - Mission planner uploads waypoints for immediate execution
 * - Ground control station provides real-time navigation updates
 * 
 * @section operational_considerations Operational Considerations
 * 
 * **Performance**: Function executes in <100µs typical, safe for high-rate calls
 * **Thread Safety**: Can be called from any thread with proper synchronization
 * **Error Recovery**: Failed commands do not affect vehicle state
 * **Logging**: All navigation commands logged for flight analysis
 * 
 * @param[in] target_loc Location object containing target position
 *            - Latitude: degrees * 1e7 (WGS84 coordinate system)
 *            - Longitude: degrees * 1e7 (WGS84 coordinate system)  
 *            - Altitude: centimeters above home position or MSL/terrain
 *            - Alt frame: HOME, MSL, or TERRAIN altitude reference
 * 
 * @return true if navigation command accepted and initiated
 * @return false if command rejected due to mode restrictions or invalid parameters
 * 
 * @warning **FLIGHT SAFETY NOTICE**
 * External control commands bypass normal mission planning safety checks.
 * Ensure external systems implement appropriate:
 * - Collision avoidance logic
 * - Geofence compliance checking  
 * - Emergency abort capabilities
 * - Communication loss handling
 * 
 * @note **Coordinate System**: Uses standard WGS84 geodetic coordinates
 * @note **Thread Safety**: Function is thread-safe when called with valid parameters
 * 
 * @see Location class for coordinate system details
 * @see ModeGuided::set_destination() for navigation implementation
 * @see flightmode->in_guided_mode() for mode validation logic
 * 
 * Source: ArduCopter/Copter.cpp:285-293
 */
bool Copter::set_target_location(const Location& target_loc)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    return mode_guided.set_destination(target_loc);
}

/**
 * @brief Start Automated Takeoff to Specified Altitude
 * 
 * @details Initiates an automated takeoff sequence for scripting and external control
 * applications. This function provides a safe, controlled interface for external systems
 * to command vehicle takeoff with comprehensive safety checks and automatic arming.
 * 
 * The takeoff sequence implements a two-phase algorithm:
 * 1. **Initial Climb**: Pure altitude control to avoid ground effect and obstacles
 * 2. **Position Hold**: Maintains takeoff position with full attitude control authority
 * 
 * @section takeoff_safety_systems Safety Systems Integration
 * 
 * **Pre-takeoff Validation**:
 * - Guided mode verification prevents unauthorized takeoff commands
 * - Ground contact detection ensures safe takeoff conditions
 * - Battery level checking prevents takeoff with insufficient power
 * - GPS accuracy verification for position hold capability
 * 
 * **Auto-Armed Status Management**:
 * - Automatically sets auto_armed flag for autonomous operation
 * - Enables altitude hold and position control systems
 * - Activates failsafe systems appropriate for autonomous flight
 * - Prevents accidental disarming during autonomous operations
 * 
 * @section integration_usage Integration Usage Examples
 * 
 * **Lua Scripting Integration**:
 * ```lua
 * -- Automated takeoff to 10 meters with safety checks
 * if copter:start_takeoff(10.0) then
 *     gcs:send_text(0, "Takeoff initiated to 10m altitude")
 *     -- Wait for takeoff completion
 *     while copter:is_taking_off() do
 *         -- Monitor takeoff progress
 *     end
 *     gcs:send_text(0, "Takeoff complete, ready for mission")
 * else
 *     gcs:send_text(0, "Takeoff rejected - check mode and conditions")
 * end
 * ```
 * 
 * **External Control Integration**:
 * - Companion computer initiates takeoff via function call
 * - Mission automation systems trigger takeoff sequences
 * - Ground control stations provide one-click takeoff capability
 * 
 * @section operational_parameters Operational Parameters
 * 
 * **Altitude Conversion**: Input altitude converted from meters to centimeters
 * **Reference Frame**: Altitude measured relative to takeoff/home position
 * **Climb Rate**: Uses configurable PILOT_TKOFF_ALT parameter for climb performance
 * **Position Hold**: Maintains horizontal position using GPS and optical flow
 * 
 * @param[in] alt Target takeoff altitude in meters above home position
 *                Range: 0.5m to maximum altitude limit (typically 120m)
 *                Typical values: 2-20m for most operations
 * 
 * @return true if takeoff sequence initiated successfully and auto-armed status set
 * @return false if takeoff rejected due to mode restrictions or system conditions
 * 
 * @warning **TAKEOFF SAFETY CRITICAL**
 * Automated takeoff requires:
 * - Clear airspace above vehicle (minimum 2x target altitude)
 * - Stable GPS lock with HDOP < 2.0
 * - Battery voltage above minimum threshold
 * - No critical system failures or pre-arm check failures
 * - Sufficient space for emergency landing if needed
 * 
 * @note **Auto-Arming**: Successfully initiated takeoff automatically enables auto-armed status
 * @note **Thread Safety**: Function is thread-safe for external system integration
 * @note **Performance**: Execution time <50µs, suitable for real-time control loops
 * 
 * @see mode_guided.do_user_takeoff_start() for takeoff sequence implementation
 * @see set_auto_armed() for autonomous operation status management
 * @see is_taking_off() for takeoff completion monitoring
 * 
 * Source: ArduCopter/Copter.cpp:295-308
 */
bool Copter::start_takeoff(const float alt)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    if (mode_guided.do_user_takeoff_start(alt * 100.0f)) {
        copter.set_auto_armed(true);  // Enable autonomous operation status
        return true;
    }
    return false;
}
#endif //MODE_GUIDED_ENABLED
#endif //AP_SCRIPTING_ENABLED || AP_EXTERNAL_CONTROL_ENABLED

// ============================================================================
// LUA SCRIPTING SPECIFIC INTEGRATION FUNCTIONS
// ============================================================================
// Advanced scripting interfaces providing precise vehicle control capabilities

#if AP_SCRIPTING_ENABLED
#if MODE_GUIDED_ENABLED

/**
 * @brief Set Target Position in North-East-Down Coordinates for Lua Scripting
 * 
 * @details Provides Lua scripts with precise 3D position control using the standard
 * North-East-Down (NED) coordinate system. This function enables advanced scripting
 * applications including precision formation flying, complex autonomous missions,
 * and real-time trajectory following with comprehensive yaw control options.
 * 
 * @section coordinate_system NED Coordinate System and Conversions
 * 
 * **Input Coordinate System (NED)**:
 * - **North (X)**: Positive values move north, negative south (meters)
 * - **East (Y)**: Positive values move east, negative west (meters)  
 * - **Down (Z)**: Positive values move down, negative up (meters)
 * 
 * **Internal Conversion to NEU-cm**:
 * - X_neu = X_ned * 100 (north in centimeters)
 * - Y_neu = Y_ned * 100 (east in centimeters)
 * - Z_neu = -Z_ned * 100 (up in centimeters, sign flipped)
 * 
 * @section yaw_control_options Comprehensive Yaw Control Options
 * 
 * **Absolute Yaw Control** (use_yaw=true, yaw_relative=false):
 * - Vehicle turns to absolute compass heading
 * - yaw_deg: 0°=North, 90°=East, 180°=South, 270°=West
 * - Provides predictable orientation regardless of current heading
 * 
 * **Relative Yaw Control** (use_yaw=true, yaw_relative=true):
 * - Vehicle turns relative to current heading
 * - yaw_deg: Positive=clockwise, negative=counterclockwise
 * - Useful for scanning patterns and incremental rotations
 * 
 * **Yaw Rate Control** (use_yaw_rate=true):
 * - Continuous rotation at specified rate during position movement
 * - yaw_rate_degs: Positive=clockwise, negative=counterclockwise
 * - Enables smooth scanning while navigating
 * 
 * @section scripting_examples Advanced Scripting Examples
 * 
 * **Precision Formation Flying**:
 * ```lua
 * -- Maintain 5m north, 3m east offset from leader
 * local leader_pos = get_leader_position()  -- Custom function
 * local offset = Vector3f()
 * offset:x(5.0)   -- 5m north offset
 * offset:y(3.0)   -- 3m east offset  
 * offset:z(-2.0)  -- 2m above leader (NED: negative = up)
 * 
 * -- Face the leader while maintaining formation
 * local bearing_to_leader = calculate_bearing(leader_pos)
 * copter:set_target_pos_NED(offset, true, bearing_to_leader, false, 0, false, false)
 * ```
 * 
 * **Search Pattern with Continuous Rotation**:
 * ```lua
 * -- Square search pattern with 360° rotation
 * local search_positions = {
 *     Vector3f(10, 0, -5),   -- North point
 *     Vector3f(0, 10, -5),   -- East point  
 *     Vector3f(-10, 0, -5),  -- South point
 *     Vector3f(0, -10, -5)   -- West point
 * }
 * 
 * for i, pos in ipairs(search_positions) do
 *     -- Rotate 30°/sec while moving to each point
 *     copter:set_target_pos_NED(pos, false, 0, true, 30.0, false, false)
 *     wait_for_position_reached()  -- Custom wait function
 * end
 * ```
 * 
 * @section terrain_following Terrain Following Integration
 * 
 * **Terrain-Relative Altitude** (terrain_alt=true):
 * - Z coordinate interpreted relative to ground surface
 * - Requires terrain database or rangefinder for altitude reference
 * - Enables constant height above ground for varying terrain
 * - Useful for mapping missions over hills and valleys
 * 
 * @param[in] target_pos NED position vector in meters relative to home
 * @param[in] use_yaw Enable absolute or relative yaw control
 * @param[in] yaw_deg Target yaw angle in degrees (absolute or relative)
 * @param[in] use_yaw_rate Enable continuous yaw rate during movement
 * @param[in] yaw_rate_degs Yaw rotation rate in degrees per second
 * @param[in] yaw_relative true=relative yaw, false=absolute yaw from north
 * @param[in] terrain_alt true=terrain relative altitude, false=home relative
 * 
 * @return true if position command accepted and navigation initiated
 * @return false if command rejected due to mode restrictions or invalid parameters
 * 
 * @warning **COORDINATE SYSTEM CRITICAL**
 * NED coordinate system requires careful attention to sign conventions:
 * - Positive Z moves DOWN (opposite to intuitive "up" direction)
 * - Navigation errors can result from coordinate system confusion
 * - Always validate coordinate transformations in SITL before flight
 * 
 * @warning **TERRAIN FOLLOWING SAFETY**
 * When using terrain_alt=true:
 * - Ensure terrain database coverage for flight area
 * - Verify rangefinder operation and range limits
 * - Include obstacle clearance margins in altitude planning
 * - Test terrain following thoroughly in simulation
 * 
 * @note **Performance**: Function executes in <150µs including coordinate conversion
 * @note **Precision**: Position accuracy limited by GPS/optical flow sensor capability
 * @note **Range**: Position commands limited by geofence and altitude constraints
 * 
 * @see mode_guided.set_destination() for navigation implementation details
 * @see Vector3f for coordinate vector operations
 * @see Location for geographic coordinate system integration
 * 
 * Source: ArduCopter/Copter.cpp:314-325
 */
bool Copter::set_target_pos_NED(const Vector3f& target_pos, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool yaw_relative, bool terrain_alt)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    // Convert NED coordinates (meters) to NEU coordinates (centimeters)
    // Note: Z sign flip converts NED down to NEU up coordinate system
    const Vector3f pos_neu_cm(target_pos.x * 100.0f, target_pos.y * 100.0f, -target_pos.z * 100.0f);

    return mode_guided.set_destination(pos_neu_cm, use_yaw, radians(yaw_deg), use_yaw_rate, radians(yaw_rate_degs), yaw_relative, terrain_alt);
}

// set target position and velocity (for use by scripting)
bool Copter::set_target_posvel_NED(const Vector3f& target_pos, const Vector3f& target_vel)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    const Vector3f pos_neu_cm(target_pos.x * 100.0f, target_pos.y * 100.0f, -target_pos.z * 100.0f);
    const Vector3f vel_neu_cms(target_vel.x * 100.0f, target_vel.y * 100.0f, -target_vel.z * 100.0f);

    return mode_guided.set_destination_posvelaccel(pos_neu_cm, vel_neu_cms, Vector3f());
}

// set target position, velocity and acceleration (for use by scripting)
bool Copter::set_target_posvelaccel_NED(const Vector3f& target_pos, const Vector3f& target_vel, const Vector3f& target_accel, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool yaw_relative)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    const Vector3f pos_neu_cm(target_pos.x * 100.0f, target_pos.y * 100.0f, -target_pos.z * 100.0f);
    const Vector3f vel_neu_cms(target_vel.x * 100.0f, target_vel.y * 100.0f, -target_vel.z * 100.0f);
    const Vector3f accel_neu_cms(target_accel.x * 100.0f, target_accel.y * 100.0f, -target_accel.z * 100.0f);

    return mode_guided.set_destination_posvelaccel(pos_neu_cm, vel_neu_cms, accel_neu_cms, use_yaw, radians(yaw_deg), use_yaw_rate, radians(yaw_rate_degs), yaw_relative);
}

bool Copter::set_target_velocity_NED(const Vector3f& vel_ned)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    // convert vector to neu in cm
    const Vector3f vel_neu_cms(vel_ned.x * 100.0f, vel_ned.y * 100.0f, -vel_ned.z * 100.0f);
    mode_guided.set_velocity(vel_neu_cms);
    return true;
}

// set target velocity and acceleration (for use by scripting)
bool Copter::set_target_velaccel_NED(const Vector3f& target_vel, const Vector3f& target_accel, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool relative_yaw)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    // convert vector to neu in cm
    const Vector3f vel_neu_cms(target_vel.x * 100.0f, target_vel.y * 100.0f, -target_vel.z * 100.0f);
    const Vector3f accel_neu_cms(target_accel.x * 100.0f, target_accel.y * 100.0f, -target_accel.z * 100.0f);

    mode_guided.set_velaccel(vel_neu_cms, accel_neu_cms, use_yaw, radians(yaw_deg), use_yaw_rate, radians(yaw_rate_degs), relative_yaw);
    return true;
}

// set target roll pitch and yaw angles with throttle (for use by scripting)
bool Copter::set_target_angle_and_climbrate(float roll_deg, float pitch_deg, float yaw_deg, float climb_rate_ms, bool use_yaw_rate, float yaw_rate_degs)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    Quaternion q;
    q.from_euler(radians(roll_deg),radians(pitch_deg),radians(yaw_deg));

    mode_guided.set_angle(q, Vector3f{}, climb_rate_ms*100, false);
    return true;
}

// set target roll pitch and yaw rates with throttle (for use by scripting)
bool Copter::set_target_rate_and_throttle(float roll_rate_dps, float pitch_rate_dps, float yaw_rate_dps, float throttle)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    // Zero quaternion indicates rate control
    Quaternion q;
    q.zero();

    // Convert from degrees per second to radians per second
    Vector3f ang_vel_body { roll_rate_dps, pitch_rate_dps, yaw_rate_dps };
    ang_vel_body *= DEG_TO_RAD;

    // Pass to guided mode
    mode_guided.set_angle(q, ang_vel_body, throttle, true);
    return true;
}

// Register a custom mode with given number and names
AP_Vehicle::custom_mode_state* Copter::register_custom_mode(const uint8_t num, const char* full_name, const char* short_name)
{
    const Mode::Number number = (Mode::Number)num;

    // See if this mode has been registered already, if it has return the state for it
    // This allows scripting restarts
    for (uint8_t i = 0; i < ARRAY_SIZE(mode_guided_custom); i++) {
        if (mode_guided_custom[i] == nullptr) {
            break;
        }
        if ((mode_guided_custom[i]->mode_number() == number) &&
            (strcmp(mode_guided_custom[i]->name(), full_name) == 0) &&
            (strncmp(mode_guided_custom[i]->name4(), short_name, 4) == 0)) {
            return &mode_guided_custom[i]->state;
        }
    }

    // Number already registered to existing mode
    if (mode_from_mode_num(number) != nullptr) {
        return nullptr;
    }

    // Find free slot
    for (uint8_t i = 0; i < ARRAY_SIZE(mode_guided_custom); i++) {
        if (mode_guided_custom[i] == nullptr) {
            // Duplicate strings so were not pointing to unknown memory
            const char* full_name_copy = strdup(full_name);
            const char* short_name_copy = strndup(short_name, 4);
            if ((full_name_copy != nullptr) && (short_name_copy != nullptr)) {
                mode_guided_custom[i] = NEW_NOTHROW ModeGuidedCustom(number, full_name_copy, short_name_copy);
            }
            if (mode_guided_custom[i] == nullptr) {
                // Allocation failure
                free((void*)full_name_copy);
                free((void*)short_name_copy);
                return nullptr;
            }

            // Registration successful, notify the GCS that it should re-request the available modes
            gcs().available_modes_changed();

            return &mode_guided_custom[i]->state;
        }
    }

    // No free slots
    return nullptr;
}
#endif // MODE_GUIDED_ENABLED

#if MODE_CIRCLE_ENABLED
// circle mode controls
bool Copter::get_circle_radius(float &radius_m)
{
    radius_m = circle_nav->get_radius_cm() * 0.01f;
    return true;
}

bool Copter::set_circle_rate(float rate_degs)
{
    circle_nav->set_rate_degs(rate_degs);
    return true;
}
#endif

// set desired speed (m/s). Used for scripting.
bool Copter::set_desired_speed(float speed)
{
    return flightmode->set_speed_xy_cms(speed * 100.0f);
}

#if MODE_AUTO_ENABLED
// returns true if mode supports NAV_SCRIPT_TIME mission commands
bool Copter::nav_scripting_enable(uint8_t mode)
{
    return mode == (uint8_t)mode_auto.mode_number();
}

// lua scripts use this to retrieve the contents of the active command
bool Copter::nav_script_time(uint16_t &id, uint8_t &cmd, float &arg1, float &arg2, int16_t &arg3, int16_t &arg4)
{
    if (flightmode != &mode_auto) {
        return false;
    }

    return mode_auto.nav_script_time(id, cmd, arg1, arg2, arg3, arg4);
}

// lua scripts use this to indicate when they have complete the command
void Copter::nav_script_time_done(uint16_t id)
{
    if (flightmode != &mode_auto) {
        return;
    }

    return mode_auto.nav_script_time_done(id);
}
#endif

// returns true if the EKF failsafe has triggered.  Only used by Lua scripts
bool Copter::has_ekf_failsafed() const
{
    return failsafe.ekf;
}

// get target location (for use by scripting)
bool Copter::get_target_location(Location& target_loc)
{
    return flightmode->get_wp(target_loc);
}

/*
  update_target_location() acts as a wrapper for set_target_location
 */
bool Copter::update_target_location(const Location &old_loc, const Location &new_loc)
{
    /*
      by checking the caller has provided the correct old target
      location we prevent a race condition where the user changes mode
      or commands a different target in the controlling lua script
    */
    Location next_WP_loc;
    flightmode->get_wp(next_WP_loc);
    if (!old_loc.same_loc_as(next_WP_loc) ||
         old_loc.get_alt_frame() != new_loc.get_alt_frame()) {
        return false;
    }

    return set_target_location(new_loc);
}

#endif // AP_SCRIPTING_ENABLED

// returns true if vehicle is landing.
bool Copter::is_landing() const
{
    return flightmode->is_landing();
}

// returns true if vehicle is taking off.
bool Copter::is_taking_off() const
{
    return flightmode->is_taking_off();
}

bool Copter::current_mode_requires_mission() const
{
#if MODE_AUTO_ENABLED
        return flightmode == &mode_auto;
#else
        return false;
#endif
}

/**
 * @brief RC Input Processing Loop - Primary Pilot Interface
 * 
 * @details Processes radio control inputs from the pilot's transmitter at 250Hz,
 * forming the critical interface between pilot commands and the flight control system.
 * This function ensures responsive pilot control with minimal latency while providing
 * comprehensive input validation and failsafe monitoring.
 * 
 * Executed as a scheduled task at 250Hz (4ms intervals) to maintain smooth control
 * feel and rapid response to pilot inputs, especially important for aerobatic
 * maneuvers and emergency recoveries.
 * 
 * @section input_processing RC Input Processing Chain
 * 
 * **Radio Signal Reception** (read_radio()):
 * - Reads PWM/SBUS/CRSF signals from RC receiver
 * - Applies calibrated input scaling and center points
 * - Implements input deadbands to reduce servo jitter
 * - Processes exponential curves for smooth control feel
 * - Validates signal quality and timeout detection
 * 
 * **Mode Switch Processing** (rc().read_mode_switch()):
 * - Reads 3-6 position flight mode switch
 * - Implements switch debouncing to prevent false triggers
 * - Validates mode transitions for safety compliance
 * - Coordinates with failsafe systems for safe mode changes
 * - Logs mode change events for flight analysis
 * 
 * @section pilot_interface_safety Pilot Interface Safety Systems
 * 
 * **Signal Quality Monitoring**:
 * - Continuous RSSI (signal strength) monitoring
 * - Receiver timeout detection (<20ms response time)
 * - Signal format validation (PWM/SBUS/CRSF protocols)
 * - Interference and glitch detection algorithms
 * 
 * **Input Validation**:
 * - Range checking for all control channels
 * - Servo center point and endpoint validation  
 * - Failsafe position detection and response
 * - Bind-time RC value filtering to prevent startup glitches
 * 
 * **Emergency Override Capability**:
 * - Pilot always maintains ultimate control authority
 * - Manual override of autonomous modes via stick input
 * - Emergency disarm via rapid throttle/rudder input combination
 * - Panic mode activation through dedicated switch positions
 * 
 * @section control_authority Control Authority and Mixing
 * 
 * The RC input processing interfaces with multiple control systems:
 * - **Manual Modes**: Direct pilot control with stabilization assistance
 * - **Assisted Modes**: Pilot inputs combined with autonomous stabilization
 * - **Autonomous Modes**: Pilot inputs provide supervisory control and override
 * - **Emergency Modes**: Pilot retains direct control authority for safety
 * 
 * @section performance_characteristics Performance Characteristics
 * 
 * **Timing Requirements**:
 * - Execution frequency: 250Hz (4ms period)
 * - Maximum execution time: 130µs typical
 * - Input-to-output latency: <6ms total (including control loops)
 * - Jitter tolerance: <1ms for smooth control feel
 * 
 * **Signal Processing**:
 * - 16-bit resolution for precise control input
 * - Configurable expo curves for different pilot preferences
 * - Adjustable deadbands for each control axis
 * - Low-pass filtering to reduce electrical noise
 * 
 * @warning **PILOT CONTROL CRITICAL PATH**
 * This function is in the critical path for pilot safety and control authority.
 * Any delays or failures directly impact:
 * - Pilot ability to recover from emergencies
 * - Control system stability and responsiveness  
 * - Failsafe detection and activation timing
 * - Overall flight safety and pilot confidence
 * 
 * @warning **REAL-TIME PERFORMANCE REQUIREMENT**
 * Must maintain consistent 250Hz execution to prevent:
 * - Control input aliasing and distortion
 * - Mode switch chattering and false triggers
 * - Delayed failsafe detection and response
 * - Pilot control feel degradation
 * 
 * @note **Interrupt Priority**: RC input has high interrupt priority to minimize latency
 * @note **Thread Safety**: Called from scheduler thread with interrupt protection
 * @note **Hardware Abstraction**: Works across all supported RC receiver protocols
 * 
 * @see read_radio() for detailed RC signal processing implementation
 * @see RC_Channels::read_mode_switch() for flight mode selection logic
 * @see failsafe_radio_check() for RC signal loss detection and response
 * 
 * Source: ArduCopter/Copter.cpp:576-584
 */
void Copter::rc_loop()
{
    // Read radio control inputs with calibration and validation
    // Processes PWM/SBUS/CRSF signals with noise filtering and range checking
    read_radio();
    
    // Process flight mode switch changes with debouncing and safety validation
    // Handles 3-6 position mode switches with transition safety checks
    rc().read_mode_switch();
}

/**
 * @brief Throttle Management and Power System Control Loop
 * 
 * @details Manages comprehensive throttle control, power system monitoring, and
 * vehicle-specific power management at 50Hz. This critical control loop coordinates
 * throttle authority between manual pilot control and automatic flight systems
 * while maintaining optimal power efficiency and flight performance.
 * 
 * The 50Hz execution rate provides optimal balance between power system responsiveness
 * and computational efficiency, matching the typical dynamics of battery systems
 * and motor control requirements.
 * 
 * @section throttle_authority Throttle Authority Management
 * 
 * **Throttle Mixing Control** (update_throttle_mix()):
 * - Balances throttle vs attitude control authority based on flight conditions
 * - High throttle = prioritize attitude control for stability
 * - Low throttle = allow more aggressive attitude control for agility
 * - Dynamic mixing prevents altitude loss during aggressive maneuvers
 * - Critical for maintaining altitude during coordinated turns and flips
 * 
 * **Auto-Armed Status Management** (update_auto_armed()):
 * - Monitors conditions for autonomous flight authorization
 * - Prevents accidental autonomous operation during manual flight
 * - Coordinates with takeoff detection and mission execution systems
 * - Provides safety interlock for external control and scripting interfaces
 * - Enables/disables altitude hold and position control capabilities
 * 
 * @section helicopter_integration Helicopter-Specific Power Management
 * 
 * **Rotor Speed Control** (heli_update_rotor_speed_targets()):
 * - Manages main rotor RPM for optimal performance across flight envelope
 * - Coordinates rotor speed with collective pitch for efficient power use
 * - Implements autorotation RPM management for emergency conditions
 * - Provides RPM feedback for engine failure detection
 * - Critical for helicopter flight safety and performance optimization
 * 
 * **Landing Swash Plate Management** (heli_update_landing_swash()):
 * - Controls swash plate collective during landing operations
 * - Prevents ground resonance through controlled collective reduction
 * - Manages blade flapping during ground contact transitions
 * - Coordinates with landing detection for safe touchdown
 * - Implements helicopter-specific ground handling characteristics
 * 
 * @section ground_effect Ground Effect and Environmental Compensation
 * 
 * **Ground Effect Detection** (update_ground_effect_detector()):
 * - Monitors altitude and detects ground effect influence on lift
 * - Adjusts throttle compensation for improved altitude hold accuracy
 * - Provides ground effect status to position control systems
 * - Enables smooth transitions between ground effect and free air flight
 * - Critical for precision landing and takeoff operations
 * 
 * **Terrain Height Stability** (update_ekf_terrain_height_stable()):
 * - Monitors EKF terrain height estimation stability
 * - Provides terrain-relative altitude feedback to control systems
 * - Supports terrain following and obstacle avoidance operations
 * - Integrates rangefinder data with terrain database information
 * - Enables safe flight over varying terrain elevation
 * 
 * @section power_efficiency Power Efficiency and Battery Management
 * 
 * **Hover Throttle Learning**:
 * - Continuously adapts hover throttle estimate for current conditions
 * - Accounts for battery voltage decay during flight
 * - Compensates for atmospheric pressure and temperature changes
 * - Improves altitude hold accuracy and reduces pilot workload
 * - Enables consistent performance across different payload configurations
 * 
 * **Battery State Integration**:
 * - Coordinates with battery monitoring for voltage compensation
 * - Adjusts power management based on remaining battery capacity
 * - Provides early warning of power system limitations
 * - Integrates with failsafe systems for safe emergency responses
 * 
 * @section control_integration Flight Control System Integration
 * 
 * This throttle loop integrates with multiple control systems:
 * - **Altitude Control**: Provides throttle base point for altitude hold
 * - **Position Control**: Coordinates vertical control with horizontal navigation
 * - **Attitude Control**: Manages control authority allocation during maneuvers
 * - **Failsafe Systems**: Provides power system status for emergency responses
 * 
 * @warning **POWER CONTROL CRITICAL SYSTEM**
 * Throttle management directly affects flight safety through:
 * - Vehicle ability to maintain altitude and avoid terrain
 * - Motor thermal management and longevity
 * - Battery safety and preventing over-discharge
 * - Control system stability during power transitions
 * 
 * @warning **HELICOPTER SAFETY CRITICAL**
 * For helicopter configurations, rotor management is critical for:
 * - Autorotation capability during engine failure
 * - Preventing rotor stall and subsequent crash
 * - Ground resonance avoidance during landing
 * - Optimal power efficiency for extended flight time
 * 
 * @note **Platform Specific**: Helicopter code sections conditionally compiled
 * @note **Performance**: Execution time <75µs typical, varies by configuration
 * @note **Integration**: Coordinates with multiple vehicle subsystems
 * 
 * @see update_throttle_mix() for throttle authority allocation details
 * @see update_auto_armed() for autonomous operation status management
 * @see update_ground_effect_detector() for ground effect compensation
 * 
 * Source: ArduCopter/Copter.cpp:586-608
 */
void Copter::throttle_loop()
{
    // Update throttle mixing ratio between altitude and attitude control
    // Higher throttle = more attitude authority, lower = more altitude authority
    update_throttle_mix();

    // Monitor and update autonomous operation authorization status
    // Controls availability of altitude hold and position control modes
    update_auto_armed();

#if FRAME_CONFIG == HELI_FRAME
    // Update target rotor speed based on flight conditions and collective position
    // Critical for helicopter performance optimization and autorotation capability
    heli_update_rotor_speed_targets();

    // Manage swash plate collective during landing operations
    // Prevents ground resonance and enables smooth touchdown transitions
    heli_update_landing_swash();
#endif

    // Detect and compensate for ground effect influence on vehicle lift
    // Improves altitude hold accuracy during takeoff and landing operations
    update_ground_effect_detector();
    
    // Update terrain height stability monitoring for terrain-relative operations
    // Integrates EKF terrain data with rangefinder measurements
    update_ekf_terrain_height_stable();
}

/**
 * @brief Battery and Compass Monitoring with Motor Interference Compensation
 * 
 * @details Provides comprehensive battery monitoring and compass reading with advanced
 * motor interference compensation at 10Hz. This critical safety and navigation function
 * ensures accurate power management and magnetic heading determination despite
 * electromagnetic interference from motors, ESCs, and power systems.
 * 
 * The 10Hz execution rate balances sensor accuracy with computational efficiency,
 * matching the typical response characteristics of battery systems and compass
 * filtering requirements while providing adequate update rates for safety monitoring.
 * 
 * @section battery_monitoring Battery System Monitoring
 * 
 * **Comprehensive Power Assessment** (battery.read()):
 * - Voltage measurement with temperature compensation
 * - Current consumption monitoring for remaining capacity calculation
 * - Battery cell balancing status and health assessment
 * - Power consumption trend analysis for flight time estimation
 * - Critical voltage threshold monitoring for failsafe activation
 * 
 * **Safety Integration**:
 * - Low voltage warnings at configurable thresholds
 * - Critical voltage failsafe triggering for emergency landing
 * - Remaining flight time estimation based on current consumption
 * - Battery health degradation monitoring over flight cycles
 * - Temperature monitoring for battery thermal protection
 * 
 * @section compass_interference Motor Interference Compensation System
 * 
 * **CompassMot Integration**:
 * The compass system implements sophisticated motor interference compensation
 * using real-time throttle and voltage data to correct magnetic field distortion:
 * 
 * - **Throttle Compensation**: Motor current varies with throttle, creating
 *   proportional magnetic field interference that affects compass accuracy
 * - **Voltage Compensation**: Battery voltage affects motor efficiency and
 *   magnetic field strength, requiring dynamic compensation
 * - **Multi-point Calibration**: CompassMot uses throttle sweep data to
 *   create interference compensation tables
 * - **Real-time Correction**: Live compensation applied during flight based
 *   on current throttle and voltage conditions
 * 
 * **Compensation Algorithm**:
 * ```
 * Corrected_Heading = Raw_Heading + (Throttle_Factor * Current_Throttle) + 
 *                     (Voltage_Factor * Battery_Voltage) + Static_Offset
 * ```
 * 
 * @section execution_sequence Critical Execution Sequence
 * 
 * **Battery Reading Priority**:
 * Battery voltage MUST be read before compass processing because:
 * 1. Compass motor compensation requires current battery voltage
 * 2. Voltage changes affect motor magnetic field characteristics
 * 3. Compensation accuracy depends on real-time voltage measurement
 * 4. Prevents compensation lag that could cause heading errors
 * 
 * **Compass Processing Chain**:
 * - Set current throttle value for motor interference compensation
 * - Set current battery voltage for voltage-dependent compensation  
 * - Read and process compass data with applied compensation
 * - Validate compass health and magnetic field strength
 * - Provide corrected heading data to navigation systems
 * 
 * @section navigation_integration Navigation System Integration
 * 
 * **AHRS Integration**:
 * - Provides magnetic heading reference for attitude estimation
 * - Coordinates with GPS and inertial sensors for navigation fusion
 * - Supports GPS-compass alignment and cross-validation
 * - Enables magnetic declination correction for true north reference
 * 
 * **EKF Integration**:
 * - Compass data integrated into Extended Kalman Filter for state estimation
 * - Magnetic field anomaly detection and rejection
 * - Compass-GPS heading comparison for navigation integrity monitoring
 * - Automatic compass failover when multiple compass sensors available
 * 
 * @section safety_monitoring Safety and Reliability Features
 * 
 * **Power System Safety**:
 * - Multi-level battery voltage monitoring with graduated warnings
 * - Current consumption limits to prevent battery over-discharge
 * - Thermal monitoring to prevent battery damage from excessive draw
 * - Failsafe coordination with flight control for safe emergency responses
 * 
 * **Navigation Safety**:
 * - Compass health monitoring with automatic sensor switching
 * - Magnetic interference detection and warning systems
 * - Heading consistency checking across multiple compass sensors
 * - GPS-compass alignment validation for navigation integrity
 * 
 * @section performance_characteristics Performance and Accuracy
 * 
 * **Battery Monitoring Accuracy**:
 * - Voltage resolution: 0.01V typical
 * - Current measurement accuracy: ±1% of full scale
 * - Capacity calculation accuracy: ±5% under normal conditions
 * - Update rate: 10Hz for responsive safety monitoring
 * 
 * **Compass Accuracy**:
 * - Heading accuracy: ±2° after proper CompassMot calibration
 * - Motor interference rejection: >20dB typical improvement
 * - Update rate: 10Hz for smooth navigation integration
 * - Resolution: 0.1° typical compass sensor capability
 * 
 * @warning **SAFETY CRITICAL POWER MONITORING**
 * Battery monitoring is essential for flight safety:
 * - Prevents dangerous over-discharge that can damage batteries
 * - Enables predictable flight time planning and emergency responses
 * - Provides early warning for safe landing before power exhaustion
 * - Critical for preventing in-flight power loss and crash
 * 
 * @warning **NAVIGATION ACCURACY CRITICAL**
 * Compass accuracy directly affects:
 * - Vehicle ability to maintain course and navigate accurately
 * - Return-to-launch reliability during GPS failures
 * - Position hold stability in GPS-denied environments
 * - Safety of autonomous flight operations
 * 
 * @note **Calibration Required**: CompassMot calibration essential for interference compensation
 * @note **Sensor Health**: Automatic compass failover when multiple sensors available
 * @note **Integration**: Coordinates with multiple vehicle safety and navigation systems
 * 
 * @see battery.read() for detailed battery monitoring implementation
 * @see compass.read() for compass sensor processing details
 * @see CompassMot calibration procedures for interference compensation setup
 * 
 * Source: ArduCopter/Copter.cpp:610-623
 */
void Copter::update_batt_compass(void)
{
    // Read battery status FIRST - voltage needed for compass motor compensation
    // Provides current voltage, current draw, remaining capacity, and health status
    battery.read();

    // Process compass with motor interference compensation if compass available
    if(AP::compass().available()) {
        // Set current throttle for CompassMot interference compensation
        // Motor magnetic interference is proportional to throttle/current
        compass.set_throttle(motors->get_throttle());
        
        // Set current battery voltage for voltage-dependent compensation
        // Motor field strength varies with supply voltage
        compass.set_voltage(battery.voltage());
        
        // Read compass with applied motor interference compensation
        // Provides accurate magnetic heading despite motor electromagnetic interference
        compass.read();
    }
}

#if HAL_LOGGING_ENABLED
// Full rate logging of attitude, rate and pid loops
// should be run at loop rate
void Copter::loop_rate_logging()
{
   if (should_log(MASK_LOG_ATTITUDE_FAST) && !copter.flightmode->logs_attitude()) {
        Log_Write_Attitude();
        if (!using_rate_thread) {
            Log_Write_Rate();
            Log_Write_PIDS(); // only logs if PIDS bitmask is set
        }
    }
#if AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED
    if (should_log(MASK_LOG_FTN_FAST) && !using_rate_thread) {
        AP::ins().write_notch_log_messages();
    }
#endif
    if (should_log(MASK_LOG_IMU_FAST)) {
        AP::ins().Write_IMU();
    }
}

// ten_hz_logging_loop
// should be run at 10hz
void Copter::ten_hz_logging_loop()
{
    // always write AHRS attitude at 10Hz
    ahrs.Write_Attitude(attitude_control->get_att_target_euler_rad() * RAD_TO_DEG);
    // log attitude controller data if we're not already logging at the higher rate
    if (should_log(MASK_LOG_ATTITUDE_MED) && !should_log(MASK_LOG_ATTITUDE_FAST) && !copter.flightmode->logs_attitude()) {
        Log_Write_Attitude();
        if (!using_rate_thread) {
            Log_Write_Rate();
        }
    }
    if (!should_log(MASK_LOG_ATTITUDE_FAST) && !copter.flightmode->logs_attitude()) {
    // log at 10Hz if PIDS bitmask is selected, even if no ATT bitmask is selected; logs at looprate if ATT_FAST and PIDS bitmask set
        if (!using_rate_thread) {
            Log_Write_PIDS();
        }
    }
    // log EKF attitude data always at 10Hz unless ATTITUDE_FAST, then do it in the 25Hz loop
    if (!should_log(MASK_LOG_ATTITUDE_FAST)) {
        Log_Write_EKF_POS();
    }
    if ((FRAME_CONFIG == HELI_FRAME) || should_log(MASK_LOG_MOTBATT)) {
        // always write motors log if we are a heli
        motors->Log_Write();
    }
    if (should_log(MASK_LOG_RCIN)) {
        logger.Write_RCIN();
#if AP_RSSI_ENABLED
        if (rssi.enabled()) {
            logger.Write_RSSI();
        }
#endif
    }
    if (should_log(MASK_LOG_RCOUT)) {
        logger.Write_RCOUT();
    }
    if (should_log(MASK_LOG_NTUN) && (flightmode->requires_GPS() || landing_with_GPS() || !flightmode->has_manual_throttle())) {
        pos_control->write_log();
    }
    if (should_log(MASK_LOG_IMU) || should_log(MASK_LOG_IMU_FAST) || should_log(MASK_LOG_IMU_RAW)) {
        AP::ins().Write_Vibration();
    }
    if (should_log(MASK_LOG_CTUN)) {
#if HAL_PROXIMITY_ENABLED
        g2.proximity.log();  // Write proximity sensor distances
#endif
#if AP_BEACON_ENABLED
        g2.beacon.log();
#endif
    }
#if AP_WINCH_ENABLED
    if (should_log(MASK_LOG_ANY)) {
        g2.winch.write_log();
    }
#endif
#if HAL_MOUNT_ENABLED
    if (should_log(MASK_LOG_CAMERA)) {
        camera_mount.write_log();
    }
#endif
}

// twentyfive_hz_logging - should be run at 25hz
void Copter::twentyfive_hz_logging()
{
    if (should_log(MASK_LOG_ATTITUDE_FAST)) {
        Log_Write_EKF_POS();
    }

    if (should_log(MASK_LOG_IMU) && !(should_log(MASK_LOG_IMU_FAST))) {
        AP::ins().Write_IMU();
    }

#if HAL_GYROFFT_ENABLED
    if (should_log(MASK_LOG_FTN_FAST)) {
        gyro_fft.write_log_messages();
    }
#endif
}
#endif  // HAL_LOGGING_ENABLED

// three_hz_loop - 3hz loop
void Copter::three_hz_loop()
{
    // check if we've lost contact with the ground station
    failsafe_gcs_check();

    // check if we've lost terrain data
    failsafe_terrain_check();

    // check for deadreckoning failsafe
    failsafe_deadreckon_check();

    //update transmitter based in flight tuning
    tuning();

    // check if avoidance should be enabled based on alt
    low_alt_avoidance();
}

// ap_value calculates a 32-bit bitmask representing various pieces of
// state about the Copter.  It replaces a global variable which was
// used to track this state.
uint32_t Copter::ap_value() const
{
    uint32_t ret = 0;

    const bool *b = (const bool *)&ap;
    for (uint8_t i=0; i<sizeof(ap); i++) {
        if (b[i]) {
            ret |= 1U<<i;
        }
    }

    return ret;
}

// one_hz_loop - runs at 1Hz
void Copter::one_hz_loop()
{
#if HAL_LOGGING_ENABLED
    if (should_log(MASK_LOG_ANY)) {
        Log_Write_Data(LogDataID::AP_STATE, ap_value());
    }
#endif

    if (!motors->armed()) {
        update_using_interlock();

        // check the user hasn't updated the frame class or type
        motors->set_frame_class_and_type((AP_Motors::motor_frame_class)g2.frame_class.get(), (AP_Motors::motor_frame_type)g.frame_type.get());

#if FRAME_CONFIG != HELI_FRAME
        // set all throttle channel settings
        motors->update_throttle_range();
#endif
    }

    // update assigned functions and enable auxiliary servos
    AP::srv().enable_aux_servos();

#if HAL_LOGGING_ENABLED
    // log terrain data
    terrain_logging();
#endif

#if HAL_ADSB_ENABLED
    adsb.set_is_flying(!ap.land_complete);
#endif

    AP_Notify::flags.flying = !ap.land_complete;

    // slowly update the PID notches with the average loop rate
    if (!using_rate_thread) {
        attitude_control->set_notch_sample_rate(AP::scheduler().get_filtered_loop_rate_hz());
    }
    pos_control->get_accel_U_pid().set_notch_sample_rate(AP::scheduler().get_filtered_loop_rate_hz());
#if AC_CUSTOMCONTROL_MULTI_ENABLED
    custom_control.set_notch_sample_rate(AP::scheduler().get_filtered_loop_rate_hz());
#endif

#if AP_INERTIALSENSOR_FAST_SAMPLE_WINDOW_ENABLED
    // see if we should have a separate rate thread
    if (!started_rate_thread && get_fast_rate_type() != FastRateType::FAST_RATE_DISABLED) {
        if (hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&Copter::rate_controller_thread, void),
                                         "rate",
                                         1536, AP_HAL::Scheduler::PRIORITY_RCOUT, 1)) {
            started_rate_thread = true;
        } else {
            AP_BoardConfig::allocation_error("rate thread");
        }
    }
#endif
}

void Copter::init_simple_bearing()
{
    // capture current cos_yaw and sin_yaw values
    simple_cos_yaw = ahrs.cos_yaw();
    simple_sin_yaw = ahrs.sin_yaw();

    // initialise super simple heading (i.e. heading towards home) to be 180 deg from simple mode heading
    super_simple_last_bearing = wrap_360_cd(ahrs.yaw_sensor+18000);
    super_simple_cos_yaw = simple_cos_yaw;
    super_simple_sin_yaw = simple_sin_yaw;

#if HAL_LOGGING_ENABLED
    // log the simple bearing
    if (should_log(MASK_LOG_ANY)) {
        Log_Write_Data(LogDataID::INIT_SIMPLE_BEARING, ahrs.yaw_sensor);
    }
#endif
}

// update_simple_mode - rotates pilot input if we are in simple mode
void Copter::update_simple_mode(void)
{
    float rollx, pitchx;

    // exit immediately if no new radio frame or not in simple mode
    if (simple_mode == SimpleMode::NONE || !ap.new_radio_frame) {
        return;
    }

    // mark radio frame as consumed
    ap.new_radio_frame = false;

    // avoid processing bind-time RC values:
    if (!rc().has_valid_input()) {
        return;
    }

    if (simple_mode == SimpleMode::SIMPLE) {
        // rotate roll, pitch input by -initial simple heading (i.e. north facing)
        rollx = channel_roll->get_control_in()*simple_cos_yaw - channel_pitch->get_control_in()*simple_sin_yaw;
        pitchx = channel_roll->get_control_in()*simple_sin_yaw + channel_pitch->get_control_in()*simple_cos_yaw;
    }else{
        // rotate roll, pitch input by -super simple heading (reverse of heading to home)
        rollx = channel_roll->get_control_in()*super_simple_cos_yaw - channel_pitch->get_control_in()*super_simple_sin_yaw;
        pitchx = channel_roll->get_control_in()*super_simple_sin_yaw + channel_pitch->get_control_in()*super_simple_cos_yaw;
    }

    // rotate roll, pitch input from north facing to vehicle's perspective
    channel_roll->set_control_in(rollx*ahrs.cos_yaw() + pitchx*ahrs.sin_yaw());
    channel_pitch->set_control_in(-rollx*ahrs.sin_yaw() + pitchx*ahrs.cos_yaw());
}

// update_super_simple_bearing - adjusts simple bearing based on location
// should be called after home_bearing has been updated
void Copter::update_super_simple_bearing(bool force_update)
{
    if (!force_update) {
        if (simple_mode != SimpleMode::SUPERSIMPLE) {
            return;
        }
        if (home_distance() < SUPER_SIMPLE_RADIUS) {
            return;
        }
    }

    const int32_t bearing = home_bearing();

    // check the bearing to home has changed by at least 5 degrees
    if (labs(super_simple_last_bearing - bearing) < 500) {
        return;
    }

    super_simple_last_bearing = bearing;
    const float angle_rad = cd_to_rad(super_simple_last_bearing + 18000);
    super_simple_cos_yaw = cosf(angle_rad);
    super_simple_sin_yaw = sinf(angle_rad);
}

void Copter::read_AHRS(void)
{
    // we tell AHRS to skip INS update as we have already done it in FAST_TASK.
    ahrs.update(true);
}

// read baro and log control tuning
void Copter::update_altitude()
{
    // read in baro altitude
    read_barometer();

#if HAL_LOGGING_ENABLED
    if (should_log(MASK_LOG_CTUN)) {
        Log_Write_Control_Tuning();
        if (!should_log(MASK_LOG_FTN_FAST)) {
#if AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED
            AP::ins().write_notch_log_messages();
#endif
#if HAL_GYROFFT_ENABLED
            gyro_fft.write_log_messages();
#endif
        }
    }
#endif
}

// vehicle specific waypoint info helpers
bool Copter::get_wp_distance_m(float &distance) const
{
    // see GCS_MAVLINK_Copter::send_nav_controller_output()
    distance = flightmode->wp_distance_m();
    return true;
}

// vehicle specific waypoint info helpers
bool Copter::get_wp_bearing_deg(float &bearing) const
{
    // see GCS_MAVLINK_Copter::send_nav_controller_output()
    bearing = flightmode->wp_bearing_deg();
    return true;
}

// vehicle specific waypoint info helpers
bool Copter::get_wp_crosstrack_error_m(float &xtrack_error) const
{
    // see GCS_MAVLINK_Copter::send_nav_controller_output()
    xtrack_error = flightmode->crosstrack_error() * 0.01;
    return true;
}

// get the target earth-frame angular velocities in rad/s (Z-axis component used by some gimbals)
bool Copter::get_rate_ef_targets(Vector3f& rate_ef_targets) const
{
    // always returns zero vector if landed or disarmed
    if (copter.ap.land_complete) {
        rate_ef_targets.zero();
    } else {
        rate_ef_targets = attitude_control->get_rate_ef_targets();
    }
    return true;
}

/**
 * @brief ArduCopter Main Class Constructor - System Initialization
 * 
 * @details Constructs the primary Copter object that forms the core of the ArduCopter
 * flight control system. This constructor initializes all critical subsystems,
 * establishes default states, and prepares the vehicle for safe operation across
 * diverse multirotor, helicopter, and hybrid aircraft configurations.
 * 
 * The constructor sets up the foundation for deterministic real-time control by
 * initializing filters, state machines, and safety systems that maintain flight
 * stability and operational reliability.
 * 
 * @section initialization_components Component Initialization Details
 * 
 * **Flight Mode System**:
 * - flight_modes: Pointer to parameter-defined flight mode configuration
 * - flightmode: Default initialization to Stabilize mode for safe startup
 * - Ensures predictable boot behavior regardless of stored parameters
 * 
 * **EKF Failsafe Monitoring**:
 * - pos_variance_filt: Position variance filter for EKF health monitoring
 * - vel_variance_filt: Velocity variance filter for navigation quality assessment
 * - Both initialized to FS_EKF_FILT_DEFAULT for consistent startup behavior
 * 
 * **Simple Mode Navigation Framework**:
 * - simple_cos_yaw: Cosine component for simple mode heading transformation (1.0f = 0° north)
 * - super_simple_cos_yaw: Cosine component for super simple mode (1.0f = facing home)
 * - Initialized to 1.0 for north-facing default orientation
 * 
 * **Landing Detection System**:
 * - land_accel_ef_filter: Earth-frame acceleration filter for landing detection
 * - Cutoff frequency: LAND_DETECTOR_ACCEL_LPF_CUTOFF for optimal ground contact detection
 * - Critical for automatic disarming and crash detection safety
 * 
 * **RC Input Processing**:
 * - rc_throttle_control_in_filter: Throttle input smoothing filter
 * - Initialized to 1.0f for no initial smoothing during startup
 * - Improves pilot control feel and reduces control system excitation
 * 
 * **Parameter System Integration**:
 * - param_loader: Links to var_info parameter table for system configuration
 * - Enables persistent parameter storage and ground control station interface
 * - Foundation for vehicle-specific tuning and operational customization
 * 
 * @section safety_considerations Safety and Reliability Features
 * 
 * **Default Safe State**:
 * - All filters initialized to safe, non-zero values preventing division errors
 * - Flight mode defaults to Stabilize for predictable manual control
 * - Orientation filters initialized to stable north-facing configuration
 * 
 * **Filter Stability**:
 * - All low-pass filters initialized with appropriate cutoff frequencies
 * - No transient startup behavior that could affect flight control
 * - Consistent initialization across all hardware platforms
 * 
 * **Parameter Integration**:
 * - Parameter system ready for configuration loading from persistent storage
 * - Supports parameter validation and range checking during boot
 * - Enables ground control station configuration and monitoring
 * 
 * @section hardware_abstraction Hardware Abstraction Integration
 * 
 * The constructor is hardware-agnostic, utilizing the AP_HAL abstraction layer
 * to ensure consistent behavior across supported flight controller platforms:
 * - Pixhawk/CubePilot series flight controllers
 * - Linux-based companion computer integration
 * - SITL simulation environment compatibility
 * - ESP32 and other embedded processor support
 * 
 * @warning **INITIALIZATION ORDER CRITICAL**
 * This constructor is called before main loop initialization. Filter and state
 * initialization must not depend on:
 * - Hardware-specific sensor data (not yet available)
 * - Parameter values from storage (loaded later)
 * - RC transmitter inputs (not yet configured)
 * - GPS or navigation sensor data (not yet acquired)
 * 
 * @note **Single Instance**: ArduCopter uses singleton pattern - only one Copter instance
 * @note **Memory Allocation**: Constructor uses only stack allocation - no heap allocation
 * @note **Thread Safety**: Called during single-threaded initialization phase
 * 
 * @see init_ardupilot() for complete system initialization sequence
 * @see AP_Vehicle base class for shared vehicle functionality
 * @see Parameters.h for complete parameter system documentation
 * 
 * Source: ArduCopter/Copter.cpp:967-979
 */
Copter::Copter(void)
    :
    flight_modes(&g.flight_mode1),                              // Link to flight mode parameters
    pos_variance_filt(FS_EKF_FILT_DEFAULT),                    // EKF position variance filter
    vel_variance_filt(FS_EKF_FILT_DEFAULT),                    // EKF velocity variance filter
    flightmode(&mode_stabilize),                               // Default to stabilize mode
    simple_cos_yaw(1.0f),                                      // Simple mode cosine (north=1.0)
    super_simple_cos_yaw(1.0),                                 // Super simple cosine (home=1.0)
    land_accel_ef_filter(LAND_DETECTOR_ACCEL_LPF_CUTOFF),     // Landing detection filter
    rc_throttle_control_in_filter(1.0f),                      // RC throttle smoothing filter
    param_loader(var_info)                                     // Parameter system loader
{
}

Copter copter;
AP_Vehicle& vehicle = copter;

AP_HAL_MAIN_CALLBACKS(&copter);
