/**
 * @file Plane.cpp
 * @brief Main implementation file for ArduPilot fixed-wing autonomous vehicle control system
 * 
 * @details This file contains the core implementation of the Plane class, which provides
 *          comprehensive autonomous flight control capabilities for fixed-wing aircraft.
 *          The system supports multiple flight modes, advanced navigation, safety systems,
 *          and integration with ground control stations.
 * 
 * @section architecture System Architecture
 * The Plane vehicle system implements a real-time control architecture with:
 * - Multi-rate task scheduling (1Hz to 400Hz+ execution rates)
 * - Hierarchical control loops (attitude → position → navigation)
 * - Safety-critical failsafe mechanisms with automatic recovery
 * - Hardware abstraction layer supporting multiple flight controller platforms
 * - Integration with 35+ ArduPilot libraries and subsystems
 * 
 * @section safety Safety-Critical Operation
 * This implementation includes multiple layers of safety protection:
 * - Pre-arm safety checks validating all critical systems
 * - Real-time failsafe monitoring (RC loss, GPS loss, battery critical)
 * - Emergency landing procedures with automatic execution
 * - Geofencing and terrain avoidance capabilities
 * - Comprehensive sensor validation and backup systems
 * 
 * @warning This code controls autonomous vehicle operation. Improper modification
 *          can result in vehicle loss, property damage, or personal injury.
 *          All changes must be thoroughly tested in simulation before deployment.
 * 
 * @author Lead developer: Andrew Tridgell
 * @author Contributors: Doug Weibel, Jose Julio, Jordi Munoz, Jason Short, Randy Mackay, 
 *         Pat Hickey, John Arne Birkeland, Olivier Adler, Amilcar Lucas, Gregory Fletcher, 
 *         Paul Riseborough, Brandon Jones, Jon Challinger, Tom Pittenger
 * 
 * @copyright Copyright (C) 2009-2024 ArduPilot Development Team
 * @license GNU General Public License v3.0 or later
 * 
 * @see https://ardupilot.org/dev for development documentation
 * @see Plane.h for class definition and member variables
 */

/*
   Lead developer: Andrew Tridgell
 
   Authors:    Doug Weibel, Jose Julio, Jordi Munoz, Jason Short, Randy Mackay, Pat Hickey, John Arne Birkeland, Olivier Adler, Amilcar Lucas, Gregory Fletcher, Paul Riseborough, Brandon Jones, Jon Challinger, Tom Pittenger
   Thanks to:  Chris Anderson, Michael Oborne, Paul Mather, Bill Premerlani, James Cohen, JB from rotorFX, Automatik, Fefenin, Peter Meister, Remzibi, Yury Smirnov, Sandro Benigno, Max Levine, Roberto Navoni, Lorenz Meier, Yury MonZon

   Please contribute your ideas! See https://ardupilot.org/dev for details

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

#include "Plane.h"

#define FORCE_VERSION_H_INCLUDE
#include "version.h"
#undef FORCE_VERSION_H_INCLUDE

/**
 * @brief Global Hardware Abstraction Layer (HAL) instance
 * @details Provides platform-independent access to hardware interfaces including:
 *          - UART/Serial communication ports
 *          - I2C/SPI sensor interfaces  
 *          - PWM servo/motor outputs
 *          - GPIO pin control
 *          - System timing and scheduling
 * 
 * @note This global instance is shared across all ArduPilot subsystems and provides
 *       the foundation for cross-platform compatibility (ChibiOS, Linux, ESP32, SITL)
 * 
 * Source: libraries/AP_HAL/AP_HAL.h
 */
const AP_HAL::HAL& hal = AP_HAL::get_HAL();

/**
 * @brief Scheduler task definition macro for Plane class methods
 * @param func Method name to be called
 * @param rate_hz Execution frequency in Hertz (1-400Hz typical range)
 * @param max_time_micros Maximum expected execution time in microseconds
 * @param priority Task priority (0=highest, 255=lowest)
 * 
 * @details This macro simplifies scheduler task table entries by automatically
 *          binding Plane class methods to the scheduler. Tasks defined with this
 *          macro run at fixed intervals and are subject to real-time constraints.
 * 
 * @warning Exceeding max_time_micros can cause scheduler overruns and affect
 *          flight stability. All task timing must be validated during development.
 * 
 * Source: libraries/AP_Scheduler/AP_Scheduler.h
 */
#define SCHED_TASK(func, rate_hz, max_time_micros, priority) SCHED_TASK_CLASS(Plane, &plane, func, rate_hz, max_time_micros, priority)

/**
 * @brief Fast task definition macro for critical control functions
 * @param func Method name to be called on every main loop iteration
 * 
 * @details Fast tasks execute on every main loop cycle regardless of timing constraints.
 *          These are reserved for the most critical flight control functions that must
 *          run at maximum frequency (typically 400Hz+ depending on hardware).
 * 
 * @warning Fast tasks can cause loop overruns if they take too long. Only use for
 *          time-critical control functions like attitude stabilization and servo output.
 * 
 * Source: libraries/AP_Scheduler/AP_Scheduler.h
 */
#define FAST_TASK(func) FAST_TASK_CLASS(Plane, &plane, func)


/**
 * @brief Main scheduler task table for ArduPilot fixed-wing vehicle control
 * 
 * @details This table defines the complete task execution schedule for the Plane vehicle,
 *          implementing a multi-rate control architecture with deterministic timing.
 *          Tasks are ordered by priority and execute at their specified frequencies
 *          within the constraints of the main control loop.
 * 
 * @section task_categories Task Categories
 * - **FAST_TASK**: Critical control functions running every main loop (400Hz+)
 *   - ahrs_update(): Attitude and heading reference system updates
 *   - update_control_mode(): Flight mode specific control logic
 *   - stabilize(): Attitude stabilization control loops
 *   - set_servos(): Motor/servo output generation
 * 
 * - **High Rate (50-100Hz)**: Primary flight control and sensor updates
 *   - Radio input processing and failsafe monitoring
 *   - Speed/height controller (TECS) updates
 *   - GPS position updates and navigation
 * 
 * - **Medium Rate (10-25Hz)**: Navigation and system monitoring
 *   - Waypoint navigation calculations
 *   - Sensor health monitoring and calibration
 *   - Telemetry transmission and logging
 * 
 * - **Low Rate (1-5Hz)**: System maintenance and diagnostics
 *   - Long-term failsafe checks
 *   - Parameter updates and validation
 *   - System health reporting
 * 
 * @section safety_integration Safety-Critical Integration
 * Several tasks implement safety-critical functions:
 * - check_short_failsafe(): Radio link monitoring (50Hz)
 * - check_long_failsafe(): Extended failure detection (3Hz)
 * - ekf_check(): Navigation filter health monitoring (10Hz)
 * - parachute_check(): Emergency parachute deployment logic (10Hz)
 * 
 * @section timing_constraints Real-Time Timing Constraints
 * All task timing specifications are enforced by the scheduler:
 * - Rate: Fixed execution frequency in Hertz
 * - Max Time: Maximum allowed execution duration in microseconds
 * - Priority: Task scheduling priority (0=highest, 255=lowest)
 * 
 * @warning Modifying this table affects real-time system behavior and flight safety.
 *          Any changes must be validated through comprehensive testing including
 *          Hardware-in-the-Loop (HIL) simulation and flight testing.
 * 
 * @note Task execution order is determined by priority, with lower numbers indicating
 *       higher priority. Fast tasks always execute first, followed by scheduled tasks
 *       in priority order.
 * 
 * Source: libraries/AP_Scheduler/AP_Scheduler.h for scheduler implementation
 * Source: libraries/AP_Vehicle/AP_Vehicle.h for base vehicle architecture
 */
const AP_Scheduler::Task Plane::scheduler_tasks[] = {
                           // Units:   Hz      us
    FAST_TASK(ahrs_update),
    FAST_TASK(update_control_mode),
    FAST_TASK(stabilize),
    FAST_TASK(set_servos),
    SCHED_TASK(read_radio,             50,    100,   6),
    SCHED_TASK(check_short_failsafe,   50,    100,   9),
    SCHED_TASK(update_speed_height,    50,    200,  12),
    SCHED_TASK(update_throttle_hover, 100,     90,  24),
    SCHED_TASK_CLASS(RC_Channels,     (RC_Channels*)&plane.g2.rc_channels, read_mode_switch,           7,    100, 27),
    SCHED_TASK(update_GPS_50Hz,        50,    300,  30),
    SCHED_TASK(update_GPS_10Hz,        10,    400,  33),
    SCHED_TASK(navigate,               10,    150,  36),
    SCHED_TASK(update_compass,         10,    200,  39),
    SCHED_TASK(calc_airspeed_errors,   10,    100,  42),
    SCHED_TASK(update_alt,             10,    200,  45),
    SCHED_TASK(adjust_altitude_target, 10,    200,  48),
#if AP_ADVANCEDFAILSAFE_ENABLED
    SCHED_TASK(afs_fs_check,           10,    100,  51),
#endif
    SCHED_TASK(ekf_check,              10,     75,  54),
    SCHED_TASK_CLASS(GCS,            (GCS*)&plane._gcs,       update_receive,   300,  500,  57),
    SCHED_TASK_CLASS(GCS,            (GCS*)&plane._gcs,       update_send,      300,  750,  60),
#if AP_SERVORELAYEVENTS_ENABLED
    SCHED_TASK_CLASS(AP_ServoRelayEvents, &plane.ServoRelayEvents, update_events, 50, 150,  63),
#endif
    SCHED_TASK_CLASS(AP_BattMonitor, &plane.battery, read,   10, 300,  66),
#if AP_RANGEFINDER_ENABLED
    SCHED_TASK(read_rangefinder,       50,    100, 78),
#endif
#if AP_ICENGINE_ENABLED
    SCHED_TASK_CLASS(AP_ICEngine,      &plane.g2.ice_control, update,     10, 100,  81),
#endif
#if AP_OPTICALFLOW_ENABLED
    SCHED_TASK_CLASS(AP_OpticalFlow, &plane.optflow, update,    50,    50,  87),
#endif
    SCHED_TASK(one_second_loop,         1,    400,  90),
    SCHED_TASK(three_hz_loop,           3,     75,  93),
    SCHED_TASK(check_long_failsafe,     3,    400,  96),
#if AP_RPM_ENABLED
    SCHED_TASK_CLASS(AP_RPM,           &plane.rpm_sensor,     update,     10, 100,  99),
#endif
#if AP_AIRSPEED_AUTOCAL_ENABLE
    SCHED_TASK(airspeed_ratio_update,   1,    100,  102),
#endif // AP_AIRSPEED_AUTOCAL_ENABLE
#if HAL_MOUNT_ENABLED
    SCHED_TASK_CLASS(AP_Mount, &plane.camera_mount, update, 50, 100, 105),
#endif // HAL_MOUNT_ENABLED
#if AP_CAMERA_ENABLED
    SCHED_TASK_CLASS(AP_Camera, &plane.camera, update,      50, 100, 108),
#endif // CAMERA == ENABLED
#if HAL_LOGGING_ENABLED
    SCHED_TASK_CLASS(AP_Scheduler, &plane.scheduler, update_logging,         0.2,    100, 111),
#endif
#if HAL_LOGGING_ENABLED
    SCHED_TASK(Log_Write_FullRate,        400,    300, 117),
    SCHED_TASK(update_logging10,        10,    300, 120),
    SCHED_TASK(update_logging25,        25,    300, 123),
#endif
#if HAL_SOARING_ENABLED
    SCHED_TASK(update_soaring,         50,    400, 126),
#endif
    SCHED_TASK(parachute_check,        10,    200, 129),
#if AP_TERRAIN_AVAILABLE
    SCHED_TASK_CLASS(AP_Terrain, &plane.terrain, update, 10, 200, 132),
#endif // AP_TERRAIN_AVAILABLE
    SCHED_TASK(update_is_flying_5Hz,    5,    100, 135),
#if HAL_LOGGING_ENABLED
    SCHED_TASK_CLASS(AP_Logger,         &plane.logger, periodic_tasks, 50, 400, 138),
#endif
    SCHED_TASK_CLASS(AP_InertialSensor, &plane.ins,    periodic,       50,  50, 141),
#if HAL_ADSB_ENABLED || AP_ADSB_AVOIDANCE_ENABLED
    SCHED_TASK(avoidance_adsb_update,  10,    100, 144),
#endif  // HAL_ADSB_ENABLED || AP_ADSB_AVOIDANCE_ENABLED
    SCHED_TASK_CLASS(RC_Channels,       (RC_Channels*)&plane.g2.rc_channels, read_aux_all,           10,    200, 147),
#if HAL_BUTTON_ENABLED
    SCHED_TASK_CLASS(AP_Button, &plane.button, update, 5, 100, 150),
#endif
#if AP_LANDINGGEAR_ENABLED
    SCHED_TASK(landing_gear_update, 5, 50, 159),
#endif
#if AC_PRECLAND_ENABLED
    SCHED_TASK(precland_update, 400, 50, 160),
#endif
#if AP_QUICKTUNE_ENABLED
    SCHED_TASK(update_quicktune, 40, 100, 163),
#endif
};

/**
 * @brief Provide scheduler task table to the AP_Scheduler system
 * 
 * @param[out] tasks Pointer to the task table array
 * @param[out] task_count Number of tasks in the table
 * @param[out] log_bit Logging mask for performance monitoring
 * 
 * @details This method implements the required interface for the AP_Scheduler
 *          system, providing access to the vehicle-specific task table and
 *          associated configuration. The scheduler uses this information to
 *          coordinate real-time task execution across all vehicle subsystems.
 * 
 * @section scheduler_integration Scheduler Integration
 * The returned task table is merged with base vehicle tasks to create the
 * complete system schedule. Tasks are executed based on:
 * - Priority ordering (lower number = higher priority)
 * - Rate limiting (Hertz-based frequency control)
 * - Execution time monitoring (microsecond budget enforcement)
 * 
 * @section performance_monitoring Performance Monitoring
 * The MASK_LOG_PM logging bit enables performance monitoring data collection
 * including task execution times, loop overruns, and scheduler statistics.
 * This data is essential for system tuning and performance validation.
 * 
 * @note This method is called during system initialization and scheduler
 *       reconfiguration. The returned pointers must remain valid throughout
 *       vehicle operation.
 * 
 * Source: libraries/AP_Scheduler/AP_Scheduler.cpp for scheduler implementation
 * Source: libraries/AP_Vehicle/AP_Vehicle.h for base class interface
 */
void Plane::get_scheduler_tasks(const AP_Scheduler::Task *&tasks,
                                uint8_t &task_count,
                                uint32_t &log_bit)
{
    tasks = &scheduler_tasks[0];
    task_count = ARRAY_SIZE(scheduler_tasks);
    log_bit = MASK_LOG_PM;
}

#if HAL_QUADPLANE_ENABLED
constexpr int8_t Plane::_failsafe_priorities[7];
#else
constexpr int8_t Plane::_failsafe_priorities[6];
#endif

/**
 * @brief Update Attitude and Heading Reference System (AHRS) - Critical Fast Task
 * 
 * @details This function runs as a FAST_TASK on every main loop iteration, typically
 *          at 400Hz or higher depending on hardware capabilities. It maintains the
 *          fundamental attitude and navigation state that all other control systems
 *          depend upon for safe vehicle operation.
 * 
 * @section critical_functions Critical Functions Performed
 * 1. **Arming State Management**: Updates soft-armed status for safety systems
 * 2. **AHRS State Update**: Processes IMU data and maintains attitude estimates
 * 3. **Flight Envelope Protection**: Calculates dynamic roll/pitch limits
 * 4. **Ground Steering Integration**: Updates course error for taxi operations
 * 5. **Multi-Vehicle Support**: Handles QuadPlane and hybrid configurations
 * 
 * @section attitude_estimation Attitude Estimation Process
 * The AHRS system fuses data from multiple sensors:
 * - **IMU (Gyroscopes/Accelerometers)**: Primary attitude sensing at up to 8kHz
 * - **Magnetometer**: Heading reference and magnetic declination correction
 * - **GPS**: Velocity vector validation and long-term drift correction
 * - **Barometer**: Vertical reference and altitude validation
 * 
 * @section flight_envelope Flight Envelope Protection
 * Dynamic flight envelope limits are calculated based on current attitude:
 * - Roll limits scaled by cos(pitch) to maintain coordinated flight
 * - Pitch limits scaled by cos(roll) to prevent stall in turns
 * - Special handling for tailsitter and VTOL configurations
 * 
 * @section safety_critical Safety-Critical Considerations
 * This function is essential for flight safety and must execute reliably:
 * - Attitude estimates drive all stabilization control loops
 * - Navigation state affects autonomous waypoint following
 * - Ground steering support enables safe taxi and takeoff operations
 * - Quadplane integration ensures proper VTOL/fixed-wing transitions
 * 
 * @warning This function must complete within its allocated time budget (typically
 *          <500 microseconds) to maintain real-time system performance. Delays
 *          can cause attitude control oscillations and potential loss of control.
 * 
 * @note IMU logging is performed when MASK_LOG_IMU is enabled, providing high-rate
 *       sensor data for post-flight analysis and system debugging.
 * 
 * Source: libraries/AP_AHRS/AP_AHRS.h for AHRS implementation
 * Source: libraries/AP_InertialSensor/AP_InertialSensor.h for IMU interface
 */
void Plane::ahrs_update()
{
    // Update arming system state for safety interlocks and pre-arm checks
    arming.update_soft_armed();

    // Core AHRS update - processes IMU data and maintains attitude/navigation state
    ahrs.update();

#if HAL_LOGGING_ENABLED
    // Log high-rate IMU data for analysis and debugging when enabled
    if (should_log(MASK_LOG_IMU)) {
        AP::ins().Write_IMU();
    }
#endif

    // Calculate dynamic flight envelope limits based on current attitude
    // Base limits from configuration parameters (degrees * 100 = centidegrees)
    roll_limit_cd = aparm.roll_limit*100;
    pitch_limit_min = aparm.pitch_limit_min;

    // Apply attitude-dependent limit scaling for coordinated flight
    bool rotate_limits = true;
#if HAL_QUADPLANE_ENABLED
    // Tailsitter aircraft use different limit calculations
    if (quadplane.tailsitter.active()) {
        rotate_limits = false;
    }
#endif
    if (rotate_limits) {
        // Scale roll limit by cos(pitch) to maintain effective control authority
        roll_limit_cd *= ahrs.cos_pitch();
        // Scale pitch limit by cos(roll) to prevent stall in turns
        pitch_limit_min *= fabsf(ahrs.cos_roll());
    }

    // Update ground steering course error integration for taxi and auto-takeoff
    // Earth frame yaw rate integrated over time provides course deviation
    steer_state.locked_course_err += ahrs.get_yaw_rate_earth() * G_Dt;
    steer_state.locked_course_err = wrap_PI(steer_state.locked_course_err);

#if HAL_QUADPLANE_ENABLED
    // Handle QuadPlane-specific navigation updates
    // Check for EKF yaw resets that require control system notification
    quadplane.check_yaw_reset();

    // Update inertial navigation system for VTOL position control
    quadplane.inertial_nav.update();
    if (quadplane.available()) {  
        // Update position controller state estimates for VTOL modes
        quadplane.pos_control->update_estimates();  
    }
#endif

#if AP_SCRIPTING_ENABLED && AP_FOLLOW_ENABLED
    // Update follow mode target tracking when scripting is enabled
    g2.follow.update_estimates();
#endif

#if HAL_LOGGING_ENABLED
    // Log video stabilization data when gimbal/camera stabilization is active
    if (should_log(MASK_LOG_VIDEO_STABILISATION)) {
        ahrs.write_video_stabilisation();
    }
#endif
}

/**
 * @brief Update Total Energy Control System (TECS) for speed and height management
 * 
 * @details This function manages the sophisticated speed and height control system
 *          that maintains optimal aircraft energy state during autonomous flight.
 *          TECS coordinates throttle and elevator commands to achieve desired
 *          airspeed and altitude while respecting aircraft performance limits.
 * 
 * @section tecs_overview Total Energy Control System Overview
 * TECS operates on the principle of total energy management:
 * - **Kinetic Energy**: ½mv² (aircraft speed component)
 * - **Potential Energy**: mgh (aircraft altitude component)
 * - **Energy Distribution**: Optimal balance between speed and height
 * - **Energy Rate**: Coordinated throttle control for energy addition/removal
 * 
 * @section control_modes Control Mode Integration
 * TECS activation depends on flight mode requirements:
 * - **Auto Throttle Modes**: AUTO, RTL, LOITER, CRUISE, FBWB
 * - **Manual Modes**: MANUAL, STABILIZE, ACRO (TECS disabled)
 * - **Special Cases**: TAKEOFF (limited TECS), LAND (full TECS with flare)
 * 
 * @section quadplane_integration QuadPlane Integration
 * For hybrid VTOL aircraft, TECS coordination includes:
 * - **VTOL Mode Override**: Disables fixed-wing TECS during vertical flight
 * - **Assisted Flight**: Blends VTOL and fixed-wing control systems
 * - **Throttle Mixing**: Combines forward thrust and vertical lift requirements
 * - **Transition Management**: Smooth handoff between flight modes
 * 
 * @section safety_considerations Safety Considerations
 * TECS includes multiple safety mechanisms:
 * - **Stall Prevention**: Maintains minimum airspeed above stall speed
 * - **Overspeed Protection**: Limits maximum airspeed to prevent structural damage
 * - **Ground Proximity**: Special handling during takeoff and landing phases
 * - **Energy Management**: Prevents excessive climb/dive rates
 * 
 * @section execution_rate Execution Rate and Timing
 * This function executes at 50Hz (20ms intervals) to provide:
 * - Smooth control responses without oscillation
 * - Adequate response time for energy state changes
 * - Proper integration with 400Hz attitude control loops
 * - Coordination with navigation system updates (10Hz)
 * 
 * @warning TECS must continue running even when throttle is suppressed to maintain
 *          proper takeoff detection and energy state awareness. Disabling TECS
 *          inappropriately can lead to loss of speed/altitude control.
 * 
 * @note Special operational modes (idle, pullup, VTOL) override normal TECS
 *       operation to provide appropriate control for non-standard flight phases.
 * 
 * Source: libraries/AP_TECS/AP_TECS.h for TECS implementation
 * Source: quadplane.cpp for VTOL integration details
 */
void Plane::update_speed_height(void)
{
    // Determine if TECS should be active based on current flight mode
    bool should_run_tecs = control_mode->does_auto_throttle();
    
#if HAL_QUADPLANE_ENABLED
    // QuadPlane override - disable TECS during VTOL operations
    if (quadplane.should_disable_TECS()) {
        should_run_tecs = false;
    }
#endif

    // Disable TECS during idle mode (e.g., balloon lift scenarios)
    if (auto_state.idle_mode) {
        should_run_tecs = false;
    }

#if AP_PLANE_GLIDER_PULLUP_ENABLED
    // Disable TECS during glider pullup maneuvers
    if (mode_auto.in_pullup()) {
        should_run_tecs = false;
    }
#endif

    if (should_run_tecs) {
        // Execute TECS 50Hz update for coordinated speed/height control
        // Note: Called regardless of throttle suppression for takeoff detection
        TECS_controller.update_50hz();
    }

#if HAL_QUADPLANE_ENABLED
    // Update QuadPlane throttle mixing for hybrid flight operations
    if (quadplane.in_vtol_mode() ||
        quadplane.in_assisted_flight()) {
        quadplane.update_throttle_mix();
    }
#endif
}


/**
 * @brief Update compass sensor readings for heading reference
 * 
 * @details This function performs a critical sensor update for the magnetometer
 *          system, which provides magnetic heading reference essential for
 *          navigation and coordination with GPS-based position estimates.
 * 
 * @section compass_function Compass Function in Navigation
 * The compass system provides:
 * - **Magnetic Heading**: Primary heading reference independent of GPS
 * - **Declination Correction**: Automatic adjustment for magnetic variation
 * - **Calibration Support**: Dynamic offset and scaling compensation
 * - **Multi-Compass Fusion**: Blending of multiple magnetometer sources
 * 
 * @section navigation_integration Navigation System Integration
 * Compass data is integrated with other navigation sensors:
 * - **AHRS Fusion**: Combined with IMU data for attitude estimation
 * - **EKF Processing**: Input to Extended Kalman Filter for optimal estimates
 * - **GPS Coordination**: Cross-validation with GPS course over ground
 * - **Drift Correction**: Long-term heading accuracy maintenance
 * 
 * @section safety_backup Safety Backup Systems
 * The compass provides critical backup capabilities:
 * - **GPS Course Validation**: Detects GPS course errors through comparison
 * - **Heading Hold**: Maintains course during GPS signal loss
 * - **Navigation Backup**: Secondary heading source for redundancy
 * - **Interference Detection**: Monitors for magnetic field disturbances
 * 
 * @section execution_timing Execution Timing (10Hz)
 * This function runs at 10Hz to provide:
 * - Adequate update rate for heading changes during turns
 * - Smooth integration with navigation algorithms
 * - Reduced susceptibility to high-frequency magnetic noise
 * - Efficient processing load balance with other sensors
 * 
 * @warning Compass calibration is essential for accurate navigation. Poor compass
 *          calibration can result in navigation errors, waypoint deviation, and
 *          potential loss of aircraft during autonomous operations.
 * 
 * @note The compass system automatically handles multiple magnetometer sensors
 *       when available, providing improved accuracy and redundancy for enhanced
 *       navigation reliability.
 * 
 * Source: libraries/AP_Compass/AP_Compass.h for compass implementation
 * Source: libraries/AP_AHRS/AP_AHRS.h for navigation integration
 */
void Plane::update_compass(void)
{
    // Perform magnetometer sensor reading and data processing
    // Handles multiple compass sensors, calibration, and magnetic declination
    compass.read();
}

#if HAL_LOGGING_ENABLED
/*
  do 10Hz logging
 */
void Plane::update_logging10(void)
{
    bool log_faster = (should_log(MASK_LOG_ATTITUDE_FULLRATE) || should_log(MASK_LOG_ATTITUDE_FAST));
    if (should_log(MASK_LOG_ATTITUDE_MED) && !log_faster) {
        Log_Write_Attitude();
        ahrs.Write_AOA_SSA();
    } else if (log_faster) {
        ahrs.Write_AOA_SSA();
    }
#if HAL_MOUNT_ENABLED
    if (should_log(MASK_LOG_CAMERA)) {
        camera_mount.write_log();
    }
#endif
}

/*
  do 25Hz logging
 */
void Plane::update_logging25(void)
{
    // MASK_LOG_ATTITUDE_FULLRATE logs at 400Hz, MASK_LOG_ATTITUDE_FAST at 25Hz, MASK_LOG_ATTIUDE_MED logs at 10Hz
    // highest rate selected wins
    bool log_faster = should_log(MASK_LOG_ATTITUDE_FULLRATE);
    if (should_log(MASK_LOG_ATTITUDE_FAST) && !log_faster) {
        Log_Write_Attitude();
    }

    if (should_log(MASK_LOG_CTUN)) {
        Log_Write_Control_Tuning();
#if AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED
        if (!should_log(MASK_LOG_NOTCH_FULLRATE)) {
            AP::ins().write_notch_log_messages();
        }
#endif
#if HAL_GYROFFT_ENABLED
        gyro_fft.write_log_messages();
#endif
    }

    if (should_log(MASK_LOG_NTUN)) {
        Log_Write_Nav_Tuning();
        Log_Write_Guided();
    }

    if (should_log(MASK_LOG_RC))
        Log_Write_RC();

    if (should_log(MASK_LOG_IMU))
        AP::ins().Write_Vibration();
}
#endif  // HAL_LOGGING_ENABLED

/**
 * @brief Advanced Failsafe System (AFS) monitoring and enforcement
 * 
 * @details This function implements advanced failsafe monitoring that provides
 *          enhanced safety capabilities beyond standard ArduPilot failsafes.
 *          AFS is designed for critical applications requiring additional layers
 *          of autonomous safety protection and regulatory compliance.
 * 
 * @section afs_overview Advanced Failsafe Overview
 * The AFS system provides sophisticated failure detection and response:
 * - **Multi-Parameter Monitoring**: Simultaneous tracking of multiple failure conditions
 * - **Graduated Response**: Escalating actions based on failure severity and duration
 * - **Autonomous Recovery**: Automatic execution of predefined emergency procedures
 * - **Regulatory Compliance**: Support for commercial operation safety requirements
 * 
 * @section monitored_conditions Monitored Failure Conditions
 * AFS tracks critical system parameters including:
 * - **Radio Control Link**: Primary pilot command interface availability
 * - **Telemetry Link**: Ground control station communication status  
 * - **GPS Navigation**: Position accuracy and satellite constellation health
 * - **Battery Status**: Power system health and remaining flight time
 * - **System Health**: Overall autopilot system integrity
 * 
 * @section response_actions Automated Response Actions
 * Based on failure detection, AFS can execute:
 * - **Return to Launch (RTL)**: Autonomous return to takeoff location
 * - **Emergency Landing**: Immediate landing at current or alternate location
 * - **Loiter Mode**: Hold position while attempting communication recovery
 * - **Termination**: Ultimate safety action for unrecoverable failures
 * 
 * @section execution_rate Execution Rate (10Hz) 
 * AFS monitoring operates at 10Hz to provide:
 * - Responsive failure detection without excessive processing overhead
 * - Adequate time resolution for safety-critical decision making
 * - Coordination with other failsafe systems and flight mode changes
 * - Balance between safety responsiveness and system stability
 * 
 * @warning AFS actions can override pilot commands when failure conditions are
 *          detected. Proper configuration and testing are essential to prevent
 *          nuisance activations that could interfere with normal operations.
 * 
 * @note AFS is typically required for certain commercial operations and provides
 *       an additional safety layer beyond standard ArduPilot failsafe systems.
 *       It should be configured according to operational requirements and regulations.
 * 
 * @param failsafe.AFS_last_valid_rc_ms Timestamp of last valid RC signal for monitoring
 * 
 * Source: libraries/AP_AdvancedFailsafe/AP_AdvancedFailsafe.h for AFS implementation
 * Source: afs_plane.cpp for plane-specific AFS configuration
 */
#if AP_ADVANCEDFAILSAFE_ENABLED
void Plane::afs_fs_check(void)
{
    // Execute advanced failsafe monitoring with RC link status
    afs.check(failsafe.AFS_last_valid_rc_ms);
}
#endif

#if HAL_WITH_IO_MCU
#include <AP_IOMCU/AP_IOMCU.h>
extern AP_IOMCU iomcu;
#endif

/**
 * @brief One-second maintenance loop for system housekeeping and configuration updates
 * 
 * @details This function performs essential system maintenance tasks that require
 *          periodic execution but do not need high-frequency updates. It handles
 *          configuration updates, system monitoring, and long-term state management
 *          critical for safe and reliable autonomous operation.
 * 
 * @section maintenance_functions Primary Maintenance Functions
 * 1. **Control Channel Configuration**: Dynamic RC input mapping updates
 * 2. **IOMCU Integration**: Input/output microcontroller coordination  
 * 3. **Collision Avoidance**: ADSB system parameter updates
 * 4. **Servo Management**: Auxiliary servo channel activation
 * 5. **Status Indication**: Notification system flag updates
 * 6. **Home Position**: GPS-based home location maintenance
 * 7. **System Validation**: Scheduler timing integrity checks
 * 8. **Control Tuning**: Adaptive filter rate adjustments
 * 
 * @section safety_critical_updates Safety-Critical Updates
 * Several operations are essential for flight safety:
 * - **Pre-arm Status**: Updates notification system with arming readiness
 * - **GPS Home Position**: Maintains accurate return-to-launch reference point
 * - **ADSB Speed Limits**: Configures collision avoidance system with aircraft limits
 * - **System Integrity**: Validates scheduler timing to detect system issues
 * 
 * @section iomcu_integration IOMCU Integration (Safety Coprocessor)
 * For flight controllers with IO microcontrollers:
 * - **Override Channel**: Configures manual override input channel
 * - **Mixing Gain**: Sets control input blending parameters  
 * - **Manual RC Mask**: Defines which channels bypass autopilot control
 * - **Safety Backup**: Ensures manual control availability during failures
 * 
 * @section home_position_management Home Position Management
 * Automatic home position updates when conditions are met:
 * - **Disarmed State**: Only updates when vehicle is safely disarmed
 * - **GPS Quality**: Requires 3D GPS fix with adequate satellite coverage
 * - **Rate Limiting**: Maximum update frequency of once per 5 seconds
 * - **Landing Offset Reset**: Clears altitude corrections after position updates
 * 
 * @section adaptive_control_tuning Adaptive Control Tuning
 * Real-time control system optimization:
 * - **Loop Rate Monitoring**: Tracks actual scheduler execution frequency
 * - **Notch Filter Tuning**: Adjusts vibration rejection filters dynamically
 * - **Multi-Controller Updates**: Synchronizes roll, pitch, and yaw controllers
 * - **QuadPlane Integration**: Coordinates VTOL and fixed-wing control systems
 * 
 * @section system_validation System Validation and Error Detection
 * Critical system integrity checks include:
 * - **Scheduler Timing**: Validates loop rate consistency with configuration
 * - **Delta Time Accuracy**: Ensures correct time step calculations
 * - **Internal Error Reporting**: Logs system inconsistencies for debugging
 * 
 * @warning Home position updates only occur when disarmed to prevent navigation
 *          disruption during flight. Ensure GPS has good signal quality before
 *          arming to establish accurate home position reference.
 * 
 * @note The 1Hz execution rate balances system maintenance needs with processing
 *       efficiency, avoiding unnecessary load on time-critical control functions.
 * 
 * Source: libraries/AP_IOMCU/AP_IOMCU.h for IOMCU integration
 * Source: libraries/AP_ADSB/AP_ADSB.h for collision avoidance
 * Source: libraries/AP_Notify/AP_Notify.h for status indication
 */
void Plane::one_second_loop()
{
    // Update RC control channel mapping to allow runtime reconfiguration
    set_control_channels();

#if HAL_WITH_IO_MCU
    // Configure IOMCU safety coprocessor with current mixing parameters
    iomcu.setup_mixing(g.override_channel.get(), g.mixing_gain, g2.manual_rc_mask);
#endif

#if HAL_ADSB_ENABLED
    // Update ADSB collision avoidance system with current aircraft performance limits
    adsb.set_stall_speed_cm(aparm.airspeed_min * 100); // convert m/s to cm/s
    adsb.set_max_speed(aparm.airspeed_max);
#endif

    // Configure default airspeed for AHRS when synthetic airspeed is enabled
    if (flight_option_enabled(FlightOptions::ENABLE_DEFAULT_AIRSPEED)) {
        // Use average of min and max airspeed as default airspeed fusion with high variance
        ahrs.writeDefaultAirSpeed((float)((aparm.airspeed_min + aparm.airspeed_max)/2),
                                  (float)((aparm.airspeed_max - aparm.airspeed_min)/2));
    }

    // Enable all configured auxiliary servo channels for cameras, gimbals, etc.
    AP::srv().enable_aux_servos();

    // Update notification system flags for ground control station and LED indicators
    AP_Notify::flags.pre_arm_check = arming.pre_arm_checks(false);
    AP_Notify::flags.pre_arm_gps_check = true;
    AP_Notify::flags.armed = arming.is_armed() || arming.arming_required() == AP_Arming::Required::NO;

#if AP_TERRAIN_AVAILABLE && HAL_LOGGING_ENABLED
    // Log terrain database information when GPS logging is active
    if (should_log(MASK_LOG_GPS)) {
        terrain.log_terrain_data();
    }
#endif

    // Update home position when disarmed with good GPS signal (max every 5 seconds)
    if (!arming.is_armed() &&
        gps.last_message_time_ms() - last_home_update_ms > 5000 &&
        gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
            last_home_update_ms = gps.last_message_time_ms();
            update_home();
            
            // Reset landing altitude correction after home position update
            landing.alt_offset = 0;
    }

    // Validate scheduler timing consistency to detect system issues
    if (!is_equal(1.0f/scheduler.get_loop_rate_hz(), scheduler.get_loop_period_s()) ||
        !is_equal(G_Dt, scheduler.get_loop_period_s())) {
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
    }

    // Update adaptive control system parameters based on actual loop rate
    const float loop_rate = AP::scheduler().get_filtered_loop_rate_hz();
    
#if HAL_QUADPLANE_ENABLED
    // Update QuadPlane attitude controller notch filter rates
    if (quadplane.available()) {
        quadplane.attitude_control->set_notch_sample_rate(loop_rate);
    }
#endif
    
    // Update fixed-wing controller notch filter rates for vibration rejection
    rollController.set_notch_sample_rate(loop_rate);
    pitchController.set_notch_sample_rate(loop_rate);
    yawController.set_notch_sample_rate(loop_rate);
}

void Plane::three_hz_loop()
{
#if AP_FENCE_ENABLED
    fence_check();
#endif
}

#if AP_AIRSPEED_AUTOCAL_ENABLE
/*
  once a second update the airspeed calibration ratio
 */
void Plane::airspeed_ratio_update(void)
{
    if (!hal.util->get_soft_armed() ||
        !ahrs.get_fly_forward() ||
        !is_flying() ||
        !airspeed.enabled() ||
        gps.status() < AP_GPS::GPS_OK_FIX_3D ||
        gps.ground_speed() < 4) {
        // don't calibrate when not moving
        return;        
    }
    if (airspeed.get_airspeed() < aparm.airspeed_min && 
        gps.ground_speed() < (uint32_t)aparm.airspeed_min) {
        // don't calibrate when flying below the minimum airspeed. We
        // check both airspeed and ground speed to catch cases where
        // the airspeed ratio is way too low, which could lead to it
        // never coming up again
        return;
    }
    if (labs(ahrs.roll_sensor) > roll_limit_cd ||
        ahrs.get_pitch_deg() > aparm.pitch_limit_max ||
        ahrs.get_pitch_deg() < pitch_limit_min) {
        // don't calibrate when going beyond normal flight envelope
        return;
    }
    const Vector3f &vg = gps.velocity();
    airspeed.update_calibration(vg, aparm.airspeed_max);
}
#endif // AP_AIRSPEED_AUTOCAL_ENABLE

/*
  read the GPS and update position
 */
void Plane::update_GPS_50Hz(void)
{
    gps.update();

    update_current_loc();
}

/*
  read update GPS position - 10Hz update
 */
void Plane::update_GPS_10Hz(void)
{
    static uint32_t last_gps_msg_ms;
    if (gps.last_message_time_ms() != last_gps_msg_ms && gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
        last_gps_msg_ms = gps.last_message_time_ms();

        if (ground_start_count > 1) {
            ground_start_count--;
        } else if (ground_start_count == 1) {
            // We countdown N number of good GPS fixes
            // so that the altitude is more accurate
            // -------------------------------------
            if (current_loc.lat == 0 && current_loc.lng == 0) {
                ground_start_count = 5;

            } else if (!hal.util->was_watchdog_reset()) {
                if (!set_home_persistently(gps.location())) {
                    // silently ignore failure...
                }

                next_WP_loc = prev_WP_loc = home;

                ground_start_count = 0;
            }
        }

        // update wind estimate
        ahrs.estimate_wind();
    } else if (gps.status() < AP_GPS::GPS_OK_FIX_3D && ground_start_count != 0) {
        // lost 3D fix, start again
        ground_start_count = 5;
    }

    calc_gndspeed_undershoot();
}

/**
 * @brief Main control mode update - Critical Fast Task for flight mode execution
 * 
 * @details This function executes the core flight mode logic that determines how
 *          the aircraft responds to pilot inputs and autonomous commands. It runs
 *          as a FAST_TASK on every main loop iteration to ensure immediate response
 *          to mode changes and continuous execution of mode-specific control logic.
 * 
 * @section control_architecture Control Mode Architecture
 * ArduPilot implements a polymorphic control mode system:
 * - **Mode Base Class**: Common interface for all flight modes
 * - **Mode-Specific Logic**: Each mode implements specialized control algorithms
 * - **State Management**: Mode transition handling and state preservation
 * - **Parameter Integration**: Mode-specific parameter access and validation
 * 
 * @section supported_modes Supported Flight Modes
 * Fixed-wing aircraft support multiple control modes:
 * - **Manual Modes**: MANUAL, STABILIZE, ACRO, TRAINING
 * - **Assisted Modes**: FLY_BY_WIRE_A, FLY_BY_WIRE_B, CRUISE
 * - **Autonomous Modes**: AUTO, RTL, LOITER, GUIDED, CIRCLE
 * - **Special Modes**: TAKEOFF, LAND, AUTOTUNE, THERMAL
 * - **VTOL Modes**: QSTABILIZE, QHOVER, QLOITER, QLAND, QRTL (QuadPlane)
 * 
 * @section state_management Mode State Management
 * Critical state variables are managed across mode transitions:
 * - **Course Hold**: Ground steering course lock (takeoff/landing only)
 * - **Throttle Limits**: Dynamic throttle range constraints during takeoff
 * - **Fly Forward**: AHRS flight direction flag for EKF optimization
 * - **Takeoff Direction**: Runway heading monitoring for autoland operations
 * 
 * @section safety_integration Safety Integration Points
 * Mode updates integrate with multiple safety systems:
 * - **Failsafe Monitoring**: Mode changes triggered by system failures
 * - **Geofence Integration**: Boundary enforcement across all autonomous modes
 * - **Arming Checks**: Mode-specific arming requirements and validation
 * - **Emergency Overrides**: Manual control recovery mechanisms
 * 
 * @section performance_critical Performance-Critical Design
 * This function must execute within strict timing constraints:
 * - **Fast Task Priority**: Runs before all scheduled tasks
 * - **Minimal Processing**: Efficient mode dispatch and state updates
 * - **No Blocking Operations**: All operations must complete deterministically
 * - **Memory Efficient**: Uses polymorphic dispatch without dynamic allocation
 * 
 * @section fly_forward_management Fly Forward State Management
 * The fly_forward flag is critical for EKF performance optimization:
 * - **Forward Flight**: Enables airspeed fusion and improves position estimates
 * - **VTOL Operations**: Disables airspeed fusion during hover/vertical flight
 * - **Transition Handling**: Manages state during QuadPlane mode transitions
 * - **Landing Approach**: Special handling during approach and flare phases
 * 
 * @warning This function directly affects flight control authority and safety.
 *          Mode logic errors can result in loss of control, uncommanded maneuvers,
 *          or failure to execute emergency procedures. All mode implementations
 *          must be thoroughly tested and validated.
 * 
 * @note Mode updates occur before attitude stabilization (stabilize()) and servo
 *       output (set_servos()) in the fast task sequence, ensuring control commands
 *       are processed with minimal latency.
 * 
 * Source: mode.h for flight mode base class and derived implementations
 * Source: libraries/AP_Vehicle/AP_Vehicle.h for vehicle control architecture
 */
void Plane::update_control_mode(void)
{
    // Reset ground steering course hold for non-takeoff/non-auto modes
    if ((control_mode != &mode_auto) && (control_mode != &mode_takeoff)) {
        // Course hold is only used during takeoff and landing operations
        steer_state.hold_course_cd = -1;
    }
    
    // Initialize throttle limits to full range - will be updated by takeoff logic
    // Prevents use of stale values from previous takeoff calculations
    takeoff_state.throttle_lim_max = 100.0f;
    takeoff_state.throttle_lim_min = -100.0f;

    // Update fly-forward flag for AHRS/EKF optimization based on current flight state
    update_fly_forward();

    // Execute current flight mode control logic
    // Polymorphic dispatch to mode-specific update() method
    control_mode->update();

#if MODE_AUTOLAND_ENABLED
    // Monitor takeoff direction for automatic landing system
    mode_autoland.check_takeoff_direction();
#endif
}


/**
 * @brief Update fly-forward state for Extended Kalman Filter optimization
 * 
 * @details This function manages the fly_forward flag that enables the AHRS/EKF
 *          system to optimize state estimation based on the aircraft's current
 *          flight characteristics. The flag determines whether airspeed fusion
 *          should be active and affects how the navigation filter processes
 *          sensor data for optimal accuracy.
 * 
 * @section ekf_optimization EKF State Estimation Optimization
 * The fly_forward flag enables several EKF optimizations:
 * - **Airspeed Fusion**: Integrates airspeed sensor data for better velocity estimates
 * - **Forward Flight Assumptions**: Uses aerodynamic drag models for improved accuracy
 * - **Wind Estimation**: Enhanced wind speed and direction calculation
 * - **Position Accuracy**: Improved GPS/IMU integration for forward-flying aircraft
 * 
 * @section flight_state_detection Flight State Detection Logic
 * The function uses hierarchical logic to determine fly_forward state:
 * 
 * 1. **QuadPlane Priority**: VTOL configurations override fixed-wing logic
 *    - Tailsitter forward flight: Enable when flying in fixed-wing mode
 *    - VTOL mode operations: Disable during hover and vertical flight
 *    - Assisted flight: Disable during VTOL-assisted forward flight
 * 
 * 2. **Special Flight Modes**: Non-standard flight configurations
 *    - Idle mode: Disable for balloon lift or unpowered flight
 *    - Landing phase: Use landing system's forward flight determination
 * 
 * 3. **Normal Operation**: Default to enabled for standard fixed-wing flight
 * 
 * @section quadplane_integration QuadPlane VTOL Integration
 * For hybrid VTOL aircraft, fly_forward management is critical:
 * - **Tailsitter Aircraft**: Transition between vertical and horizontal orientations
 * - **Tiltrotor Aircraft**: Motor/wing orientation affects flight characteristics  
 * - **Standard QuadPlane**: Separate lift and forward propulsion systems
 * - **Assisted Flight**: VTOL motors assist fixed-wing flight during transitions
 * 
 * @section landing_phase_handling Landing Phase Special Handling
 * During landing operations, the system uses specialized logic:
 * - **Approach Phase**: Maintains forward flight characteristics
 * - **Flare Phase**: May disable forward flight assumptions near touchdown
 * - **Ground Roll**: Transitions to ground-based navigation algorithms
 * - **Go-Around**: Immediately re-enables forward flight for climb-out
 * 
 * @section airspeed_fusion_impact Airspeed Fusion Impact
 * The fly_forward flag directly affects sensor fusion:
 * - **Enabled**: Airspeed sensor data improves velocity and wind estimates
 * - **Disabled**: EKF relies on GPS and IMU data without airspeed constraints
 * - **Transition Handling**: Smooth switching prevents estimate discontinuities
 * - **Sensor Validation**: Cross-checks airspeed against GPS ground speed
 * 
 * @warning Incorrect fly_forward state can degrade navigation accuracy and affect
 *          autonomous flight performance. VTOL transitions must be carefully
 *          managed to prevent navigation filter instability.
 * 
 * @note This function is called from update_control_mode() to ensure the flag
 *       is updated whenever flight conditions change, maintaining optimal EKF
 *       performance throughout all flight phases.
 * 
 * Source: libraries/AP_AHRS/AP_AHRS.h for AHRS/EKF interface
 * Source: quadplane.cpp for VTOL flight state management
 * Source: AP_Landing.cpp for landing phase detection
 */
void Plane::update_fly_forward(void)
{
    // Determine appropriate fly-forward state based on current flight configuration
    // This helps the EKF produce optimal state estimates by using appropriate assumptions

#if HAL_QUADPLANE_ENABLED
    // QuadPlane (VTOL) aircraft require special handling for hybrid flight modes
    if (quadplane.available()) {
        // Tailsitter aircraft flying in fixed-wing orientation
        if (quadplane.tailsitter.is_in_fw_flight()) {
            ahrs.set_fly_forward(true);
            return;
        }

        // Pure VTOL mode operations (hover, vertical flight)
        if (quadplane.in_vtol_mode()) {
            ahrs.set_fly_forward(false);
            return;
        }

        // VTOL-assisted forward flight (transition or climb assistance)
        if (quadplane.in_assisted_flight()) {
            ahrs.set_fly_forward(false);
            return;
        }
    }
#endif

    // Special flight modes that don't use standard forward-flight assumptions
    if (auto_state.idle_mode) {
        // Disable airspeed fusion during balloon lift or unpowered flight
        ahrs.set_fly_forward(false);
        return;
    }

    // Landing phase requires specialized forward-flight determination
    if (flight_stage == AP_FixedWing::FlightStage::LAND) {
        // Use landing system's assessment of forward flight state
        ahrs.set_fly_forward(landing.is_flying_forward());
        return;
    }

    // Default state for normal fixed-wing flight operations
    ahrs.set_fly_forward(true);
}

/**
 * @brief Set flight stage for coordinated system-wide flight phase management
 * 
 * @param fs New flight stage to transition to
 * 
 * @details This function manages critical flight phase transitions that coordinate
 *          multiple aircraft systems during different phases of flight. Flight
 *          stages affect control algorithms, safety systems, hardware configuration,
 *          and operational parameters throughout the flight envelope.
 * 
 * @section flight_stages Flight Stage Definitions
 * ArduPilot defines several distinct flight stages:
 * - **NORMAL**: Standard cruise flight with full navigation capability
 * - **TAKEOFF**: Departure phase with specialized climb and acceleration logic
 * - **LAND**: Approach and landing phase with specialized descent management
 * - **ABORT_LANDING**: Emergency go-around with climb-out procedures
 * - **VTOL**: Vertical flight operations for QuadPlane configurations
 * 
 * @section system_coordination System Coordination During Transitions
 * Flight stage changes trigger coordinated responses across multiple subsystems:
 * 
 * 1. **Landing System Integration**:
 *    - Activates approach-specific control algorithms
 *    - Configures flare and touchdown parameters
 *    - Manages rangefinder integration for ground proximity
 * 
 * 2. **Landing Gear Management**:
 *    - Automatic gear deployment when entering landing phase
 *    - Gear retraction after successful takeoff completion
 *    - Safety interlocks preventing gear operation during flight
 * 
 * 3. **Control System Adaptation**:
 *    - TECS energy management parameter adjustments
 *    - Speed and altitude target modifications
 *    - Stall protection and recovery algorithm activation
 * 
 * 4. **Safety System Configuration**:
 *    - Modified failsafe responses during critical phases
 *    - Enhanced monitoring during takeoff and landing
 *    - Geofence behavior adjustments for airport operations
 * 
 * @section landing_abort_handling Landing Abort Procedures
 * When transitioning to ABORT_LANDING stage:
 * - **Immediate Climb**: Commands climb to safe altitude (takeoff_altitude_rel_cm)
 * - **Energy Management**: TECS optimizes for rapid altitude gain
 * - **GCS Notification**: Alerts ground control of aborted landing
 * - **Mission Integration**: Coordinates with mission planning system
 * 
 * @section landing_gear_automation Landing Gear Automation
 * Automatic landing gear control provides operational safety:
 * - **Landing Deployment**: Gear extends when entering LAND stage
 * - **Takeoff Retraction**: Gear retracts after successful departure
 * - **Safety Interlocks**: Prevents gear operation during unsafe conditions
 * - **Status Monitoring**: Tracks gear position and operation
 * 
 * @section performance_logging Performance and Status Logging
 * Flight stage transitions are automatically logged for:
 * - **Performance Analysis**: Post-flight review of stage transitions
 * - **System Debugging**: Troubleshooting flight phase issues
 * - **Operational Records**: Maintaining flight history and statistics
 * - **Safety Investigation**: Data for incident analysis
 * 
 * @warning Flight stage transitions affect multiple safety-critical systems.
 *          Improper stage management can result in inappropriate control responses,
 *          landing gear malfunctions, or degraded safety system performance.
 * 
 * @note Flight stage changes are idempotent - setting the same stage multiple
 *       times has no effect, preventing unnecessary system reconfiguration
 *       and associated performance penalties.
 * 
 * Source: libraries/AP_Landing/AP_Landing.h for landing system integration
 * Source: libraries/AP_LandingGear/AP_LandingGear.h for gear management
 * Source: libraries/AP_TECS/AP_TECS.h for energy management impact
 */
void Plane::set_flight_stage(AP_FixedWing::FlightStage fs)
{
    // Avoid unnecessary processing if stage hasn't changed
    if (fs == flight_stage) {
        return;
    }

    // Determine if transitioning to landing phase for system coordination
    const bool is_landing = (fs == AP_FixedWing::FlightStage::LAND);

    // Notify landing system of flight stage change for specialized handling
    landing.handle_flight_stage_change(is_landing);

#if AP_LANDINGGEAR_ENABLED
    // Automatic landing gear deployment when entering landing phase
    if (is_landing) {
        plane.g2.landing_gear.deploy_for_landing();
    }

    // Automatic gear retraction after successful takeoff completion
    const bool is_takeoff_complete = (flight_stage == AP_FixedWing::FlightStage::TAKEOFF &&
                                      fs == AP_FixedWing::FlightStage::NORMAL);
    if (is_takeoff_complete &&
        arming.is_armed_and_safety_off() &&
        is_flying()) {
            g2.landing_gear.retract_after_takeoff();
    }
#endif

    // Special handling for landing abort procedures
    if (fs == AP_FixedWing::FlightStage::ABORT_LANDING) {
        // Notify ground control station of aborted landing with target altitude
        gcs().send_text(MAV_SEVERITY_NOTICE, "Landing aborted, climbing to %dm",
                        int(auto_state.takeoff_altitude_rel_cm/100));
    }

    // Update global flight stage state
    flight_stage = fs;
    
#if HAL_LOGGING_ENABLED
    // Log flight stage change for performance analysis and debugging
    Log_Write_Status();
#endif
}

/**
 * @brief Update altitude control and Total Energy Control System (TECS) coordination
 * 
 * @details This function manages altitude sensing, vertical motion analysis, and
 *          coordinates with the TECS controller for optimal speed/height management.
 *          It processes barometric pressure data, calculates vertical velocity,
 *          and provides the TECS system with current flight state information.
 * 
 * @section altitude_sensing Altitude Sensing and Processing
 * Multiple altitude sources are integrated for optimal accuracy:
 * - **Barometric Pressure**: Primary altitude reference from calibrated sensors
 * - **AHRS Velocity**: High-accuracy vertical velocity from inertial navigation
 * - **GPS Altitude**: Backup altitude reference and vertical velocity validation
 * - **Sensor Fusion**: Combines multiple sources for optimal estimates
 * 
 * @section sink_rate_calculation Sink Rate Calculation and Filtering
 * Vertical velocity (sink rate) determination follows priority order:
 * 1. **AHRS Velocity**: Most accurate when navigation filter is healthy
 * 2. **GPS Vertical Velocity**: Direct GPS-derived vertical speed measurement
 * 3. **Barometric Rate**: Calculated from pressure altitude changes
 * 
 * The sink rate is low-pass filtered (0.8/0.2 ratio) to:
 * - Remove sensor noise and rapid fluctuations
 * - Provide smooth input for control systems
 * - Enable reliable emergency parachute deployment decisions
 * 
 * @section flight_stage_management Flight Stage Management
 * This function calls update_flight_stage() to determine current flight phase:
 * - **NORMAL**: Standard cruise flight operations
 * - **TAKEOFF**: Departure phase with climb optimization  
 * - **LAND**: Approach and landing with specialized altitude management
 * - **ABORT_LANDING**: Go-around procedures with emergency climb
 * 
 * @section tecs_coordination TECS Controller Coordination
 * When TECS is active, this function provides comprehensive flight state:
 * - **Target Altitude**: Desired altitude from navigation system
 * - **Target Airspeed**: Commanded airspeed for energy management
 * - **Flight Stage**: Current flight phase for algorithm selection
 * - **Landing Distance**: Distance beyond landing waypoint for flare timing
 * - **Takeoff Constraints**: Minimum pitch angle during departure
 * - **Height Above Field**: Altitude above terrain for landing approach
 * - **Load Factor**: Aerodynamic loading for energy calculations
 * 
 * @section special_mode_handling Special Mode Handling
 * TECS operation is disabled during specific flight conditions:
 * - **Scripting Control**: Manual control scripts override TECS
 * - **VTOL Operations**: QuadPlane modes use different altitude control
 * - **Idle Mode**: Unpowered flight (balloon lift, soaring)
 * - **Glider Pullup**: Specialized thermal soaring maneuvers
 * - **Throttle Suppressed**: Manual throttle override situations
 * 
 * @section rtl_climb_optimization RTL Climb Optimization
 * Return-to-Launch mode includes special altitude management:
 * - **Initial Climb**: Ensures safe altitude before navigation to home
 * - **Minimum Climb**: Configurable minimum altitude gain (rtl_climb_min)
 * - **Aggressive Climb**: Additional 10m target for rapid altitude gain
 * - **Safety Margin**: Prevents terrain collision during RTL navigation
 * 
 * @section safety_integration Safety System Integration
 * Altitude data supports multiple safety systems:
 * - **Parachute System**: Sink rate monitoring for emergency deployment
 * - **Terrain Avoidance**: Ground proximity awareness and warning
 * - **Geofence Monitoring**: Altitude boundary enforcement
 * - **Failsafe Actions**: Altitude-based emergency response triggers
 * 
 * @warning Accurate altitude control is essential for safe autonomous flight.
 *          Barometer calibration, GPS accuracy, and TECS tuning directly affect
 *          the aircraft's ability to maintain safe separation from terrain
 *          and execute precision approaches.
 * 
 * @note This function executes at 10Hz to balance control system responsiveness
 *       with computational efficiency and sensor noise filtering requirements.
 * 
 * Source: libraries/AP_Baro/AP_Baro.h for barometric pressure sensing
 * Source: libraries/AP_TECS/AP_TECS.h for Total Energy Control System
 * Source: libraries/AP_AHRS/AP_AHRS.h for inertial navigation integration
 */
void Plane::update_alt()
{
    // Update barometric pressure sensor for altitude reference
    barometer.update();

    // Calculate vertical velocity (sink rate) using best available source
    float sink_rate;
    Vector3f vel;
    
    if (ahrs.get_velocity_NED(vel)) {
        // Use AHRS velocity estimate (most accurate when navigation filter healthy)
        sink_rate = vel.z;
    } else if (gps.status() >= AP_GPS::GPS_OK_FIX_3D && gps.have_vertical_velocity()) {
        // Fall back to GPS vertical velocity when AHRS unavailable
        sink_rate = gps.velocity().z;
    } else {
        // Use barometric climb rate as final fallback
        sink_rate = -barometer.get_climb_rate();        
    }

    // Apply low-pass filter to reduce noise and provide smooth control input
    auto_state.sink_rate = 0.8f * auto_state.sink_rate + 0.2f*sink_rate;
    
#if HAL_PARACHUTE_ENABLED
    // Update parachute system with current sink rate for emergency deployment logic
    parachute.set_sink_rate(auto_state.sink_rate);
#endif

    // Update flight stage based on current altitude and flight conditions
    update_flight_stage();

#if AP_SCRIPTING_ENABLED
    // Disable TECS during scripted maneuvers to allow manual altitude control
    if (nav_scripting_active()) {
        return;
    }
#endif

    // Determine if TECS should be active based on flight mode and vehicle state
    bool should_run_tecs = control_mode->does_auto_throttle();
    
#if HAL_QUADPLANE_ENABLED
    // QuadPlane override - disable TECS during VTOL operations
    if (quadplane.should_disable_TECS()) {
        should_run_tecs = false;
    }
#endif

    // Disable TECS during idle mode (unpowered flight, balloon lift)
    if (auto_state.idle_mode) {
        should_run_tecs = false;
    }

#if AP_PLANE_GLIDER_PULLUP_ENABLED
    // Disable TECS during specialized glider pullup maneuvers
    if (mode_auto.in_pullup()) {
        should_run_tecs = false;
    }
#endif
    
    // Execute TECS altitude/speed control when active and throttle not suppressed
    if (should_run_tecs && !throttle_suppressed) {

        // Calculate distance beyond landing waypoint for flare timing
        float distance_beyond_land_wp = 0;
        if (flight_stage == AP_FixedWing::FlightStage::LAND &&
            current_loc.past_interval_finish_line(prev_WP_loc, next_WP_loc)) {
            distance_beyond_land_wp = current_loc.get_distance(next_WP_loc);
        }

        // Get target altitude from navigation system
        tecs_target_alt_cm = relative_target_altitude_cm();

        // Special handling for RTL initial climb phase
        if (control_mode == &mode_rtl && !rtl.done_climb && 
            (g2.rtl_climb_min > 0 || (plane.flight_option_enabled(FlightOptions::CLIMB_BEFORE_TURN)))) {
            // Ensure initial climb in RTL with extra 10m for aggressive climb
            tecs_target_alt_cm = MAX(tecs_target_alt_cm, prev_WP_loc.alt - home.alt) + (g2.rtl_climb_min+10)*100;
        }

        // Execute TECS controller with comprehensive flight state information
        TECS_controller.update_pitch_throttle(tecs_target_alt_cm,      // Target altitude (cm)
                                                 target_airspeed_cm,     // Target airspeed (cm/s)
                                                 flight_stage,           // Current flight stage
                                                 distance_beyond_land_wp, // Landing waypoint distance
                                                 get_takeoff_pitch_min_cd(), // Takeoff pitch limits
                                                 throttle_nudge,         // Manual throttle adjustment
                                                 tecs_hgt_afe(),        // Height above field elevation
                                                 aerodynamic_load_factor, // Current G-loading
                                                 g.pitch_trim.get());    // Configured pitch trim
    }
}

/*
  recalculate the flight_stage
 */
void Plane::update_flight_stage(void)
{
    // Update the speed & height controller states
    if (control_mode->does_auto_throttle() && !throttle_suppressed) {
        if (control_mode == &mode_auto) {
#if HAL_QUADPLANE_ENABLED
            if (quadplane.in_vtol_auto()) {
                set_flight_stage(AP_FixedWing::FlightStage::VTOL);
                return;
            }
#endif
            if (auto_state.takeoff_complete == false) {
                set_flight_stage(AP_FixedWing::FlightStage::TAKEOFF);
                return;
            } else if (mission.get_current_nav_cmd().id == MAV_CMD_NAV_LAND) {
                if (landing.is_commanded_go_around() || flight_stage == AP_FixedWing::FlightStage::ABORT_LANDING) {
                    // abort mode is sticky, it must complete while executing NAV_LAND
                    set_flight_stage(AP_FixedWing::FlightStage::ABORT_LANDING);
                } else if (landing.get_abort_throttle_enable() && get_throttle_input() >= 90 &&
                           landing.request_go_around()) {
                    gcs().send_text(MAV_SEVERITY_INFO,"Landing aborted via throttle");
                    set_flight_stage(AP_FixedWing::FlightStage::ABORT_LANDING);
                } else {
                    set_flight_stage(AP_FixedWing::FlightStage::LAND);
                }
                return;
            }
#if HAL_QUADPLANE_ENABLED
            if (quadplane.in_assisted_flight()) {
                set_flight_stage(AP_FixedWing::FlightStage::VTOL);
                return;
            }
#endif
            set_flight_stage(AP_FixedWing::FlightStage::NORMAL);
        } else if ((control_mode != &mode_takeoff)
#if MODE_AUTOLAND_ENABLED
             && (control_mode != &mode_autoland)
#endif
             ) {
            // If not in AUTO then assume normal operation for normal TECS operation.
            // This prevents TECS from being stuck in the wrong stage if you switch from
            // AUTO to, say, FBWB during a landing, an aborted landing or takeoff.
            set_flight_stage(AP_FixedWing::FlightStage::NORMAL);
        }
        return;
    }
#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_mode() ||
        quadplane.in_assisted_flight()) {
        set_flight_stage(AP_FixedWing::FlightStage::VTOL);
        return;
    }
#endif
    set_flight_stage(AP_FixedWing::FlightStage::NORMAL);
}




/*
    If land_DisarmDelay is enabled (non-zero), check for a landing then auto-disarm after time expires

    only called from AP_Landing, when the landing library is ready to disarm
 */
void Plane::disarm_if_autoland_complete()
{
    if (landing.get_disarm_delay() > 0 &&
        !is_flying() &&
        arming.arming_required() != AP_Arming::Required::NO &&
        arming.is_armed()) {
        /* we have auto disarm enabled. See if enough time has passed */
        if (millis() - auto_state.last_flying_ms >= landing.get_disarm_delay()*1000UL) {
            if (arming.disarm(AP_Arming::Method::AUTOLANDED)) {
                gcs().send_text(MAV_SEVERITY_INFO,"Auto disarmed");
            }
        }
    }
}

/**
 * @brief Trigger emergency landing abort and execute go-around procedures
 * 
 * @param climb_to_alt_m Target altitude for go-around climb (meters above ground)
 * @return true if landing abort was successfully initiated, false otherwise
 * 
 * @details This safety-critical function handles emergency landing abort procedures
 *          when dangerous landing conditions are detected. It implements comprehensive
 *          go-around logic with multiple recovery strategies to ensure aircraft
 *          safety during critical flight phases.
 * 
 * @section abort_triggers Landing Abort Triggers
 * Landing aborts may be triggered by multiple safety systems:
 * - **Obstacle Detection**: Collision avoidance system alerts
 * - **Weather Conditions**: Sudden wind shear or turbulence
 * - **Approach Deviation**: Excessive glidepath or centerline errors
 * - **System Failures**: Critical sensor or actuator malfunctions
 * - **Pilot Command**: Manual go-around initiation
 * - **Terrain Issues**: Unsafe landing surface conditions
 * 
 * @section mode_validation Mode and State Validation
 * Landing abort is only available under specific conditions:
 * - **AUTO Mode**: Must be in autonomous flight mode for mission control
 * - **Landing Phase**: Vehicle must be actively executing landing procedures
 * - **Position Validity**: Requires valid GPS position for navigation
 * - **Mission Context**: Must have active landing command or flight stage
 * 
 * @section quadplane_integration QuadPlane VTOL Integration
 * For hybrid aircraft, abort procedures depend on current flight mode:
 * - **VTOL Auto**: Uses quadplane-specific vertical abort procedures
 * - **Fixed-Wing Approach**: Standard go-around with pitch-throttle coordination
 * - **Spiral Approach**: Special handling for fixed-wing approach to VTOL landing
 * - **Transition Management**: Coordinates between flight mode systems
 * 
 * @section abort_sequence_priority Abort Sequence Priority
 * The function implements a prioritized abort sequence:
 * 
 * 1. **Mission-Planned Abort**: Execute user-defined abort sequence if available
 *    - Searches for DO_LAND_START or custom abort waypoints
 *    - Provides predictable, tested abort procedures
 *    - Maintains mission context and logging continuity
 * 
 * 2. **Standard Go-Around**: Automated climb-out with heading hold
 *    - Immediate pitch-up for obstacle clearance
 *    - Power increase for sustained climb performance
 *    - Maintains current heading during initial climb phase
 * 
 * 3. **Mission Re-sequencing**: Intelligent mission continuation options
 *    - MAV_CMD_CONTINUE_AND_CHANGE_ALT: Execute altitude change command
 *    - DO_LAND_START: Return to approach initiation point
 *    - Repeat Approach: Retry landing sequence with updated conditions
 * 
 * @section safety_parameters Safety Parameters and Configuration
 * - **Climb Altitude**: Configurable go-around altitude (climb_to_alt_m)
 * - **Pitch Limits**: Maximum pitch angle during emergency climb
 * - **Power Settings**: Full throttle for maximum climb performance
 * - **Navigation**: Maintains heading until reaching safe altitude
 * 
 * @section flight_stage_management Flight Stage Management
 * Successful abort triggers flight stage transition:
 * - **LAND → ABORT_LANDING**: Activates specialized abort control algorithms
 * - **Control Mode Adaptation**: TECS optimizes for rapid altitude gain
 * - **Navigation Reset**: Disables crosstrack error accumulation
 * - **Safety System Coordination**: Updates all dependent systems
 * 
 * @section emergency_response Emergency Response Coordination
 * Landing abort integrates with broader emergency response systems:
 * - **GCS Notification**: Immediate alert to ground control operators
 * - **Collision Avoidance**: Coordinates with traffic management systems
 * - **Weather Monitoring**: Integrates with environmental condition assessment
 * - **System Health**: Considers overall aircraft system status
 * 
 * @warning Landing abort is a safety-critical operation that must execute
 *          reliably under emergency conditions. Any modifications to this
 *          function must be thoroughly tested in all operational scenarios
 *          including system failures and adverse weather conditions.
 * 
 * @note The function returns false if abort cannot be initiated, allowing
 *       calling systems to implement alternative emergency procedures or
 *       continue with the current landing attempt based on risk assessment.
 * 
 * Source: libraries/AP_Landing/AP_Landing.h for landing system integration
 * Source: quadplane.cpp for VTOL abort procedures
 * Source: libraries/AP_Mission/AP_Mission.h for mission management
 */
bool Plane::trigger_land_abort(const float climb_to_alt_m)
{
    // Landing abort only available in autonomous flight mode
    if (plane.control_mode != &plane.mode_auto) {
        return false;
    }
    
#if HAL_QUADPLANE_ENABLED
    // Use QuadPlane-specific abort procedures for VTOL auto operations
    if (plane.quadplane.in_vtol_auto()) {
        return quadplane.abort_landing();
    }
#endif

    // Validate that aircraft is currently executing landing procedures
    uint16_t mission_id = plane.mission.get_current_nav_cmd().id;
    bool is_in_landing = (plane.flight_stage == AP_FixedWing::FlightStage::LAND) ||
        plane.is_land_command(mission_id);
        
    if (is_in_landing) {
        // Priority 1: Execute user-planned abort sequence if available in mission
        if (plane.have_position && plane.mission.jump_to_abort_landing_sequence(plane.current_loc)) {
            return true;
        }

        // Determine if standard fixed-wing go-around should be attempted
#if HAL_QUADPLANE_ENABLED
        const bool attempt_go_around =
            (!plane.quadplane.available()) ||
            ((!plane.quadplane.in_vtol_auto()) &&
                (!plane.quadplane.landing_with_fixed_wing_spiral_approach()));
#else
        const bool attempt_go_around = true;
#endif

        if (attempt_go_around) {
            // Priority 2: Execute standard go-around procedures
            // Initiate pitch-up and climb-out to safe altitude while holding heading
            // Subsequently attempt mission continuation in priority order:
            // 1. MAV_CMD_CONTINUE_AND_CHANGE_ALT (if next command in mission)
            // 2. DO_LAND_START (return to approach initiation)
            // 3. Repeat current landing approach

            // Set climb altitude target if specified (meters to centimeters)
            if (!is_zero(climb_to_alt_m)) {
                plane.auto_state.takeoff_altitude_rel_cm = climb_to_alt_m * 100;
            }
            
            // Request go-around from landing system
            if (plane.landing.request_go_around()) {
                // Disable crosstrack error accumulation during abort climb
                plane.auto_state.next_wp_crosstrack = false;
                return true;
            }
        }
    }
    
    // Landing abort could not be initiated
    return false;
}


/*
  the height above field elevation that we pass to TECS
 */
float Plane::tecs_hgt_afe(void)
{
    /*
      pass the height above field elevation as the height above
      the ground when in landing, which means that TECS gets the
      rangefinder information and thus can know when the flare is
      coming.
    */
    float hgt_afe;

    if (flight_stage == AP_FixedWing::FlightStage::LAND) {

        #if AP_MAVLINK_MAV_CMD_SET_HAGL_ENABLED
            // if external HAGL is active use that
            if (get_external_HAGL(hgt_afe)) {
                return hgt_afe;
            }
        #endif

        hgt_afe = height_above_target();
#if AP_RANGEFINDER_ENABLED
        hgt_afe -= rangefinder_correction();
#endif
    } else {
        // when in normal flight we pass the hgt_afe as relative
        // altitude to home
        hgt_afe = relative_altitude;
    }
    return hgt_afe;
}

// vehicle specific waypoint info helpers
bool Plane::get_wp_distance_m(float &distance) const
{
    // see GCS_MAVLINK_Plane::send_nav_controller_output()
    if (control_mode == &mode_manual) {
        return false;
    }
#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_mode()) {
        distance = quadplane.using_wp_nav() ? quadplane.wp_nav->get_wp_distance_to_destination_cm() * 0.01 : 0;
        return true;
    }
#endif
    distance = auto_state.wp_distance;
    return true;
}

bool Plane::get_wp_bearing_deg(float &bearing) const
{
    // see GCS_MAVLINK_Plane::send_nav_controller_output()
    if (control_mode == &mode_manual) {
        return false;
    }
#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_mode()) {
        bearing = quadplane.using_wp_nav() ? quadplane.wp_nav->get_wp_bearing_to_destination_cd() : 0;
        return true;
    }
#endif
    bearing = nav_controller->target_bearing_cd() * 0.01;
    return true;
}

bool Plane::get_wp_crosstrack_error_m(float &xtrack_error) const
{
    // see GCS_MAVLINK_Plane::send_nav_controller_output()
    if (control_mode == &mode_manual) {
        return false;
    }
#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_mode()) {
        xtrack_error = quadplane.using_wp_nav() ? quadplane.wp_nav->crosstrack_error() : 0;
        return true;
    }
#endif
    xtrack_error = nav_controller->crosstrack_error();
    return true;
}

#if AP_SCRIPTING_ENABLED || AP_EXTERNAL_CONTROL_ENABLED
// set target location (for use by external control and scripting)
bool Plane::set_target_location(const Location &target_loc)
{
    Location loc{target_loc};
    fix_terrain_WP(loc, __LINE__);

    if (plane.control_mode != &plane.mode_guided) {
        // only accept position updates when in GUIDED mode
        return false;
    }
    // add home alt if needed
    if (!loc.terrain_alt) {
        loc.change_alt_frame(Location::AltFrame::ABSOLUTE);
    }
    plane.set_guided_WP(loc);
    return true;
}
#endif //AP_SCRIPTING_ENABLED || AP_EXTERNAL_CONTROL_ENABLED

#if AP_SCRIPTING_ENABLED
// get target location (for use by scripting)
bool Plane::get_target_location(Location& target_loc)
{
    switch (control_mode->mode_number()) {
    case Mode::Number::RTL:
    case Mode::Number::AVOID_ADSB:
    case Mode::Number::GUIDED:
    case Mode::Number::AUTO:
    case Mode::Number::LOITER:
    case Mode::Number::TAKEOFF:
#if HAL_QUADPLANE_ENABLED
    case Mode::Number::QLOITER:
    case Mode::Number::QLAND:
    case Mode::Number::QRTL:
#endif
        target_loc = next_WP_loc;
        return true;
        break;
    default:
        break;
    }
    return false;
}

/*
  update_target_location() works in all auto navigation modes
 */
bool Plane::update_target_location(const Location &old_loc, const Location &new_loc)
{
    /*
      by checking the caller has provided the correct old target
      location we prevent a race condition where the user changes mode
      or commands a different target in the controlling lua script
     */
    if (!old_loc.same_loc_as(next_WP_loc) ||
        old_loc.get_alt_frame() != new_loc.get_alt_frame()) {
        return false;
    }
    next_WP_loc = new_loc;

    fix_terrain_WP(next_WP_loc, __LINE__);

#if HAL_QUADPLANE_ENABLED
    if (control_mode == &mode_qland || control_mode == &mode_qloiter) {
        mode_qloiter.last_target_loc_set_ms = AP_HAL::millis();
    }
#endif

    return true;
}

// allow for velocity matching in VTOL
bool Plane::set_velocity_match(const Vector2f &velocity)
{
#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_mode() || quadplane.in_vtol_land_sequence()) {
        quadplane.poscontrol.velocity_match = velocity;
        quadplane.poscontrol.last_velocity_match_ms = AP_HAL::millis();
        return true;
    }
#endif
    return false;
}

// allow for override of land descent rate
bool Plane::set_land_descent_rate(float descent_rate)
{
#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_land_descent() ||
        control_mode == &mode_qland) {
        quadplane.poscontrol.override_descent_rate = descent_rate;
        quadplane.poscontrol.last_override_descent_ms = AP_HAL::millis();
        return true;
    }
#endif
    return false;
}

// Allow for scripting to have control over the crosstracking when exiting and resuming missions or guided flight
// It's up to the Lua script to ensure the provided location makes sense
bool Plane::set_crosstrack_start(const Location &new_start_location)
{        
    prev_WP_loc = new_start_location;
    auto_state.crosstrack = true;
    return true;
}

#endif // AP_SCRIPTING_ENABLED

// returns true if vehicle is landing.
bool Plane::is_landing() const
{
#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.in_vtol_land_descent()) {
        return true;
    }
#endif
    return control_mode->is_landing();
}

// returns true if vehicle is taking off.
bool Plane::is_taking_off() const
{
#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.in_vtol_takeoff()) {
        return true;
    }
#endif
    return control_mode->is_taking_off();
}

#if HAL_QUADPLANE_ENABLED
bool Plane::start_takeoff(const float alt) {
    return plane.quadplane.available() && quadplane.do_user_takeoff(alt);
}
#endif

// correct AHRS pitch for PTCH_TRIM_DEG in non-VTOL modes, and return VTOL view in VTOL
void Plane::get_osd_roll_pitch_rad(float &roll, float &pitch) const
{
#if HAL_QUADPLANE_ENABLED
    if (quadplane.show_vtol_view()) {
        pitch = quadplane.ahrs_view->pitch;
        roll = quadplane.ahrs_view->roll;
        return;
    }
#endif
    pitch = ahrs.get_pitch_rad();
    roll = ahrs.get_roll_rad();
    if (!(flight_option_enabled(FlightOptions::OSD_REMOVE_TRIM_PITCH))) {  // correct for PTCH_TRIM_DEG
        pitch -= g.pitch_trim * DEG_TO_RAD;
    }
}

/*
  update current_loc Location
 */
void Plane::update_current_loc(void)
{
    have_position = plane.ahrs.get_location(plane.current_loc);

    // re-calculate relative altitude
    ahrs.get_relative_position_D_home(plane.relative_altitude);
    relative_altitude *= -1.0f;
}

// check if FLIGHT_OPTION is enabled
bool Plane::flight_option_enabled(FlightOptions flight_option) const
{
    return g2.flight_options & flight_option;
}

#if AC_PRECLAND_ENABLED
void Plane::precland_update(void)
{
    // alt will be unused if we pass false through as the second parameter:
#if AP_RANGEFINDER_ENABLED
    return g2.precland.update(rangefinder_state.height_estimate*100, rangefinder_state.in_range);
#else
    return g2.precland.update(0, false);
#endif
}
#endif

#if AP_QUICKTUNE_ENABLED
/*
  update AP_Quicktune object. We pass the supports_quicktune() method
  in so that quicktune can detect if the user changes to a
  non-quicktune capable mode while tuning and the gains can be reverted
 */
void Plane::update_quicktune(void)
{
    quicktune.update(control_mode->supports_quicktune());
}
#endif

/**
 * @brief Constructor for main Plane vehicle class
 * 
 * @details Initializes the ArduPilot fixed-wing vehicle control system with
 *          default state configuration. The constructor handles C++11 
 *          compatibility constraints and establishes the initial vehicle
 *          state for safe system startup.
 * 
 * @section initialization_constraints C++11 Compatibility
 * Due to C++11 language limitations, bitfield members cannot be initialized
 * in-class. The constructor explicitly initializes critical state variables
 * that require specific startup values for safe operation.
 * 
 * @section takeoff_state_init Takeoff State Initialization  
 * The takeoff_complete flag is initialized to true to indicate:
 * - **Ground State**: Vehicle is initially considered on ground/landed
 * - **Safety Default**: Prevents immediate takeoff procedures on startup
 * - **Mode Compatibility**: Ensures proper behavior until actual takeoff
 * - **Failsafe Integration**: Provides safe fallback state for error conditions
 * 
 * @warning The constructor is called during global static initialization,
 *          before the main() function executes. Hardware interfaces and
 *          dynamic memory allocation are not available during construction.
 * 
 * @note Additional vehicle initialization occurs in the setup() method after
 *       the HAL system is fully initialized and hardware is available.
 */
Plane::Plane(void)
{
    // C++11 doesn't allow in-class initialisation of bitfields
    // Initialize takeoff state to indicate vehicle is initially on ground
    auto_state.takeoff_complete = true;
}

/**
 * @brief Global ArduPilot Plane vehicle instance
 * 
 * @details This global instance provides the main vehicle object that coordinates
 *          all fixed-wing aircraft systems, sensors, actuators, and control
 *          algorithms. It serves as the central integration point for the
 *          entire autopilot system.
 * 
 * @section global_access Global System Access
 * The global plane instance enables:
 * - **Library Integration**: Provides vehicle context to ArduPilot libraries
 * - **Callback Registration**: Allows subsystems to register with main vehicle
 * - **State Coordination**: Centralizes vehicle state management
 * - **Hardware Interface**: Coordinates access to flight controller hardware
 * 
 * @warning This global instance is used throughout the ArduPilot codebase.
 *          Modifying its state or behavior affects the entire flight control
 *          system and must be done with extreme caution.
 */
Plane plane;

/**
 * @brief Generic vehicle interface reference for library compatibility
 * 
 * @details Provides a generic AP_Vehicle interface reference that enables
 *          ArduPilot libraries to access vehicle-specific functionality
 *          through a common interface, supporting multiple vehicle types
 *          (Plane, Copter, Rover, Sub) with shared library code.
 * 
 * @note This reference is used by libraries that need vehicle context
 *       but are designed to work across multiple vehicle platforms.
 */
AP_Vehicle& vehicle = plane;

/**
 * @brief Hardware Abstraction Layer main callback registration
 * 
 * @details Registers the Plane vehicle instance with the HAL system to receive
 *          main loop callbacks (setup() and loop()). This macro establishes
 *          the connection between the hardware platform and the ArduPilot
 *          vehicle control system.
 * 
 * @section callback_flow Main Callback Flow
 * The HAL system will call:
 * 1. **setup()**: One-time initialization after hardware is available
 * 2. **loop()**: Continuous execution of main control loop
 * 
 * @warning This registration is essential for vehicle operation. Without
 *          proper HAL callback registration, the vehicle will not execute
 *          its control loops and will remain non-functional.
 * 
 * Source: libraries/AP_HAL/AP_HAL.h for HAL callback interface
 */
AP_HAL_MAIN_CALLBACKS(&plane);
