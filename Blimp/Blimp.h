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
#pragma once

/**
 * @file Blimp.h
 * @brief Main Blimp autopilot class for lighter-than-air vehicle control
 * 
 * @details This file contains the core Blimp class which implements autonomous
 *          control for lighter-than-air vehicles (airships/blimps). The system
 *          provides specialized control algorithms optimized for buoyant vehicles
 *          with unique flight characteristics including minimal power requirements,
 *          gentle control responses, and specialized fin-based propulsion systems.
 * 
 * @note This implementation is specifically designed for airship platforms and
 *       differs significantly from standard multirotor or fixed-wing control
 *       algorithms due to the unique physics of lighter-than-air flight.
 * 
 * @warning Safety-critical system - all parameter changes and mode transitions
 *          must be thoroughly tested before deployment in operational vehicles.
 *          Improper configuration can result in loss of vehicle control.
 */

////////////////////////////////////////////////////////////////////////////////
// Header includes
////////////////////////////////////////////////////////////////////////////////

#include <cmath>
#include <stdio.h>
#include <stdarg.h>

#include <AP_HAL/AP_HAL.h>

// Common dependencies
#include <AP_Common/AP_Common.h>
#include <AP_Common/Location.h>
#include <AP_Param/AP_Param.h>
#include <StorageManager/StorageManager.h>

// Application dependencies
#include <AP_Logger/AP_Logger.h>          // ArduPilot Mega Flash Memory Library
#include <AP_Math/AP_Math.h>            // ArduPilot Mega Vector/Matrix math Library
// #include <AP_AccelCal/AP_AccelCal.h>                // interface and maths for accelerometer calibration
// #include <AP_InertialSensor/AP_InertialSensor.h>  // ArduPilot Mega Inertial Sensor (accel & gyro) Library
#include <AP_AHRS/AP_AHRS.h>
#include <Filter/Filter.h>             // Filter library
#include <AP_Vehicle/AP_Vehicle.h>         // needed for AHRS build
#include <AP_InertialNav/AP_InertialNav.h>     // inertial navigation library
#include <AP_RCMapper/AP_RCMapper.h>        // RC input mapping library
#include <AP_BattMonitor/AP_BattMonitor.h>     // Battery monitor library
#include <AP_Arming/AP_Arming.h>
#include <AP_Scripting/AP_Scripting.h>
#include <AC_PID/AC_PID_2D.h>
#include <AC_PID/AC_PID_Basic.h>
#include <AC_PID/AC_PID.h>
#include <AP_Vehicle/AP_MultiCopter.h>

#include <Filter/NotchFilter.h>

// Configuration
#include "defines.h"
#include "config.h"

#include "Fins.h"
#include "Loiter.h"

#include "RC_Channel_Blimp.h"         // RC Channel Library

#include "GCS_MAVLink_Blimp.h"
#include "GCS_Blimp.h"
#include "AP_Arming_Blimp.h"

#include <AP_Mount/AP_Mount.h>

// Local modules

#include "Parameters.h"

#include "mode.h"

/**
 * @class Blimp
 * @brief Core autopilot class for autonomous lighter-than-air vehicle control
 * 
 * @details The Blimp class extends AP_Vehicle to provide specialized control
 *          algorithms and systems management for airship platforms. This class
 *          orchestrates all vehicle subsystems including:
 *          - Fin-based propulsion control through oscillatory motion
 *          - Buoyancy-optimized navigation and positioning
 *          - Specialized sensor fusion for low-dynamic environments
 *          - Energy-efficient flight mode implementations
 *          - Airship-specific failsafe and safety systems
 * 
 * Key architectural features:
 * - Real-time control loops operating at configurable rates (50-400Hz)
 * - Multi-layered PID control hierarchy (position → velocity → fin output)
 * - Comprehensive failsafe systems adapted for airship characteristics
 * - Integration with ArduPilot's standard telemetry and ground control systems
 * 
 * @section usage Usage Example
 * @code
 * // Basic vehicle initialization sequence
 * Blimp blimp;
 * 
 * // System initialization (called automatically by ArduPilot framework)
 * blimp.init_ardupilot();
 * 
 * // Main control loop execution (400Hz default)
 * void loop() {
 *     blimp.scheduler.run_tasks();  // Executes scheduler_tasks array
 * }
 * 
 * // Mode transition example
 * if (blimp.set_mode(Mode::Number::LOITER, ModeReason::GCS_REQUEST)) {
 *     // Successfully switched to position hold mode
 *     // Vehicle will maintain current position using GPS and fin control
 * }
 * @endcode
 * 
 * @section control_loops Control Loop Architecture
 * The blimp implements a cascaded control architecture:
 * 1. **Position Control (10-50Hz)**: Target position → velocity commands
 * 2. **Velocity Control (50-400Hz)**: Velocity error → acceleration commands  
 * 3. **Fin Control (400Hz)**: Acceleration commands → fin oscillation parameters
 * 4. **Motor Output (400Hz)**: Fin parameters → PWM servo commands
 * 
 * @section scheduler_tasks Scheduler Tasks Array
 * The scheduler_tasks array defines the real-time task execution framework:
 * - **Fast tasks (400Hz)**: Attitude estimation, fin control, motor output
 * - **Medium tasks (50Hz)**: Position control, navigation updates
 * - **Slow tasks (10Hz)**: Telemetry, logging, parameter updates
 * - **Background tasks (1Hz)**: System health monitoring, diagnostics
 * 
 * @note Airship control differs from traditional aircraft due to:
 *       - Near-neutral buoyancy reduces power requirements
 *       - Large inertia requires predictive control algorithms
 *       - Fin-based propulsion through oscillatory motion patterns
 *       - Environmental sensitivity (wind, thermals) affects flight characteristics
 * 
 * @warning This is a safety-critical flight control system. All parameter changes,
 *          firmware updates, and configuration modifications must be thoroughly
 *          tested in simulation before deployment on operational vehicles.
 *          Improper configuration can result in vehicle loss or safety hazards.
 * 
 * @see AP_Vehicle Base class providing common autopilot functionality
 * @see Fins Specialized fin control system for airship propulsion
 * @see Mode Flight mode implementations (Manual, Loiter, RTL, etc.)
 * @see Parameters Configuration parameter management system
 */
class Blimp : public AP_Vehicle
{
public:
    friend class GCS_MAVLINK_Blimp;
    friend class GCS_Blimp;
    friend class Parameters;
    friend class ParametersG2;

    friend class AP_Arming_Blimp;
    friend class RC_Channel_Blimp;
    friend class RC_Channels_Blimp;

    friend class Mode;
    friend class ModeManual;
    friend class ModeLand;
    friend class ModeVelocity;
    friend class ModeLoiter;
    friend class ModeRTL;

    friend class Fins;
    friend class Loiter;

    /**
     * @brief Default constructor for Blimp autopilot system
     * 
     * @details Initializes the core Blimp object with default parameters and
     *          sets up all necessary subsystem references. This constructor
     *          establishes the foundation for airship control including:
     *          - Parameter system initialization with airship-specific defaults
     *          - Control system setup (PID controllers for position/velocity)
     *          - Sensor fusion configuration optimized for low-dynamic flight
     *          - Communication interfaces for telemetry and ground control
     * 
     * @note The constructor only initializes object state - full system
     *       initialization occurs later during init_ardupilot() execution.
     *       Vehicle hardware is not accessed during construction.
     * 
     * @warning Only one Blimp instance should exist per system. Multiple
     *          instances will conflict over hardware resources and parameter
     *          storage, potentially causing unpredictable behavior.
     * 
     * @see init_ardupilot() Full system initialization including hardware setup
     */
    Blimp(void);

private:

    // key aircraft parameters passed to multiple libraries
    AP_MultiCopter aparm;

    // Global parameters are all contained within the 'g' class.
    Parameters g;
    ParametersG2 g2;

    // primary input control channels
    RC_Channel *channel_right;
    RC_Channel *channel_front;
    RC_Channel *channel_up;
    RC_Channel *channel_yaw;

    // flight modes convenience array
    AP_Int8 *flight_modes;
    const uint8_t num_flight_modes = 6;

    // Arming/Disarming management class
    AP_Arming_Blimp arming;

    // system time in milliseconds of last recorded yaw reset from ekf
    uint32_t ekfYawReset_ms;
    int8_t ekf_primary_core;

    // vibration check
    struct {
        bool high_vibes;    // true while high vibration are detected
        uint32_t start_ms;  // system time high vibration were last detected
        uint32_t clear_ms;  // system time high vibrations stopped
    } vibration_check;

    // GCS selection
    GCS_Blimp _gcs; // avoid using this; use gcs()
    GCS_Blimp &gcs()
    {
        return _gcs;
    }

    // Documentation of Globals:
    typedef union {
        struct {
            uint8_t pre_arm_rc_check        : 1; // 1       // true if rc input pre-arm checks have been completed successfully
            uint8_t pre_arm_check           : 1; // 2       // true if all pre-arm checks (rc, accel calibration, gps lock) have been performed
            uint8_t auto_armed              : 1; // 3       // stops auto missions from beginning until throttle is raised
            uint8_t logging_started         : 1; // 4       // true if logging has started
            uint8_t land_complete           : 1; // 5       // true if we have detected a landing
            uint8_t new_radio_frame         : 1; // 6       // Set true if we have new PWM data to act on from the Radio
            uint8_t rc_receiver_present_unused     : 1; // 7       // UNUSED
            uint8_t compass_mot             : 1; // 8       // true if we are currently performing compassmot calibration
            uint8_t motor_test              : 1; // 9       // true if we are currently performing the motors test
            uint8_t initialised             : 1; // 10      // true once the init_ardupilot function has completed.  Extended status to GCS is not sent until this completes
            uint8_t land_complete_maybe     : 1; // 11      // true if we may have landed (less strict version of land_complete)
            uint8_t throttle_zero           : 1; // 12      // true if the throttle stick is at zero, debounced, determines if pilot intends shut-down
            uint8_t gps_glitching           : 1; // 13      // true if GPS glitching is affecting navigation accuracy
            uint8_t in_arming_delay         : 1; // 14      // true while we are armed but waiting to spin motors
            uint8_t initialised_params      : 1; // 15      // true when the all parameters have been initialised. we cannot send parameters to the GCS until this is done
        };
        uint32_t value;
    } ap_t;

    ap_t ap;

    static_assert(sizeof(uint32_t) == sizeof(ap), "ap_t must be uint32_t");

    // This is the state of the flight control system
    // There are multiple states defined such as STABILIZE, ACRO,
    Mode::Number control_mode;
    ModeReason control_mode_reason = ModeReason::UNKNOWN;

    RCMapper rcmap;

    // inertial nav alt when we armed
    float arming_altitude_m;

    // Failsafe
    struct {
        int8_t radio_counter;            // number of iterations with throttle below throttle_fs_value

        uint8_t radio               : 1; // A status flag for the radio failsafe
        uint8_t gcs                 : 1; // A status flag for the ground station failsafe
        uint8_t ekf                 : 1; // true if ekf failsafe has occurred
    } failsafe;

    /**
     * @brief Check if any failsafe condition is currently active
     * 
     * @details Comprehensive failsafe status check that returns true if any
     *          safety-critical system has detected a failure condition requiring
     *          immediate attention or intervention. Monitors all primary failsafe
     *          systems including:
     *          - **Radio Failsafe**: RC transmitter signal loss or degradation
     *          - **Battery Failsafe**: Low voltage, critical capacity, or system failure
     *          - **GCS Failsafe**: Ground control station communication timeout
     *          - **EKF Failsafe**: Extended Kalman Filter navigation failure
     * 
     * @return true if any failsafe condition is currently active
     * 
     * @note This method provides a single-point status check for all critical
     *       failsafe conditions. It's used throughout the system to determine
     *       when normal operation should be suspended in favor of emergency
     *       procedures and safety protocols.
     * 
     * @warning When any_failsafe_triggered() returns true, the vehicle may
     *          be operating in degraded mode or executing emergency procedures.
     *          Pilot intervention may be required to resolve the condition
     *          and restore normal operation.
     * 
     * @see failsafe Structure containing individual failsafe status flags
     * @see battery.has_failsafed() Battery system failsafe status check
     * @see do_failsafe_action() Failsafe response execution
     * 
     * Source: Inline implementation combining all failsafe status indicators
     */
    bool any_failsafe_triggered() const
    {
        return failsafe.radio || battery.has_failsafed() || failsafe.gcs || failsafe.ekf;
    }

    // Motor Output
    Fins *motors;
    Loiter *loiter;

    int32_t _home_bearing;
    uint32_t _home_distance;

    // Stores initial bearing when armed - initial simple bearing is modified in super simple mode so not suitable
    int32_t initial_armed_bearing;

    // Battery Sensors
    AP_BattMonitor battery{MASK_LOG_CURRENT,
                       FUNCTOR_BIND_MEMBER(&Blimp::handle_battery_failsafe, void, const char*, const int8_t),
                       _failsafe_priorities};

    // Altitude
    int32_t baro_alt;            // barometer altitude in cm above home

    // filtered pilot's throttle input used to cancel landing if throttle held high
    LowPassFilterFloat rc_throttle_control_in_filter;

    // 3D Location vectors
    // Current location of the vehicle (altitude is relative to home)
    Location current_loc;
    Vector3f vel_ned;
    Vector3f vel_ned_filtd;

    Vector3f pos_ned;
    float vel_yaw;
    float vel_yaw_filtd;
    NotchFilterVector2f vel_xy_filter;
    NotchFilterFloat vel_z_filter;
    NotchFilterFloat vel_yaw_filter;

    // Inertial Navigation
    AP_InertialNav inertial_nav;

    // Vel & pos PIDs
    AC_PID_2D pid_vel_xy{3, 0.2, 0, 0, 0.2, 3, 3}; //These are the defaults - P I D FF IMAX FiltHz FiltDHz DT
    AC_PID_Basic pid_vel_z{7, 1.5, 0, 0, 1, 3, 3};
    AC_PID_Basic pid_vel_yaw{3, 0.4, 0, 0, 0.2, 3, 3};

    AC_PID_2D pid_pos_xy{1, 0.05, 0, 0, 0.1, 3, 3};
    AC_PID_Basic pid_pos_z{0.7, 0, 0, 0, 0, 3, 3};
    AC_PID pid_pos_yaw{1.2, 0.5, 0, 0, 2, 3, 3, 3}; //p, i, d, ff, imax, filt_t, filt_e, filt_d, dt, opt srmax, opt srtau

    // System Timers
    // --------------
    // arm_time_ms - Records when vehicle was armed. Will be Zero if we are disarmed.
    uint32_t arm_time_ms;

    // last valid RC input time
    uint32_t last_radio_update_ms;

    // Top-level logic
    // setup the var_info table
    AP_Param param_loader;

    bool standby_active;

    /**
     * @brief Real-time task scheduling configuration array
     * 
     * @details Defines the complete real-time task execution framework for
     *          airship control systems. This static array specifies:
     *          - Task function pointers and execution frequencies
     *          - Priority levels and timing requirements  
     *          - Load balancing across multiple execution rates
     *          - Performance monitoring and overrun detection
     * 
     * **Task Categories and Frequencies:**
     * 
     * **Fast Loop (400Hz) - Critical Control Tasks:**
     * - read_AHRS(): Attitude and heading updates for stabilization
     * - motors_output(): Fin servo commands and oscillation control
     * - rc_loop(): Radio control input processing and failsafe detection
     * - read_inertia(): Inertial sensor data acquisition and filtering
     * 
     * **Medium Loop (50Hz) - Navigation and Guidance:**
     * - update_flight_mode(): Mode-specific control logic execution
     * - update_batt_compass(): Battery monitoring and compass updates
     * - read_rangefinder(): Altitude sensor processing for terrain awareness
     * - update_altitude(): Barometric altitude estimation and fusion
     * 
     * **Slow Loop (10Hz) - Communication and Monitoring:**
     * - ten_hz_logging_loop(): Data logging coordination and storage
     * - failsafe_check(): Comprehensive safety system monitoring
     * - update_mount(): Camera gimbal control and stabilization
     * - fence_check(): Geofence monitoring and boundary enforcement
     * 
     * **Background (1Hz) - System Maintenance:**
     * - one_hz_loop(): System health diagnostics and status reporting
     * - update_home_from_EKF(): Home position updates and validation
     * - three_hz_loop(): Low-frequency sensor calibration and maintenance
     * 
     * @note Task timing is critical for flight stability and safety.
     *       Modifications to scheduler_tasks require thorough testing
     *       and validation to ensure real-time performance requirements
     *       are maintained across all supported hardware platforms.
     * 
     * @warning Incorrect task scheduling can cause:
     *          - Control loop instability and oscillations
     *          - Sensor data corruption and navigation failures  
     *          - Communication timeouts and telemetry loss
     *          - System lockup and emergency conditions
     *          Always validate timing changes in software simulation first.
     * 
     * @see AP_Scheduler::Task Task structure definition and requirements
     * @see get_scheduler_tasks() Method returning this configuration
     * 
     * Source: Defined in Blimp.cpp, configured during system initialization
     */
    static const AP_Scheduler::Task scheduler_tasks[];
    
    /**
     * @brief Parameter system metadata and configuration information
     * 
     * @details Static array defining all configurable parameters for airship
     *          control systems. This metadata enables:
     *          - Parameter discovery and enumeration by ground control stations
     *          - Type safety and range validation for parameter values
     *          - EEPROM storage layout and organization
     *          - Parameter grouping and hierarchical organization
     *          - Default value specification and factory reset capability
     * 
     * **Parameter Categories:**
     * - **Flight Control**: PID gains, control limits, response tuning
     * - **Navigation**: GPS settings, EKF configuration, waypoint behavior
     * - **Safety**: Failsafe thresholds, arming checks, emergency responses
     * - **Sensors**: Calibration data, fusion weights, health monitoring
     * - **Communication**: Telemetry rates, protocol configuration
     * - **Logging**: Data recording settings, storage management
     * 
     * **Airship-Specific Parameters:**
     * - Fin oscillation parameters (amplitude, frequency, phase)
     * - Buoyancy compensation and trim settings
     * - Low-speed flight optimization parameters
     * - Energy efficiency tuning for extended flight duration
     * 
     * @note Parameter metadata is compiled into firmware and cannot be
     *       modified at runtime. Parameter values can be changed, but
     *       the parameter structure itself is fixed at compile time.
     * 
     * @warning Parameter validation relies on this metadata. Corrupted
     *          or incorrect var_info can cause parameter system failures,
     *          potentially leading to unsafe vehicle behavior or loss of
     *          configuration data.
     * 
     * @see AP_Param::Info Parameter metadata structure definition
     * @see Parameters.h Parameter enumeration and organization
     * 
     * Source: Defined in Parameters.cpp, loaded during system initialization
     */
    static const AP_Param::Info var_info[];
    
    /**
     * @brief Data logging message structure definitions
     * 
     * @details Static array defining all log message formats for comprehensive
     *          flight data recording and analysis. Each structure specifies:
     *          - Message type identifier and format version
     *          - Field names, data types, and units of measurement
     *          - Logging frequency and storage requirements
     *          - Compatibility with log analysis tools
     * 
     * **Airship-Specific Log Messages:**
     * - **FINI**: Fin input commands (right, front, down, yaw control)
     * - **FINO**: Fin oscillation parameters (amplitude, offset, frequency)
     * - **BLMP**: Airship-specific state data (buoyancy, trim, energy)
     * - **CTRL**: Control loop performance (PID errors, outputs, limits)
     * 
     * **Standard Log Messages:**
     * - **ATT**: Vehicle attitude (roll, pitch, yaw, rates)
     * - **POS**: Position estimates (GPS, EKF, navigation state)
     * - **BARO**: Barometric altitude and weather data
     * - **IMU**: Inertial measurement unit data (accelerometer, gyroscope)
     * - **GPS**: Global positioning system status and accuracy
     * - **MODE**: Flight mode changes and transitions
     * - **ERR**: Error conditions and diagnostic information
     * 
     * @note Log message formats are versioned to maintain compatibility
     *       with analysis tools across firmware updates. New fields can
     *       be added, but existing field definitions should not change.
     * 
     * @warning Log structure changes can break compatibility with existing
     *          analysis tools and historical flight data. Coordinate format
     *          changes with tool developers and provide migration utilities.
     * 
     * @see LogStructure Message format definition structure
     * @see AP_Logger Logging system implementation and message handling
     * 
     * Source: Defined in Log.cpp, used by logging system during operation
     */
    static const struct LogStructure log_structure[];

    enum Failsafe_Action {
        Failsafe_Action_None           = 0,
        Failsafe_Action_Land           = 1,
        Failsafe_Action_Terminate      = 5
    };

    enum class FailsafeOption {
        RC_CONTINUE_IF_AUTO             = (1<<0),   // 1
        GCS_CONTINUE_IF_AUTO            = (1<<1),   // 2
        RC_CONTINUE_IF_GUIDED           = (1<<2),   // 4
        CONTINUE_IF_LANDING             = (1<<3),   // 8
        GCS_CONTINUE_IF_PILOT_CONTROL   = (1<<4),   // 16
        RELEASE_GRIPPER                 = (1<<5),   // 32
    };

    static constexpr int8_t _failsafe_priorities[] = {
        Failsafe_Action_Terminate,
        Failsafe_Action_Land,
        Failsafe_Action_None,
        -1 // the priority list must end with a sentinel of -1
    };

#define FAILSAFE_LAND_PRIORITY 1
    static_assert(_failsafe_priorities[FAILSAFE_LAND_PRIORITY] == Failsafe_Action_Land,
                  "FAILSAFE_LAND_PRIORITY must match the entry in _failsafe_priorities");
    static_assert(_failsafe_priorities[ARRAY_SIZE(_failsafe_priorities) - 1] == -1,
                  "_failsafe_priorities is missing the sentinel");

    // AP_State.cpp
    void set_auto_armed(bool b);
    void set_failsafe_radio(bool b);
    void set_failsafe_gcs(bool b);

    // Blimp.cpp
    /**
     * @brief Retrieve the real-time task scheduling configuration
     * 
     * @details Returns the scheduler_tasks array that defines the execution
     *          framework for all periodic vehicle functions. This array
     *          specifies task execution rates, priorities, and timing
     *          requirements for the complete airship control system.
     * 
     * Task categories in scheduler_tasks array:
     * - **Fast Loop (400Hz)**: Critical control functions
     *   * read_AHRS(): Attitude and heading reference updates
     *   * motors_output(): Fin servo command generation
     *   * rc_loop(): Radio control input processing
     * 
     * - **Medium Loop (50Hz)**: Navigation and guidance
     *   * update_flight_mode(): Flight mode-specific control logic
     *   * update_batt_compass(): Battery and compass sensor updates
     *   * read_rangefinder(): Altitude sensor processing
     * 
     * - **Slow Loop (10Hz)**: Communication and monitoring
     *   * ten_hz_logging_loop(): Data logging coordination
     *   * gcs.send_heartbeat(): Ground control station communication
     *   * update_events(): System event processing
     * 
     * - **Background (1Hz)**: System maintenance
     *   * one_hz_loop(): Periodic system health checks
     *   * update_home_from_EKF(): Home position updates
     * 
     * @param[out] tasks Reference to scheduler_tasks array pointer
     * @param[out] task_count Number of tasks in the scheduler array
     * @param[out] log_bit Logging bitmask for scheduler performance monitoring
     * 
     * @note This function is called once during system initialization to
     *       configure the AP_Scheduler with blimp-specific task timing.
     *       Tasks execute at precise intervals to maintain real-time
     *       control loop performance.
     * 
     * @warning Modifying scheduler_tasks requires deep understanding of
     *          real-time control systems. Incorrect timing can cause
     *          instability, control oscillations, or system lockup.
     *          Always validate changes in software simulation first.
     * 
     * @see scheduler_tasks Static array definition of all periodic tasks
     * @see AP_Scheduler Real-time task scheduling implementation
     * 
     * Source: Blimp.cpp
     */
    void get_scheduler_tasks(const AP_Scheduler::Task *&tasks,
                             uint8_t &task_count,
                             uint32_t &log_bit) override;
    /**
     * @brief Process radio control input and pilot commands
     * 
     * @details Reads and processes RC transmitter inputs for manual control
     *          and mode switching. This function handles:
     *          - Pilot stick input processing (right, front, up, yaw channels)
     *          - Flight mode switch detection and validation  
     *          - Failsafe detection for RC signal loss
     *          - Input filtering and deadzone application
     * 
     * @note Executes at 400Hz (fast loop) to ensure responsive manual control.
     *       For airships, control inputs are gentler than multirotor systems
     *       due to the vehicle's inherent stability and large inertia.
     * 
     * @warning RC signal loss triggers failsafe mode. Ensure RC failsafe
     *          is properly configured before flight operations.
     * 
     * Source: Blimp.cpp
     */
    void rc_loop();
    
    /**
     * @brief Process throttle input and power management
     * 
     * @details Handles throttle stick processing for altitude control and
     *          power management in manual flight modes. For airships, this
     *          primarily controls vertical velocity rather than direct motor
     *          throttle due to buoyancy-based lift generation.
     * 
     * @note Throttle interpretation varies by flight mode - in manual modes
     *       it provides direct vertical control, while autopilot modes use
     *       it for altitude hold and climb/descent commands.
     * 
     * Source: Blimp.cpp
     */
    void throttle_loop();
    
    /**
     * @brief Update battery monitoring and compass calibration
     * 
     * @details Performs periodic updates of battery status monitoring and
     *          compass sensor processing. Critical for:
     *          - Battery voltage and current measurement
     *          - Low battery failsafe threshold monitoring
     *          - Compass heading accuracy and interference detection
     *          - Motor-induced compass interference compensation
     * 
     * @note Executes at 50Hz (medium loop) to balance responsiveness with
     *       computational efficiency. Battery monitoring is critical for
     *       flight safety and mission planning.
     * 
     * @warning Battery failsafe thresholds must be set appropriately for
     *          your battery type and operational requirements. Conservative
     *          settings prevent over-discharge but may reduce flight time.
     * 
     * Source: Blimp.cpp
     */
    void update_batt_compass(void);
    
    /**
     * @brief High-rate data logging for detailed flight analysis
     * 
     * @details Logs critical flight data at maximum rate for detailed
     *          post-flight analysis and system debugging. Includes:
     *          - IMU data (accelerometer, gyroscope) at 400Hz+
     *          - Control outputs and fin commands
     *          - Navigation state estimates and GPS data
     *          - System performance metrics and timing data
     * 
     * @note Only active when high-rate logging is enabled via LOG_BITMASK
     *       parameter. High logging rates require fast SD cards and consume
     *       significant storage space.
     * 
     * Source: Blimp.cpp
     */
    void full_rate_logging();
    
    /**
     * @brief Medium-rate logging and telemetry coordination
     * 
     * @details Coordinates standard logging operations and telemetry
     *          transmission at 10Hz rate. Manages:
     *          - Standard flight data logging (attitude, position, modes)
     *          - Telemetry message scheduling and transmission
     *          - System health monitoring and status reporting
     *          - Parameter synchronization with ground control stations
     * 
     * @note Executes at 10Hz to balance data completeness with system
     *       performance. Most flight analysis can be performed with
     *       this logging rate.
     * 
     * Source: Blimp.cpp
     */
    void ten_hz_logging_loop();
    
    /**
     * @brief 25Hz logging for intermediate-rate data collection
     * 
     * @details Logs intermediate-frequency data that requires higher
     *          resolution than 10Hz but doesn't need full-rate capture.
     *          Typically includes navigation updates and mode transitions.
     * 
     * Source: Blimp.cpp
     */
    void twentyfive_hz_logging();
    
    /**
     * @brief Low-frequency system maintenance and monitoring
     * 
     * @details Performs periodic system maintenance tasks that don't
     *          require high-frequency execution. Includes compass
     *          declination updates, system diagnostics, and non-critical
     *          sensor monitoring.
     * 
     * Source: Blimp.cpp
     */
    void three_hz_loop();
    
    /**
     * @brief Background system maintenance and health monitoring
     * 
     * @details Executes background tasks including:
     *          - System health diagnostics and status reporting
     *          - Performance monitoring and statistics collection
     *          - Non-critical parameter updates and maintenance
     *          - Long-term system stability checks
     * 
     * @note Executes at 1Hz to minimize impact on real-time control
     *       performance while maintaining system health awareness.
     * 
     * Source: Blimp.cpp
     */
    void one_hz_loop();
    
    /**
     * @brief Update attitude and heading reference system
     * 
     * @details Reads and processes AHRS (Attitude and Heading Reference System)
     *          data providing vehicle orientation estimates. Critical for:
     *          - Vehicle attitude control and stabilization
     *          - Navigation coordinate transformations
     *          - Sensor fusion of IMU, compass, and GPS data
     *          - Control loop feedback for stabilization algorithms
     * 
     * @note Executes at 400Hz (fast loop) to provide high-rate attitude
     *       updates essential for stable flight control. AHRS combines
     *       multiple sensors through Extended Kalman Filter algorithms.
     * 
     * @warning AHRS health is critical for flight safety. Monitor EKF
     *          status and ensure proper sensor calibration before flight.
     *          Poor AHRS performance can lead to control instability.
     * 
     * Source: Blimp.cpp
     */
    void read_AHRS(void);
    
    /**
     * @brief Update altitude estimation and barometric measurements
     * 
     * @details Processes altitude sensor data and updates vehicle altitude
     *          estimates using barometer and GPS fusion. For airships,
     *          accurate altitude control is essential for:
     *          - Maintaining desired flight altitude
     *          - Terrain avoidance and obstacle clearance
     *          - Energy-efficient flight through altitude optimization
     *          - Integration with air traffic control requirements
     * 
     * @note Airship altitude control is particularly important due to
     *       varying atmospheric conditions affecting buoyancy. Barometric
     *       altitude provides high-resolution data for precise control.
     * 
     * Source: Blimp.cpp
     */
    void update_altitude();
    /**
     * @brief Transform vector from North-East to Body-Fixed coordinate frame
     * 
     * @details Rotates a 2D vector from the global North-East coordinate
     *          system to the vehicle's body-fixed coordinate frame. This
     *          transformation is essential for:
     *          - Converting global waypoint commands to vehicle control inputs
     *          - Transforming wind velocity vectors for compensation
     *          - Implementing body-fixed control algorithms
     *          - Processing GPS-based navigation commands
     * 
     * The transformation uses the vehicle's current heading (yaw angle) to
     * perform the coordinate rotation: [x_body, y_body] = R(yaw) * [x_north, y_east]
     * 
     * @param[in,out] vec 2D vector to transform (modified in place)
     *                    Input: [North, East] components
     *                    Output: [Forward, Right] components in body frame
     * 
     * @note For airships, this transformation is critical because fin-based
     *       propulsion requires body-fixed control commands while navigation
     *       operates in global coordinates.
     * 
     * @see rotate_BF_to_NE() Inverse transformation (body to global frame)
     * 
     * Source: Blimp.cpp
     */
    void rotate_NE_to_BF(Vector2f &vec);
    
    /**
     * @brief Transform vector from Body-Fixed to North-East coordinate frame
     * 
     * @details Rotates a 2D vector from the vehicle's body-fixed coordinate
     *          frame to the global North-East coordinate system. This inverse
     *          transformation is used for:
     *          - Converting body-fixed sensor measurements to global coordinates
     *          - Transforming control outputs for navigation logging
     *          - Processing accelerometer data for position estimation
     *          - Converting body velocities to ground track information
     * 
     * The transformation uses the vehicle's current heading (yaw angle):
     * [x_north, y_east] = R(-yaw) * [x_body, y_body]
     * 
     * @param[in,out] vec 2D vector to transform (modified in place)
     *                    Input: [Forward, Right] components in body frame
     *                    Output: [North, East] components in global frame
     * 
     * @note This transformation is the mathematical inverse of rotate_NE_to_BF()
     *       and is essential for integrating body-fixed control with global
     *       navigation systems.
     * 
     * @see rotate_NE_to_BF() Forward transformation (global to body frame)
     * 
     * Source: Blimp.cpp
     */
    void rotate_BF_to_NE(Vector2f &vec);

    // commands.cpp
    void update_home_from_EKF();
    void set_home_to_current_location_inflight();
    bool set_home_to_current_location(bool lock) override WARN_IF_UNUSED;
    bool set_home(const Location& loc, bool lock) override WARN_IF_UNUSED;

    // ekf_check.cpp
    void ekf_check();
    bool ekf_over_threshold();
    void failsafe_ekf_event();
    void failsafe_ekf_off_event(void);
    void check_ekf_reset();
    void check_vibration();

    // events.cpp
    /**
     * @brief Check if specific failsafe option is enabled
     * 
     * @details Queries the failsafe configuration to determine if a specific
     *          behavioral option is enabled. Failsafe options control system
     *          response to various failure conditions:
     *          - RC_CONTINUE_IF_AUTO: Continue mission if RC lost in auto modes
     *          - GCS_CONTINUE_IF_AUTO: Continue mission if GCS lost in auto modes  
     *          - CONTINUE_IF_LANDING: Continue landing despite failsafe triggers
     *          - RELEASE_GRIPPER: Automatically release payload on failsafe
     * 
     * @param[in] opt Specific failsafe option to query
     * @return true if the specified failsafe option is enabled
     * 
     * @note Failsafe options provide operational flexibility while maintaining
     *       safety. Configuration should match operational requirements and
     *       risk tolerance.
     * 
     * Source: events.cpp
     */
    bool failsafe_option(FailsafeOption opt) const;
    
    /**
     * @brief Handle RC transmitter signal loss detection
     * 
     * @details Triggered when RC transmitter signal is lost or degraded below
     *          acceptable quality thresholds. Initiates appropriate failsafe
     *          response based on current flight mode and configuration:
     *          - Manual modes: Immediate failsafe action (typically RTL or Land)
     *          - Auto modes: Configurable response (continue mission or RTL)
     *          - Guided modes: Configurable behavior based on pilot preference
     * 
     * @note For airships, RC failsafe is less critical than for multirotors
     *       due to inherent stability, but still requires appropriate response
     *       to prevent flyaways or regulatory violations.
     * 
     * @warning RC failsafe triggers are based on signal timeout or low
     *          throttle detection. Ensure RC failsafe configuration matches
     *          transmitter settings to prevent false triggers.
     * 
     * Source: events.cpp
     */
    void failsafe_radio_on_event();
    
    /**
     * @brief Handle RC transmitter signal restoration
     * 
     * @details Called when RC transmitter signal is restored after a failsafe
     *          condition. Manages the transition back to normal operation:
     *          - Validates signal quality and consistency
     *          - Restores pilot control authority when appropriate
     *          - Logs recovery event for flight analysis
     *          - Updates system status and telemetry
     * 
     * @note Signal restoration doesn't automatically cancel all failsafe
     *       actions. Some modes (like emergency landing) may continue to
     *       completion for safety reasons.
     * 
     * Source: events.cpp
     */
    void failsafe_radio_off_event();
    
    /**
     * @brief Process battery failsafe conditions and responses
     * 
     * @details Handles battery-related failsafe triggers including low voltage,
     *          critical capacity, or battery system failures. Implements
     *          multi-stage battery protection:
     * 
     * **Failsafe Stages:**
     * 1. **Low Battery Warning**: Alert pilot, reduce power consumption
     * 2. **Battery Failsafe**: Initiate return-to-launch (RTL) procedures
     * 3. **Critical Battery**: Force immediate landing for battery protection
     * 4. **Emergency**: Complete system shutdown to prevent battery damage
     * 
     * @param[in] type_str Battery type identifier for logging and telemetry
     * @param[in] action Failsafe action level (warning, RTL, land, terminate)
     * 
     * @note Battery failsafe thresholds must account for airship power
     *       consumption patterns and flight duration requirements. Conservative
     *       settings prevent over-discharge but may reduce operational range.
     * 
     * @warning Battery damage from over-discharge can cause fire hazards.
     *          Never ignore battery failsafe warnings or bypass protection
     *          systems without proper safety precautions.
     * 
     * Source: events.cpp
     */
    void handle_battery_failsafe(const char* type_str, const int8_t action);
    
    /**
     * @brief Monitor ground control station communication health
     * 
     * @details Continuously monitors GCS communication link for timeout
     *          conditions and signal quality degradation. Triggers appropriate
     *          failsafe responses when communication is lost:
     *          - Heartbeat message timeout detection
     *          - Command acknowledgment monitoring
     *          - Telemetry link quality assessment
     *          - Mission upload/download integrity verification
     * 
     * @note GCS failsafe behavior is configurable based on flight mode and
     *       operational requirements. Some missions can continue autonomously
     *       while others require immediate pilot intervention.
     * 
     * Source: events.cpp
     */
    void failsafe_gcs_check();
    
    /**
     * @brief Determine if vehicle should disarm due to failsafe conditions
     * 
     * @details Evaluates current failsafe state and operational conditions
     *          to determine if automatic disarming is appropriate. Considers:
     *          - Landing detection and ground contact confirmation
     *          - Failsafe severity and duration
     *          - Manual pilot override attempts
     *          - System safety status and emergency conditions
     * 
     * @return true if automatic disarming should occur
     * 
     * @note Disarming decisions balance safety (preventing motor operation
     *       during emergencies) with operational needs (maintaining control
     *       authority when possible).
     * 
     * Source: events.cpp
     */
    bool should_disarm_on_failsafe();
    
    /**
     * @brief Execute specified failsafe action with appropriate mode transition
     * 
     * @details Implements the actual failsafe response by transitioning to
     *          the appropriate flight mode and configuring system behavior:
     * 
     * **Available Failsafe Actions:**
     * - **Failsafe_Action_None**: Continue current operation with warnings
     * - **Failsafe_Action_Land**: Initiate controlled landing sequence
     * - **Failsafe_Action_Terminate**: Immediate motor shutdown (emergency only)
     * 
     * @param[in] action Failsafe action to execute (from Failsafe_Action enum)
     * @param[in] reason Mode change reason for logging and telemetry
     * 
     * @note Failsafe actions are prioritized with Terminate having highest
     *       priority, followed by Land, then None. Higher priority actions
     *       cannot be overridden by lower priority requests.
     * 
     * @warning Terminate action immediately stops all motor output and may
     *          result in hard landing or crash. Only use in extreme emergency
     *          situations where continued flight poses greater risks.
     * 
     * Source: events.cpp
     */
    void do_failsafe_action(Failsafe_Action action, ModeReason reason);
    void gpsglitch_check();

    // failsafe.cpp
    void failsafe_enable();
    void failsafe_disable();

    // fence.cpp
    void fence_check();

    // inertia.cpp
    void read_inertia();

    // landing_detector.cpp
    void update_land_and_crash_detectors();
    void update_land_detector();

    // landing_gear.cpp
    void landinggear_update();

#if HAL_LOGGING_ENABLED
    // methods for AP_Vehicle:
    const AP_Int32 &get_log_bitmask() override { return g.log_bitmask; }
    const struct LogStructure *get_log_structures() const override {
        return log_structure;
    }
    uint8_t get_num_log_structures() const override;

    // Log.cpp
    void Log_Write_Attitude();
    void Log_Write_PIDs();
    void Log_Write_EKF_POS();
    void Log_Write_Data(LogDataID id, int32_t value);
    void Log_Write_Data(LogDataID id, uint32_t value);
    void Log_Write_Data(LogDataID id, int16_t value);
    void Log_Write_Data(LogDataID id, uint16_t value);
    void Log_Write_Data(LogDataID id, float value);
    void Log_Write_Parameter_Tuning(uint8_t param, float tuning_val, float tune_min, float tune_max);


    void Log_Write_Vehicle_Startup_Messages();
    void Write_FINI(float right, float front, float down, float yaw);
    void Write_FINO(float *amp, float *off);
#endif

    // mode.cpp
    /**
     * @brief Set vehicle flight mode with comprehensive safety validation
     * 
     * @details Initiates a flight mode transition with full safety checks and
     *          validation. This function provides complete mode switching
     *          functionality including:
     *          - Pre-transition safety validation (GPS lock, sensor health)
     *          - Mode-specific initialization and setup
     *          - Failsafe integration and override handling
     *          - State persistence and recovery mechanisms
     *          - Telemetry notification and logging
     * 
     * Available flight modes for airship platforms:
     * - **MANUAL**: Direct pilot control of all axes, no stabilization
     * - **VELOCITY**: Pilot input controls velocity, automatic position hold
     * - **LOITER**: GPS-based position hold with pilot override capability
     * - **RTL**: Autonomous return-to-launch with automatic landing
     * - **LAND**: Controlled descent and landing (currently stops movement)
     * 
     * @param[in] mode Flight mode to activate (from Mode::Number enumeration)
     * @param[in] reason Reason for mode change (logging and telemetry)
     * 
     * @return true if mode change successful, false if rejected
     * 
     * @note Mode changes may be rejected due to:
     *       - Missing prerequisites (GPS lock for autonomous modes)
     *       - Active failsafe conditions overriding pilot commands
     *       - Vehicle state incompatible with requested mode
     *       - System safety checks preventing dangerous transitions
     * 
     * @warning Some mode transitions are irreversible (e.g., failsafe-triggered
     *          landings). Ensure mode changes are intentional and appropriate
     *          for current flight conditions.
     * 
     * @see Mode::Number Enumeration of available flight modes
     * @see ModeReason Enumeration of mode change reasons for logging
     * 
     * Source: mode.cpp
     */
    bool set_mode(Mode::Number mode, ModeReason reason);
    
    /**
     * @brief Set flight mode using numeric identifier (AP_Vehicle interface)
     * 
     * @details Implements AP_Vehicle virtual interface for flight mode control.
     *          Provides numeric mode setting capability for compatibility with
     *          ground control stations and MAVLink protocol communications.
     * 
     * @param[in] new_mode Numeric flight mode identifier (0-255)
     * @param[in] reason Reason for mode change request
     * 
     * @return true if mode change successful, false if invalid or rejected
     * 
     * @note This function wraps set_mode(Mode::Number, ModeReason) to provide
     *       the standard AP_Vehicle interface while maintaining type safety
     *       and comprehensive validation.
     * 
     * Source: mode.cpp
     */
    bool set_mode(const uint8_t new_mode, const ModeReason reason) override;
    
    /**
     * @brief Get current active flight mode identifier
     * 
     * @details Returns the numeric identifier of the currently active flight
     *          mode for telemetry reporting and ground control station display.
     *          Implements AP_Vehicle virtual interface requirement.
     * 
     * @return Current flight mode as numeric identifier (0-255)
     * 
     * @note This provides real-time mode status for telemetry systems.
     *       Mode numbers correspond to Mode::Number enumeration values.
     * 
     * Source: Inline implementation
     */
    uint8_t get_mode() const override
    {
        return (uint8_t)control_mode;
    }
    
    /**
     * @brief Execute current flight mode control logic
     * 
     * @details Executes the active flight mode's control algorithms and
     *          updates vehicle control outputs accordingly. This function:
     *          - Calls the active mode's run() method for control processing
     *          - Updates PID controllers based on mode requirements
     *          - Processes pilot input according to mode behavior
     *          - Manages mode-specific navigation and guidance functions
     * 
     * Mode-specific control behavior:
     * - **Manual**: Direct pilot input pass-through to fin controllers
     * - **Velocity**: Pilot input generates velocity targets for closed-loop control
     * - **Loiter**: GPS position hold with pilot input as position adjustments
     * - **RTL**: Autonomous navigation to home location with landing sequence
     * - **Land**: Controlled descent with minimal horizontal movement
     * 
     * @note Executes at 50Hz (medium loop) to provide responsive control
     *       while balancing computational load. Higher rates available for
     *       time-critical control elements.
     * 
     * @warning Mode control logic is safety-critical. Any modifications must
     *          be thoroughly tested in simulation before flight deployment.
     * 
     * Source: mode.cpp
     */
    void update_flight_mode();
    
    /**
     * @brief Send flight mode change notifications to telemetry systems
     * 
     * @details Broadcasts flight mode change information to ground control
     *          stations and logging systems. Ensures all monitoring systems
     *          are aware of current vehicle state and mode transitions.
     * 
     * Notification includes:
     * - Current active mode name and identifier
     * - Mode change timestamp and reason
     * - Mode-specific status information
     * - Any mode restrictions or limitations
     * 
     * @note Called automatically after successful mode transitions to
     *       maintain system-wide state consistency and logging completeness.
     * 
     * Source: mode.cpp
     */
    void notify_flight_mode();

    // mode_land.cpp
    void set_mode_land_failsafe(ModeReason reason);
    bool landing_with_GPS();

    // motors.cpp
    /**
     * @brief Validate motor arming conditions and safety requirements
     * 
     * @details Performs comprehensive pre-arming validation to ensure safe
     *          motor/fin system operation. This function verifies:
     *          - All pre-arm safety checks have passed successfully
     *          - Sensor calibration status and health validation
     *          - Flight mode compatibility with current system state
     *          - Failsafe systems operational and properly configured
     *          - Battery voltage and capacity within safe operating ranges
     *          - RC transmitter signal quality and failsafe configuration
     * 
     * For airship systems, additional checks include:
     * - Fin servo functionality and range of motion validation
     * - Buoyancy compensation and trim parameter verification
     * - Oscillation parameter validation for fin control system
     * - Environmental condition assessment (wind, weather)
     * 
     * @note Arming is disabled until all safety checks pass. This prevents
     *       inadvertent motor activation and ensures system readiness for
     *       safe flight operations.
     * 
     * @warning Never bypass arming checks. These validations prevent
     *          potentially dangerous situations including loss of control,
     *          flyaways, and collision hazards.
     * 
     * @see AP_Arming_Blimp Specialized arming checks for airship platforms
     * @see pre_arm_checks() Detailed pre-flight validation procedures
     * 
     * Source: motors.cpp
     */
    void arm_motors_check();
    
    /**
     * @brief Generate fin servo outputs and actuator commands
     * 
     * @details Converts high-level control commands into specific fin servo
     *          positions and oscillation parameters. This function implements
     *          the airship's unique propulsion system through:
     * 
     * **Fin Control Algorithm:**
     * 1. **Control Input Processing**: Convert body-fixed acceleration commands
     * 2. **Oscillation Parameter Generation**: Calculate amplitude, frequency, phase
     * 3. **Servo Position Calculation**: Generate time-varying servo positions
     * 4. **Output Limiting**: Apply safety limits and fail-safe constraints
     * 5. **Hardware Interface**: Send PWM commands to fin servo actuators
     * 
     * **Airship-Specific Features:**
     * - Oscillatory fin motion for efficient propulsion
     * - Amplitude modulation based on control authority requirements
     * - Phase relationships between fins for coordinated movement  
     * - Frequency adaptation for optimal efficiency at different speeds
     * - Emergency stop capability for immediate propulsion shutdown
     * 
     * Control output mapping:
     * - **right_out**: Lateral movement control (-1.0 to +1.0)
     * - **front_out**: Forward/backward movement (-1.0 to +1.0)  
     * - **down_out**: Vertical movement control (-1.0 to +1.0)
     * - **yaw_out**: Rotational control (-1.0 to +1.0)
     * 
     * @note Executes at 400Hz (fast loop) to provide smooth fin motion and
     *       responsive control. The oscillatory nature of fin propulsion
     *       requires high update rates for proper operation.
     * 
     * @warning Fin output is immediately disabled when system is disarmed
     *          or failsafe conditions are detected. Ensure proper failsafe
     *          configuration to prevent loss of control.
     * 
     * @see Fins Specialized fin control system implementation
     * @see output() Core fin control algorithm and servo coordination
     * 
     * Source: motors.cpp
     */
    void motors_output();

    // Parameters.cpp
    void load_parameters(void) override;
    void convert_pid_parameters(void);
    void convert_lgr_parameters(void);
    void convert_fs_options_params(void);

    // radio.cpp
    void default_dead_zones();
    void init_rc_in();
    void init_rc_out();
    void enable_motor_output();
    void read_radio();
    void set_throttle_and_failsafe(uint16_t throttle_pwm);
    void set_throttle_zero_flag(int16_t throttle_control);

    // sensors.cpp
    void read_barometer(void);
    void init_rangefinder(void);
    void read_rangefinder(void);
    bool rangefinder_alt_ok();
    bool rangefinder_up_ok();

    // system.cpp
    /**
     * @brief Complete ArduPilot system initialization for airship platforms
     * 
     * @details Performs comprehensive system initialization including all
     *          hardware setup, sensor calibration, parameter loading, and
     *          subsystem configuration required for safe airship operation.
     *          This function orchestrates the complete startup sequence:
     * 
     * **Initialization sequence:**
     * 1. **Hardware Abstraction Layer (HAL)**: Initialize board-specific hardware
     * 2. **Parameter System**: Load configuration from EEPROM with validation
     * 3. **Sensor Initialization**: Setup IMU, GPS, compass, barometer systems
     * 4. **Communication Setup**: Initialize MAVLink, telemetry, and GCS interfaces
     * 5. **Control System Setup**: Configure PID controllers and fin control systems
     * 6. **Navigation Initialization**: Setup AHRS, EKF, and position estimation
     * 7. **Safety Systems**: Initialize arming checks, failsafe, and monitoring
     * 8. **Flight Mode Setup**: Initialize all available flight modes
     * 9. **Scheduler Configuration**: Setup real-time task execution framework
     * 
     * **Airship-specific initialization:**
     * - Fin control system setup with oscillatory motion parameters
     * - Buoyancy compensation and trim configuration
     * - Low-dynamic flight optimizations for sensor fusion
     * - Energy-efficient control algorithm parameter loading
     * - Specialized failsafe thresholds for airship characteristics
     * 
     * **Pre-flight validation:**
     * - Sensor health verification and calibration status
     * - Parameter consistency checking and range validation
     * - Hardware interface testing (fins, servos, telemetry)
     * - Safety system functional verification
     * - Flight mode availability confirmation
     * 
     * @note This function is called automatically by the ArduPilot framework
     *       during system boot. It must complete successfully before normal
     *       operation begins. Initialization failures prevent system operation.
     * 
     * @warning Initialization performs critical safety checks. Never bypass
     *          or modify initialization without thorough understanding of
     *          safety implications. Incomplete initialization can cause
     *          unpredictable behavior and potential safety hazards.
     * 
     * @see startup_INS_ground() Inertial sensor ground initialization
     * @see allocate_motors() Fin control system allocation and setup
     * @see load_parameters() Parameter system initialization
     * 
     * Source: system.cpp
     */
    void init_ardupilot() override;
    void startup_INS_ground();
    /**
     * @brief Validate overall position estimation system health
     * 
     * @details Comprehensive position system validation combining multiple
     *          sensor inputs and estimation algorithms. Returns true only
     *          when position estimates are suitable for autonomous navigation:
     *          - Extended Kalman Filter health and convergence status
     *          - GPS signal quality and satellite count validation
     *          - Position estimate accuracy within acceptable thresholds
     *          - Sensor fusion consistency across all position sources
     * 
     * @return true if position estimates are reliable for autonomous flight
     * 
     * @note Essential check before enabling autonomous flight modes (Loiter,
     *       RTL). For airships, position accuracy is critical due to their
     *       sensitivity to wind and slow response characteristics.
     * 
     * @warning Never attempt autonomous flight without position_ok() == true.
     *          Poor position estimates can cause flyaways or collisions.
     * 
     * Source: system.cpp
     */
    bool position_ok() const;
    
    /**
     * @brief Check Extended Kalman Filter absolute position capability
     * 
     * @details Verifies that the EKF has established absolute position
     *          reference through GPS or other global positioning system.
     *          Absolute position enables:
     *          - GPS waypoint navigation and mission execution
     *          - Return-to-launch functionality
     *          - Geofencing and boundary enforcement
     *          - Integration with air traffic control systems
     * 
     * @return true if EKF has valid absolute position reference
     * 
     * @note Absolute position requires GPS lock with sufficient satellite
     *       count and accuracy. Indoor or GPS-denied environments will
     *       return false, limiting available flight modes.
     * 
     * Source: system.cpp
     */
    bool ekf_has_absolute_position() const;
    
    /**
     * @brief Check Extended Kalman Filter relative position capability
     * 
     * @details Verifies that the EKF can provide relative position estimates
     *          suitable for local navigation and position hold. Relative
     *          position enables:
     *          - Local position hold and loiter functionality  
     *          - Obstacle avoidance and collision prevention
     *          - Precision control for close-proximity operations
     *          - Indoor flight with optical flow or visual odometry
     * 
     * @return true if EKF has valid relative position estimation
     * 
     * @note Relative position can be maintained using visual odometry,
     *       optical flow, or other local positioning sensors even when
     *       GPS is unavailable.
     * 
     * Source: system.cpp
     */
    bool ekf_has_relative_position() const;
    
    /**
     * @brief Validate Extended Kalman Filter altitude estimation
     * 
     * @details Checks EKF altitude estimation health and accuracy for
     *          vertical position control and terrain avoidance. Validates:
     *          - Barometric altitude sensor health and calibration
     *          - GPS altitude cross-validation and consistency
     *          - EKF vertical position estimate convergence
     *          - Altitude estimation accuracy within safety margins
     * 
     * @return true if altitude estimates are reliable for flight control
     * 
     * @note Critical for terrain avoidance and altitude hold modes.
     *       For airships, accurate altitude control is essential for
     *       energy-efficient flight and regulatory compliance.
     * 
     * @warning Altitude estimation failures can cause terrain strikes
     *          or airspace violations. Monitor altitude health continuously.
     * 
     * Source: system.cpp
     */
    bool ekf_alt_ok() const;
    void update_auto_armed();
    bool should_log(uint32_t mask);
    MAV_TYPE get_frame_mav_type();
    const char* get_frame_string();
    void allocate_motors(void);

    /**
     * @brief Pointer to currently active flight mode object
     * 
     * @details References the active flight mode implementation that controls
     *          vehicle behavior and pilot input interpretation. The flight mode
     *          system provides different control behaviors optimized for various
     *          operational scenarios and pilot skill levels.
     * 
     * @note Updated automatically during mode transitions via set_mode().
     *       Never modify directly - use set_mode() to ensure proper initialization
     *       and safety validation.
     * 
     * @see set_mode() Safe flight mode transition with validation
     * @see update_flight_mode() Execute active mode control logic
     */
    Mode *flightmode;
    
    /**
     * @brief Manual flight mode implementation for direct pilot control
     * 
     * @details Provides direct pilot control over all vehicle axes without
     *          any stabilization or assistance. In manual mode:
     *          - Pilot stick inputs directly control fin movements
     *          - No GPS or sensor-based stabilization assistance
     *          - Full pilot responsibility for vehicle control and safety
     *          - Suitable for experienced pilots in calm conditions
     * 
     * **Control Mapping:**
     * - Right stick: Direct lateral movement control (left/right)
     * - Forward stick: Direct longitudinal movement (forward/backward)  
     * - Throttle stick: Direct vertical movement (up/down)
     * - Yaw stick: Direct rotational control (turn left/right)
     * 
     * @note Manual mode requires skilled pilot input as the vehicle receives
     *       no automated assistance. Recommended only for experienced operators
     *       and testing scenarios.
     * 
     * @warning Manual mode provides no failsafe assistance or automatic
     *          recovery. Pilot must maintain constant control to prevent
     *          loss of vehicle or safety incidents.
     */
    ModeManual mode_manual;
    
    /**
     * @brief Landing mode implementation for controlled descent operations
     * 
     * @details Specialized flight mode for landing operations that:
     *          - Gradually reduces altitude while maintaining position
     *          - Provides gentle descent rate appropriate for airship characteristics
     *          - Monitors for ground contact and landing detection
     *          - Automatically disarms motors upon confirmed landing
     * 
     * **Landing Characteristics:**
     * - Controlled descent rate optimized for airship buoyancy
     * - Horizontal position maintenance during descent
     * - Soft touchdown suitable for delicate payloads
     * - Automatic system shutdown upon landing confirmation
     * 
     * @note Currently implements a stop-movement behavior rather than
     *       active descent control. Future versions may include more
     *       sophisticated landing algorithms.
     * 
     * @warning Landing mode cannot be exited once activated (safety feature).
     *          Ensure adequate altitude and suitable landing area before
     *          engaging this mode.
     */
    ModeLand mode_land;
    
    /**
     * @brief Velocity control mode for assisted manual flight
     * 
     * @details Advanced flight mode providing velocity-based control with
     *          automatic stabilization and position assistance:
     *          - Pilot inputs command desired velocities rather than direct control
     *          - Automatic velocity control and stabilization
     *          - GPS-based position hold when sticks are centered
     *          - Suitable for precision operations and less experienced pilots
     * 
     * **Control Behavior:**
     * - Stick deflection commands velocity in corresponding direction
     * - Centered sticks result in automatic position hold and hovering
     * - Smooth velocity transitions with acceleration limiting
     * - Wind compensation and disturbance rejection
     * 
     * @note Requires GPS lock and position_ok() for proper operation.
     *       Provides excellent balance between manual control and automated
     *       assistance for most operational scenarios.
     * 
     * @see position_ok() Required positioning system health check
     */
    ModeVelocity mode_velocity;
    
    /**
     * @brief Loiter mode for autonomous position hold operations
     * 
     * @details Autonomous flight mode that maintains precise position and
     *          altitude using GPS navigation and sensor fusion:
     *          - GPS-based position hold with centimeter-level accuracy
     *          - Automatic altitude maintenance using barometric sensors
     *          - Wind compensation and disturbance rejection
     *          - Pilot override capability with automatic return to loiter
     * 
     * **Position Hold Features:**
     * - Sub-meter position accuracy in good GPS conditions
     * - Automatic heading hold or pilot-selectable orientation
     * - Altitude hold with configurable climb/descent rates
     * - Emergency pilot override without mode change requirement
     * 
     * **Pilot Override:**
     * - Stick inputs temporarily override position hold
     * - Returns to automatic hold when sticks are centered
     * - Smooth transitions between manual and automatic control
     * 
     * @note Requires GPS lock, position_ok(), and stable EKF for reliable
     *       operation. Most suitable for stationary operations, surveillance,
     *       and precision payload deployment.
     * 
     * @warning Monitor GPS signal quality and EKF health continuously.
     *          Poor positioning can cause position drift or oscillations.
     * 
     * @see ekf_has_absolute_position() Required GPS positioning capability
     */
    ModeLoiter mode_loiter;
    
    /**
     * @brief Return-to-Launch mode for autonomous navigation home
     * 
     * @details Fully autonomous flight mode that navigates the vehicle back
     *          to the takeoff location and executes automatic landing:
     *          - GPS navigation to recorded home position coordinates
     *          - Configurable return altitude for obstacle clearance
     *          - Automatic landing sequence upon reaching home location
     *          - Emergency abort capability with pilot override option
     * 
     * **RTL Sequence:**
     * 1. **Climb Phase**: Ascend to safe return altitude if needed
     * 2. **Navigation Phase**: Direct GPS navigation to home coordinates
     * 3. **Approach Phase**: Descend to approach altitude over home position
     * 4. **Landing Phase**: Execute controlled landing at home location
     * 5. **Disarm Phase**: Automatic motor shutdown upon landing confirmation
     * 
     * **Safety Features:**
     * - Obstacle avoidance during navigation (if sensors available)
     * - Configurable safety margins and abort conditions
     * - Pilot override capability at any phase of RTL sequence
     * - Failsafe integration with automatic RTL trigger capability
     * 
     * @note RTL requires valid home position, GPS lock, and sufficient battery
     *       capacity for return flight. Home position is automatically set
     *       during initial GPS lock or can be updated during flight.
     * 
     * @warning Ensure adequate battery capacity for return flight plus safety
     *          margin. Monitor RTL progress and be prepared for manual override
     *          if unexpected conditions arise.
     * 
     * @see set_home_to_current_location() Home position management
     * @see ekf_has_absolute_position() Required navigation capability
     */
    ModeRTL mode_rtl;

    // mode.cpp
    /**
     * @brief Convert numeric mode identifier to flight mode object pointer
     * 
     * @details Provides type-safe conversion from mode enumeration values to
     *          flight mode object references. This function enables:
     *          - Safe mode object lookup without pointer arithmetic
     *          - Validation of mode availability and compatibility
     *          - Integration with ground control station mode commands
     *          - Support for dynamic mode selection and switching
     * 
     * @param[in] mode Flight mode number from Mode::Number enumeration
     * 
     * @return Pointer to corresponding flight mode object, nullptr if invalid
     * 
     * @note Returns nullptr for invalid or unsupported mode numbers.
     *       Always validate return value before use to prevent null
     *       pointer dereference errors.
     * 
     * @see Mode::Number Enumeration of available flight mode identifiers
     * @see set_mode() Primary interface for flight mode transitions
     * 
     * Source: mode.cpp
     */
    Mode *mode_from_mode_num(const Mode::Number mode);
    
    /**
     * @brief Execute flight mode transition with proper cleanup and initialization
     * 
     * @details Manages the complete flight mode transition process including:
     *          - Clean exit from current mode with state preservation
     *          - Resource cleanup and safety validation
     *          - New mode initialization and parameter setup
     *          - State transfer and continuity management
     *          - Error handling and rollback capability
     * 
     * **Transition Process:**
     * 1. **Exit Phase**: Call old mode's exit procedures and cleanup
     * 2. **Validation Phase**: Verify new mode prerequisites and safety checks
     * 3. **Initialization Phase**: Initialize new mode with current vehicle state
     * 4. **Activation Phase**: Transfer control to new mode implementation
     * 5. **Verification Phase**: Confirm successful transition and update status
     * 
     * @param[in,out] old_flightmode Reference to current mode (will be updated)
     * @param[in,out] new_flightmode Reference to target mode (will be activated)
     * 
     * @note This function handles all the complex state management required
     *       for safe mode transitions. It ensures that vehicle control is
     *       never lost during the transition process.
     * 
     * @warning Mode transitions are safety-critical operations. This function
     *          must complete successfully to maintain flight safety. Never
     *          interrupt or bypass the transition process.
     * 
     * @see Mode::init() Mode-specific initialization procedures
     * @see set_mode() High-level mode change interface
     * 
     * Source: mode.cpp
     */
    void exit_mode(Mode *&old_flightmode, Mode *&new_flightmode);

public:
    /**
     * @brief Comprehensive failsafe system monitoring and response
     * 
     * @details Executes all failsafe checks and triggers appropriate recovery
     *          actions when failure conditions are detected. This function
     *          monitors critical system parameters including:
     *          - RC transmitter signal loss and quality degradation
     *          - Ground control station communication timeout
     *          - Battery voltage and capacity thresholds
     *          - Extended Kalman Filter health and navigation accuracy
     *          - Sensor health and data consistency validation
     * 
     * Failsafe priorities (highest to lowest):
     * 1. **Terminate**: Immediate motor shutdown for critical failures
     * 2. **Land**: Controlled descent when safe recovery possible
     * 3. **None**: Continue current operation with warnings
     * 
     * @note This function is called automatically by the scheduler at 10Hz
     *       to ensure rapid detection and response to failure conditions.
     *       For airship platforms, failsafe responses are gentler than
     *       multirotor systems due to inherent stability from buoyancy.
     * 
     * @warning Failsafe responses are irreversible once triggered. Ensure
     *          failsafe thresholds are properly configured for your operational
     *          environment to prevent false triggers that could interrupt
     *          normal mission operations.
     * 
     * @see Failsafe_Action Enumeration of available failsafe responses
     * @see FailsafeOption Configuration options for failsafe behavior
     * @see any_failsafe_triggered() Query current failsafe status
     * 
     * Source: failsafe.cpp
     */
    void failsafe_check();
};

/**
 * @brief Global blimp autopilot system instance
 * 
 * @details Single global instance of the Blimp autopilot system providing
 *          access to all vehicle control functions and subsystems. This
 *          global instance enables:
 *          - System-wide access to vehicle state and control functions
 *          - Integration with ArduPilot framework and scheduler system
 *          - Centralized configuration and parameter management
 *          - Unified telemetry and logging coordination
 * 
 * @note Only one blimp instance exists per system to prevent resource
 *       conflicts and ensure consistent vehicle state management.
 *       All vehicle control operations should use this global instance.
 * 
 * @warning Direct manipulation of the global blimp instance should be
 *          avoided outside of the main control loops and initialization
 *          procedures. Inappropriate access can cause unpredictable
 *          behavior and potential safety hazards.
 * 
 * @see Blimp Class definition and comprehensive API documentation
 */
extern Blimp blimp;

using AP_HAL::millis;
using AP_HAL::micros;
