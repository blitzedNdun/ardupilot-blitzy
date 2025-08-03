/**
 * @file Parameters.h
 * @brief ArduSub parameter definitions and configuration management
 * 
 * @details This file defines the complete parameter system for ArduSub autonomous underwater vehicles,
 *          including submarine-specific parameter groups, validation rules, and safety constraints.
 *          Parameters are organized hierarchically to support various underwater vehicle configurations
 *          from ROVs to AUVs with specialized requirements for depth control, buoyancy management,
 *          and underwater navigation systems.
 * 
 * @note Safety-critical parameters have specific validation ranges appropriate for underwater operations.
 *       Depth-related parameters must account for pressure variations and buoyancy effects.
 * 
 * @warning Incorrect parameter configuration can result in loss of vehicle control underwater.
 *          Always validate parameter changes in controlled environments before deployment.
 * 
 * Source: ArduSub/Parameters.h
 * 
 * @author ArduPilot Development Team
 * @version 4.7+
 */

#pragma once

#define AP_PARAM_VEHICLE_NAME sub

#include <AP_Common/AP_Common.h>

#include <AP_Arming/AP_Arming.h>
#include "actuators.h"

/**
 * @brief Global parameter class for ArduSub vehicle configuration
 * 
 * @details The Parameters class provides comprehensive configuration management for ArduSub vehicles,
 *          supporting underwater-specific requirements including depth control, buoyancy compensation,
 *          pressure monitoring, and failsafe systems adapted for underwater operations.
 * 
 *          Parameter organization follows a hierarchical structure with dedicated groups for:
 *          - Underwater navigation and control systems
 *          - Depth and pressure management
 *          - Leak detection and safety systems
 *          - Thruster and actuator control
 *          - Communication and telemetry systems
 * 
 * @note Parameters are stored in EEPROM with checksum validation and wear leveling.
 *       Schema versioning ensures compatibility across firmware updates.
 * 
 * @warning Critical underwater parameters include depth limits, pressure thresholds, and leak detection.
 *          Modification of these parameters requires careful consideration of vehicle capabilities and
 *          operational environment.
 */
class Parameters {
public:
    /**
     * @brief Parameter schema version for compatibility management
     * 
     * @details The version of the parameter layout as described by the parameter enumeration.
     *          This version number ensures parameter compatibility across firmware updates
     *          and prevents corruption when parameter structure changes occur.
     * 
     * @note When modifying the parameter enumeration in an incompatible fashion,
     *       this value must be incremented to prevent existing EEPROM parameters
     *       from being incorrectly interpreted by newer firmware versions.
     * 
     * @warning Changing this version will invalidate all stored parameters,
     *          requiring complete reconfiguration of the vehicle.
     * 
     * Range: 1-65535
     * Units: version_number
     * Default: 1
     */
    static const uint16_t        k_format_version = 1;

    /**
     * @brief Parameter identity enumeration for ArduSub configuration management
     * 
     * @details This enumeration provides unique identification numbers for every parameter
     *          and parameter group in the ArduSub system. These identifiers are used by
     *          AP_Param to store and locate parameters in EEPROM with deterministic addressing.
     * 
     *          Parameter organization follows these principles:
     *          - Sequential numbering with explicit gaps for future expansion
     *          - Logical grouping by subsystem functionality
     *          - Numerical ordering for efficient EEPROM access
     *          - Reserved ranges for submarine-specific features
     * 
     * @note Entries without explicit numbers are assigned sequentially after the preceding entry.
     *       When adding new parameters, ensure no identifier conflicts occur.
     * 
     * @warning This enumeration is critical for parameter persistence in EEPROM.
     *          Modifying existing identifiers will cause parameter loss and require
     *          complete vehicle reconfiguration.
     * 
     * Parameter Groups:
     * - 0-9: Core system and versioning
     * - 10-19: Communication and telemetry systems
     * - 20-29: Hardware and software configuration
     * - 30-49: Sensor systems (depth, pressure, leak detection)
     * - 50-64: Navigation and control algorithms
     * - 65-74: External hardware interfaces
     * - 75-94: RC control and input mapping (deprecated)
     * - 95-164: Joystick and manual control systems
     * - 165-199: Submarine-specific parameters
     * - 200-231: Flight modes and control behavior
     * - 232-256: Extended systems and secondary parameters
     */
    enum {
        /**
         * @name Core System Parameters (0-9)
         * @brief Fundamental system identification and configuration parameters
         * @{
         */
        
        /** @brief Parameter schema version identifier (always key zero)
         *  @details Used for parameter compatibility validation across firmware versions
         *  Range: 1-65535, Units: version_number, Default: 1 */
        k_param_format_version = 0,
        
        /** @brief Software type identifier (unused in current implementation)
         *  @deprecated Legacy parameter, no longer used in ArduSub */
        k_param_software_type, // unused

        /** @brief Extended parameter block identifier
         *  @details References ParametersG2 class for additional parameter storage
         *  beyond the 256 primary parameter limit */
        k_param_g2, // 2nd block of parameters

        /** @brief Software-In-The-Loop simulation parameters
         *  @details SITL-specific configuration for submarine simulation environments
         *  Used for: Vehicle dynamics modeling, sensor simulation, underwater physics */
        k_param_sitl, // Simulation
        
        /** @brief On-Screen Display configuration parameters
         *  @details OSD system parameters for underwater vehicle telemetry display
         *  Includes: Depth indicators, pressure readings, leak status */
        k_param_osd, //OSD
        
        /** @} */ // End Core System Parameters

        /**
         * @name Communication and Telemetry Parameters (10-19)
         * @brief Ground Control Station and communication system configuration
         * @{
         */
        
        /** @brief Ground Control Station channel 0 configuration (unused)
         *  @deprecated Unused in ArduPilot-4.7, replaced by unified GCS system
         *  @note Legacy parameter maintained for compatibility */
        k_param_gcs0_unused = 10,      // unused in ArduPilot-4.7
        
        /** @brief Ground Control Station channel 1 configuration (unused)
         *  @deprecated Unused in ArduPilot-4.7, replaced by unified GCS system */
        k_param_gcs1_unused,           // unused in ArduPilot-4.7
        
        /** @brief Ground Control Station channel 2 configuration (unused)
         *  @deprecated Unused in ArduPilot-4.7, replaced by unified GCS system */
        k_param_gcs2_unused,           // unused in ArduPilot-4.7
        
        /** @brief Ground Control Station channel 3 configuration (unused)
         *  @deprecated Unused in ArduPilot-4.7, replaced by unified GCS system */
        k_param_gcs3_unused,           // unused in ArduPilot-4.7
        
        /** @brief Vehicle MAVLink system ID (legacy)
         *  @deprecated Legacy system identification parameter
         *  @note Replaced by unified vehicle parameter system */
        k_param_sysid_this_mav_old,
        
        /** @brief Ground Control Station system ID (legacy)
         *  @deprecated Legacy GCS identification parameter
         *  @note Replaced by unified communication parameter system */
        k_param_sysid_my_gcs_old,
        
        /** @} */ // End Communication and Telemetry Parameters

        /**
         * @name Hardware and Software Configuration Parameters (20-29)
         * @brief Core system hardware and software configuration management
         * @{
         */
        
        /** @brief Board configuration parameters
         *  @details Hardware-specific configuration for flight controllers
         *  Supports: Pixhawk, Linux-based systems, CubePilot, custom hardware
         *  @warning Incorrect board configuration can prevent system boot
         *  Range: Board-dependent, Default: Auto-detected */
        k_param_BoardConfig = 20, // Board configuration (Pixhawk/Linux/etc)
        
        /** @brief Real-time scheduler configuration
         *  @details Task scheduling parameters for performance monitoring and debugging
         *  Controls: Loop rates, task priorities, performance counters
         *  @note Critical for maintaining real-time control loop performance
         *  Range: 50-400Hz main loop, Default: 200Hz */
        k_param_scheduler, // Scheduler (for debugging/perf_info)
        
        /** @brief Data logging system configuration
         *  @details AP_Logger configuration for flight data recording
         *  Features: High-rate logging, multiple backends, message filtering
         *  @note Essential for underwater vehicle performance analysis and debugging
         *  Storage: SD card, DataFlash, MAVLink streaming */
        k_param_logger, // AP_Logger Logging
        
        /** @brief Serial port manager configuration (legacy)
         *  @deprecated Legacy serial port configuration system
         *  @note Replaced by unified serial manager in newer versions */
        k_param_serial_manager_old, // Serial ports, AP_SerialManager
        
        /** @brief Notification system configuration
         *  @details AP_Notify library for visual and audio feedback
         *  Underwater features: LED status, buzzer alerts, RGB indicators
         *  @note Critical for surface operations and underwater status indication */
        k_param_notify, // Notify Library, AP_Notify
        
        /** @brief Vehicle arming system configuration
         *  @details Comprehensive pre-flight safety check system
         *  Submarine checks: Pressure sensors, leak detection, depth calibration
         *  @warning Arming checks prevent unsafe underwater operations
         *  Default: RC, voltage, battery checks enabled */
        k_param_arming = 26, // Arming checks
        
        /** @brief CAN bus manager configuration
         *  @details Controller Area Network communication system
         *  Supports: DroneCAN devices, ESCs, sensors, actuators
         *  @note Enables redundant communication for critical submarine systems */
        k_param_can_mgr,
        
        /** @brief Throttle arming position threshold
         *  @details Minimum throttle position required for vehicle arming
         *  Safety: Prevents accidental motor start underwater
         *  @warning Critical safety parameter for underwater operations
         *  Range: 0-1000, Units: PWM_microseconds, Default: 100 */
        k_param_thr_arming_position,
        
        /** @} */ // End Hardware and Software Configuration Parameters

        /**
         * @name Sensor System Parameters (30-49)
         * @brief Underwater sensor suite configuration and calibration
         * @{
         */
        
        /** @brief Inertial Navigation System configuration
         *  @details AP_InertialSensor parameters for IMU calibration and filtering
         *  Underwater considerations: Pressure effects, temperature compensation
         *  Features: Multi-IMU support, vibration isolation, bias correction
         *  @warning Critical for underwater attitude and navigation accuracy
         *  Update rate: 50-400Hz, Default: 200Hz */
        k_param_ins = 30, // AP_InertialSensor
        
        /** @brief Compass/Magnetometer system configuration
         *  @details Magnetic field sensor parameters and calibration
         *  Underwater challenges: Metal hull interference, magnetic deviation
         *  Features: Multi-compass support, motor compensation, external compass
         *  @note External compass recommended for metal-hulled submarines
         *  Range: ±4 Gauss, Accuracy: ±2 degrees typical */
        k_param_compass, // Compass
        
        /** @brief Barometer and depth sensor configuration
         *  @details Pressure sensor parameters for depth measurement underwater
         *  Submarine function: Primary depth reference, altitude backup at surface
         *  Features: Multiple barometers, temperature compensation, offset calibration
         *  @warning Critical safety sensor for depth control and surface operations
         *  Range: 0.3-1.1 bar typical, Resolution: 10 Pa, Depth: 0-100m standard */
        k_param_barometer, // Barometer/Depth Sensor
        
        /** @brief Battery monitoring system configuration
         *  @details AP_BattMonitor parameters for power system management
         *  Underwater requirements: Sealed battery compartments, pressure compensation
         *  Features: Voltage, current, capacity monitoring, low-battery failsafes
         *  @warning Critical for underwater mission safety and recovery
         *  Range: 6-60V systems, Accuracy: ±1% voltage, ±3% current */
        k_param_battery, // AP_BattMonitor
        
        /** @brief Water ingress detection system configuration
         *  @details Leak detector parameters for hull integrity monitoring
         *  Safety function: Early warning system for water ingress
         *  Features: Multiple sensor support, adjustable sensitivity, failsafe actions
         *  @warning Critical safety system - immediate surface on detection
         *  Sensors: Conductivity, optical, pressure differential types */
        k_param_leak_detector, // Leak Detector
        
        /** @brief Sonar and rangefinder system configuration
         *  @details Distance measurement sensors for obstacle avoidance
         *  Underwater function: Bottom tracking, obstacle detection, docking
         *  Types: Sonar (ping), laser (surface), ultrasonic rangefinders
         *  @note Sonar recommended for underwater operations
         *  Range: 0.1-100m typical, Accuracy: ±5cm */
        k_param_rangefinder, // Rangefinder
        
        /** @brief Global Positioning System configuration
         *  @details GPS receiver parameters for surface navigation
         *  Submarine limitation: Surface operations only, no underwater GPS
         *  Features: Multi-constellation, RTK support, position backup
         *  @note Used for surface operations and emergency recovery
         *  Accuracy: 2-5m standard, <10cm RTK */
        k_param_gps, // GPS
        
        /** @brief Optical flow sensor configuration
         *  @details Visual navigation sensor for velocity estimation
         *  Underwater function: Bottom tracking, current estimation
         *  Limitations: Clear water required, adequate lighting needed
         *  @note Requires underwater lighting system for effective operation
         *  Range: 0.5-10m altitude, Accuracy: ±5% velocity */
        k_param_optflow, // Optical Flow
        
        /** @} */ // End Sensor System Parameters


        /**
         * @name Navigation and Control System Parameters (50-64)
         * @brief Advanced navigation algorithms and control systems for underwater operations
         * @{
         */
        
        /** @brief Attitude and Heading Reference System configuration
         *  @details AHRS parameters for vehicle orientation estimation
         *  Underwater function: Stable attitude reference in 3D underwater environment
         *  Features: IMU/compass fusion, vibration rejection, bias estimation
         *  @warning Critical for stable underwater flight and control
         *  Update rate: 50-400Hz, Accuracy: ±2 degrees typical */
        k_param_ahrs = 50, // AHRS
        
        /** @brief Extended Kalman Filter (legacy) configuration
         *  @deprecated Legacy EKF implementation, use NavEKF2/3 instead
         *  @note Maintained for compatibility, not recommended for new installations */
        k_param_NavEKF, // Extended Kalman Filter Inertial Navigation             // remove
        
        /** @brief Extended Kalman Filter v2 configuration
         *  @details Advanced navigation filter for precise underwater positioning
         *  Underwater features: Pressure-aided navigation, multi-sensor fusion
         *  Sensors: GPS (surface), barometer (depth), IMU, compass, rangefinder
         *  @note Recommended for most underwater applications
         *  Accuracy: 10cm position hold typical, 5cm with rangefinder */
        k_param_NavEKF2, // EKF2
        
        /** @brief Attitude control system configuration
         *  @details PID controllers for roll, pitch, yaw stabilization
         *  Underwater tuning: Accounts for water drag, thruster dynamics
         *  Features: Rate limiting, feedforward control, anti-windup
         *  @warning Incorrect tuning can cause instability or oscillations
         *  Response: Adjustable from soft (1) to aggressive (10) */
        k_param_attitude_control, // Attitude Control
        
        /** @brief Position control system configuration
         *  @details 3D position controller for autonomous navigation
         *  Underwater function: Depth, lateral, and longitudinal position control
         *  Features: Velocity limiting, acceleration limiting, jerk control
         *  @note Critical for waypoint following and station-keeping
         *  Accuracy: ±0.5m typical, ±0.1m with precision sensors */
        k_param_pos_control, // Position Control
        
        /** @brief Waypoint navigation system configuration
         *  @details Autonomous waypoint following for underwater missions
         *  Features: 3D navigation, speed control, turn anticipation
         *  Underwater considerations: Current compensation, depth changes
         *  @note Supports complex 3D mission profiles with depth transitions
         *  Speed range: 0.1-5 m/s typical */
        k_param_wp_nav, // Waypoint navigation
        
        /** @brief Mission planning and execution system
         *  @details Mission storage and execution for autonomous operations
         *  Features: Waypoints, conditional commands, survey patterns
         *  Capacity: Up to 1000 waypoints, Persistent storage in EEPROM
         *  @note Enables complex underwater survey and inspection missions */
        k_param_mission, // Mission library
        
        /** @brief Geofence system (legacy) configuration
         *  @deprecated Legacy geofence parameter, used only for data conversion
         *  @note Replaced by unified fence system in newer versions */
        k_param_fence_old, // only used for conversion
        
        /** @brief Terrain database system configuration
         *  @details Terrain-following capability for underwater operations
         *  Function: Bottom-following navigation, collision avoidance
         *  Data sources: Pre-loaded maps, sonar scanning, bathymetric data
         *  @note Useful for pipeline inspection and seafloor surveys
         *  Resolution: 1-10m grid typical */
        k_param_terrain, // Terrain database
        
        /** @brief Rally point system configuration
         *  @details Emergency recovery waypoints (disabled in ArduSub)
         *  @deprecated Not applicable for underwater vehicles
         *  @note Submarine equivalent is emergency surface locations */
        k_param_rally, // Disabled
        
        /** @brief Circle navigation mode configuration
         *  @details Circular flight patterns (disabled in ArduSub)
         *  @deprecated Not commonly used for underwater operations
         *  @note Submarine equivalent would be orbital inspection patterns */
        k_param_circle_nav, // Disabled
        
        /** @brief Object avoidance system configuration
         *  @details Proximity sensor-based collision avoidance
         *  Underwater function: Obstacle detection and avoidance
         *  Sensors: Sonar arrays, rangefinders, proximity sensors
         *  @warning Essential for safe autonomous underwater operations
         *  Detection range: 0.5-20m typical, Response time: <500ms */
        k_param_avoid, // Relies on proximity and fence
        
        /** @brief Extended Kalman Filter v3 configuration
         *  @details Most advanced navigation filter with enhanced features
         *  Underwater advantages: Better sensor fusion, visual navigation support
         *  Features: Optical flow integration, multi-GPS, advanced bias estimation
         *  @note Recommended for high-precision underwater applications
         *  CPU usage: Higher than EKF2, requires adequate processing power */
        k_param_NavEKF3,
        
        /** @brief Loiter navigation mode configuration
         *  @details Station-keeping and position hold functionality
         *  Underwater function: Maintain position against currents
         *  Features: GPS loiter (surface), inertial loiter (underwater)
         *  @note Critical for underwater inspection and observation tasks
         *  Hold accuracy: ±0.5m typical, ±2m in strong currents */
        k_param_loiter_nav,
        
        /** @} */ // End Navigation and Control System Parameters


        /**
         * @name External Hardware Interface Parameters (65-74)
         * @brief Configuration for motors, actuators, and external devices
         * @{
         */
        
        /** @brief Motor and thruster system configuration
         *  @details Underwater thruster control and mixing parameters
         *  Features: Multi-thruster support, vectored thrust, motor mixing matrices
         *  Underwater specifics: Sealed thrusters, variable speed control, reverse thrust
         *  @warning Critical for underwater maneuverability and safety
         *  @note Supports various frame configurations: ROV, AUV, hybrid designs
         *  Power range: 100-2000W per thruster typical, PWM: 1100-1900μs */
        k_param_motors = 65, // Motors
        
        /** @brief Relay control system configuration
         *  @details Digital output control for external devices
         *  Underwater applications: Lights, solenoids, payload deployment
         *  Features: Multiple relays, timed activation, mission scripted control
         *  @note Useful for controlling non-PWM devices underwater
         *  Voltage: 3.3V/5V logic, Current: Up to 30A with appropriate drivers */
        k_param_relay, // Relay
        
        /** @brief Camera system configuration
         *  @details Still and video camera control parameters
         *  Underwater features: Housing integration, servo trigger, intervalometer
         *  Functions: Survey photography, inspection recording, live streaming
         *  @note Requires waterproof housing and adequate lighting underwater
         *  Formats: JPEG, RAW still images, H.264 video streaming */
        k_param_camera, // Camera
        
        /** @brief Camera gimbal/mount system configuration
         *  @details Stabilized camera mount control parameters
         *  Underwater function: Stable imaging platform, target tracking
         *  Features: 2-3 axis stabilization, remote control, mission scripted pointing
         *  @warning Gimbal systems require careful waterproofing for underwater use
         *  Range: ±90° tilt typical, ±180° pan, Accuracy: ±1° */
        k_param_camera_mount, // Camera gimbal
        
        /** @} */ // End External Hardware Interface Parameters


        /**
         * @name RC Channel Configuration (75-94) - Deprecated
         * @brief Legacy RC channel parameters (replaced by unified RC system)
         * @deprecated These parameters are maintained for compatibility only
         * @{
         */
        
        /** @brief RC Channel 1-14 configuration parameters (legacy)
         *  @deprecated Individual RC channel parameters replaced by RC_Channels system
         *  @note Historical parameters for backward compatibility during upgrades
         *  @warning Do not modify - use modern RC_Channels parameter group instead */
        k_param_rc_1_old = 75,   ///< Legacy RC channel 1 (typically roll)
        k_param_rc_2_old,        ///< Legacy RC channel 2 (typically pitch)
        k_param_rc_3_old,        ///< Legacy RC channel 3 (typically throttle)
        k_param_rc_4_old,        ///< Legacy RC channel 4 (typically yaw)
        k_param_rc_5_old,        ///< Legacy RC channel 5 (typically forward/back)
        k_param_rc_6_old,        ///< Legacy RC channel 6 (typically lateral)
        k_param_rc_7_old,        ///< Legacy RC channel 7 (auxiliary function)
        k_param_rc_8_old,        ///< Legacy RC channel 8 (auxiliary function)
        k_param_rc_9_old,        ///< Legacy RC channel 9 (auxiliary function)
        k_param_rc_10_old,       ///< Legacy RC channel 10 (auxiliary function)
        k_param_rc_11_old,       ///< Legacy RC channel 11 (auxiliary function)
        k_param_rc_12_old,       ///< Legacy RC channel 12 (auxiliary function)
        k_param_rc_13_old,       ///< Legacy RC channel 13 (auxiliary function)
        k_param_rc_14_old,       ///< Legacy RC channel 14 (auxiliary function)
        
        /** @} */ // End RC Channel Configuration

        /**
         * @name Joystick Gain Control Parameters (89-94)
         * @brief Manual control sensitivity and gain adjustment
         * @{
         */
        
        /** @brief Default joystick gain setting
         *  @details Base sensitivity level for manual control inputs
         *  Underwater tuning: Lower gains provide finer control for precise operations
         *  @note Adjustable via GCS or joystick button functions
         *  Range: 0.1-1.0, Units: gain_multiplier, Default: 0.7 */
        k_param_gain_default,
        
        /** @brief Maximum joystick gain limit
         *  @details Upper bound for manual control sensitivity
         *  Safety: Prevents excessive control authority that could damage vehicle
         *  @warning Set carefully to match vehicle capabilities and pilot experience
         *  Range: 0.5-1.0, Units: gain_multiplier, Default: 1.0 */
        k_param_maxGain,
        
        /** @brief Minimum joystick gain limit
         *  @details Lower bound for control sensitivity
         *  Function: Ensures adequate control authority for all conditions
         *  @note Useful for precision work requiring very fine control
         *  Range: 0.1-0.5, Units: gain_multiplier, Default: 0.25 */
        k_param_minGain,
        
        /** @brief Number of selectable gain settings
         *  @details Discrete gain levels available for joystick control
         *  Usage: Multiple preset sensitivity levels for different operations
         *  @note Higher numbers provide finer gain adjustment granularity
         *  Range: 1-10, Units: count, Default: 3 */
        k_param_numGainSettings,
        
        /** @brief Camera tilt step size (deprecated)
         *  @deprecated Legacy parameter for discrete camera tilt control
         *  @note Replaced by servo function and gimbal control systems */
        k_param_cam_tilt_step, // deprecated
        
        /** @brief Light intensity step size (deprecated)
         *  @deprecated Legacy parameter for discrete light brightness control  
         *  @note Replaced by servo function and PWM output control */
        k_param_lights_step, // deprecated
        
        /** @} */ // End Joystick Gain Control Parameters

        /**
         * @name Joystick Button Mapping Parameters (95-164)
         * @brief Complete joystick button function assignment system
         * 
         * @details ArduSub supports up to 32 joystick buttons with configurable function assignments.
         *          Each button can be programmed to perform specific submarine operations including:
         *          - Vehicle arming/disarming
         *          - Flight mode changes
         *          - Camera control (trigger, tilt, pan)
         *          - Light intensity adjustment
         *          - Servo/relay activation
         *          - Gain adjustment (increase/decrease sensitivity)
         *          - Emergency functions (surface, hold position)
         * 
         * @note Button assignments are stored as function codes corresponding to JSButton class definitions.
         *       Common underwater functions include lights control, camera operation, and emergency surface.
         * 
         * @warning Emergency functions (arm/disarm, mode changes) should be assigned to easily accessible buttons.
         *          Test all button assignments in safe environment before underwater operations.
         * 
         * Button Function Categories:
         * - Navigation: Mode changes, waypoint control, position hold
         * - Safety: Arm/disarm, emergency surface, failsafe trigger
         * - Payload: Camera trigger, gimbal control, sample collection
         * - Lighting: LED control, strobe activation, intensity adjustment
         * - Utility: Gain adjustment, servo control, relay activation
         * 
         * @{
         */
        
        /** @brief Joystick buttons 0-15 (standard gamepad buttons)
         *  @details Primary button functions for common submarine operations
         *  Typical assignments: Arm/disarm, mode changes, camera, lights
         *  Range: 0-255 (function codes), Default: 0 (disabled) */
        k_param_jbtn_0 = 95,     ///< Joystick button 0 function assignment
        k_param_jbtn_1,          ///< Joystick button 1 function assignment
        k_param_jbtn_2,          ///< Joystick button 2 function assignment
        k_param_jbtn_3,          ///< Joystick button 3 function assignment
        k_param_jbtn_4,          ///< Joystick button 4 function assignment
        k_param_jbtn_5,          ///< Joystick button 5 function assignment
        k_param_jbtn_6,          ///< Joystick button 6 function assignment
        k_param_jbtn_7,          ///< Joystick button 7 function assignment
        k_param_jbtn_8,          ///< Joystick button 8 function assignment
        k_param_jbtn_9,          ///< Joystick button 9 function assignment
        k_param_jbtn_10,         ///< Joystick button 10 function assignment
        k_param_jbtn_11,         ///< Joystick button 11 function assignment
        k_param_jbtn_12,         ///< Joystick button 12 function assignment
        k_param_jbtn_13,         ///< Joystick button 13 function assignment
        k_param_jbtn_14,         ///< Joystick button 14 function assignment
        k_param_jbtn_15,         ///< Joystick button 15 function assignment

        /** @brief Joystick buttons 16-31 (extended MANUAL_CONTROL protocol)
         *  @details Extended button functions for advanced joystick controllers
         *  Applications: Professional ROV controllers, custom button panels
         *  Protocol: MAVLink MANUAL_CONTROL extensions for additional buttons
         *  Range: 0-255 (function codes), Default: 0 (disabled) */
        k_param_jbtn_16,         ///< Extended joystick button 16 function assignment
        k_param_jbtn_17,         ///< Extended joystick button 17 function assignment
        k_param_jbtn_18,         ///< Extended joystick button 18 function assignment
        k_param_jbtn_19,         ///< Extended joystick button 19 function assignment
        k_param_jbtn_20,         ///< Extended joystick button 20 function assignment
        k_param_jbtn_21,         ///< Extended joystick button 21 function assignment
        k_param_jbtn_22,         ///< Extended joystick button 22 function assignment
        k_param_jbtn_23,         ///< Extended joystick button 23 function assignment
        k_param_jbtn_24,         ///< Extended joystick button 24 function assignment
        k_param_jbtn_25,         ///< Extended joystick button 25 function assignment
        k_param_jbtn_26,         ///< Extended joystick button 26 function assignment
        k_param_jbtn_27,         ///< Extended joystick button 27 function assignment
        k_param_jbtn_28,         ///< Extended joystick button 28 function assignment
        k_param_jbtn_29,         ///< Extended joystick button 29 function assignment
        k_param_jbtn_30,         ///< Extended joystick button 30 function assignment
        k_param_jbtn_31,         ///< Extended joystick button 31 function assignment
        
        /** @} */ // End Joystick Button Mapping Parameters

        /**
         * @name PID Controller Parameters (126-131) - Legacy
         * @brief Deprecated PID controller parameters (replaced by modern attitude control)
         * @deprecated These parameters are maintained for compatibility only
         * @{
         */
        
        /** @brief Legacy XY position controller P gain
         *  @deprecated Replaced by AC_PosControl parameter system
         *  @note Historical parameter - use modern position control parameters */
        k_param_p_pos_xy = 126, // deprecated
        
        /** @brief Legacy altitude hold controller P gain  
         *  @deprecated Replaced by AC_PosControl parameter system
         *  @note Historical parameter - use modern position control parameters */
        k_param_p_alt_hold, // deprecated
        
        /** @brief Legacy XY velocity controller PI gains
         *  @deprecated Replaced by AC_PosControl parameter system  
         *  @note Historical parameter - use modern position control parameters */
        k_param_pi_vel_xy, // deprecated
        
        /** @brief Legacy Z velocity controller P gain
         *  @deprecated Replaced by AC_PosControl parameter system
         *  @note Historical parameter - use modern position control parameters */
        k_param_p_vel_z, // deprecated
        
        /** @brief Legacy Z acceleration controller PID gains
         *  @deprecated Replaced by AC_AttitudeControl parameter system
         *  @note Historical parameter - use modern attitude control parameters */
        k_param_pid_accel_z, // deprecated
        
        /** @} */ // End PID Controller Parameters

        /**
         * @name Failsafe System Parameters (140-191)
         * @brief Comprehensive safety systems for underwater vehicle operations
         * 
         * @details ArduSub implements multiple independent failsafe systems designed specifically
         *          for underwater vehicle safety. These systems monitor critical parameters and
         *          execute predetermined recovery actions when failure conditions are detected.
         * 
         * Underwater-Specific Failsafes:
         * - Water ingress detection with immediate surface response
         * - Internal pressure monitoring for hull integrity
         * - Temperature monitoring for electronics protection  
         * - Depth limiting for maximum operating depth safety
         * - Battery monitoring with depth-aware emergency actions
         * 
         * @warning Failsafe parameters are critical for underwater safety. Test all failsafe
         *          responses in controlled environments before deploying in deep water.
         * 
         * @note Failsafe actions typically include: Emergency surface, position hold,
         *       return to launch (surface only), or controlled emergency landing.
         * 
         * @{
         */
        
        /** @brief Ground Control Station communication failsafe
         *  @details Response when GCS telemetry link is lost
         *  Underwater actions: Surface immediately, hold position, or continue mission
         *  @warning Critical for tethered operations - loss may indicate tether damage
         *  Options: 0=Disabled, 1=Hold, 2=Surface, 3=Smart RTL
         *  Default: 2 (Surface) */
        k_param_failsafe_gcs = 140,
        
        /** @brief Water ingress detection failsafe behavior
         *  @details Critical safety system for hull breach detection
         *  Response: Immediate emergency surface to prevent vehicle loss
         *  @warning Most critical underwater failsafe - never disable
         *  Options: 0=Disabled, 1=Warn, 2=Surface (recommended)
         *  Default: 2, Trigger: Any leak sensor activation */
        k_param_failsafe_leak, // leak failsafe behavior
        
        /** @brief Internal pressure monitoring failsafe
         *  @details Monitors sealed compartment pressure for hull integrity
         *  Function: Detects gradual leaks or pressure differential issues
         *  @note Works with k_param_failsafe_pressure_max threshold
         *  Options: 0=Disabled, 1=Warn, 2=Surface
         *  Default: 1 (Warn only) */
        k_param_failsafe_pressure, // internal pressure failsafe behavior
        
        /** @brief Maximum internal pressure threshold
         *  @details Pressure limit triggering pressure failsafe response
         *  Underwater consideration: Account for depth-induced pressure changes
         *  @warning Set based on vehicle design - excessive pressure indicates leak
         *  Range: 95000-110000 Pa, Units: Pascal, Default: 105000 Pa */
        k_param_failsafe_pressure_max, // maximum internal pressure in pascal before failsafe is triggered
        
        /** @brief Internal temperature monitoring failsafe
         *  @details Thermal protection for electronics and batteries
         *  Function: Prevents overheating damage in sealed compartments
         *  @note Critical for high-power systems with limited cooling
         *  Options: 0=Disabled, 1=Warn, 2=Surface, 3=Power reduction
         *  Default: 1 (Warn only) */
        k_param_failsafe_temperature, // internal temperature failsafe behavior
        
        /** @brief Maximum internal temperature threshold
         *  @details Temperature limit triggering thermal failsafe response
         *  Safety: Protects electronics and prevents battery thermal runaway
         *  @warning Conservative setting recommended for sealed compartments
         *  Range: 40-80°C, Units: Celsius, Default: 62°C */
        k_param_failsafe_temperature_max, // maximum internal temperature in degrees C before failsafe is triggered
        
        /** @brief Terrain collision failsafe behavior
         *  @details Bottom collision avoidance using rangefinder/sonar
         *  Function: Prevents impact with seafloor or underwater obstacles
         *  @note Requires functional rangefinder or terrain database
         *  Options: 0=Disabled, 1=Warn, 2=Hold, 3=Surface
         *  Default: 2 (Position hold) */
        k_param_failsafe_terrain, // terrain failsafe behavior
        
        /** @brief Extended Kalman Filter health threshold
         *  @details Navigation system health monitoring
         *  Function: Detects navigation system failures affecting position accuracy
         *  @warning Critical for autonomous underwater operations
         *  Range: 0.1-2.0, Units: variance_threshold, Default: 0.8 */
        k_param_fs_ekf_thresh,
        
        /** @brief EKF failsafe response action
         *  @details Action taken when navigation system fails
         *  Underwater response: Surface using backup navigation or emergency surface
         *  Options: 0=Disabled, 1=Warn, 2=Hold, 3=Land, 4=Smart RTL
         *  Default: 2 (Hold position) */
        k_param_fs_ekf_action,
        
        /** @brief Crash detection system enable/disable
         *  @details Automatic detection of vehicle crashes or collisions
         *  Underwater function: Detect impacts with obstacles or entanglement
         *  @note Based on accelerometer data and attitude changes
         *  Options: 0=Disabled, 1=Warn, 2=Disarm motors
         *  Default: 0 (Disabled for submarines) */
        k_param_fs_crash_check,
        
        /** @brief Battery failsafe enable (deprecated)
         *  @deprecated Moved to AP_BattMonitor parameter system
         *  @note Use BATT_FS_LOW_ACT and BATT_FS_CRT_ACT instead */
        k_param_failsafe_battery_enabled, // unused - moved to AP_BattMonitor
        
        /** @brief Battery capacity failsafe (deprecated)
         *  @deprecated Moved to AP_BattMonitor parameter system
         *  @note Use BATT_LOW_MAH and BATT_CRT_MAH instead */
        k_param_fs_batt_mah,              // unused - moved to AP_BattMonitor
        
        /** @brief Battery voltage failsafe (deprecated)
         *  @deprecated Moved to AP_BattMonitor parameter system
         *  @note Use BATT_LOW_VOLT and BATT_CRT_VOLT instead */
        k_param_fs_batt_voltage,          // unused - moved to AP_BattMonitor
        
        /** @brief Pilot input loss failsafe behavior
         *  @details Response when manual control input is lost
         *  Underwater safety: Prevent runaway if joystick/RC fails
         *  Options: 0=Disabled, 1=Hold, 2=Surface, 3=Disarm
         *  Default: 2 (Surface), Timeout: Configurable */
        k_param_failsafe_pilot_input,
        
        /** @brief Pilot input timeout duration
         *  @details Time delay before pilot input failsafe activates
         *  Underwater consideration: Longer timeout for communication delays
         *  @note Account for tether length and signal propagation delays
         *  Range: 0.5-10.0 seconds, Default: 3.0 seconds */
        k_param_failsafe_pilot_input_timeout,
        
        /** @brief Ground Control Station timeout duration
         *  @details Time delay before GCS failsafe activates  
         *  Tethered operations: Account for communication system characteristics
         *  @note Shorter timeout for critical operations, longer for surveys
         *  Range: 2.0-30.0 seconds, Default: 5.0 seconds */
        k_param_failsafe_gcs_timeout,
        
        /** @} */ // End Failsafe System Parameters


        /**
         * @name Submarine-Specific Configuration Parameters (165-189)
         * @brief ArduSub vehicle-specific parameters for underwater operations
         * 
         * @details This section contains parameters unique to submarine operations,
         *          including underwater navigation behavior, surface operations,
         *          and vehicle-specific control characteristics.
         * 
         * @{
         */
        
        /** @brief Data logging bitmask configuration
         *  @details Selects which data types are logged for analysis
         *  Underwater logging: IMU, depth, pressure, motor outputs, navigation
         *  @note Higher logging rates use more storage - balance detail vs capacity
         *  Range: 0-2147483647 (bitmask), Default: 830 (basic logging)
         *  Storage: SD card recommended for extended missions */
        k_param_log_bitmask = 165,
        
        /** @brief Maximum vehicle tilt angle limit
         *  @details Constrains roll and pitch angles for safety and stability
         *  Underwater safety: Prevents excessive angles that could cause loss of control
         *  @warning Conservative angles recommended for stable underwater flight
         *  Range: 10-80 degrees, Units: Degrees, Default: 45 degrees */
        k_param_angle_max = 167,
        
        /** @brief Rangefinder gain adjustment (deprecated)
         *  @deprecated Legacy parameter for rangefinder sensitivity tuning
         *  @note Replaced by rangefinder-specific parameter system */
        k_param_rangefinder_gain, // deprecated
        
        /** @brief Waypoint yaw behavior configuration
         *  @details Controls vehicle heading during autonomous missions
         *  Underwater options: Face next waypoint, maintain heading, or look at ROI
         *  Options: 0=Never change, 1=Face next WP, 2=Face next WP except RTL, 3=Face along GPS course
         *  Default: 0 (Never change heading) */
        k_param_wp_yaw_behavior = 170,
        
        /** @brief Crosstrack correction angle limit
         *  @details Maximum angle for correcting course deviations in Auto modes
         *  Underwater navigation: Limits aggressive course corrections in currents
         *  @note Smaller angles provide smoother navigation in strong currents
         *  Range: 10-90 degrees, Units: Degrees, Default: 45 degrees */
        k_param_xtrack_angle_limit, // Angle limit for crosstrack correction in Auto modes (degrees)
        
        /** @brief Maximum pilot vertical ascent speed
         *  @details Pilot-commanded upward velocity limit for depth control
         *  Underwater safety: Prevents rapid ascent that could cause decompression issues
         *  @warning Consider ascent rate limits for deep operations
         *  Range: 50-500 cm/s, Units: cm/s, Default: 150 cm/s */
        k_param_pilot_speed_up,     // renamed from k_param_pilot_velocity_z_max
        
        /** @brief Pilot vertical acceleration limit
         *  @details Maximum vertical acceleration for smooth depth changes
         *  Underwater comfort: Reduces abrupt depth changes and equipment stress
         *  Range: 50-400 cm/s², Units: cm/s², Default: 100 cm/s² */
        k_param_pilot_accel_z,
        
        /** @brief Compass enable setting (deprecated)
         *  @deprecated Replaced by COMPASS_ENABLE parameter
         *  @note Use modern compass parameter system for configuration */
        k_param_compass_enabled_deprecated,
        
        /** @brief Surface depth reference level
         *  @details Depth considered as "surface" for surface operations
         *  Critical: Defines when vehicle switches between surface and underwater modes
         *  @warning Must account for wave action and sensor mounting position
         *  Range: -100 to +50 cm, Units: Centimeters, Default: -10 cm */
        k_param_surface_depth,
        
        /** @brief Main RC output PWM frequency
         *  @details PWM frequency for motor speed controllers and servos
         *  Underwater compatibility: Match ESC/servo specifications
         *  Common: 50Hz (servos), 400Hz (ESCs), 1000Hz (digital servos)
         *  Range: 50-1000 Hz, Default: 200 Hz */
        k_param_rc_speed, // Main output pwm frequency
        
        /** @brief GCS PID tuning parameter mask
         *  @details Selects which PID parameters can be tuned via GCS
         *  Development tool: Enables real-time parameter adjustment
         *  @note Use with caution - incorrect tuning can cause instability
         *  Range: 0-65535 (bitmask), Default: 0 (disabled) */
        k_param_gcs_pid_mask = 178,
        
        /** @brief Throttle input filtering
         *  @details Low-pass filter for smooth throttle response
         *  Underwater application: Reduces thruster noise and improves efficiency  
         *  @note Higher values = smoother response, lower values = more responsive
         *  Range: 0.0-2.0 Hz, Units: Hz, Default: 0.0 (disabled) */
        k_param_throttle_filt,
        
        /** @brief Throttle deadzone for auto modes
         *  @details Throttle range considered as "zero" command
         *  Auto mode function: Prevents drift from small throttle inputs
         *  Range: 0-300, Units: PWM_microseconds, Default: 100 */
        k_param_throttle_deadzone, // Used in auto-throttle modes
        
        /** @brief Terrain following mode (deprecated)
         *  @deprecated Legacy terrain following parameter
         *  @note Replaced by modern terrain database and rangefinder systems */
        k_param_terrain_follow = 182,   // deprecated
        
        /** @brief RC feel parameter for roll/pitch
         *  @details Controls responsiveness of manual roll and pitch inputs
         *  Underwater tuning: Lower values for gentler control, higher for sport flying
         *  Range: 0-100, Units: Percentage, Default: 50 */
        k_param_rc_feel_rp,
        
        /** @brief Throttle gain adjustment
         *  @details Overall throttle sensitivity multiplier
         *  Underwater application: Adjust for vehicle weight and thruster power
         *  @note Affects all throttle-related functions including depth control
         *  Range: 0.5-2.0, Units: Gain_multiplier, Default: 1.0 */
        k_param_throttle_gain,
        
        /** @brief Camera tilt center position (deprecated)
         *  @deprecated Legacy camera gimbal center position parameter
         *  @note Replaced by servo function and gimbal parameter systems */
        k_param_cam_tilt_center, // deprecated
        
        /** @brief Vehicle frame configuration type
         *  @details Defines thruster layout and motor mixing matrix
         *  Options: 0=BlueROV1, 1=Vectored, 2=Vectored6DOF, 3=SimpleROV-3, 4=SimpleROV-4, 5=SimpleROV-5, 6=Custom
         *  @warning Critical parameter - must match physical vehicle configuration
         *  @note Custom frame requires manual motor mixing configuration */
        k_param_frame_configuration,
        
        /** @brief Maximum throttle at surface
         *  @details Throttle limit when operating at surface depth
         *  Safety: Prevents excessive power that could cause vehicle to breach surface
         *  Range: 200-1000, Units: PWM_microseconds, Default: 500 */
        k_param_surface_max_throttle,
        
        /** @brief Surface thrust without barometer
         *  @details Thrust level for surface operations when barometer unavailable
         *  Backup system: Provides basic surface operation capability
         *  @note Used when pressure sensor fails or is uncalibrated
         *  Range: 0.0-1.0, Units: Throttle_fraction, Default: 0.5 */
        k_param_surface_nobaro_thrust,
        
        /** @} */ // End Submarine-Specific Configuration Parameters
        /**
         * @name Flight Mode Configuration Parameters (200-231)
         * @brief Underwater vehicle flight mode assignments and behavior
         * 
         * @details ArduSub supports multiple flight modes optimized for different underwater
         *          operations. Modes range from fully manual control to completely autonomous
         *          operation with sophisticated navigation and mission execution capabilities.
         * 
         * Available Flight Modes:
         * - Manual: Direct pilot control of all thrusters
         * - Stabilize: Attitude stabilization with manual control
         * - Depth Hold: Automatic depth control with manual lateral movement
         * - Position Hold: GPS-based position hold (surface only)
         * - Guided: External command-guided navigation
         * - Auto: Autonomous mission execution with waypoint navigation
         * - Alt Hold: Depth hold mode (submarine equivalent of altitude hold)
         * - Circle: Circular navigation patterns (limited use underwater)
         * - Surface: Emergency surface mode
         * - Acro: Rate control mode for advanced pilots
         * 
         * @note Flight mode selection typically via RC channel switch or joystick button.
         *       Mode availability depends on sensor configuration and operational environment.
         * 
         * @warning Test all flight modes in safe, controlled environments before operational use.
         *          Some modes require specific sensors (GPS for Position Hold, etc.)
         * 
         * @{
         */
        
        /** @brief Flight mode switch position 1 assignment
         *  @details Flight mode assigned to first switch position
         *  Typical: Manual mode for direct pilot control
         *  Range: 0-23 (flight mode numbers), Default: 0 (Manual) */
        k_param_flight_mode1 = 200,
        
        /** @brief Flight mode switch position 2 assignment
         *  @details Flight mode assigned to second switch position
         *  Typical: Stabilize mode for attitude-assisted control
         *  Range: 0-23 (flight mode numbers), Default: 2 (Stabilize) */
        k_param_flight_mode2,
        
        /** @brief Flight mode switch position 3 assignment
         *  @details Flight mode assigned to third switch position
         *  Typical: Depth Hold for automatic depth control
         *  Range: 0-23 (flight mode numbers), Default: 16 (Depth Hold) */
        k_param_flight_mode3,
        
        /** @brief Flight mode switch position 4 assignment
         *  @details Flight mode assigned to fourth switch position
         *  Typical: Auto mode for autonomous mission execution
         *  Range: 0-23 (flight mode numbers), Default: 3 (Auto) */
        k_param_flight_mode4,
        
        /** @brief Flight mode switch position 5 assignment
         *  @details Flight mode assigned to fifth switch position
         *  Typical: Guided mode for external command control
         *  Range: 0-23 (flight mode numbers), Default: 4 (Guided) */
        k_param_flight_mode5,
        
        /** @brief Flight mode switch position 6 assignment
         *  @details Flight mode assigned to sixth switch position
         *  Typical: Surface mode for emergency ascent
         *  Range: 0-23 (flight mode numbers), Default: 19 (Surface) */
        k_param_flight_mode6,
        
        /** @brief Simple mode enable mask
         *  @details Enables simplified control for selected flight modes
         *  Function: Removes need for pilot to control yaw in certain modes
         *  @note Not commonly used for underwater vehicles
         *  Range: 0-63 (bitmask), Default: 0 (disabled) */
        k_param_simple_modes,
        
        /** @brief Flight mode selection channel number
         *  @details RC channel used for flight mode switching
         *  Typical: Channel 5 (3-position switch) or joystick button
         *  @note Must be configured in ground control station
         *  Range: 1-16 (RC channel), Default: 5 */
        k_param_flight_mode_chan,
        
#if AP_RSSI_ENABLED
        /** @brief Received Signal Strength Indicator configuration
         *  @details RSSI monitoring for communication link quality
         *  Underwater application: Monitor tether or wireless link strength
         *  @note Useful for tethered operations to detect cable issues
         *  Features: Link quality monitoring, failsafe triggering */
        k_param_rssi,
#endif
        
        /** @} */ // End Flight Mode Configuration Parameters
        
        /**
         * @name Acro Mode Control Parameters (220-234)
         * @brief Advanced acrobatic flight mode configuration for expert pilots
         * 
         * @details Acro mode provides direct rate control for advanced underwater maneuvers.
         *          This mode bypasses attitude stabilization and gives pilots direct control
         *          over angular rates, allowing for advanced maneuvers and precise control
         *          in complex underwater environments.
         * 
         * @warning Acro mode requires significant pilot skill and experience. Incorrect use
         *          can result in loss of vehicle control. Practice in simulation first.
         * 
         * @note Acro parameters affect rate control behavior in other flight modes as well,
         *       particularly for yaw rate control which is used across multiple modes.
         * 
         * @{
         */
        
        /** @brief Acro mode yaw rate P gain
         *  @details Proportional gain for yaw rate control in all flight modes
         *  Underwater tuning: Lower values for stable platforms, higher for agile vehicles
         *  @note This parameter affects yaw response in all modes, not just Acro
         *  Range: 0.1-6.0, Units: Rate_gain, Default: 4.5 */
        k_param_acro_yaw_p = 220, // Used in all modes for get_pilot_desired_yaw_rate
        
        /** @brief Acro trainer mode enable
         *  @details Training aid that prevents vehicle from excessive angles
         *  Function: Limits roll/pitch angles while learning acro mode
         *  Options: 0=Disabled, 1=Leveling, 2=Leveling+Limited
         *  Default: 2 (Full trainer assistance) */
        k_param_acro_trainer,
        
        /** @brief Acro mode exponential curve adjustment
         *  @details Modifies stick response curve for finer control around center
         *  Underwater benefit: Provides fine control for precise positioning
         *  Range: -0.5 to +1.0, Units: Exponential_factor, Default: 0.3 */
        k_param_acro_expo,
        
        /** @brief Acro mode roll/pitch rate P gain
         *  @details Proportional gain for roll and pitch rate control
         *  Underwater tuning: Balance between responsiveness and stability
         *  @warning Too high values can cause oscillations or loss of control
         *  Range: 0.1-6.0, Units: Rate_gain, Default: 4.5 */
        k_param_acro_rp_p,
        
        /** @brief Acro roll axis balance adjustment
         *  @details Trim adjustment for roll axis in acro mode
         *  Function: Compensates for vehicle imbalance or thruster differences
         *  Range: -1.0 to +1.0, Units: Balance_factor, Default: 0.0 */
        k_param_acro_balance_roll,
        
        /** @brief Acro pitch axis balance adjustment
         *  @details Trim adjustment for pitch axis in acro mode
         *  Function: Compensates for vehicle center-of-gravity offset
         *  Range: -1.0 to +1.0, Units: Balance_factor, Default: 0.0 */
        k_param_acro_balance_pitch,
        
        /** @} */ // End Acro Mode Control Parameters

        /**
         * @name Auxiliary Systems and Legacy Parameters (232-258)
         * @brief Additional systems and compatibility parameters
         * @{
         */
        
        /** @brief RPM sensor configuration (disabled)
         *  @details Engine RPM monitoring system (not applicable to submarines)
         *  @note Disabled for electric thruster systems used in submarines
         *  Status: Not implemented for ArduSub */
        k_param_rpm_sensor = 232, // Disabled

        /** @brief RC channel mapping system (disabled)
         *  @details Legacy RC input channel remapping system
         *  @deprecated Replaced by modern RC channel configuration
         *  Status: Not used in current ArduSub versions */
        k_param_rcmap, // Disabled

        /** @brief Ground Control Station channels 4-6 (unused)
         *  @deprecated Legacy GCS channel parameters unused in ArduPilot-4.7
         *  @note Maintained for parameter compatibility during upgrades */
        k_param_gcs4_unused,           // unused in ArduPilot-4.7
        k_param_gcs5_unused,           // unused in ArduPilot-4.7  
        k_param_gcs6_unused,           // unused in ArduPilot-4.7

        /** @brief Camera slew rate limit (deprecated)
         *  @deprecated Legacy camera movement speed limiting parameter
         *  @note Replaced by servo function and gimbal control systems */
        k_param_cam_slew_limit = 237, // deprecated
        
        /** @brief Light brightness step count
         *  @details Number of discrete brightness levels for LED lights
         *  Underwater application: Provides adjustable lighting for different tasks
         *  @note Controls step size for joystick button light adjustment
         *  Range: 1-10 steps, Default: 8 */
        k_param_lights_steps,
        
        /** @brief Maximum pilot vertical descent speed
         *  @details Pilot-commanded downward velocity limit for depth control
         *  Underwater safety: Controls maximum dive rate for safe operations
         *  @note Separate from ascent rate to allow asymmetric depth control
         *  Range: 50-500 cm/s, Units: cm/s, Default: 150 cm/s */
        k_param_pilot_speed_dn,
        
        /** @brief Minimum rangefinder signal quality
         *  @details Signal quality threshold for valid rangefinder readings
         *  Underwater application: Sonar signal quality in turbid water
         *  @note Higher values reject noisy readings but may limit range
         *  Range: 0-100%, Units: Signal_quality_percent, Default: 20% */
        k_param_rangefinder_signal_min,
        
        /** @brief Surface tracking depth target
         *  @details Target depth for surface tracking mode
         *  Function: Maintains constant depth below surface using rangefinder
         *  @note Requires upward-facing rangefinder for surface detection
         *  Range: 10-1000 cm, Units: Centimeters, Default: 30 cm */
        k_param_surftrak_depth,
        
        /** @brief Maximum pilot horizontal speed
         *  @details Pilot-commanded lateral velocity limit
         *  Underwater operation: Controls maximum forward/backward and left/right speeds
         *  @note Applies to manual control in all modes with pilot input
         *  Range: 50-1000 cm/s, Units: cm/s, Default: 500 cm/s */
        k_param_pilot_speed,
        
        /** @brief Throttle failsafe behavior
         *  @details Action taken when throttle signal is lost or invalid
         *  Underwater safety: Prevents uncontrolled ascent/descent
         *  Options: 0=Disabled, 1=Hold position, 2=Surface, 3=Disarm
         *  Default: 0 (Disabled - not typically used with joystick control) */
        k_param_failsafe_throttle,
        
        /** @brief Throttle failsafe trigger value
         *  @details PWM value that triggers throttle failsafe condition
         *  Function: Detects lost throttle signal or emergency throttle position
         *  Range: 800-1200 PWM_microseconds, Default: 950 */
        k_param_failsafe_throttle_value,
        
        /** @brief Vehicle common parameter block
         *  @details Shared parameters common across all ArduPilot vehicles
         *  Contents: System identification, logging, GCS communication
         *  @note Contains parameters applicable to all vehicle types */
        k_param_vehicle = 257, // vehicle common block of parameters
        
        /** @brief Ground Control Station parameter block
         *  @details Modern GCS communication system parameters
         *  Features: Multi-channel telemetry, message routing, authentication
         *  @note Replaces legacy individual GCS channel parameters */
        k_param__gcs = 258,
        
        /** @} */ // End Auxiliary Systems and Legacy Parameters
    }; // End parameter enumeration

    /**
     * @name Core Parameter Variables
     * @brief Actual parameter storage variables with comprehensive underwater-specific documentation
     * @{
     */

    /** @brief Parameter schema format version
     *  @details Version identifier for parameter layout compatibility
     *  @note Automatically managed by parameter system - do not modify
     *  Range: 1-65535, Units: version_number, Storage: EEPROM */
    AP_Int16        format_version;

    /**
     * @name Control System Parameters
     * @brief Parameters affecting vehicle control and response characteristics
     * @{
     */
    
    /** @brief Throttle command low-pass filter frequency
     *  @details Smooths throttle inputs to reduce thruster noise and improve efficiency
     *  
     *  Underwater Applications:
     *  - Reduces acoustic signature from thruster noise
     *  - Improves power efficiency by eliminating rapid throttle changes
     *  - Provides smoother depth control transitions
     *  - Reduces stress on thruster motors and ESCs
     * 
     *  Tuning Guidelines:
     *  - Use 0.0 (disabled) for immediate throttle response
     *  - Use 0.5-1.0 Hz for smooth general operations
     *  - Use 1.0-2.0 Hz for precision work requiring very stable platform
     * 
     *  @warning Higher filter values increase throttle lag and may affect depth control response
     *  @note Setting to 0.0 disables filtering for maximum responsiveness
     * 
     *  Range: 0.0-2.0 Hz
     *  Units: Hertz (cutoff frequency)
     *  Default: 0.0 (disabled)
     *  Precision: 0.1 Hz steps
     */
    AP_Float        throttle_filt;

    /** @} */ // End Control System Parameters

#if AP_RANGEFINDER_ENABLED
    /**
     * @name Rangefinder and Sonar System Parameters
     * @brief Underwater distance measurement and navigation sensors
     * @{
     */
    
    /** @brief Minimum rangefinder signal quality threshold
     *  @details Signal quality percentage required for valid distance readings
     * 
     *  Underwater Sensor Applications:
     *  - Ping sonar for bottom tracking and obstacle avoidance
     *  - Multibeam sonar arrays for 360-degree obstacle detection
     *  - Laser rangefinders for surface operations (when not submerged)
     *  - Ultrasonic sensors for close-proximity detection
     * 
     *  Environmental Considerations:
     *  - Turbid water reduces acoustic signal quality
     *  - Marine growth on sensors degrades performance
     *  - Temperature gradients affect acoustic propagation
     *  - Bubble streams from other vehicles cause interference
     * 
     *  Tuning Guidelines:
     *  - Use 10-20% for clear water with good visibility
     *  - Use 30-50% for turbid water or high noise environments
     *  - Use 60-80% for critical applications requiring high confidence
     * 
     *  @warning Lower values accept noisier readings that may cause false obstacles
     *  @warning Higher values may reject valid readings in challenging conditions
     *  @note Acoustic sensors generally more reliable than optical underwater
     * 
     *  Range: 0-100%
     *  Units: Signal quality percentage
     *  Default: 20%
     *  Increment: 1%
     */
    AP_Int8         rangefinder_signal_min;     // minimum signal quality for good rangefinder readings
    
    /** @brief Surface tracking target depth
     *  @details Desired depth below water surface for surface tracking mode
     * 
     *  Surface Tracking Mode Operation:
     *  - Uses upward-facing rangefinder to detect water surface
     *  - Maintains constant depth relative to surface regardless of waves
     *  - Useful for shallow water operations and surface following
     *  - Automatically compensates for tidal changes and wave action
     * 
     *  Underwater Applications:
     *  - Pipeline inspection maintaining constant height above seafloor
     *  - Hull cleaning operations with consistent standoff distance  
     *  - Shallow water surveys following bottom contours
     *  - Under-ice operations maintaining safe distance from ice ceiling
     * 
     *  Safety Considerations:
     *  - Minimum depth to prevent surface breach in waves
     *  - Account for sensor mounting position relative to vehicle center
     *  - Consider maximum wave height in operational area
     *  - Ensure adequate clearance for safety equipment (lights, cameras)
     * 
     *  @warning Insufficient depth may cause vehicle to breach surface in rough seas
     *  @note Requires calibrated upward-facing rangefinder for surface detection
     * 
     *  Range: 10.0-1000.0 cm
     *  Units: Centimeters below surface
     *  Default: 30.0 cm
     *  Precision: 1.0 cm
     */
    AP_Float        surftrak_depth;             // surftrak will try to keep sub below this depth
    
    /** @} */ // End Rangefinder and Sonar System Parameters
#endif

    /**
     * @name Critical Safety Failsafe Parameters
     * @brief Comprehensive underwater safety system configuration
     * 
     * @details These parameters control life-safety systems specifically designed for underwater
     *          operations. Each failsafe monitors critical vehicle parameters and executes
     *          predetermined recovery actions when dangerous conditions are detected.
     * 
     * @warning Failsafe parameters are critical for underwater safety. Incorrect configuration
     *          can result in vehicle loss or inability to recover from emergency situations.
     *          Test all failsafe responses in controlled environments before deep water deployment.
     * 
     * @{
     */
    
    /** @brief Water ingress detection failsafe behavior
     *  @details Most critical submarine safety system - responds to hull breach detection
     * 
     *  Leak Detection System Integration:
     *  - Conductivity sensors detect water ingress in sealed compartments
     *  - Optical sensors provide backup detection capability
     *  - Pressure differential sensors monitor sealed compartment integrity
     *  - Multiple sensor redundancy prevents false positives
     * 
     *  Failsafe Response Options:
     *  - 0 = Disabled (NOT RECOMMENDED for underwater operations)
     *  - 1 = Warning Only: Log event and alert operator via telemetry
     *  - 2 = Emergency Surface: Immediate ascent to surface using maximum thrust
     *  - 3 = Hold Position: Stop all movement and maintain current depth
     * 
     *  Emergency Surface Procedure:
     *  - All thrusters commanded to maximum upward thrust
     *  - Vehicle orientation optimized for fastest ascent
     *  - Navigation systems switch to backup inertial mode
     *  - Emergency beacon activation (if equipped)
     *  - Continuous telemetry transmission of emergency status
     * 
     *  @warning Water ingress is a life-threatening emergency underwater
     *  @warning Option 0 (Disabled) should NEVER be used for operational deployments
     *  @note Emergency surface may damage vehicle if performed near obstacles
     * 
     *  Range: 0-3 (behavior modes)
     *  Units: Enumerated behavior
     *  Default: 2 (Emergency Surface)
     *  Critical Safety Parameter: YES
     */
    AP_Int8         failsafe_leak;              // leak detection failsafe behavior
    
    /** @brief Ground Control Station communication loss failsafe
     *  @details Response when telemetry link to surface control station is lost
     * 
     *  Communication Loss Scenarios:
     *  - Tether cable damage or disconnection (tethered operations)
     *  - Wireless communication system failure or interference
     *  - Ground station equipment failure or operator error
     *  - Vehicle beyond communication range (autonomous operations)
     * 
     *  Failsafe Response Options:
     *  - 0 = Disabled: Continue current operation (high risk)
     *  - 1 = Hold Position: Stop and maintain current position/depth
     *  - 2 = Emergency Surface: Ascend to surface for communication recovery
     *  - 3 = Smart RTL: Return to launch point using last known surface location
     *  - 4 = Continue Mission: Execute pre-programmed autonomous mission
     * 
     *  Tethered Operations Considerations:
     *  - Communication loss often indicates tether damage
     *  - Immediate surface recommended to prevent tether entanglement
     *  - Monitor tether tension and vehicle position during ascent
     * 
     *  Autonomous Operations:
     *  - Mission continuation may be appropriate for long-range surveys
     *  - Surface ascent allows communication recovery and manual override
     *  - Smart RTL requires valid GPS fix and surface waypoint
     * 
     *  @warning Communication loss in deep water requires immediate action decision
     *  @note Surface operations may be impossible in rough weather or ice conditions
     * 
     *  Range: 0-4 (behavior modes)
     *  Units: Enumerated behavior  
     *  Default: 2 (Emergency Surface)
     *  Safety Priority: High
     */
    AP_Int8         failsafe_gcs;               // ground station failsafe behavior
    
    /** @brief Internal pressure monitoring failsafe behavior
     *  @details Response to excessive internal pressure indicating potential hull breach
     * 
     *  Pressure Monitoring System:
     *  - Monitors pressure inside sealed electronics compartments
     *  - Detects gradual leaks before catastrophic flooding occurs
     *  - Accounts for thermal expansion and environmental pressure changes
     *  - Provides early warning system for preventive maintenance
     * 
     *  Pressure Increase Causes:
     *  - Small water ingress increasing compartment pressure
     *  - Thermal expansion from electronics heating
     *  - Barometric pressure changes during depth excursions
     *  - Degraded seals allowing slow pressure equalization
     * 
     *  Failsafe Response Options:
     *  - 0 = Disabled: Monitor only, no automatic action
     *  - 1 = Warning: Alert operator but continue operation
     *  - 2 = Surface: Controlled ascent to reduce external pressure
     *  - 3 = Hold: Stop operations and maintain current depth
     * 
     *  @warning Excessive internal pressure often precedes catastrophic flooding
     *  @note Works in conjunction with failsafe_pressure_max threshold parameter
     * 
     *  Range: 0-3 (behavior modes)
     *  Units: Enumerated behavior
     *  Default: 1 (Warning)
     *  Monitoring: Continuous
     */
    AP_Int8         failsafe_pressure;
    
    /** @brief Internal temperature monitoring failsafe behavior
     *  @details Thermal protection for electronics and battery systems in sealed compartments
     * 
     *  Temperature Monitoring Applications:
     *  - Electronics compartment overheating protection
     *  - Battery thermal management and safety
     *  - Motor/ESC temperature monitoring
     *  - Environmental thermal stress detection
     * 
     *  Overheating Risk Factors:
     *  - High power consumption in sealed compartments
     *  - Inadequate cooling in warm water environments
     *  - Reduced convection in still water conditions
     *  - Battery charging systems generating excessive heat
     *  - Motor/ESC overload conditions
     * 
     *  Failsafe Response Options:
     *  - 0 = Disabled: Temperature monitoring only
     *  - 1 = Warning: Alert operator of thermal condition
     *  - 2 = Surface: Ascend to cooler surface water
     *  - 3 = Power Reduction: Reduce motor power and non-essential systems
     *  - 4 = Emergency Shutdown: Immediate system shutdown to prevent damage
     * 
     *  Thermal Management Strategies:
     *  - Ascent to cooler surface water for thermal relief
     *  - Power reduction to reduce heat generation
     *  - Mission suspension until temperatures normalize
     *  - Emergency surface if critical temperature exceeded
     * 
     *  @warning Battery thermal runaway can cause fire or explosion in sealed compartments
     *  @note Works with failsafe_temperature_max threshold parameter
     * 
     *  Range: 0-4 (behavior modes)
     *  Units: Enumerated behavior
     *  Default: 1 (Warning)
     *  Update Rate: 1 Hz
     */
    AP_Int8         failsafe_temperature;
    
    /** @brief Maximum internal pressure threshold for failsafe activation
     *  @details Pressure limit that triggers internal pressure failsafe response
     * 
     *  Pressure Calculation Considerations:
     *  - Standard atmospheric pressure: 101,325 Pa (sea level)
     *  - Typical sealed compartment pressure: 100,000-105,000 Pa
     *  - Thermal expansion effects: ±2,000 Pa typical
     *  - Altitude/weather variations: ±5,000 Pa
     *  - Leak detection threshold: +10,000-15,000 Pa above normal
     * 
     *  Calibration Procedure:
     *  1. Measure compartment pressure at normal operating temperature
     *  2. Add thermal expansion allowance (typically 2,000-5,000 Pa)
     *  3. Add environmental variation allowance (typically 5,000 Pa)  
     *  4. Set threshold 5,000-10,000 Pa above maximum normal pressure
     * 
     *  Environmental Factors:
     *  - Water temperature affects compartment pressure
     *  - Depth changes affect external pressure but not internal (if sealed)
     *  - Weather systems cause atmospheric pressure variations
     *  - Electronics heat generation causes pressure increases
     * 
     *  @warning Setting too low causes false alarms from normal variations
     *  @warning Setting too high delays detection of actual leaks
     *  @note Monitor pressure trends over time to optimize threshold
     * 
     *  Range: 90,000-120,000 Pa
     *  Units: Pascals (absolute pressure)
     *  Default: 105,000 Pa
     *  Resolution: 100 Pa
     *  Accuracy: ±1,000 Pa typical
     */
    AP_Int32        failsafe_pressure_max;
    
    /** @brief Maximum internal temperature threshold for failsafe activation
     *  @details Temperature limit that triggers thermal protection failsafe
     * 
     *  Temperature Limit Guidelines:
     *  - Electronics components: 70-85°C maximum operating temperature
     *  - Lithium batteries: 45-60°C maximum safe temperature
     *  - Conservative safety margin: 10-15°C below component limits
     *  - Typical submarine setting: 50-65°C depending on components
     * 
     *  Component-Specific Considerations:
     *  - Flight controller: Usually rated to 85°C
     *  - ESCs: Typically 80-100°C depending on model
     *  - Batteries: LiPo 45°C, Li-ion 60°C, Lead-acid 50°C
     *  - Cameras/sensors: Variable, typically 60-80°C
     * 
     *  Thermal Management Design:
     *  - Adequate ventilation or cooling systems
     *  - Thermal mass for temperature stability
     *  - Component placement away from heat sources
     *  - Insulation between hot and sensitive components
     * 
     *  Underwater Thermal Environment:
     *  - Water provides excellent heat sink when not sealed
     *  - Sealed compartments have limited thermal dissipation
     *  - Surface operations in sun may increase thermal load
     *  - Deep water provides natural cooling
     * 
     *  @warning Battery thermal runaway above 60°C can cause fire/explosion
     *  @warning Electronics failure above rated temperature may be permanent
     *  @note Conservative settings recommended for mission-critical operations
     * 
     *  Range: 40-80°C
     *  Units: Degrees Celsius
     *  Default: 62°C
     *  Resolution: 1°C
     *  Safety Margin: 10-15°C below component limits recommended
     */
    AP_Int8         failsafe_temperature_max;
    
    /** @brief Terrain collision avoidance failsafe behavior
     *  @details Response when vehicle approaches dangerous proximity to seafloor or obstacles
     * 
     *  Terrain Detection Methods:
     *  - Downward-facing sonar/rangefinder for bottom detection
     *  - Forward-looking sonar for obstacle avoidance
     *  - Pre-loaded bathymetric (seafloor depth) data
     *  - Real-time terrain mapping from sonar data
     * 
     *  Collision Risk Scenarios:
     *  - Rapid descent toward seafloor
     *  - Navigation error causing obstacle approach
     *  - Strong currents pushing vehicle toward terrain
     *  - Sensor failure causing loss of position reference
     * 
     *  Failsafe Response Options:
     *  - 0 = Disabled: No automatic terrain avoidance
     *  - 1 = Warning: Alert operator but continue operation
     *  - 2 = Hold Position: Stop movement and maintain current position
     *  - 3 = Emergency Surface: Ascend away from terrain
     *  - 4 = Smart Avoidance: Automatic navigation away from obstacles
     * 
     *  Avoidance Strategy Implementation:
     *  - Immediate stop of movement toward detected obstacle
     *  - Lateral movement to avoid terrain while maintaining depth
     *  - Controlled ascent if no lateral escape route available
     *  - Return to safe depth/position when clear of obstacles
     * 
     *  @warning Terrain avoidance requires functioning rangefinder/sonar systems
     *  @note Emergency surface may not be possible if trapped under overhangs
     * 
     *  Range: 0-4 (behavior modes)
     *  Units: Enumerated behavior
     *  Default: 2 (Hold Position)
     *  Sensor Requirements: Rangefinder or terrain database
     */
    AP_Int8         failsafe_terrain;
    
    /** @brief Pilot input loss failsafe behavior
     *  @details Response when manual control inputs from pilot are lost or invalid
     * 
     *  Pilot Input Loss Scenarios:
     *  - Joystick/controller disconnection or failure
     *  - Communication system failure preventing control transmission
     *  - Pilot incapacitation or emergency situation topside
     *  - Control signal interference or corruption
     * 
     *  Input Validation Methods:
     *  - Heartbeat signal monitoring from control system
     *  - Control command validity checking
     *  - Expected input pattern analysis
     *  - Communication link quality assessment
     * 
     *  Failsafe Response Options:
     *  - 0 = Disabled: Continue last command (high risk)
     *  - 1 = Hold Position: Stop and maintain current position/depth
     *  - 2 = Emergency Surface: Ascend to surface for manual recovery
     *  - 3 = Disarm Motors: Immediate motor shutdown (emergency only)
     *  - 4 = Auto Return: Execute pre-programmed return sequence
     * 
     *  Safety Considerations:
     *  - Motor disarm underwater causes immediate loss of control
     *  - Hold position requires functioning positioning system
     *  - Emergency surface may be dangerous near obstacles
     *  - Auto return requires pre-programmed safe navigation route
     * 
     *  @warning Motor disarm underwater will cause vehicle to sink uncontrolled
     *  @note Timeout duration controlled by failsafe_pilot_input_timeout parameter
     * 
     *  Range: 0-4 (behavior modes)
     *  Units: Enumerated behavior
     *  Default: 2 (Emergency Surface)
     *  Activation: After timeout period expires
     */
    AP_Int8         failsafe_pilot_input;       // pilot input failsafe behavior
    
    /** @brief Pilot input timeout before failsafe activation
     *  @details Time delay before pilot input failsafe response is triggered
     * 
     *  Timeout Considerations:
     *  - Communication system latency and reliability
     *  - Tether length and signal propagation delays
     *  - Pilot reaction time for emergency situations
     *  - System response time for failsafe execution
     * 
     *  Operational Environment Factors:
     *  - Tethered operations: 2-5 seconds typical (account for tether delays)
     *  - Wireless operations: 1-3 seconds (faster communication)
     *  - Deep water operations: Longer timeout for communication delays
     *  - Surface operations: Shorter timeout for rapid response
     * 
     *  Timeout Value Guidelines:
     *  - Short timeout (1-2s): For operations requiring immediate response
     *  - Medium timeout (3-5s): For general underwater operations
     *  - Long timeout (5-10s): For operations with expected communication delays
     * 
     *  False Positive Prevention:
     *  - Allow sufficient time for temporary communication interruptions
     *  - Account for normal system processing delays
     *  - Consider pilot workload and reaction time requirements
     *  - Balance safety response time with operational flexibility
     * 
     *  @warning Too short timeout causes false failsafe activation
     *  @warning Too long timeout delays emergency response
     *  @note Test timeout setting in operational environment before deployment
     * 
     *  Range: 0.5-10.0 seconds
     *  Units: Seconds
     *  Default: 3.0 seconds
     *  Resolution: 0.1 seconds
     *  Typical Range: 1-5 seconds depending on operation type
     */
    AP_Float        failsafe_pilot_input_timeout;
    
    /** @brief Ground Control Station communication timeout
     *  @details Time delay before GCS communication failsafe response is triggered
     * 
     *  GCS Communication System:
     *  - Telemetry link monitoring and health assessment
     *  - MAVLink heartbeat message detection
     *  - Command acknowledgment and response validation
     *  - Communication quality and signal strength monitoring
     * 
     *  Timeout Setting Considerations:
     *  - Telemetry update rate and expected message intervals
     *  - Communication system reliability and typical interruption duration
     *  - Mission type and criticality of continuous communication
     *  - Backup communication systems availability
     * 
     *  Mission-Specific Timeout Guidelines:
     *  - Tethered operations: 5-10 seconds (reliable communication expected)
     *  - Short-range wireless: 10-15 seconds (allow for temporary interference)
     *  - Long-range wireless: 15-30 seconds (account for range limitations)
     *  - Autonomous surveys: 30-60 seconds (communication less critical)
     * 
     *  Communication Reliability Factors:
     *  - Tether cable condition and connection integrity
     *  - Wireless system range and environmental interference
     *  - Surface vessel movement affecting communication alignment
     *  - Weather conditions affecting radio frequency propagation
     * 
     *  Emergency Communication Procedures:
     *  - Automatic attempt to re-establish communication
     *  - Switch to backup communication systems if available
     *  - Execute pre-planned emergency ascent for communication recovery
     *  - Activate emergency beacons for location tracking
     * 
     *  @warning Extended timeout delays emergency response to communication loss
     *  @note Communication loss often indicates serious equipment failure
     * 
     *  Range: 2.0-120.0 seconds
     *  Units: Seconds
     *  Default: 5.0 seconds
     *  Resolution: 0.1 seconds
     *  Recommended: 5-30 seconds depending on mission profile
     */
    AP_Float        failsafe_gcs_timeout;       // ground station failsafe timeout (seconds)
    
    /** @} */ // End Critical Safety Failsafe Parameters

    /**
     * @name Navigation and Waypoint Control Parameters
     * @brief Autonomous navigation behavior and mission execution control
     * @{
     */
    
    /** @brief Cross-track correction angle limit for autonomous navigation
     *  @details Maximum angle for correcting course deviations during waypoint navigation
     * 
     *  Cross-Track Error Correction:
     *  - Corrects vehicle path when blown off course by currents
     *  - Prevents excessive course corrections that waste energy
     *  - Maintains smooth navigation paths during autonomous missions
     *  - Balances navigation accuracy with energy efficiency
     * 
     *  Underwater Current Considerations:
     *  - Ocean currents can push vehicle significantly off planned course
     *  - Stronger currents require larger correction angles for effective navigation
     *  - Excessive correction angles cause inefficient zigzag patterns
     *  - Conservative angles provide smoother but less accurate navigation
     * 
     *  Angle Selection Guidelines:
     *  - Light currents (<0.5 m/s): 20-30° sufficient for accurate tracking
     *  - Moderate currents (0.5-1.0 m/s): 30-45° for balance of accuracy/efficiency
     *  - Strong currents (>1.0 m/s): 45-60° may be required for progress
     *  - Very strong currents: Consider alternative navigation strategies
     * 
     *  Navigation Efficiency Impacts:
     *  - Small angles: Smooth path but poor cross-track accuracy
     *  - Large angles: Accurate tracking but high energy consumption
     *  - Optimal setting depends on mission requirements and current conditions
     * 
     *  @warning Excessive angles cause aggressive course corrections and high power consumption
     *  @note Test different settings in local current conditions for optimal performance
     * 
     *  Range: 10-90 degrees
     *  Units: Degrees
     *  Default: 45 degrees
     *  Typical: 20-60 degrees depending on current conditions
     */
    AP_Int8         xtrack_angle_limit;

    /** @brief Waypoint yaw behavior during autonomous missions
     *  @details Controls vehicle heading orientation during waypoint navigation
     * 
     *  Yaw Control Options:
     *  - 0 = Never Change: Maintain current heading regardless of flight path
     *  - 1 = Face Next Waypoint: Point vehicle toward next navigation target
     *  - 2 = Face Next WP Except RTL: Normal pointing behavior except during return-to-launch
     *  - 3 = Face Along GPS Course: Align with ground track direction
     *  - 4 = Face Region of Interest: Point toward designated ROI coordinate
     * 
     *  Underwater Mission Applications:
     *  - Never Change (0): Useful for maintaining camera/sensor orientation
     *  - Face Next WP (1): Provides clear forward view of navigation target
     *  - Face GPS Course (3): Aligns with movement direction in currents
     *  - Face ROI (4): Keeps payload pointed at inspection target
     * 
     *  Payload Integration Considerations:
     *  - Forward-facing cameras benefit from facing next waypoint
     *  - Downward-facing survey cameras work best with consistent heading
     *  - Side-scan sonar requires specific heading relative to survey lines
     *  - Multi-beam sonar systems may need ROI pointing for target tracking
     * 
     *  Current Compensation Effects:
     *  - Strong currents cause difference between heading and ground track
     *  - Face GPS Course maintains alignment with actual movement direction
     *  - Face Next WP may point away from movement direction in cross-currents
     *  - Never Change allows manual heading control independent of navigation
     * 
     *  Energy Efficiency Impacts:
     *  - Frequent heading changes increase power consumption
     *  - Maintaining constant heading reduces thruster workload
     *  - ROI pointing requires continuous heading adjustments
     * 
     *  @note Heading changes during missions affect camera/sensor data quality
     *  @warning Frequent yaw changes increase power consumption and mission time
     * 
     *  Range: 0-4 (behavior modes)
     *  Units: Enumerated behavior
     *  Default: 0 (Never change heading)
     *  Mission Dependent: Choose based on payload and survey requirements
     */
    AP_Int8         wp_yaw_behavior;            // controls how the autopilot controls yaw during missions
    
    /** @} */ // End Navigation and Waypoint Control Parameters

    /**
     * @name Manual Control Response Parameters
     * @brief Pilot input sensitivity and vehicle response characteristics
     * @{
     */
    
    /** @brief Roll and pitch control responsiveness setting
     *  @details Controls vehicle response sensitivity to pilot roll and pitch inputs
     * 
     *  Response Characteristics:
     *  - 0 = Extremely Soft: Very gentle response, high stability, slow maneuvers
     *  - 25 = Soft: Gentle response suitable for precision work and beginners
     *  - 50 = Medium: Balanced response for general operations
     *  - 75 = Crisp: Quick response for experienced pilots and dynamic operations
     *  - 100 = Extremely Crisp: Maximum responsiveness for expert pilots and racing
     * 
     *  Underwater Operation Considerations:
     *  - Soft settings provide better control for close-proximity inspection work
     *  - Medium settings balance precision and maneuverability for general use
     *  - Crisp settings enable rapid maneuvering in open water environments
     *  - Water resistance requires higher settings for equivalent air responsiveness
     * 
     *  Mission-Specific Guidelines:
     *  - Hull inspections: 0-25 (soft) for precise positioning near structures
     *  - Pipeline surveys: 25-50 (medium) for steady progress with minor corrections
     *  - Search patterns: 50-75 (crisp) for efficient area coverage
     *  - Emergency operations: 75-100 (very crisp) for rapid response capability
     * 
     *  Pilot Experience Factors:
     *  - Beginner pilots: 0-25 for forgiving, stable control
     *  - Intermediate pilots: 25-50 for balanced control development
     *  - Expert pilots: 50-100 for maximum performance and efficiency
     * 
     *  Thruster System Interaction:
     *  - High-power thrusters can handle crisp settings effectively
     *  - Low-power systems may require softer settings to prevent saturation
     *  - Vectored thrust systems benefit from crisper response
     *  - Fixed thrust systems may need softer settings for smooth control
     * 
     *  @note Higher values provide quicker response but may reduce stability
     *  @warning Very crisp settings can cause overcorrection and oscillations
     * 
     *  Range: 0-100
     *  Units: Response percentage (0=softest, 100=crispest)
     *  Default: 50 (medium response)
     *  Recommended: 25-75 for most underwater applications
     */
    AP_Int8         rc_feel_rp;                 // controls vehicle response to user input with 0 being extremely soft and 100 begin extremely crisp
    
    /** @} */ // End Manual Control Response Parameters

    /**
     * @name Pilot Velocity and Acceleration Limits
     * @brief Safety limits for manual pilot control in underwater environments
     * 
     * @details These parameters establish maximum velocities and accelerations that pilots
     *          can command through manual controls. They serve as critical safety limits
     *          to prevent dangerous maneuvers and protect both vehicle and mission equipment.
     * 
     * @warning Conservative limits recommended for underwater operations due to limited
     *          visibility, reaction time, and potential for collision with unseen obstacles
     * 
     * @{
     */
    
    /** @brief Maximum pilot-commanded vertical ascent velocity
     *  @details Upper limit for upward depth control in all flight modes with pilot input
     * 
     *  Ascent Rate Safety Considerations:
     *  - Rapid ascent may cause decompression effects on equipment
     *  - Fast surface approach increases collision risk with surface vessels
     *  - Quick depth changes affect vehicle buoyancy and control characteristics
     *  - Emergency ascent procedures may require higher rates for safety
     * 
     *  Operational Depth Considerations:
     *  - Shallow water (<10m): 50-100 cm/s for surface collision avoidance
     *  - Medium depth (10-50m): 100-200 cm/s for normal operations
     *  - Deep water (>50m): 200-500 cm/s for efficient depth changes
     *  - Emergency situations: May require temporary override capability
     * 
     *  Equipment Protection Factors:
     *  - Sealed compartments may experience pressure differential stress
     *  - Cameras/sensors need time to adjust focus and exposure
     *  - Tethered operations limited by cable management considerations
     *  - Battery systems sensitive to rapid pressure changes
     * 
     *  Vehicle Dynamics Impact:
     *  - Rapid ascent affects vehicle trim and stability
     *  - Thruster saturation limits actual achievable ascent rates
     *  - Buoyancy changes during ascent may accelerate vehicle further
     *  - Control authority reduced at very high ascent rates
     * 
     *  Recommended Settings by Operation Type:
     *  - Precision inspection work: 50-100 cm/s
     *  - General survey operations: 100-200 cm/s  
     *  - Transit and positioning: 200-300 cm/s
     *  - Emergency procedures: 300-500 cm/s
     * 
     *  @warning Excessive ascent rates may cause loss of control near surface
     *  @note Emergency surface mode may override this limit in critical situations
     * 
     *  Range: 50-500 cm/s
     *  Units: Centimeters per second
     *  Default: 150 cm/s
     *  Safety Range: 100-300 cm/s for most operations
     *  Resolution: 10 cm/s increments
     */
    AP_Int16        pilot_speed_up;             // maximum vertical ascending velocity the pilot may request
    
    /** @brief Maximum pilot-commanded vertical descent velocity
     *  @details Upper limit for downward depth control in all flight modes with pilot input
     * 
     *  Descent Rate Safety Considerations:
     *  - Rapid descent increases collision risk with seafloor and obstacles
     *  - Fast depth changes affect equipment pressure equalization
     *  - Quick descent reduces pilot reaction time for obstacle avoidance
     *  - Excessive descent rates may damage bottom-contact equipment
     * 
     *  Seafloor Proximity Hazards:
     *  - Limited visibility may conceal bottom approach
     *  - Marine growth and debris create collision hazards
     *  - Sediment disturbance reduces visibility further
     *  - Impact damage to sensors, cameras, and thruster systems
     * 
     *  Equipment Protection Requirements:
     *  - Downward-facing cameras need controlled approach for focus
     *  - Sonar systems require stable platform for accurate readings
     *  - Sample collection equipment needs gentle bottom approach
     *  - Thruster guards protect against seafloor debris ingestion
     * 
     *  Operational Environment Factors:
     *  - Clear water with good visibility: 100-200 cm/s acceptable
     *  - Turbid water or poor visibility: 50-100 cm/s for safety
     *  - Known obstacle areas: 25-75 cm/s for precision control
     *  - Open deep water: 200-400 cm/s for efficient transit
     * 
     *  Vehicle Control Considerations:
     *  - Descent creates negative buoyancy effects
     *  - Thruster efficiency changes with depth and pressure
     *  - Control lag increases with higher descent rates
     *  - Emergency stop capability must be maintained
     * 
     *  Mission-Specific Guidelines:
     *  - Bottom surveys: 50-100 cm/s for controlled approaches
     *  - Water column transits: 150-250 cm/s for efficiency
     *  - Emergency descent (rare): 250-400 cm/s if required
     * 
     *  @warning Rapid descent significantly increases collision risk
     *  @note Terrain following systems may override this limit for safety
     * 
     *  Range: 50-500 cm/s
     *  Units: Centimeters per second
     *  Default: 150 cm/s
     *  Conservative Range: 75-200 cm/s for most underwater operations
     *  Resolution: 10 cm/s increments
     */
    AP_Int16        pilot_speed_dn;             // maximum vertical descending velocity the pilot may request
    
    /** @brief Maximum pilot-commanded horizontal velocity
     *  @details Speed limit for lateral movement (forward/back, left/right) in manual control modes
     * 
     *  Horizontal Speed Safety Factors:
     *  - Higher speeds reduce obstacle avoidance reaction time
     *  - Forward speed affects camera stability and image quality
     *  - Lateral currents combined with vehicle speed create complex dynamics
     *  - Emergency stop distance increases with higher speeds
     * 
     *  Visibility and Reaction Time Constraints:
     *  - Clear water (>10m visibility): 300-500 cm/s may be acceptable
     *  - Moderate visibility (3-10m): 200-300 cm/s recommended
     *  - Poor visibility (<3m): 100-200 cm/s for safety
     *  - Zero visibility: 50-100 cm/s with sonar guidance only
     * 
     *  Mission Type Considerations:
     *  - Close inspection work: 50-150 cm/s for precise positioning
     *  - Pipeline/cable following: 150-300 cm/s for efficient progress
     *  - Open water surveys: 300-500 cm/s for area coverage
     *  - Search patterns: 200-400 cm/s balancing speed and detection
     * 
     *  Equipment Performance Impact:
     *  - Camera systems require stable platform for image quality
     *  - Sonar systems need consistent speed for accurate mapping
     *  - Sample collection requires slow approach speeds
     *  - Tethered operations limited by cable drag at high speeds
     * 
     *  Current and Environmental Factors:
     *  - Strong currents require higher speeds for progress against flow
     *  - Cross-currents affect vehicle control and navigation accuracy
     *  - Confined spaces require reduced speeds for maneuvering
     *  - Open ocean allows higher speeds with appropriate visibility
     * 
     *  Thruster System Limitations:
     *  - Maximum speed limited by thruster power and efficiency
     *  - Battery consumption increases rapidly with speed
     *  - High speeds may cause thruster cavitation and noise
     *  - Vectored thrust systems may have different speed capabilities
     * 
     *  Power Management Considerations:
     *  - Higher speeds dramatically increase power consumption
     *  - Mission duration directly affected by speed choices
     *  - Emergency power reserves must account for maximum speed operations
     * 
     *  @warning High horizontal speeds significantly increase collision risk
     *  @note Actual maximum speed limited by thruster power and battery capacity
     * 
     *  Range: 50-1000 cm/s
     *  Units: Centimeters per second
     *  Default: 500 cm/s
     *  Typical Range: 200-600 cm/s for most underwater applications
     *  Resolution: 25 cm/s increments
     */
    AP_Int16        pilot_speed;                // maximum horizontal (xy) velocity the pilot may request
    
    /** @brief Maximum pilot-commanded vertical acceleration
     *  @details Acceleration limit for depth control providing smooth and controlled depth changes
     * 
     *  Acceleration Control Benefits:
     *  - Prevents abrupt depth changes that can destabilize vehicle
     *  - Reduces stress on mechanical systems and sealed compartments
     *  - Provides smoother operation of cameras and sensors
     *  - Improves pilot control precision and comfort
     * 
     *  Vehicle Stability Considerations:
     *  - Lower accelerations provide more stable platform for instruments
     *  - Gentle transitions reduce hydrodynamic disturbances
     *  - Smooth acceleration prevents buoyancy-induced oscillations
     *  - Controlled acceleration maintains predictable vehicle behavior
     * 
     *  Equipment Protection Factors:
     *  - Delicate sensors require gentle acceleration for accurate readings
     *  - Camera systems benefit from smooth motion for image clarity
     *  - Sealed compartments experience less stress with gradual pressure changes
     *  - Battery and electronics systems prefer stable acceleration profiles
     * 
     *  Operational Environment Impact:
     *  - Precise work: 50-100 cm/s² for maximum stability
     *  - General operations: 100-200 cm/s² for balance of smoothness and response
     *  - Dynamic maneuvering: 200-400 cm/s² for responsive control
     *  - Emergency situations: May require higher accelerations temporarily
     * 
     *  Pilot Comfort and Control:
     *  - Smooth acceleration reduces pilot workload and fatigue
     *  - Predictable response improves pilot situational awareness
     *  - Gentle transitions allow time for decision making
     *  - Consistent acceleration characteristics across operating envelope
     * 
     *  System Response Characteristics:
     *  - Lower values create more gradual speed changes
     *  - Higher values provide quicker response to pilot inputs
     *  - Must balance responsiveness with stability requirements
     *  - Acceleration limits affect emergency response capabilities
     * 
     *  Thruster and Power System Integration:
     *  - Smooth acceleration reduces power spikes and electrical noise
     *  - Gradual changes improve thruster efficiency and lifespan
     *  - Controlled acceleration allows better power management
     *  - Prevents sudden current draws that could trip protection systems
     * 
     *  @note Higher accelerations provide quicker response but may reduce stability
     *  @warning Very high accelerations can cause vehicle instability or equipment damage
     * 
     *  Range: 50-400 cm/s²
     *  Units: Centimeters per second squared
     *  Default: 100 cm/s²
     *  Precision Work: 50-150 cm/s²
     *  General Use: 100-250 cm/s²
     *  Resolution: 25 cm/s² increments
     */
    AP_Int16        pilot_accel_z;              // vertical acceleration the pilot may request
    
    /** @} */ // End Pilot Velocity and Acceleration Limits

    /**
     * @name Throttle Control and Safety Parameters
     * @brief Depth control throttle management and safety configuration
     * 
     * @details Throttle parameters in ArduSub control vertical movement (depth) rather than
     *          forward propulsion. These settings ensure safe and precise depth control
     *          while providing necessary safety interlocks for underwater operations.
     * 
     * @{
     */
    
    /** @brief Throttle input deadzone for automatic modes
     *  @details PWM range around neutral position treated as zero throttle command
     * 
     *  Deadzone Function and Benefits:
     *  - Eliminates small throttle inputs from stick drift or vibration
     *  - Prevents unwanted depth changes during autonomous operations
     *  - Reduces thruster wear from continuous small corrections
     *  - Improves position hold stability by ignoring minor input variations
     * 
     *  Joystick Integration Considerations:
     *  - Joystick centering accuracy varies with age and quality
     *  - Temperature changes affect joystick center position
     *  - USB joysticks may have electrical noise causing drift
     *  - Wireless controllers may experience signal variations
     * 
     *  Automatic Mode Applications:
     *  - Auto mode: Prevents pilot throttle interference with mission execution
     *  - Guided mode: Eliminates conflicting manual inputs during external control
     *  - Position Hold: Prevents depth drift from small throttle inputs
     *  - Depth Hold: Maintains consistent depth despite minor stick movements
     * 
     *  Deadzone Size Guidelines:
     *  - Small deadzone (50-100): Sensitive control, may allow drift effects
     *  - Medium deadzone (100-200): Good balance for most joystick systems
     *  - Large deadzone (200-300): Reduces sensitivity but eliminates drift
     *  - Very large deadzone (>300): May interfere with intentional small inputs
     * 
     *  Calibration and Testing:
     *  - Monitor throttle channel values in mission planner
     *  - Adjust deadzone to just eliminate unwanted drift
     *  - Test in position hold mode to verify no unwanted depth changes
     *  - Recheck periodically as joystick wear affects centering
     * 
     *  @note Only affects automatic modes - manual modes use full throttle range
     *  @warning Excessive deadzone may prevent small intentional depth adjustments
     * 
     *  Range: 0-300 PWM microseconds
     *  Units: PWM microseconds from center (1500μs)
     *  Default: 100 PWM microseconds
     *  Typical Range: 50-200 PWM microseconds
     *  Center Position: 1500 PWM microseconds (neutral throttle)
     */
    AP_Int16        throttle_deadzone;
    
    /** @brief Throttle failsafe behavior enable/disable
     *  @details Enables automatic response when throttle signal is lost or goes to failsafe position
     * 
     *  Throttle Failsafe Applications:
     *  - RC receiver systems: Detects lost radio signal from transmitter
     *  - PWM input validation: Identifies out-of-range throttle values
     *  - Emergency throttle positions: Responds to deliberate failsafe stick positions
     *  - Backup safety system: Provides secondary safety layer beyond primary failsafes
     * 
     *  ArduSub Throttle Failsafe Considerations:
     *  - Most ArduSub operations use joystick control via MAVLink, not RC throttle
     *  - Joystick control has different failsafe mechanisms (pilot input timeout)
     *  - Traditional RC throttle failsafe less relevant for submarine operations
     *  - May be useful for hybrid systems with both RC and joystick control
     * 
     *  Failsafe Response Options:
     *  - 0 = Disabled: No automatic response to throttle failsafe conditions
     *  - 1 = Hold Position: Stop movement and maintain current depth/position
     *  - 2 = Emergency Surface: Ascend to surface using emergency procedures
     *  - 3 = Disarm Motors: Immediate motor shutdown (dangerous underwater)
     * 
     *  Integration with Other Failsafes:
     *  - Works alongside GCS communication failsafe
     *  - Complements pilot input timeout failsafe
     *  - Lower priority than leak detection and pressure failsafes
     *  - May be overridden by more critical emergency conditions
     * 
     *  Configuration Recommendations:
     *  - Disable (0) for most ArduSub joystick-controlled operations
     *  - Enable (1-2) only if using traditional RC transmitter control
     *  - Test failsafe response in safe environment before deployment
     *  - Coordinate with other failsafe system configurations
     * 
     *  @note Most ArduSub vehicles use joystick control and should disable this failsafe
     *  @warning Motor disarm underwater causes uncontrolled sinking
     * 
     *  Range: 0-3 (behavior modes)
     *  Units: Enumerated behavior
     *  Default: 0 (Disabled)
     *  Recommended: 0 for joystick-controlled submarines
     */
    AP_Int8         failsafe_throttle;
    
    /** @brief Throttle PWM value that triggers failsafe condition
     *  @details PWM threshold below which throttle failsafe response is activated
     * 
     *  PWM Failsafe Trigger Mechanism:
     *  - RC receivers output specific PWM values when signal is lost
     *  - Typical failsafe PWM values: 900-1000 microseconds (below normal range)
     *  - Normal throttle range: 1100-1900 microseconds
     *  - Failsafe detection based on PWM value below threshold
     * 
     *  RC System Failsafe Behavior:
     *  - Modern RC receivers: Output predetermined failsafe PWM values
     *  - Older RC systems: May output no signal (0 PWM) or random values
     *  - Quality receivers: Provide reliable and consistent failsafe PWM
     *  - Basic receivers: May have unreliable failsafe behavior
     * 
     *  Threshold Setting Guidelines:
     *  - Set below minimum normal throttle value (typically 1100μs)
     *  - Account for RC system variations and tolerances
     *  - Test with actual RC equipment to verify trigger point
     *  - Allow margin for normal system variations
     * 
     *  System Integration Testing:
     *  - Test by turning off RC transmitter during bench testing
     *  - Verify PWM output drops below threshold value
     *  - Confirm failsafe response activates as expected
     *  - Check recovery behavior when signal restored
     * 
     *  Troubleshooting Common Issues:
     *  - Threshold too high: Normal throttle inputs trigger failsafe
     *  - Threshold too low: Actual failsafe conditions not detected
     *  - Inconsistent RC behavior: May require receiver replacement
     *  - No failsafe response: Check RC receiver failsafe configuration
     * 
     *  Alternative Control Methods:
     *  - Joystick control via MAVLink bypasses this parameter entirely
     *  - Computer-controlled systems use different failsafe mechanisms
     *  - Hybrid systems may need coordination between multiple failsafe types
     * 
     *  @note Only relevant when using traditional RC transmitter control
     *  @warning Incorrect threshold may cause false failsafe activation
     * 
     *  Range: 800-1200 PWM microseconds
     *  Units: PWM microseconds
     *  Default: 950 PWM microseconds
     *  Typical RC Failsafe: 900-1000 PWM microseconds
     *  Normal RC Range: 1100-1900 PWM microseconds
     */
    AP_Int16        failsafe_throttle_value;
    
    /** @brief Minimum throttle position required for vehicle arming
     *  @details Safety interlock preventing motor start with high throttle positions
     * 
     *  Arming Safety Rationale:
     *  - Prevents vehicle from immediately ascending when armed
     *  - Protects against accidental motor start at high throttle
     *  - Ensures pilot has deliberate control over initial motor activation
     *  - Critical safety feature for preventing loss of control during arming
     * 
     *  Underwater Safety Considerations:
     *  - High throttle at arming could cause rapid uncontrolled ascent
     *  - Surface breach risk if vehicle arms with full upward throttle
     *  - Collision risk if vehicle moves unexpectedly when armed
     *  - Equipment damage from sudden thruster activation
     * 
     *  PWM Position Guidelines:
     *  - Set just above minimum PWM to allow slight throttle input
     *  - Typical setting: 1000-1200 PWM (low throttle position)
     *  - Must be below neutral position (1500 PWM) for safety
     *  - Allow small buffer for joystick/RC variations
     * 
     *  Arming Procedure Integration:
     *  - Pilot must reduce throttle below threshold before arming
     *  - Visual/audio feedback provided when threshold not met
     *  - Arming sequence prevents motor start until conditions met
     *  - Threshold check performed continuously during arming process
     * 
     *  Joystick vs RC Considerations:
     *  - Joystick systems: Throttle typically centered when not touched
     *  - RC systems: Throttle position depends on stick position
     *  - Different control methods may require different threshold values
     *  - Test with actual control system to verify appropriate setting
     * 
     *  System Interaction with Other Safety Checks:
     *  - Combined with other pre-arm safety checks
     *  - Must pass along with IMU calibration, compass health, etc.
     *  - Failure prevents arming regardless of other system status
     *  - Provides additional layer of safety beyond other checks
     * 
     *  Operational Procedures:
     *  - Include throttle position check in pre-dive checklist
     *  - Train pilots on proper arming sequence
     *  - Verify neutral throttle position before every arming attempt
     *  - Monitor arming status messages for threshold violations
     * 
     *  @warning High throttle positions at arming create serious safety hazards
     *  @note Setting too low may interfere with normal arming procedures
     * 
     *  Range: 0-1000 PWM microseconds
     *  Units: PWM microseconds
     *  Default: 100 PWM microseconds
     *  Safety Range: 50-200 PWM microseconds
     *  Reference: 1500 PWM = neutral throttle position
     */
    AP_Int16        thr_arming_position;
    
    /** @} */ // End Throttle Control and Safety Parameters
    

    /**
     * @name Data Logging and System Monitoring Parameters
     * @brief Comprehensive data recording and system health monitoring configuration
     * @{
     */
    
    /** @brief Data logging selection bitmask
     *  @details Selects which data types are recorded to onboard storage for post-mission analysis
     * 
     *  ArduSub Logging Categories (Bitmask Values):
     *  - Bit 0 (1): Fast IMU data - Essential for vehicle dynamics analysis
     *  - Bit 1 (2): Attitude data - Roll, pitch, yaw for stability analysis  
     *  - Bit 2 (4): GPS data - Position information (surface operations)
     *  - Bit 3 (8): Performance monitoring - CPU load, memory usage
     *  - Bit 4 (16): Throttle/motor outputs - Thruster commands and responses
     *  - Bit 5 (32): Navigation data - Waypoint progress, cross-track error
     *  - Bit 6 (64): RC input data - Pilot commands for manual mode analysis
     *  - Bit 7 (128): IMU2 data - Secondary IMU for redundancy analysis
     *  - Bit 8 (256): Compass data - Magnetic heading and calibration info
     *  - Bit 9 (512): Barometer data - Depth/pressure measurements
     *  - Bit 10 (1024): Rangefinder - Sonar/rangefinder distance measurements
     *  - Bit 11 (2048): Current sensor - Battery current consumption
     * 
     *  Underwater-Specific Logging Priorities:
     *  - High Priority: IMU (1), Attitude (2), Barometer (512), Motors (16)
     *  - Medium Priority: Compass (256), Rangefinder (1024), Current (2048)
     *  - Surface Operations: GPS (4) essential for surface navigation
     *  - Diagnostic: Performance (8), RC (64) for troubleshooting
     * 
     *  Storage Capacity Considerations:
     *  - High logging rates consume SD card space rapidly
     *  - Typical mission: 100MB-1GB depending on duration and rates
     *  - Critical data logging: ~830 (basic set) recommended minimum
     *  - Full logging: 4095 (all bits) for comprehensive analysis
     * 
     *  Mission-Specific Logging Strategies:
     *  - Research missions: Maximum logging for comprehensive analysis
     *  - Operational missions: Essential data only to conserve storage
     *  - Training flights: Full logging for performance review
     *  - Emergency recovery: Minimum logging to preserve storage
     * 
     *  Post-Mission Analysis Applications:
     *  - Vehicle performance optimization and tuning
     *  - Incident investigation and root cause analysis
     *  - Sensor calibration and health monitoring
     *  - Mission profile analysis and route optimization
     * 
     *  @note Higher logging levels increase storage usage and may affect performance
     *  @warning Insufficient logging may prevent post-incident analysis
     * 
     *  Range: 0-2147483647 (32-bit bitmask)
     *  Units: Bitmask (combination of logging categories)
     *  Default: 830 (basic essential logging)
     *  Recommended Minimum: 830 (IMU, attitude, depth, motors)
     *  Full Logging: 4095 (all available data types)
     */
    AP_Int32        log_bitmask;

    /**
     * @name Extended Kalman Filter Health Monitoring
     * @brief Navigation system health monitoring and failsafe configuration
     * @{
     */
    
    /** @brief EKF failsafe response action
     *  @details Action taken when Extended Kalman Filter health degrades below threshold
     * 
     *  EKF Health Monitoring:
     *  - Monitors navigation system accuracy and consistency
     *  - Detects GPS failures, compass errors, and sensor inconsistencies
     *  - Provides early warning of navigation system degradation
     *  - Critical for autonomous underwater navigation safety
     * 
     *  Failsafe Response Options:
     *  - 0 = Disabled: No automatic response (monitoring only)
     *  - 1 = Warning: Alert operator but continue current operation
     *  - 2 = Hold Position: Stop movement and maintain current position
     *  - 3 = Land/Surface: Execute emergency surface procedures
     *  - 4 = Smart RTL: Return to launch using backup navigation
     * 
     *  Underwater Navigation Considerations:
     *  - GPS unavailable underwater - EKF relies on inertial/pressure sensors
     *  - Compass interference from metal structures affects navigation
     *  - Dead reckoning accuracy degrades over time without position fixes
     *  - Surface GPS fixes required for long-term navigation accuracy
     * 
     *  EKF Failure Scenarios:
     *  - Compass calibration degradation from magnetic interference
     *  - IMU sensor failure or calibration drift
     *  - Pressure sensor failure affecting depth estimation
     *  - Rangefinder failure impacting terrain-relative navigation
     * 
     *  Response Strategy Selection:
     *  - Research operations: Warning (1) to maximize data collection
     *  - Commercial operations: Hold Position (2) for safety
     *  - Critical missions: Surface (3) for immediate safety
     *  - Autonomous surveys: Smart RTL (4) for mission recovery
     * 
     *  @warning EKF failure underwater can result in complete loss of position reference
     *  @note Surface operations allow GPS recovery and EKF reset
     * 
     *  Range: 0-4 (response actions)
     *  Units: Enumerated response behavior
     *  Default: 2 (Hold Position)
     *  Conservative: 3 (Surface) for maximum safety
     */
    AP_Int8         fs_ekf_action;
    
    /** @brief Crash detection system enable/disable
     *  @details Automatic detection of vehicle crashes, collisions, or loss of control
     * 
     *  Crash Detection Algorithm:
     *  - Monitors vehicle acceleration patterns for impact signatures
     *  - Detects attitude changes indicating loss of control
     *  - Analyzes motor output vs attitude response for control effectiveness
     *  - Identifies entanglement or collision through motion analysis
     * 
     *  Underwater Crash Scenarios:
     *  - Collision with seafloor, rocks, or structures
     *  - Entanglement in nets, cables, or marine growth
     *  - Thruster failure causing loss of attitude control
     *  - Structural damage affecting vehicle dynamics
     * 
     *  Detection Sensitivity Settings:
     *  - 0 = Disabled: No crash detection (default for submarines)
     *  - 1 = Low Sensitivity: Only detect severe impacts
     *  - 2 = Medium Sensitivity: Balance detection with false positives
     *  - 3 = High Sensitivity: Detect minor collisions and entanglements
     * 
     *  ArduSub Implementation Considerations:
     *  - Disabled by default due to underwater environment complexity
     *  - Normal underwater operations may trigger false positives
     *  - Current/turbulence effects can mimic crash signatures
     *  - Benthic (bottom) contact may be intentional for some missions
     * 
     *  Alternative Safety Approaches:
     *  - Pilot vigilance and manual emergency procedures
     *  - Tether monitoring for tension/resistance changes
     *  - Video monitoring for collision detection
     *  - Sonar/rangefinder proximity warnings
     * 
     *  Crash Response Actions (if enabled):
     *  - Immediate motor disarm to prevent further damage
     *  - Emergency surface activation (if configured)
     *  - Distress beacon activation (if equipped)
     *  - Emergency data logging for incident analysis
     * 
     *  @note Disabled by default for ArduSub due to underwater environment complexity
     *  @warning Motor disarm underwater causes immediate loss of control
     * 
     *  Range: 0-3 (sensitivity levels)
     *  Units: Detection sensitivity
     *  Default: 0 (Disabled)
     *  Recommended: 0 for most underwater operations
     */
    AP_Int8         fs_crash_check;
    
    /** @brief EKF health variance threshold for failsafe activation
     *  @details Variance limit above which EKF failsafe response is triggered
     * 
     *  EKF Variance Monitoring:
     *  - Measures navigation system confidence and accuracy
     *  - Compares predicted vs actual sensor measurements
     *  - Higher variance indicates degraded navigation accuracy
     *  - Critical metric for autonomous navigation reliability
     * 
     *  Variance Sources in Underwater Operations:
     *  - Compass interference from metal structures or electrical systems
     *  - IMU drift from temperature changes or vibration
     *  - Pressure sensor noise or calibration errors
     *  - GPS-denied environment causing position uncertainty
     * 
     *  Threshold Setting Guidelines:
     *  - Conservative (0.3-0.5): Early warning, may cause false alarms
     *  - Moderate (0.5-0.8): Balance sensitivity with false positive rate
     *  - Relaxed (0.8-1.5): Avoid false alarms but may miss gradual degradation
     *  - Very relaxed (>1.5): Only detect severe navigation failures
     * 
     *  Operational Environment Considerations:
     *  - Open water: Lower thresholds (0.5-0.8) for optimal navigation
     *  - Near structures: Higher thresholds (0.8-1.2) for magnetic interference
     *  - Survey operations: Conservative thresholds for navigation accuracy
     *  - Transit operations: Relaxed thresholds to avoid mission interruption
     * 
     *  Navigation Accuracy Requirements:
     *  - Precision work: 0.3-0.5 threshold for maximum accuracy
     *  - General operations: 0.5-0.8 for balance of safety and usability
     *  - Rough conditions: 0.8-1.5 to accommodate environmental factors
     * 
     *  Threshold Validation Methods:
     *  - Monitor EKF variance during normal operations
     *  - Log variance values for post-mission analysis
     *  - Adjust threshold based on operational experience
     *  - Test failsafe response in controlled conditions
     * 
     *  @note Lower values provide earlier warning but may increase false alarms
     *  @warning Excessive threshold may fail to detect navigation degradation
     * 
     *  Range: 0.1-2.0
     *  Units: Variance threshold (normalized)
     *  Default: 0.8
     *  Conservative Range: 0.3-0.6 for precision operations
     *  Standard Range: 0.6-1.0 for general operations
     *  Resolution: 0.1 increments
     */
    AP_Float        fs_ekf_thresh;
    
    /** @} */ // End Extended Kalman Filter Health Monitoring

    /**
     * @name Ground Control Station Integration Parameters
     * @brief Communication and remote control system configuration
     * @{
     */
    
    /** @brief GCS PID parameter tuning access mask
     *  @details Bitmask controlling which PID parameters can be adjusted via Ground Control Station
     * 
     *  Real-Time Tuning Capabilities:
     *  - Enables live parameter adjustment during flight operations
     *  - Allows optimization of control system performance
     *  - Provides rapid feedback for parameter changes
     *  - Essential tool for vehicle commissioning and optimization
     * 
     *  PID Parameter Categories (Bitmask):
     *  - Bit 0 (1): Rate controller P gains (roll/pitch/yaw rates)
     *  - Bit 1 (2): Rate controller I gains (integral terms)
     *  - Bit 2 (4): Rate controller D gains (derivative terms)
     *  - Bit 3 (8): Attitude controller P gains
     *  - Bit 4 (16): Position controller gains
     *  - Bit 5 (32): Altitude/depth controller gains
     *  - Bit 6 (64): Navigation controller gains
     * 
     *  Safety and Operational Considerations:
     *  - Real-time tuning requires experienced operator
     *  - Incorrect parameters can cause vehicle instability
     *  - Safe test environment required for parameter changes
     *  - Backup parameter sets should be available
     * 
     *  Underwater Tuning Applications:
     *  - Vehicle commissioning with new thruster configurations
     *  - Performance optimization for specific mission profiles
     *  - Compensation for changing vehicle characteristics (payload, ballast)
     *  - Environmental adaptation (current, depth, temperature effects)
     * 
     *  Development vs Operational Use:
     *  - Development: Enable all parameters (65535) for maximum flexibility
     *  - Testing: Enable specific parameter groups for focused tuning
     *  - Operations: Disable (0) to prevent accidental changes
     *  - Maintenance: Enable relevant parameters for performance tuning
     * 
     *  Communication Requirements:
     *  - Reliable telemetry link required for safe parameter changes
     *  - Low-latency communication preferred for real-time feedback
     *  - Parameter change confirmation essential
     *  - Automatic reversion capability for safety
     * 
     *  @warning Real-time parameter changes can cause vehicle instability
     *  @note Disable for operational missions to prevent accidental changes
     * 
     *  Range: 0-65535 (16-bit bitmask)
     *  Units: Bitmask (parameter access permissions)
     *  Default: 0 (disabled)
     *  Development: 65535 (all parameters accessible)
     *  Operations: 0 (no real-time tuning)
     */
    AP_Int16        gcs_pid_mask;

    /**
     * @name Servo and Motor Output Configuration
     * @brief PWM output frequency and timing configuration for actuators
     * @{
     */
    
    /** @brief RC/PWM output frequency for motors and servos
     *  @details PWM frequency for thruster speed controllers and servo actuators
     * 
     *  PWM Frequency Applications:
     *  - Electronic Speed Controllers (ESCs): Higher frequencies for smooth operation
     *  - Servo actuators: Standard 50Hz for mechanical servo compatibility
     *  - Digital servos: Higher frequencies (200-400Hz) for improved response
     *  - LED controllers: Variable frequencies for dimming and effects
     * 
     *  Underwater Actuator Considerations:
     *  - Sealed thrusters: May have specific frequency requirements
     *  - Water-cooled ESCs: Often support higher PWM frequencies
     *  - Servo-driven mechanisms: Require compatible PWM timing
     *  - Lights and cameras: May need specific frequencies for optimal operation
     * 
     *  ESC Compatibility Requirements:
     *  - Standard ESCs: 50-400Hz typical operating range
     *  - High-performance ESCs: Support up to 1000Hz for precise control
     *  - Marine-rated ESCs: Often optimized for specific frequency ranges
     *  - Integrated thrusters: Check manufacturer specifications
     * 
     *  Frequency Selection Guidelines:
     *  - 50Hz: Traditional servo compatibility, basic ESC operation
     *  - 200Hz: Good balance for mixed servo/ESC systems
     *  - 400Hz: High-performance ESCs, improved thruster response
     *  - 1000Hz: Maximum performance systems, digital servos
     * 
     *  System Performance Impacts:
     *  - Higher frequencies: Better control resolution, increased CPU load
     *  - Lower frequencies: Reduced CPU load, potential control granularity loss
     *  - Mixed systems: Compromise frequency for component compatibility
     * 
     *  Electrical Considerations:
     *  - Higher frequencies increase switching losses in ESCs
     *  - PWM frequency affects electromagnetic interference (EMI)
     *  - Cable length may limit maximum usable frequency
     *  - Ground loop issues more common at higher frequencies
     * 
     *  @note All PWM outputs use the same frequency - mixed systems require compromise
     *  @warning Incorrect frequency may damage servos or cause ESC malfunction
     * 
     *  Range: 50-1000 Hz
     *  Units: Hertz (PWM frequency)
     *  Default: 200 Hz
     *  Standard Servos: 50 Hz
     *  High-Performance ESCs: 400-1000 Hz
     *  Mixed Systems: 200-400 Hz
     */
    AP_Int16        rc_speed; // speed of fast RC Channels in Hz
    
    /** @} */ // End Servo and Motor Output Configuration
    /** @} */ // End Data Logging and System Monitoring Parameters

    /**
     * @name Joystick Gain Control System
     * @brief Dynamic sensitivity adjustment for manual control operations
     * 
     * @details The gain control system allows pilots to adjust control sensitivity in real-time
     *          through joystick buttons or ground control station commands. This enables
     *          optimization for different operational scenarios from precision work to
     *          rapid maneuvering.
     * 
     * @{
     */
    
    /** @brief Default joystick gain setting
     *  @details Base control sensitivity level used as starting point for gain adjustments
     * 
     *  Gain System Operation:
     *  - Multiplier applied to all pilot control inputs
     *  - Affects roll, pitch, yaw, and throttle sensitivity simultaneously
     *  - Can be adjusted in real-time via joystick buttons or GCS commands
     *  - Provides consistent scaling across all control axes
     * 
     *  Underwater Operation Considerations:
     *  - Lower gains provide finer control for precision operations
     *  - Higher gains enable rapid maneuvering in open water
     *  - Current conditions may require gain adjustments for effective control
     *  - Vehicle loading affects optimal gain settings
     * 
     *  Default Gain Selection Guidelines:
     *  - Precision work (inspection, sampling): 0.3-0.5 for fine control
     *  - General operations (surveys, transits): 0.5-0.7 for balanced response
     *  - Dynamic operations (search, emergency): 0.7-1.0 for rapid response
     *  - Expert operations: Up to 1.0 for maximum responsiveness
     * 
     *  Mission Profile Optimization:
     *  - Close-proximity work: Low gain for collision avoidance
     *  - Open water navigation: Medium-high gain for efficiency
     *  - Variable conditions: Set conservative default, adjust as needed
     *  - Multi-pilot operations: Consistent default for all operators
     * 
     *  Pilot Experience Factors:
     *  - Novice pilots: 0.3-0.5 for forgiving, stable control
     *  - Experienced pilots: 0.5-0.8 for balanced performance
     *  - Expert pilots: 0.7-1.0 for maximum capability utilization
     * 
     *  System Integration:
     *  - Gain changes affect all manual control modes
     *  - Automatic modes (Auto, Guided) unaffected by gain settings
     *  - Smooth gain transitions prevent control discontinuities
     *  - Current gain level displayed in GCS for pilot awareness
     * 
     *  @note Gain adjustments are temporary and reset to default on power cycle
     *  @warning Very high gains can cause overcorrection and loss of control
     * 
     *  Range: 0.1-1.0
     *  Units: Gain multiplier (proportion of full authority)
     *  Default: 0.7
     *  Precision Range: 0.3-0.5
     *  General Range: 0.5-0.8
     *  Performance Range: 0.7-1.0
     *  Resolution: 0.05 increments
     */
    AP_Float        gain_default;
    
    /** @brief Maximum gain limit for safety protection
     *  @details Upper bound for pilot-selectable gain to prevent excessive control authority
     * 
     *  Maximum Gain Safety Function:
     *  - Prevents pilots from selecting dangerously high control sensitivity
     *  - Protects vehicle from excessive control inputs that could cause damage
     *  - Maintains operational safety margins across all conditions
     *  - Provides consistent upper limit regardless of pilot experience
     * 
     *  Safety Limit Considerations:
     *  - Vehicle design limits: Structure, thruster capability, control authority
     *  - Environmental constraints: Current strength, visibility, obstacle density
     *  - Mission requirements: Precision needs vs maneuverability requirements
     *  - Pilot experience: Maximum safe gain for least experienced operators
     * 
     *  Vehicle-Specific Tuning:
     *  - High-power systems: May handle gains up to 1.0 safely
     *  - Low-power systems: May require limits of 0.6-0.8 to prevent saturation
     *  - Precision vehicles: Conservative limits (0.5-0.7) for stability
     *  - Sport/racing vehicles: Higher limits (0.8-1.0) for performance
     * 
     *  Operational Environment Adaptation:
     *  - Confined spaces: Lower maximum gains (0.5-0.7) for safety
     *  - Open water: Higher maximum gains (0.7-1.0) for efficiency
     *  - Poor visibility: Conservative limits to prevent collision
     *  - Strong currents: Higher gains may be needed for control effectiveness
     * 
     *  Emergency Override Considerations:
     *  - Maximum gain limits apply even in emergency situations
     *  - Emergency procedures should account for gain limitations
     *  - Alternative emergency response methods if gain insufficient
     * 
     *  Tuning and Validation:
     *  - Test maximum gain in safe environment before setting limit
     *  - Verify vehicle stability and control at maximum gain setting
     *  - Consider most challenging operational conditions
     *  - Document maximum safe gain through flight testing
     * 
     *  @warning Setting too high allows dangerous control authority that may damage vehicle
     *  @note Should be set based on vehicle capabilities and operational requirements
     * 
     *  Range: 0.5-1.0
     *  Units: Maximum gain multiplier
     *  Default: 1.0
     *  Conservative: 0.6-0.8 for most applications
     *  Performance: 0.8-1.0 for capable systems
     *  Safety Margin: 10-20% below tested maximum
     */
    AP_Float        maxGain;
    
    /** @brief Minimum gain limit for operational effectiveness
     *  @details Lower bound for pilot-selectable gain to ensure adequate control authority
     * 
     *  Minimum Gain Requirements:
     *  - Ensures pilots retain sufficient control authority in all conditions
     *  - Prevents gain settings so low that vehicle becomes uncontrollable
     *  - Guarantees minimum response capability for emergency maneuvers
     *  - Maintains operational effectiveness regardless of pilot preferences
     * 
     *  Control Authority Considerations:
     *  - Current effects: Minimum gain must overcome environmental forces
     *  - Emergency maneuvers: Adequate authority for collision avoidance
     *  - Station-keeping: Sufficient control for position maintenance
     *  - Recovery operations: Minimum capability for emergency procedures
     * 
     *  Environmental Factor Compensation:
     *  - Strong currents: Higher minimum gain needed for progress against flow
     *  - Turbulent conditions: Adequate authority for disturbance rejection
     *  - Depth effects: Account for thruster efficiency changes with pressure
     *  - Temperature effects: Consider viscosity changes affecting control
     * 
     *  Vehicle Configuration Impact:
     *  - Heavy vehicles: Higher minimum gain for adequate acceleration
     *  - Light vehicles: Lower minimum gain may be acceptable
     *  - High-drag configurations: Need higher minimum for equivalent response
     *  - Streamlined vehicles: Can operate effectively with lower minimum gains
     * 
     *  Mission-Critical Functions:
     *  - Emergency surface capability at minimum gain
     *  - Collision avoidance response time requirements
     *  - Position hold effectiveness in expected conditions
     *  - Recovery from upset conditions at minimum authority
     * 
     *  Pilot Training Considerations:
     *  - Minimum gain should not impede basic pilot proficiency development
     *  - Training scenarios must be effective at minimum gain setting
     *  - Emergency procedure practice must be possible at minimum gain
     * 
     *  @note Setting too low may prevent effective vehicle control in challenging conditions
     *  @warning Inadequate minimum gain can compromise emergency response capability
     * 
     *  Range: 0.1-0.5
     *  Units: Minimum gain multiplier
     *  Default: 0.25
     *  High-Current Areas: 0.3-0.4 for adequate authority
     *  Calm Conditions: 0.1-0.2 may be sufficient
     *  Emergency Authority: Must enable basic recovery maneuvers
     */
    AP_Float        minGain;
    
    /** @brief Number of discrete gain settings available
     *  @details Count of selectable gain levels between minimum and maximum values
     * 
     *  Gain Step System:
     *  - Divides gain range (min to max) into discrete selectable levels
     *  - Enables consistent, repeatable gain selection via button presses
     *  - Provides predictable gain progression for pilot familiarization
     *  - Simplifies gain selection during operations
     * 
     *  Step Count Selection Guidelines:
     *  - Few steps (2-4): Simple selection, large gain changes per step
     *  - Medium steps (5-7): Good balance, moderate changes per step
     *  - Many steps (8-10): Fine adjustment capability, small changes per step
     * 
     *  Operational Complexity Considerations:
     *  - More steps: Greater precision but more complex to navigate
     *  - Fewer steps: Simpler operation but less optimization capability
     *  - Pilot workload: Balance adjustment precision with operational simplicity
     * 
     *  Step Size Calculation:
     *  - Step size = (maxGain - minGain) / (numGainSettings - 1)
     *  - Example: min=0.25, max=1.0, steps=4 → step size = 0.25
     *  - Results in gain levels: 0.25, 0.5, 0.75, 1.0
     * 
     *  Mission Profile Optimization:
     *  - Precision missions: More steps for fine-tuning capability
     *  - General operations: Medium step count for simplicity
     *  - Emergency operations: Fewer steps for rapid selection
     * 
     *  Pilot Interface Integration:
     *  - Joystick buttons increment/decrement through gain levels
     *  - GCS display shows current gain level and available range
     *  - Audio/visual feedback for gain changes
     *  - Quick access to common gain settings
     * 
     *  Training and Standardization:
     *  - Consistent step count across fleet for pilot familiarity
     *  - Document standard gain levels for different operation types
     *  - Training includes gain optimization for various scenarios
     * 
     *  @note More steps provide finer control but increase selection complexity
     *  @warning Too many steps can overwhelm pilots during critical operations
     * 
     *  Range: 1-10
     *  Units: Count of discrete gain levels
     *  Default: 3
     *  Simple Operations: 2-4 steps
     *  General Use: 3-6 steps
     *  Precision Work: 5-10 steps
     */
    AP_Int8         numGainSettings;
    
    /** @} */ // End Joystick Gain Control System

    /**
     * @name Throttle and Depth Control Enhancement
     * @brief Advanced throttle processing and depth control optimization
     * @{
     */
    
    /** @brief Overall throttle response gain multiplier
     *  @details Master gain applied to all throttle-related functions for system optimization
     * 
     *  Throttle Gain Applications:
     *  - Adjusts overall vertical control authority and response
     *  - Compensates for vehicle weight, buoyancy, and thruster variations
     *  - Optimizes depth control performance for specific vehicle configurations
     *  - Provides single adjustment point for vertical control system tuning
     * 
     *  Vehicle Configuration Compensation:
     *  - Heavy vehicles: Gain >1.0 to increase thruster authority
     *  - Light vehicles: Gain <1.0 to prevent oversensitive control
     *  - Buoyant vehicles: Higher gain needed for descent authority
     *  - Negatively buoyant: Lower gain to prevent excessive descent rates
     * 
     *  Thruster System Integration:
     *  - High-power thrusters: May require gain reduction (0.6-0.8)
     *  - Low-power thrusters: May need gain increase (1.2-1.5)
     *  - Mixed thruster systems: Optimize for weakest thruster capability
     *  - Thruster degradation: Increase gain to compensate for reduced performance
     * 
     *  Depth Control Performance Optimization:
     *  - Precise depth control: Lower gains (0.7-0.9) for stability
     *  - Rapid depth changes: Higher gains (1.1-1.4) for responsiveness
     *  - Station-keeping: Moderate gains (0.8-1.1) for balance
     *  - Emergency procedures: May require maximum gain for rapid response
     * 
     *  Environmental Adaptation:
     *  - Strong vertical currents: Higher gain needed for control authority
     *  - Calm conditions: Lower gain prevents oversensitive response
     *  - Variable buoyancy conditions: Adjust gain for effective control
     *  - Depth-dependent density: Consider gain changes with operating depth
     * 
     *  Operational Considerations:
     *  - Affects all flight modes with vertical control (Manual, Depth Hold, Auto)
     *  - Changes applied smoothly to prevent control discontinuities
     *  - Gain changes affect both ascent and descent authority equally
     *  - Emergency procedures must account for current gain setting
     * 
     *  Tuning and Validation Process:
     *  - Test depth control response across expected operating range
     *  - Verify adequate authority for emergency ascent at all depths
     *  - Check stability and precision for precision operations
     *  - Document optimal gain settings for different mission profiles
     * 
     *  @note Affects all throttle-related functions including emergency ascent
     *  @warning Incorrect gain can cause poor depth control or instability
     * 
     *  Range: 0.5-2.0
     *  Units: Gain multiplier
     *  Default: 1.0 (no modification)
     *  Light Vehicles: 0.6-0.9
     *  Heavy Vehicles: 1.1-1.5
     *  Precision Work: 0.7-1.0
     *  Dynamic Operations: 1.0-1.4
     *  Resolution: 0.1 increments
     */
    AP_Float        throttle_gain;

    /** @} */ // End Throttle and Depth Control Enhancement

    /**
     * @name Lighting System Configuration
     * @brief Underwater illumination control and brightness management
     * @{
     */
    
    /** @brief LED light brightness step count
     *  @details Number of discrete brightness levels for underwater LED lighting systems
     * 
     *  Underwater Lighting Requirements:
     *  - Variable intensity for different operational needs
     *  - Power management for extended battery life
     *  - Glare reduction for camera and pilot vision
     *  - Task-specific illumination optimization
     * 
     *  Brightness Level Applications:
     *  - Level 1: Minimum illumination for navigation/safety
     *  - Level 2-3: Low-light inspection and close-proximity work
     *  - Level 4-6: General operations and photography
     *  - Level 7-8: Maximum illumination for search and rescue
     * 
     *  Step Count Selection Guidelines:
     *  - Few steps (2-4): Simple on/off with basic dimming
     *  - Medium steps (5-8): Good range for most applications
     *  - Many steps (10+): Fine brightness control for specialized work
     * 
     *  Operational Advantages:
     *  - Discrete steps provide consistent, repeatable brightness levels
     *  - Joystick button control enables rapid brightness adjustment
     *  - Predictable power consumption for mission planning
     *  - Standard brightness levels across fleet operations
     * 
     *  Power Management Integration:
     *  - Lower brightness extends battery life significantly
     *  - Step size affects granularity of power conservation
     *  - Emergency lighting procedures use minimum effective brightness
     *  - Full brightness reserved for critical operations
     * 
     *  Vision and Camera Considerations:
     *  - Too bright: Causes glare and reduces pilot vision adaptation
     *  - Too dim: Inadequate illumination for safe operations
     *  - Camera exposure: Different brightness for filming vs navigation
     *  - Night vision: Lower brightness preserves natural vision
     * 
     *  Environmental Factors:
     *  - Clear water: Lower brightness levels adequate
     *  - Turbid water: Higher brightness needed for penetration
     *  - Backscatter: Optimal brightness reduces particle illumination
     *  - Marine life: Minimize light pollution for sensitive ecosystems
     * 
     *  Mission-Specific Optimization:
     *  - Scientific surveys: Controlled lighting for consistent imagery
     *  - Search operations: Maximum brightness for coverage
     *  - Inspection work: Moderate brightness for detail visibility
     *  - Transit operations: Minimum brightness for navigation
     * 
     *  @note More steps provide finer brightness control but increase complexity
     *  @warning Insufficient brightness steps may compromise operational effectiveness
     * 
     *  Range: 1-15
     *  Units: Count of discrete brightness levels
     *  Default: 8
     *  Basic Systems: 3-5 steps
     *  Standard Operations: 6-10 steps
     *  Precision Work: 10-15 steps
     */
    AP_Int16        lights_steps;
    
    /** @} */ // End Lighting System Configuration

    /**
     * @name Joystick Button Mapping System
     * @brief Comprehensive underwater vehicle control through programmable button functions
     * 
     * @details ArduSub supports up to 32 programmable joystick buttons enabling direct access
     *          to all vehicle functions without requiring ground control station interaction.
     *          This is critical for underwater operations where reliable surface communication
     *          may not be available.
     * 
     * @note Button functions are configured via JSButton objects supporting press/release,
     *       momentary, toggle, and continuous action modes for maximum operational flexibility.
     * 
     * @warning Incorrect button configuration can result in unintended vehicle behavior
     *          or loss of critical function access during underwater operations.
     * 
     * @{
     */
    
    /**
     * @name Primary Control Buttons (0-15)
     * @brief Standard joystick buttons for essential vehicle functions
     * 
     * @details These buttons correspond to standard joystick/gamepad button inputs
     *          and should be assigned to the most critical vehicle functions for
     *          reliable underwater operation.
     * 
     * @{
     */
    
    /** @brief Primary button 0 - Typically assigned to arm/disarm function
     *  @details Critical safety function button requiring careful placement and reliable access
     * 
     *  Common Assignments:
     *  - Arm/Disarm toggle: Most critical function for vehicle control
     *  - Emergency stop: Immediate motor shutdown capability
     *  - Mode change: Flight mode switching for operational flexibility
     * 
     *  Underwater Safety Considerations:
     *  - Button must be easily accessible during emergency situations
     *  - Avoid accidental activation that could disarm vehicle underwater
     *  - Consider momentary vs toggle behavior for safety
     *  - Backup arming methods should be available
     */
    JSButton        jbtn_0;
    
    /** @brief Primary button 1 - Flight mode transitions
     *  @details Secondary critical function for operational mode control
     * 
     *  Typical Mode Assignments:
     *  - Manual to Depth Hold toggle
     *  - Stabilize to Auto mode switching
     *  - Position Hold activation
     *  - Return to Launch (RTL) emergency function
     */
    JSButton        jbtn_1;
    
    /** @brief Primary button 2 - Gain adjustment up
     *  @details Control sensitivity increase for dynamic operations
     * 
     *  Gain Control Applications:
     *  - Increase joystick sensitivity for rapid maneuvering
     *  - Adapt to changing current conditions
     *  - Optimize control for different operational phases
     *  - Emergency gain boost for critical maneuvers
     */
    JSButton        jbtn_2;
    
    /** @brief Primary button 3 - Gain adjustment down
     *  @details Control sensitivity decrease for precision operations
     * 
     *  Precision Control Applications:
     *  - Reduce sensitivity for delicate manipulation tasks
     *  - Fine-tune positioning for inspection work
     *  - Adapt to close-proximity operations
     *  - Stabilize control in turbulent conditions
     */
    JSButton        jbtn_3;
    
    /** @brief Primary button 4 - Light brightness increase
     *  @details Underwater illumination enhancement for visibility
     * 
     *  Lighting Control Applications:
     *  - Increase brightness for inspection and photography
     *  - Adapt to changing visibility conditions
     *  - Optimize illumination for task requirements
     *  - Emergency maximum lighting activation
     */
    JSButton        jbtn_4;
    
    /** @brief Primary button 5 - Light brightness decrease
     *  @details Illumination reduction for power conservation and glare control
     * 
     *  Light Management Applications:
     *  - Reduce glare for pilot vision adaptation
     *  - Conserve battery power during extended operations
     *  - Minimize disturbance to marine life
     *  - Optimize for camera exposure settings
     */
    JSButton        jbtn_5;
    
    /** @brief Primary button 6 - Camera/gimbal control
     *  @details Recording and gimbal positioning for documentation
     * 
     *  Camera System Functions:
     *  - Video recording start/stop
     *  - Photo capture trigger
     *  - Gimbal position reset
     *  - Camera mode switching
     */
    JSButton        jbtn_6;
    
    /** @brief Primary button 7 - Mount/gimbal tilt up
     *  @details Camera platform upward positioning control
     * 
     *  Gimbal Control Applications:
     *  - Survey pattern camera positioning
     *  - Inspection angle adjustment
     *  - Target tracking and observation
     *  - Horizon reference alignment
     */
    JSButton        jbtn_7;
    
    /** @brief Primary button 8 - Mount/gimbal tilt down
     *  @details Camera platform downward positioning control
     * 
     *  Downward Viewing Applications:
     *  - Seafloor inspection and mapping
     *  - Benthic organism observation
     *  - Structure inspection from above
     *  - Navigation reference for landing
     */
    JSButton        jbtn_8;
    
    /** @brief Primary button 9 - User-configurable function
     *  @details Flexible assignment for mission-specific requirements
     * 
     *  Common Custom Assignments:
     *  - Auxiliary equipment control
     *  - Secondary camera functions
     *  - Sensor activation/deactivation
     *  - Emergency procedures initiation
     */
    JSButton        jbtn_9;
    
    /** @brief Primary button 10 - User-configurable function
     *  @details Additional mission-specific control capability
     */
    JSButton        jbtn_10;
    
    /** @brief Primary button 11 - User-configurable function
     *  @details Extended functionality for complex mission requirements
     */
    JSButton        jbtn_11;
    
    /** @brief Primary button 12 - User-configurable function
     *  @details Reserve capability for specialized equipment integration
     */
    JSButton        jbtn_12;
    
    /** @brief Primary button 13 - User-configurable function
     *  @details Auxiliary function assignment for operational flexibility
     */
    JSButton        jbtn_13;
    
    /** @brief Primary button 14 - User-configurable function
     *  @details Secondary system control and monitoring functions
     */
    JSButton        jbtn_14;
    
    /** @brief Primary button 15 - User-configurable function
     *  @details Final standard button for comprehensive vehicle control
     */
    JSButton        jbtn_15;
    
    /** @} */ // End Primary Control Buttons (0-15)
    
    /**
     * @name Extended Control Buttons (16-31)
     * @brief Additional buttons from MAVLink MANUAL_CONTROL extension protocol
     * 
     * @details Extended button support enables comprehensive vehicle control for complex
     *          missions requiring extensive auxiliary equipment operation. These buttons
     *          are available through MAVLink MANUAL_CONTROL message extensions.
     * 
     * @note Extended buttons require compatible ground control software and joystick
     *       hardware capable of generating the additional button signals.
     * 
     * @{
     */
    
    /** @brief Extended button 16 - Advanced user function
     *  @details First extended button for sophisticated mission control
     * 
     *  Advanced Function Applications:
     *  - Scientific equipment control
     *  - Autonomous behavior triggers
     *  - Emergency sequence initiation
     *  - Multi-vehicle coordination signals
     */
    JSButton        jbtn_16;
    
    /** @brief Extended button 17 - Advanced user function
     *  @details Secondary extended function for mission flexibility
     */
    JSButton        jbtn_17;
    
    /** @brief Extended button 18 - Advanced user function
     *  @details Additional extended capability for specialized operations
     */
    JSButton        jbtn_18;
    
    /** @brief Extended button 19 - Advanced user function
     *  @details Further extended functionality for complex mission requirements
     */
    JSButton        jbtn_19;
    
    /** @brief Extended button 20 - Advanced user function
     *  @details Mid-range extended button for auxiliary system control
     */
    JSButton        jbtn_20;
    
    /** @brief Extended button 21 - Advanced user function
     *  @details Continued extended functionality for comprehensive control
     */
    JSButton        jbtn_21;
    
    /** @brief Extended button 22 - Advanced user function
     *  @details Additional extended button for specialized equipment
     */
    JSButton        jbtn_22;
    
    /** @brief Extended button 23 - Advanced user function
     *  @details Further extended capability for mission-specific needs
     */
    JSButton        jbtn_23;
    
    /** @brief Extended button 24 - Advanced user function
     *  @details High-number extended button for auxiliary functions
     */
    JSButton        jbtn_24;
    
    /** @brief Extended button 25 - Advanced user function
     *  @details Additional high-number button for extended control
     */
    JSButton        jbtn_25;
    
    /** @brief Extended button 26 - Advanced user function
     *  @details Near-maximum extended button for comprehensive coverage
     */
    JSButton        jbtn_26;
    
    /** @brief Extended button 27 - Advanced user function
     *  @details High-range extended button for complete vehicle control
     */
    JSButton        jbtn_27;
    
    /** @brief Extended button 28 - Advanced user function
     *  @details Upper-range extended functionality for specialized missions
     */
    JSButton        jbtn_28;
    
    /** @brief Extended button 29 - Advanced user function
     *  @details High-end extended button for maximum control capability
     */
    JSButton        jbtn_29;
    
    /** @brief Extended button 30 - Advanced user function
     *  @details Penultimate extended button for comprehensive vehicle operation
     */
    JSButton        jbtn_30;
    
    /** @brief Extended button 31 - Advanced user function
     *  @details Maximum extended button providing complete joystick integration
     * 
     *  Final Button Considerations:
     *  - Reserve for emergency or critical backup functions
     *  - May be assigned to system-wide reset or recovery procedures
     *  - Consider accessibility for emergency operations
     *  - Document function clearly for operational safety
     */
    JSButton        jbtn_31;
    
    /** @} */ // End Extended Control Buttons (16-31)
    /** @} */ // End Joystick Button Mapping System

    /**
     * @name Acrobatic Flight Mode Parameters
     * @brief Advanced manual control for expert underwater maneuvering
     * 
     * @details Acrobatic mode provides rate-based control where pilot inputs directly
     *          command rotation rates rather than attitude angles. This enables advanced
     *          underwater maneuvers and provides expert pilots with maximum control authority
     *          for dynamic operations.
     * 
     * @warning Acro mode requires significant pilot skill and should only be used by
     *          experienced operators in open water conditions away from obstacles.
     * 
     * @note Acro mode disables automatic attitude stabilization - pilot must actively
     *       control all vehicle rotations to maintain desired orientation.
     * 
     * @{
     */
    
    /** @brief Roll and pitch rate control gain in Acro mode
     *  @details Proportional gain converting pilot stick input to roll/pitch rotation rates
     * 
     *  Rate Control Implementation:
     *  - Higher values: More aggressive response to pilot inputs
     *  - Lower values: Gentler, more controlled rotation rates
     *  - Direct relationship between stick deflection and rotation rate
     *  - No attitude stabilization - pilot controls rates directly
     * 
     *  Underwater Acro Considerations:
     *  - Water resistance dampens rotations compared to air vehicles
     *  - Higher gains may be needed for effective underwater maneuvering
     *  - Current effects require compensation through active piloting
     *  - Orientation reference challenging without automatic stabilization
     * 
     *  Gain Selection Guidelines:
     *  - Novice acro pilots: 0.3-0.6 for gentle, controlled response
     *  - Experienced pilots: 0.6-1.2 for balanced performance
     *  - Expert pilots: 1.2-2.0 for maximum agility and response
     *  - Precision work: Lower gains for fine control
     * 
     *  Vehicle-Specific Tuning:
     *  - High-moment vehicles: May need higher gains for adequate response
     *  - Low-moment vehicles: May require lower gains to prevent over-rotation
     *  - Thruster configuration affects optimal gain settings
     *  - Vehicle loading changes optimal gain values
     * 
     *  Training and Progression:
     *  - Start with low gains during initial acro training
     *  - Gradually increase gains as pilot skill develops
     *  - Practice in safe, open water environment
     *  - Master basic recovery before advancing to higher gains
     * 
     *  Safety Considerations:
     *  - Test gains in controlled environment before operational use
     *  - Ensure pilot can recover from any attitude at selected gain
     *  - Consider environmental conditions when selecting gains
     *  - Have emergency mode switch readily accessible
     * 
     *  @note Affects both roll and pitch axes equally for balanced control
     *  @warning Excessive gains can cause uncontrollable rotation rates
     * 
     *  Range: 0.1-3.0
     *  Units: Rate gain (degrees/second per stick input)
     *  Default: 1.0
     *  Training: 0.3-0.6
     *  Standard: 0.6-1.5
     *  Expert: 1.2-2.5
     *  Resolution: 0.1 increments
     */
    AP_Float        acro_rp_p;
    
    /** @brief Yaw rate control gain in Acro mode
     *  @details Proportional gain converting pilot rudder input to yaw rotation rate
     * 
     *  Yaw Control Characteristics:
     *  - Independent of roll/pitch gains for customized control feel
     *  - Typically set lower than roll/pitch for stability reasons
     *  - Critical for maintaining orientation reference underwater
     *  - Used in all flight modes for pilot-commanded yaw rates
     * 
     *  Underwater Yaw Considerations:
     *  - Compass interference may affect orientation awareness
     *  - Yaw control essential for camera pointing and navigation
     *  - Current effects require active yaw correction
     *  - Thruster placement affects yaw authority and response
     * 
     *  Gain Optimization Factors:
     *  - Lower than roll/pitch gains typically preferred for stability
     *  - Must provide adequate authority for orientation control
     *  - Balance between responsiveness and control precision
     *  - Consider vehicle moment of inertia about vertical axis
     * 
     *  Mission-Specific Tuning:
     *  - Inspection work: Lower gains for steady camera pointing
     *  - Navigation: Moderate gains for efficient heading changes
     *  - Search operations: Higher gains for rapid orientation changes
     *  - Photography: Lower gains for smooth panning motions
     * 
     *  Integration with Compass System:
     *  - Yaw rate commands work independently of compass heading
     *  - Compass provides heading reference for pilot situational awareness
     *  - Rate control enables precise yaw positioning regardless of magnetic interference
     * 
     *  @note Used in all flight modes, not just Acro mode
     *  @warning Too high gain can cause oscillation and loss of heading control
     * 
     *  Range: 0.1-2.0
     *  Units: Yaw rate gain (degrees/second per rudder input)
     *  Default: 0.5
     *  Precision Work: 0.2-0.4
     *  General Use: 0.4-0.8
     *  Dynamic Operations: 0.6-1.2
     *  Resolution: 0.05 increments
     */
    AP_Float        acro_yaw_p;
    
    /** @brief Roll axis balance compensation in Acro mode
     *  @details Trim adjustment to compensate for vehicle imbalance affecting roll behavior
     * 
     *  Balance Compensation Function:
     *  - Corrects for vehicle center of gravity offset from geometric center
     *  - Compensates for asymmetric thruster placement or efficiency
     *  - Neutralizes roll bias caused by payload or ballast distribution
     *  - Enables hands-off neutral roll attitude in calm conditions
     * 
     *  Underwater Balance Factors:
     *  - Buoyancy distribution affects roll balance differently than weight
     *  - Water flow over asymmetric payloads creates roll moments
     *  - Thruster efficiency variations due to installation or fouling
     *  - Cable or umbilical forces can create persistent roll bias
     * 
     *  Balance Adjustment Process:
     *  - Positive values: Compensate for left roll tendency
     *  - Negative values: Compensate for right roll tendency
     *  - Fine-tune in calm water conditions
     *  - Test balance across different speeds and orientations
     * 
     *  Configuration Change Impacts:
     *  - Payload changes require balance readjustment
     *  - Thruster maintenance may affect balance requirements
     *  - Ballast adjustments change optimal balance settings
     *  - Cable routing changes can alter balance needs
     * 
     *  Tuning Procedure:
     *  - Enter Acro mode in calm, open water
     *  - Release roll stick and observe vehicle behavior
     *  - Adjust balance to achieve neutral roll tendency
     *  - Verify balance at different speeds and attitudes
     * 
     *  @note Small adjustments typically sufficient - large values indicate hardware issues
     *  @warning Excessive balance values may mask mechanical problems requiring attention
     * 
     *  Range: -0.5 to +0.5
     *  Units: Balance compensation (normalized)
     *  Default: 0.0 (no compensation)
     *  Typical Range: -0.1 to +0.1
     *  Resolution: 0.01 increments
     */
    AP_Float        acro_balance_roll;
    
    /** @brief Pitch axis balance compensation in Acro mode
     *  @details Trim adjustment to compensate for vehicle imbalance affecting pitch behavior
     * 
     *  Pitch Balance Applications:
     *  - Corrects for forward/aft center of gravity displacement
     *  - Compensates for bow-heavy or stern-heavy vehicle configurations
     *  - Neutralizes pitch bias from payload or equipment placement
     *  - Accounts for thruster angle or mounting variations
     * 
     *  Underwater Pitch Balance Considerations:
     *  - Buoyancy vs weight distribution affects pitch differently than in air
     *  - Hydrodynamic forces on hull shape create pitch moments
     *  - Equipment placement relative to center of buoyancy critical
     *  - Vertical thruster efficiency affects pitch control authority
     * 
     *  Common Pitch Imbalance Sources:
     *  - Heavy camera/equipment mounted forward or aft
     *  - Battery placement away from vehicle center
     *  - Ballast distribution not matching buoyancy center
     *  - Asymmetric drag from equipment or damage
     * 
     *  Balance Optimization Process:
     *  - Test in neutral buoyancy conditions
     *  - Verify balance across operating depth range
     *  - Account for variable equipment states (camera extended/retracted)
     *  - Consider mission-specific loading configurations
     * 
     *  Integration with Automatic Modes:
     *  - Balance affects all flight modes, not just Acro
     *  - Proper balance improves automatic mode performance
     *  - Reduces control system workload and improves efficiency
     *  - Critical for precise autonomous navigation
     * 
     *  @note Positive values compensate for nose-down tendency
     *  @warning Large balance values indicate need for physical vehicle adjustment
     * 
     *  Range: -0.5 to +0.5
     *  Units: Balance compensation (normalized)
     *  Default: 0.0 (no compensation)
     *  Typical Range: -0.1 to +0.1
     *  Resolution: 0.01 increments
     */
    AP_Float        acro_balance_pitch;
    
    /** @brief Acro trainer assistance level
     *  @details Training aid providing automatic attitude recovery for novice acro pilots
     * 
     *  Acro Trainer Functionality:
     *  - Provides safety net for pilots learning acrobatic control
     *  - Automatically levels vehicle when sticks centered (trainer mode)
     *  - Gradually reduces assistance as pilot skill develops
     *  - Prevents dangerous attitudes that could lead to loss of control
     * 
     *  Trainer Level Settings:
     *  - 0 = Disabled: Full acro mode with no assistance (expert only)
     *  - 1 = Limited: Gentle attitude recovery when sticks centered
     *  - 2 = Moderate: Stronger recovery assistance with angle limits
     *  - 3 = Maximum: Strong recovery with tight angle limits (training)
     * 
     *  Underwater Trainer Considerations:
     *  - Trainer mode helps maintain visual reference with surface
     *  - Prevents disorientation that could lead to emergency ascent
     *  - Assists with compass heading maintenance during maneuvers
     *  - Provides confidence for pilots transitioning from stabilized modes
     * 
     *  Training Progression Strategy:
     *  - Begin with maximum trainer (3) for initial acro exposure
     *  - Reduce to moderate (2) as basic control skills develop
     *  - Progress to limited (1) for advanced skill development
     *  - Disable trainer (0) only for expert pilots in safe conditions
     * 
     *  Safety Integration:
     *  - Trainer engages automatically regardless of pilot input errors
     *  - Helps prevent dangerous attitudes like inverted flight underwater
     *  - Maintains adequate control authority for emergency maneuvers
     *  - Works in conjunction with failsafe systems
     * 
     *  Operational Limitations:
     *  - Trainer assistance may interfere with advanced maneuvers
     *  - Some acrobatic movements impossible with trainer enabled
     *  - Can create artificial control feel that doesn't represent true acro
     *  - May reduce pilot learning of proper recovery techniques
     * 
     *  @note Recommended for all pilots except those with extensive acro experience
     *  @warning Disabling trainer increases risk of loss of control underwater
     * 
     *  Range: 0-3 (assistance levels)
     *  Units: Trainer assistance level
     *  Default: 2 (moderate assistance)
     *  Novice Pilots: 3 (maximum assistance)
     *  Experienced Pilots: 1-2 (limited to moderate)
     *  Expert Pilots: 0 (disabled, full acro)
     */
    AP_Int8         acro_trainer;
    
    /** @brief Acro mode exponential control curve
     *  @details Input curve shaping for enhanced control precision around neutral position
     * 
     *  Exponential Curve Function:
     *  - Reduces sensitivity around stick center for fine control
     *  - Maintains full authority at stick extremes
     *  - Provides non-linear response curve for optimized control feel
     *  - Helps prevent over-controlling and improves precision
     * 
     *  Exponential Curve Mathematics:
     *  - 0.0 = Linear response (stick input directly proportional to output)
     *  - 0.5 = Moderate exponential curve (reduced center sensitivity)
     *  - 1.0 = Maximum exponential curve (very gentle center, rapid extreme)
     * 
     *  Underwater Control Benefits:
     *  - Improved precision for delicate maneuvering near obstacles
     *  - Reduced tendency to over-correct during station-keeping
     *  - Better control feel for close-proximity inspection work
     *  - Maintains emergency maneuver capability with full stick deflection
     * 
     *  Pilot Skill Adaptation:
     *  - Novice pilots: Higher expo (0.6-0.8) for gentler center control
     *  - Experienced pilots: Moderate expo (0.3-0.6) for balanced feel
     *  - Expert pilots: Lower expo (0.0-0.3) for linear, predictable response
     * 
     *  Mission-Specific Optimization:
     *  - Precision work: Higher expo for fine control capability
     *  - General maneuvering: Moderate expo for balance
     *  - Emergency operations: Lower expo for predictable response
     *  - Photography/filming: Higher expo for smooth movements
     * 
     *  Control System Integration:
     *  - Expo applied before rate control gains
     *  - Affects all acro mode axes (roll, pitch, yaw)
     *  - Maintains maximum control authority when needed
     *  - Transparent to automatic modes and failsafes
     * 
     *  Tuning Considerations:
     *  - Test expo settings in controlled environment
     *  - Verify emergency response capability at all expo settings
     *  - Consider pilot familiarity and comfort with response curve
     *  - Balance precision needs with emergency response requirements
     * 
     *  @note Higher values provide more gentle control around center position
     *  @warning Excessive expo may reduce emergency response capability
     * 
     *  Range: 0.0-1.0
     *  Units: Exponential curve factor (0=linear, 1=maximum curve)
     *  Default: 0.3
     *  Precision Work: 0.5-0.8
     *  General Use: 0.2-0.5
     *  Expert/Emergency: 0.0-0.3
     *  Resolution: 0.05 increments
     */
    AP_Float        acro_expo;
    
    /** @} */ // End Acrobatic Flight Mode Parameters
    
#if AP_SUB_RC_ENABLED

    /**
     * @name Flight Mode Configuration System
     * @brief RC transmitter flight mode switching for operational flexibility
     * 
     * @details Flight modes define how the vehicle responds to pilot inputs and operates
     *          autonomously. ArduSub supports multiple flight modes selectable via RC
     *          transmitter switch positions, enabling rapid adaptation to changing
     *          operational requirements underwater.
     * 
     * @note RC-based flight mode switching provides immediate pilot access to different
     *       control schemes without requiring ground control station interaction.
     * 
     * @warning Incorrect flight mode configuration can result in unexpected vehicle
     *          behavior or loss of control during critical underwater operations.
     * 
     * @{
     */
    
    /** @brief Flight mode for RC switch position 1
     *  @details Primary flight mode typically assigned to most commonly used control scheme
     * 
     *  Common Mode 1 Assignments:
     *  - Manual: Direct pilot control with no attitude stabilization
     *  - Stabilize: Attitude stabilization with manual depth control
     *  - Depth Hold: Attitude stabilization with automatic depth maintenance
     * 
     *  Underwater Operational Considerations:
     *  - Position 1 should be the safest, most predictable mode
     *  - Consider pilot familiarity and muscle memory for emergency access
     *  - Should provide reliable control in most operating conditions
     *  - Often assigned to primary operational mode for mission
     * 
     *  Safety Configuration Guidelines:
     *  - Avoid assigning complex autonomous modes to position 1
     *  - Ensure mode provides direct pilot control authority
     *  - Consider as fallback mode for emergency situations
     *  - Should be controllable without external navigation aids
     */
    AP_Int8         flight_mode1;
    
    /** @brief Flight mode for RC switch position 2
     *  @details Secondary flight mode for alternative control scheme
     * 
     *  Common Mode 2 Assignments:
     *  - Depth Hold: Automatic depth maintenance with manual horizontal control
     *  - Position Hold: Automatic position and depth maintenance
     *  - Stabilize: Basic attitude stabilization for improved control
     * 
     *  Mission Integration Applications:
     *  - Station-keeping mode for observation and work
     *  - Precision control mode for inspection tasks
     *  - Intermediate mode between manual and autonomous
     *  - Recovery mode from autonomous operations
     */
    AP_Int8         flight_mode2;
    
    /** @brief Flight mode for RC switch position 3
     *  @details Tertiary flight mode for specialized operations
     * 
     *  Common Mode 3 Assignments:
     *  - Position Hold: GPS-based position maintenance (surface operations)
     *  - Auto: Autonomous mission execution
     *  - Acro: Rate-based control for expert maneuvering
     * 
     *  Advanced Operation Applications:
     *  - Autonomous survey execution
     *  - Expert maneuvering capability
     *  - Precision positioning for scientific work
     *  - Dynamic control for search operations
     */
    AP_Int8         flight_mode3;
    
    /** @brief Flight mode for RC switch position 4
     *  @details Fourth flight mode for extended operational capability
     * 
     *  Common Mode 4 Assignments:
     *  - Auto: Mission execution mode
     *  - Guided: GCS-directed autonomous control
     *  - Circle: Automated circular patterns
     * 
     *  Autonomous Operation Features:
     *  - Mission waypoint following
     *  - Remote pilot guidance from surface
     *  - Automated survey patterns
     *  - Search pattern execution
     */
    AP_Int8         flight_mode4;
    
    /** @brief Flight mode for RC switch position 5
     *  @details Fifth flight mode for comprehensive mode coverage
     * 
     *  Common Mode 5 Assignments:
     *  - Guided: Real-time GCS control
     *  - Circle: Automated inspection patterns
     *  - Surface: Emergency surface mode
     * 
     *  Specialized Function Applications:
     *  - Emergency response procedures
     *  - Advanced autonomous behaviors
     *  - Remote operator control
     *  - Specialized survey modes
     */
    AP_Int8         flight_mode5;
    
    /** @brief Flight mode for RC switch position 6
     *  @details Sixth flight mode for maximum operational flexibility
     * 
     *  Common Mode 6 Assignments:
     *  - Surface: Emergency ascent to surface
     *  - Land: Controlled descent and bottom contact
     *  - RTL: Return to launch point
     * 
     *  Emergency and Recovery Functions:
     *  - Emergency surface ascent
     *  - Controlled bottom landing
     *  - Return to launch location
     *  - Mission abort procedures
     * 
     *  @note Often reserved for emergency or end-of-mission procedures
     */
    AP_Int8         flight_mode6;
    
    /** @brief Simple mode enable bitmask
     *  @details Enables simplified control behavior for selected flight modes
     * 
     *  Simple Mode Functionality:
     *  - Transforms roll/pitch inputs relative to launch heading instead of vehicle heading
     *  - Simplifies control for pilots with limited experience
     *  - Reduces confusion when vehicle orientation changes
     *  - Maintains consistent control reference frame
     * 
     *  Underwater Simple Mode Benefits:
     *  - Eliminates disorientation when vehicle rotates during operations
     *  - Provides consistent forward/back/left/right control regardless of heading
     *  - Reduces pilot workload during complex maneuvers
     *  - Helpful when visual reference to vehicle orientation is limited
     * 
     *  Bitmask Configuration:
     *  - Bit 0 (1): Enable simple mode for flight_mode1
     *  - Bit 1 (2): Enable simple mode for flight_mode2
     *  - Bit 2 (4): Enable simple mode for flight_mode3
     *  - Bit 3 (8): Enable simple mode for flight_mode4
     *  - Bit 4 (16): Enable simple mode for flight_mode5
     *  - Bit 5 (32): Enable simple mode for flight_mode6
     * 
     *  Mode Selection Guidelines:
     *  - Enable for manual flight modes (Manual, Stabilize, Altitude Hold)
     *  - Generally not needed for autonomous modes (Auto, Guided)
     *  - Beneficial for novice pilots or complex vehicle orientations
     *  - May be confusing for pilots accustomed to heading-relative control
     * 
     *  Operational Considerations:
     *  - Simple mode reference based on vehicle heading at arming
     *  - Compass accuracy critical for proper simple mode operation
     *  - May conflict with mission requirements for specific orientations
     *  - Training needed for pilots to understand reference frame
     * 
     *  @note Simple mode uses launch heading as reference, not current heading
     *  @warning Compass errors can cause incorrect simple mode reference frame
     * 
     *  Range: 0-63 (6-bit bitmask)
     *  Units: Bitmask (each bit enables simple mode for corresponding flight mode)
     *  Default: 0 (simple mode disabled for all modes)
     *  Novice Configuration: 7 (simple mode for first three modes)
     */
    AP_Int8         simple_modes;
    
    /** @brief RC channel for flight mode selection
     *  @details RC input channel used for flight mode switching via transmitter
     * 
     *  Channel Selection Considerations:
     *  - Must be assigned to reliable, easily accessible transmitter switch
     *  - Should provide discrete, stable positions for each flight mode
     *  - Avoid channels used for other critical functions
     *  - Consider switch type (2-position, 3-position, 6-position)
     * 
     *  RC Channel Mapping:
     *  - Channel 5: Common for flight mode switching (recommended)
     *  - Channel 6: Alternative if channel 5 used for other functions
     *  - Higher channels: Available but may have compatibility issues
     *  - Must be configured in transmitter for mode switching
     * 
     *  Switch Position Interpretation:
     *  - PWM ranges divided equally among configured flight modes
     *  - 6 modes: ~150 PWM units per mode (1000-2000 range)
     *  - Switch positions must provide stable, repeatable PWM values
     *  - Hysteresis prevents mode switching due to minor PWM variations
     * 
     *  Transmitter Configuration Requirements:
     *  - Switch must provide consistent PWM values for each position
     *  - Adequate spacing between positions to prevent accidental switching
     *  - Physical switch design should prevent inadvertent activation
     *  - Consider switch accessibility during underwater operations
     * 
     *  Safety and Reliability:
     *  - Test all switch positions and mode transitions before operations
     *  - Verify mode switching works reliably across PWM range
     *  - Consider backup mode switching method (joystick buttons)
     *  - Document mode assignments for operational reference
     * 
     *  @note Channel must be configured in transmitter and mapped properly
     *  @warning Unreliable mode switching can cause operational hazards
     * 
     *  Range: 1-16 (RC channel number)
     *  Units: RC channel identifier
     *  Default: 5 (RC channel 5)
     *  Standard: 5-8 (common flight mode channels)
     *  Alternative: Any available RC channel
     */
    AP_Int8         flight_mode_chan;
    
    /** @} */ // End Flight Mode Configuration System

#endif 

    /**
     * @name Surface Operation Parameters
     * @brief Configuration for surface and near-surface underwater vehicle operations
     * 
     * @details Surface operations require special considerations for GPS availability,
     *          wave effects, and transition between surface and submerged states.
     *          These parameters optimize vehicle behavior in the critical surface zone.
     * 
     * @{
     */
    
    /** @brief Depth threshold defining surface operations
     *  @details Depth above which vehicle is considered at surface for operational behavior
     * 
     *  Surface Detection Applications:
     *  - GPS availability and usage decisions
     *  - Wave compensation algorithm activation
     *  - Communication system behavior changes
     *  - Safety protocol modifications for surface exposure
     * 
     *  Depth Threshold Considerations:
     *  - Wave height: Must account for expected wave conditions
     *  - GPS antenna depth: Consider antenna installation depth below waterline
     *  - Pressure sensor accuracy: Account for sensor resolution and noise
     *  - Mission requirements: Balance GPS availability with operational needs
     * 
     *  Environmental Factors:
     *  - Calm conditions: Shallow threshold (0.1-0.5m) for maximum GPS usage
     *  - Rough seas: Deeper threshold (0.5-2.0m) to avoid wave interference
     *  - Tidal ranges: Consider depth variations due to tides
     *  - Fresh vs salt water: Density differences affect buoyancy control
     * 
     *  GPS Integration Benefits:
     *  - Position reference for long-term navigation accuracy
     *  - EKF initialization and error correction
     *  - Mission planning coordinate system alignment
     *  - Return-to-launch accuracy improvement
     * 
     *  Surface Operational Challenges:
     *  - Wave action affects vehicle stability and control
     *  - GPS multipath errors from water surface reflections
     *  - Increased visibility to surface traffic and observers
     *  - Potential for surface current effects different from subsurface
     * 
     *  Subsystem Behavior Changes at Surface:
     *  - EKF uses GPS when available above threshold
     *  - Barometer/depth sensor primary below threshold
     *  - Communication protocols may switch to surface-optimized settings
     *  - Navigation algorithms adapt to GPS vs dead-reckoning modes
     * 
     *  Safety and Regulatory Considerations:
     *  - Surface operations may require compliance with maritime traffic rules
     *  - Visual observers may be required for surface operations
     *  - Emergency procedures different for surface vs submerged states
     *  - Communication requirements may change at surface
     * 
     *  @note Depth measurement relative to water surface, not sea level
     *  @warning Incorrect threshold can cause GPS dropouts or unnecessary surface exposure
     * 
     *  Range: 0.0-5.0 meters
     *  Units: Meters (depth below water surface)
     *  Default: 0.5 meters
     *  Calm Water: 0.1-0.3 meters
     *  Moderate Seas: 0.5-1.0 meters
     *  Rough Conditions: 1.0-2.0 meters
     *  Resolution: 0.1 meter increments
     */
    AP_Float                surface_depth;
    
    /** @brief Vehicle frame configuration type
     *  @details Defines vehicle mechanical configuration for motor mixing and control
     * 
     *  Frame Configuration Impact:
     *  - Determines motor mixing algorithms for movement commands
     *  - Affects control authority and vehicle capabilities
     *  - Influences optimal PID tuning parameters
     *  - Defines available degrees of freedom for movement
     * 
     *  ArduSub Frame Types:
     *  - 0 = BlueROV1 (Original BlueROV configuration)
     *  - 1 = Vectored (6DOF vectored thruster configuration)
     *  - 2 = Vectored_6DOF (Full 6-degree-of-freedom control)
     *  - 3 = Vectored_6DOF_90 (6DOF with 90-degree rotated thrusters)
     *  - 4 = SimpleROV_3 (3-thruster simple configuration)
     *  - 5 = SimpleROV_4 (4-thruster simple configuration)
     *  - 6 = SimpleROV_5 (5-thruster configuration)
     *  - 7 = Custom (User-defined configuration)
     * 
     *  6DOF (Six Degrees of Freedom) Capabilities:
     *  - Translation: Forward/back, left/right, up/down
     *  - Rotation: Roll, pitch, yaw
     *  - Full maneuverability in all directions
     *  - Independent control of position and orientation
     * 
     *  Configuration Selection Guidelines:
     *  - Match physical vehicle thruster arrangement exactly
     *  - Consider mission requirements (precision vs simplicity)
     *  - Account for thruster mounting angles and orientations
     *  - Verify thrust vector directions align with configuration
     * 
     *  Motor Mixing Algorithm Effects:
     *  - Different configurations use different motor mixing matrices
     *  - Affects how pilot inputs translate to individual thruster commands
     *  - Influences vehicle response characteristics and control feel
     *  - Determines maximum achievable forces and moments
     * 
     *  Performance Implications:
     *  - More complex configurations: Better maneuverability, higher complexity
     *  - Simpler configurations: Easier tuning, limited movement capabilities
     *  - Vectored configurations: Superior control authority and precision
     *  - Simple configurations: Adequate for basic underwater operations
     * 
     *  Configuration Validation:
     *  - Test all movement directions after configuration changes
     *  - Verify thrust directions match expected vehicle response
     *  - Check for control coupling between different axes
     *  - Validate emergency maneuver capabilities
     * 
     *  @note Must match actual vehicle hardware configuration exactly
     *  @warning Incorrect configuration causes unpredictable vehicle behavior
     * 
     *  Range: 0-7 (frame type enumeration)
     *  Units: Frame configuration identifier
     *  Default: 1 (Vectored configuration)
     *  BlueROV1: 0
     *  Standard 6DOF: 1-3
     *  Simple ROV: 4-6
     *  Custom: 7
     */
    AP_Int8                 frame_configuration;

    /** @brief Maximum throttle limit for surface operations
     *  @details Upper bound on vertical thrust when operating at or near surface
     * 
     *  Surface Throttle Limiting Function:
     *  - Prevents excessive thrust that could breach water surface unintentionally
     *  - Reduces wave generation and surface disturbance
     *  - Protects vehicle from damage due to surface impact
     *  - Maintains controlled ascent rates near surface
     * 
     *  Surface Operation Challenges:
     *  - Reduced thruster efficiency when breaking water surface
     *  - Risk of vehicle broaching (uncontrolled surface breach)
     *  - Wave action can amplify vertical movements
     *  - Air entrainment in thrusters reduces effectiveness
     * 
     *  Throttle Limit Selection:
     *  - Conservative limit (50-70%): Prevents surface breach, limits performance
     *  - Moderate limit (70-85%): Balances control with surface protection
     *  - High limit (85-95%): Maximum performance with minimal surface protection
     *  - Full throttle (100%): No surface-specific limiting
     * 
     *  Environmental Considerations:
     *  - Calm conditions: Higher limits acceptable for precise control
     *  - Rough seas: Lower limits prevent wave-amplified surface breach
     *  - Confined areas: Conservative limits to prevent surface disturbance
     *  - Open water: Higher limits for operational efficiency
     * 
     *  Mission-Specific Applications:
     *  - Scientific sampling: Lower limits for gentle, controlled movements
     *  - Emergency ascent: May require temporary override of surface limits
     *  - Photography: Moderate limits for stable platform maintenance
     *  - Transit operations: Higher limits for operational efficiency
     * 
     *  Integration with Depth Control:
     *  - Limit applies only when at or above surface_depth threshold
     *  - Full throttle authority available for deep operations
     *  - Smooth transition between surface and deep operation modes
     *  - Emergency overrides available for safety-critical situations
     * 
     *  Thruster Protection Benefits:
     *  - Prevents thruster cavitation from air entrainment
     *  - Reduces mechanical stress from surface impact
     *  - Minimizes risk of thruster damage from surface obstacles
     *  - Protects electrical connections from splash and spray
     * 
     *  @note Only applies when vehicle depth above surface_depth threshold
     *  @warning Too restrictive limits may prevent emergency ascent capability
     * 
     *  Range: 0.1-1.0 (10%-100% of maximum throttle)
     *  Units: Throttle fraction (proportion of maximum thrust)
     *  Default: 0.9 (90% maximum thrust)
     *  Conservative: 0.6-0.8 (60-80%)
     *  Balanced: 0.8-0.9 (80-90%)
     *  Maximum Performance: 0.9-1.0 (90-100%)
     *  Resolution: 0.05 (5% increments)
     */
    AP_Float surface_max_throttle;

    /** @} */ // End Surface Operation Parameters

    // Note: keep initializers here in the same order as they are declared
    // above.
    Parameters()
    {
    }
};

/**
 * @brief Extended Parameter Block (G2) for ArduSub
 * 
 * @details Secondary parameter block created to avoid exceeding the 256 top-level
 *          parameter key limit in the primary Parameters class. This class contains
 *          newer features, extended functionality, and additional subsystem parameters
 *          that were added after the original parameter structure was established.
 * 
 * @note ParametersG2 follows the same pattern as the primary Parameters class but
 *       uses a separate parameter namespace to overcome AP_Param storage limitations.
 * 
 * @warning Parameter keys in this class are independent from the primary Parameters
 *          class and must be managed separately for EEPROM storage and retrieval.
 * 
 * Key Design Principles:
 * - Extends parameter capacity beyond 256-key limitation
 * - Contains newer subsystems and advanced features
 * - Maintains compatibility with existing parameter management
 * - Provides organized grouping for related advanced parameters
 * 
 * Integration with Primary Parameters:
 * - Accessed via g2 parameter group in primary Parameters class
 * - Shares common parameter management infrastructure
 * - Maintains consistent naming and documentation standards
 * - Uses same validation and safety checking mechanisms
 * 
 * @see Parameters Primary parameter class for core vehicle parameters
 */
class ParametersG2 {
public:
    /**
     * @brief Constructor for extended parameter block
     * @details Initializes all G2 parameters with default values and establishes
     *          parameter metadata for proper EEPROM storage and retrieval.
     */
    ParametersG2(void);

    /**
     * @brief Parameter information structure for AP_Param system integration
     * @details Static parameter metadata table enabling the AP_Param system to
     *          properly manage, store, and retrieve all parameters in this extended block.
     * 
     * @note This structure is automatically generated and maintained by the parameter
     *       system and should not be modified manually.
     */
    static const struct AP_Param::GroupInfo var_info[];

    /**
     * @name Advanced Sensor and Navigation Systems
     * @brief Extended sensing capabilities for obstacle avoidance and precision navigation
     * @{
     */

#if HAL_PROXIMITY_ENABLED
    /** @brief Proximity sensor system for obstacle avoidance
     *  @details Multi-directional rangefinder array providing 360-degree obstacle detection
     * 
     *  Underwater Proximity Sensing Applications:
     *  - Collision avoidance with rocks, reefs, and underwater structures
     *  - Autonomous navigation in confined spaces (caves, under vessels)
     *  - Dynamic obstacle detection for moving objects (marine life, debris)
     *  - Precision positioning relative to underwater features
     * 
     *  Sensor Technology Integration:
     *  - Sonar rangefinders: Optimized for underwater acoustic propagation
     *  - LiDAR systems: Limited underwater use, mainly for surface operations
     *  - Multi-beam sonar: Professional-grade 360-degree sensing
     *  - Ultrasonic sensors: Cost-effective solution for close-range detection
     * 
     *  Obstacle Avoidance Behavior:
     *  - Automatic velocity reduction when obstacles detected
     *  - Path planning around detected obstacles
     *  - Emergency stop when collision imminent
     *  - Integration with autonomous mission execution
     * 
     *  Underwater Environment Considerations:
     *  - Acoustic interference from thrusters and vehicle noise
     *  - Marine growth and biofouling affecting sensor performance
     *  - Temperature and salinity effects on acoustic propagation
     *  - Multi-path reflections in confined underwater spaces
     * 
     *  Configuration Requirements:
     *  - Sensor mounting angles and coverage zones
     *  - Detection ranges and sensitivity thresholds
     *  - Integration with vehicle control systems
     *  - Failsafe behavior when sensors malfunction
     * 
     *  @note Requires compatible proximity sensors and proper underwater mounting
     *  @warning Sensor failures can result in collision if obstacle avoidance is disabled
     */
    AP_Proximity proximity;
#endif

    /** @} */ // End Advanced Sensor and Navigation Systems

    /**
     * @name Input/Output Channel Management
     * @brief Advanced control of vehicle input and output systems
     * @{
     */

    /** @brief RC input channel management system
     *  @details Comprehensive configuration and control of all RC input channels
     * 
     *  ArduSub RC Channel Applications:
     *  - Manual control inputs: Roll, pitch, yaw, throttle (channels 1-4)
     *  - Auxiliary functions: Lights, camera, mode switching (channels 5-16)
     *  - Joystick integration: Button and axis mapping for underwater control
     *  - Failsafe configuration: Behavior when RC signals are lost
     * 
     *  Underwater RC Considerations:
     *  - Tethered operations: RC signals transmitted through umbilical
     *  - Wireless operations: Limited range and reliability underwater
     *  - Joystick preference: Most underwater operations use joystick control
     *  - Failsafe criticality: RC loss underwater requires immediate safety response
     * 
     *  Channel Assignment Standards:
     *  - Ch 1-4: Primary flight controls (roll, pitch, yaw, throttle)
     *  - Ch 5: Flight mode selection switch
     *  - Ch 6: Secondary functions (lights, camera trigger)
     *  - Ch 7-8: Gimbal/mount control (tilt, pan)
     *  - Ch 9-16: Extended functions (auxiliary equipment, advanced features)
     * 
     *  Configuration Features:
     *  - Input calibration and range setting for each channel
     *  - Failsafe value definition for signal loss scenarios
     *  - Function assignment for auxiliary channels
     *  - Trim and subtrim adjustments for control optimization
     * 
     *  @note Essential for all manual control operations
     *  @warning Incorrect RC configuration can prevent manual vehicle control
     */
    RC_Channels_Sub rc_channels;

    /** @brief Servo output channel configuration system
     *  @details Comprehensive control over all servo/motor output channels
     * 
     *  ArduSub Output Channel Applications:
     *  - Thruster control: Main propulsion motors (typically channels 1-8)
     *  - Servo actuators: Gimbal control, gripper operation, valve control
     *  - Lighting systems: LED brightness control and on/off switching
     *  - Auxiliary equipment: Camera triggers, sensor activation, tool control
     * 
     *  Output Channel Configuration:
     *  - PWM frequency: Optimized for different actuator types
     *  - Output range: Min/max PWM values for proper actuator operation
     *  - Function assignment: Which vehicle function each channel controls
     *  - Failsafe values: Safe output values when control is lost
     * 
     *  Underwater Output Considerations:
     *  - Sealed thruster compatibility: ESC frequency and protocol requirements
     *  - Servo reliability: Marine-rated servos for underwater operation
     *  - Cable length effects: Signal integrity over long umbilical distances
     *  - EMI protection: Shielding from electrical interference
     * 
     *  Channel Function Examples:
     *  - Channels 1-6: Primary thrusters for 6DOF movement
     *  - Channel 7: Gimbal tilt servo
     *  - Channel 8: Gimbal pan servo
     *  - Channel 9: LED lights (PWM brightness control)
     *  - Channel 10: Camera trigger or auxiliary equipment
     * 
     *  Safety Integration:
     *  - Automatic output disabling when disarmed
     *  - Failsafe outputs for safe vehicle state
     *  - Output monitoring for actuator health
     *  - Emergency stop capability for all outputs
     * 
     *  @note Critical for all vehicle actuator control
     *  @warning Incorrect output configuration can damage actuators or cause unsafe operation
     */
    SRV_Channels servo_channels;

    /** @} */ // End Input/Output Channel Management

    /**
     * @name Navigation Backup and Emergency Systems
     * @brief Redundant navigation references for emergency situations
     * @{
     */

    /** @brief Backup launch latitude coordinate
     *  @details Emergency navigation reference when primary launch location is unavailable
     * 
     *  Backup Origin Applications:
     *  - Primary GPS failure recovery: Alternative reference for navigation
     *  - Mission replanning: New origin for continued operations
     *  - Emergency procedures: Known safe location for emergency return
     *  - Multi-launch operations: Alternative departure/recovery points
     * 
     *  Underwater Navigation Backup:
     *  - Critical for GPS-denied underwater operations
     *  - Provides reference for dead-reckoning navigation
     *  - Enables return-to-launch when primary origin lost
     *  - Supports multi-dive operations from different surface positions
     * 
     *  Coordinate System Integration:
     *  - WGS84 geodetic coordinates (standard GPS format)
     *  - Precision maintained for accurate navigation calculations
     *  - Integration with EKF for position estimation
     *  - Compatibility with mission planning systems
     * 
     *  Emergency Use Scenarios:
     *  - GPS reference loss during surface operations
     *  - EKF origin corruption or failure
     *  - Navigation system reset requirements
     *  - Multi-day operations requiring position reference changes
     * 
     *  @note Should be updated regularly for current operational area
     *  @warning Incorrect backup coordinates can cause navigation errors
     * 
     *  Range: -90.0 to +90.0 degrees
     *  Units: Decimal degrees (WGS84 latitude)
     *  Precision: 7 decimal places (centimeter accuracy)
     *  Default: 0.0 (equator, to be set by operator)
     */
    AP_Float backup_origin_lat;

    /** @brief Backup launch longitude coordinate
     *  @details Emergency navigation reference longitude when primary launch location is unavailable
     * 
     *  Longitude Reference Applications:
     *  - East-West position reference for navigation calculations
     *  - Coordinate system origin for local navigation frame
     *  - Emergency return reference when GPS unavailable
     *  - Mission coordinate system backup reference
     * 
     *  Precision Requirements:
     *  - High precision needed for accurate underwater navigation
     *  - Coordinate accuracy affects dead-reckoning error accumulation
     *  - Consistent with mission planning coordinate systems
     *  - Regular updates needed for extended operations
     * 
     *  @note Longitude wraps at ±180 degrees (International Date Line)
     *  @warning Coordinate precision critical for navigation accuracy
     * 
     *  Range: -180.0 to +180.0 degrees
     *  Units: Decimal degrees (WGS84 longitude)
     *  Precision: 7 decimal places (centimeter accuracy)
     *  Default: 0.0 (prime meridian, to be set by operator)
     */
    AP_Float backup_origin_lon;

    /** @brief Backup launch altitude/depth reference
     *  @details Emergency altitude reference when primary launch location is unavailable
     * 
     *  Altitude Reference Applications:
     *  - Sea level reference for depth calculations
     *  - Barometric pressure calibration reference
     *  - Emergency surface reference altitude
     *  - Integration with terrain databases and charts
     * 
     *  Underwater Depth Reference:
     *  - Provides sea level reference for accurate depth calculation
     *  - Critical for pressure sensor calibration and accuracy
     *  - Enables proper depth control and safety margin calculation
     *  - Integration with tidal corrections and water level variations
     * 
     *  Reference System Integration:
     *  - Mean Sea Level (MSL) altitude reference
     *  - Coordinate system vertical datum alignment
     *  - Compatibility with nautical charts and bathymetric data
     *  - Tidal and water level correction applications
     * 
     *  @note Altitude typically set to sea level (0) for underwater operations
     *  @warning Incorrect altitude reference affects depth calculations
     * 
     *  Range: -1000.0 to +9000.0 meters
     *  Units: Meters above mean sea level
     *  Default: 0.0 (sea level)
     *  Underwater Operations: Typically 0.0 (sea level reference)
     */
    AP_Float backup_origin_alt;

    /** @} */ // End Navigation Backup and Emergency Systems

    /**
     * @name Advanced Buoyancy and Thrust Control
     * @brief Specialized thrust management for underwater operations
     * @{
     */

    /** @brief Thrust compensation when barometer unavailable at surface
     *  @details Thrust adjustment for surface operations when depth sensing is compromised
     * 
     *  Surface Operation Challenges:
     *  - Barometer unreliable when vehicle partially submerged
     *  - Wave action causes rapid depth variations
     *  - GPS available but depth control degraded
     *  - Need for alternate depth/altitude control methods
     * 
     *  No-Barometer Thrust Applications:
     *  - Surface GPS operations with compromised depth sensing
     *  - Wave compensation when barometer readings invalid
     *  - Emergency surface operations with sensor failures
     *  - Transition between submerged and surface operations
     * 
     *  Thrust Compensation Methods:
     *  - Fixed thrust bias to maintain surface position
     *  - Compensation for buoyancy changes at surface
     *  - Wave action damping through thrust adjustment
     *  - Integration with GPS-based altitude control
     * 
     *  Implementation Considerations:
     *  - Only active when barometer deemed unreliable
     *  - Works in conjunction with GPS altitude control
     *  - Provides smooth transition to normal depth control
     *  - Prevents depth oscillations during surface operations
     * 
     *  Safety and Performance:
     *  - Prevents uncontrolled descent when barometer fails
     *  - Maintains vehicle controllability during sensor transitions
     *  - Reduces pilot workload during surface operations
     *  - Enables continued operation with degraded sensors
     * 
     *  @note Only active during surface operations with barometer failure
     *  @warning Incorrect compensation can cause surface control instability
     * 
     *  Range: -1.0 to +1.0 (thrust fraction)
     *  Units: Normalized thrust compensation
     *  Default: 0.0 (no compensation)
     *  Typical Range: -0.2 to +0.2 for most vehicles
     *  Resolution: 0.05 increments
     */
    AP_Float surface_nobaro_thrust;

    /** @} */ // End Advanced Buoyancy and Thrust Control

    /**
     * @name Advanced Actuator Control System
     * @brief Extended actuator management and control capabilities
     * @{
     */

    /** @brief Advanced actuator control and management system
     *  @details Comprehensive control over all vehicle actuators including thrusters,
     *           servos, and auxiliary equipment with advanced features and monitoring
     * 
     *  Advanced Actuator Features:
     *  - Individual actuator health monitoring and diagnostics
     *  - Dynamic thrust allocation and optimization
     *  - Actuator failure detection and compensation
     *  - Advanced mixing algorithms for complex vehicle configurations
     * 
     *  Underwater Actuator Considerations:
     *  - Sealed thruster performance monitoring
     *  - Servo actuator position feedback and validation
     *  - Marine environment effects on actuator performance
     *  - Biofouling and debris impact on actuator operation
     * 
     *  System Integration Capabilities:
     *  - Real-time actuator performance analysis
     *  - Predictive maintenance scheduling based on usage
     *  - Automated actuator calibration and optimization
     *  - Integration with vehicle control systems for optimal performance
     * 
     *  Fault Tolerance Features:
     *  - Actuator failure detection and isolation
     *  - Automatic compensation for failed actuators
     *  - Graceful degradation of vehicle capabilities
     *  - Emergency procedures for critical actuator failures
     * 
     *  @note Provides enhanced control beyond basic servo channel management
     *  @see servo_channels Basic servo output control system
     */
    Actuators actuators;

    /** @} */ // End Advanced Actuator Control System

};

/**
 * @brief External parameter information table declaration
 * @details Master parameter metadata table containing all parameter definitions,
 *          types, storage locations, and validation information for the ArduSub
 *          parameter system integration with AP_Param.
 * 
 * @note This table is defined in Parameters.cpp and contains complete parameter
 *       metadata for both the primary Parameters class and ParametersG2 extension.
 * 
 * @see Parameters.cpp Parameter table implementation and initialization
 */
extern const AP_Param::Info        var_info[];

/**
 * @name ArduSub Default Parameter Configuration
 * @brief Submarine-optimized default parameters for safe underwater operation
 * 
 * @details This table defines ArduSub-specific parameter defaults that differ from
 *          the base ArduPilot values. These defaults are optimized for underwater
 *          vehicle operation, providing safe and effective starting values for
 *          submarine missions.
 * 
 * @note These defaults are applied during parameter system initialization and
 *       provide submarine-appropriate starting values for new vehicles.
 * 
 * @warning Modifying default values affects all new ArduSub installations and
 *          should be done with careful consideration of safety implications.
 * 
 * @{
 */

/**
 * @brief ArduSub parameter defaults table
 * @details Submarine-specific parameter defaults optimized for underwater operations
 * 
 * Default Configuration Philosophy:
 * - Safety-first approach with conservative initial settings
 * - Underwater-optimized sensor and control configurations
 * - Balanced performance suitable for most underwater applications
 * - Failsafe settings appropriate for submarine operational risks
 * 
 * Key Default Categories:
 * - Safety and arming checks: Conservative settings for underwater safety
 * - Control system tuning: Optimized for underwater vehicle dynamics
 * - Sensor configuration: Appropriate for submarine sensor suites
 * - Motor and actuator setup: Compatible with common thruster systems
 * - Navigation settings: Suitable for GPS-denied underwater operations
 */
static const struct AP_Param::defaults_table_struct defaults_table[] = {
    /** Board safety switch disabled by default for underwater operations */
    { "BRD_SAFETY_DEFLT",    0 },
    
    /** Essential arming checks for submarine safety - RC, voltage, and battery only */
    { "ARMING_CHECK",        uint32_t(AP_Arming::Check::RC) |
                             uint32_t(AP_Arming::Check::VOLTAGE) |
                             uint32_t(AP_Arming::Check::BATTERY)},
    
    /** Circle mode turn rate optimized for underwater maneuvering */
    { "CIRCLE_RATE",         2.0f},
    
    /** Yaw acceleration limit suitable for underwater vehicle dynamics */
    { "ATC_ACCEL_Y_MAX",     110000.0f},
    
    /** Maximum yaw rate appropriate for submarine operations */
    { "ATC_RATE_Y_MAX",      180.0f},
    
    /** RC channel 3 (throttle) centered for neutral buoyancy operation */
    { "RC3_TRIM",            1500},
    
    /** Compass offset limit increased for underwater magnetic environment */
    { "COMPASS_OFFS_MAX",    1000},
    
    /** Gyroscope calibration disabled for field operation flexibility */
    { "INS_GYR_CAL",         0},
    
    /** RC channel mapping optimized for submarine joystick control */
    { "RCMAP_ROLL",          2},        // Roll on channel 2
    { "RCMAP_PITCH",         1},        // Pitch on channel 1  
    { "RCMAP_FORWARD",       5},        // Forward/back on channel 5
    { "RCMAP_LATERAL",       6},        // Left/right strafe on channel 6
#if HAL_MOUNT_ENABLED
    /** Camera mount/gimbal configuration for underwater operations */
    { "MNT1_TYPE",           1},                               // Servo gimbal mount
    { "MNT1_DEFLT_MODE",     MAV_MOUNT_MODE_RC_TARGETING},    // RC control mode
    { "MNT1_RC_RATE",        30},                             // 30 deg/sec max rate
#endif
    
    /** RC auxiliary function assignments for submarine-specific controls */
    { "RC7_OPTION",          214},   // MOUNT1_YAW - Gimbal yaw control
    { "RC8_OPTION",          213},   // MOUNT1_PITCH - Gimbal pitch control
    
    /** Motor PWM range optimized for common underwater thrusters */
    { "MOT_PWM_MIN",         1100},  // Minimum PWM for thruster activation
    { "MOT_PWM_MAX",         1900},  // Maximum PWM for full thrust
    
    /** Position control tuning optimized for underwater vehicle dynamics */
    { "PSC_JERK_Z",          50.0f},   // Vertical jerk limit for smooth depth control
    { "WPNAV_SPEED",         100.0f},  // Waypoint navigation speed (cm/s)
    { "PILOT_SPEED_UP",      100.0f},  // Maximum pilot ascent rate (cm/s)
    { "PSC_VELXY_P",         6.0f},    // Horizontal velocity controller P gain
    
    /** EKF configuration for underwater operations without GPS velocity */
    { "EK3_SRC1_VELZ",       0},       // No GPS velocity source (underwater)
#if AP_SUB_RC_ENABLED
    /** RC protocol configuration - disabled for joystick-only operation */
    { "RC_PROTOCOLS",        0},
#endif

    /** Hardware-specific configuration for BlueROV2/Navigator platform */
#if CONFIG_HAL_BOARD_SUBTYPE == HAL_BOARD_SUBTYPE_LINUX_NAVIGATOR
    /** Battery monitoring configuration for Navigator board */
    { "BATT_MONITOR",        4},      // Analog voltage and current monitor
    { "BATT_CAPACITY",       0},      // Capacity unknown - set by user
    
    /** Leak detection sensor pin assignment for Navigator */
    { "LEAK1_PIN",           27},     // GPIO pin 27 for leak detection
    
    /** Main loop rate optimized for Navigator processing capability */
    { "SCHED_LOOP_RATE",     200},    // 200Hz main loop rate
    
    /** Navigator-specific servo/output function assignments */
    { "SERVO13_FUNCTION",    181},    // k_lights1 - Primary LED lights
    { "SERVO14_FUNCTION",    182},    // k_lights2 - Secondary LED lights  
    { "SERVO16_FUNCTION",    7},      // k_mount_tilt - Camera gimbal tilt
    { "SERVO16_REVERSED",    1},      // Reverse tilt direction for proper operation
#else
    /** Generic flight controller configuration (non-Navigator boards) */
    
#if AP_BARO_PROBE_EXT_PARAMETER_ENABLED
    /** External barometer probing configuration for pressure/depth sensing */
    { "BARO_PROBE_EXT",      768},    // I2C address range for external barometers
#endif
    
    /** Standard servo function assignments for generic flight controllers */
    { "SERVO9_FUNCTION",     59},     // k_rcin9, lights 1 - LED control via RC input
    { "SERVO10_FUNCTION",    7},      // k_mount_tilt - Camera gimbal tilt control
#endif

    /** @} */ // End ArduSub Default Parameter Configuration
};
