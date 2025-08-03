/**
 * @file ArduCopter/Parameters.h
 * @brief ArduCopter Parameter Storage and Management System
 * 
 * @details This file defines the complete parameter storage architecture for ArduCopter,
 *          implementing a hierarchical parameter system with persistent EEPROM storage,
 *          version migration support, and compile-time feature selection. The parameter
 *          system is critical for flight safety and must be handled with extreme care.
 * 
 * @warning Modifying parameter structures or enumeration values can cause loss of
 *          user configuration data and may result in unsafe flight conditions.
 *          Always increment k_format_version when making incompatible changes.
 * 
 * @author ArduPilot Development Team
 * @version 4.7+
 * @date 2024
 * 
 * @see AP_Param library for underlying parameter storage implementation
 * @see Technical Documentation: Parameter System Architecture
 */

#pragma once

/// @brief Vehicle-specific parameter namespace identifier for ArduCopter
/// @details Used by AP_Param system to differentiate between vehicle types in shared libraries
#define AP_PARAM_VEHICLE_NAME copter

#include <AP_Common/AP_Common.h>
#include "RC_Channel_Copter.h"  ///< Copter-specific RC channel implementations
#include <AP_Proximity/AP_Proximity.h>

// Conditional feature includes based on compile-time configuration
#if MODE_FOLLOW_ENABLED
 # include <AP_Follow/AP_Follow.h>  ///< Leader-follower flight mode support
#endif
#if WEATHERVANE_ENABLED
 #include <AC_AttitudeControl/AC_WeatherVane.h>  ///< Weather vane functionality for improved wind handling
#endif

/**
 * @class Parameters
 * @brief Global parameter storage class for ArduCopter configuration management
 * 
 * @details This class defines the primary parameter storage structure for ArduCopter,
 *          managing all user-configurable settings that control flight behavior,
 *          safety systems, and vehicle characteristics. Parameters are stored in
 *          non-volatile EEPROM/Flash memory with checksum validation and automatic
 *          version migration support.
 * 
 * @warning Parameter modifications require deep understanding of flight control systems.
 *          Incorrect parameter values can result in vehicle instability or crashes.
 * 
 * @note Parameters are organized into logical groups with reserved ranges to prevent
 *       conflicts during system evolution. The enumeration values directly map to
 *       EEPROM storage locations and must be preserved for backward compatibility.
 * 
 * Architecture:
 * - Primary Parameters class: Core flight parameters (legacy compatibility)
 * - ParametersG2 class: Extended parameters for new features (post-256 limit)
 * - Conditional compilation: Features can be disabled to save memory/storage
 * 
 * @see ParametersG2 for extended parameter storage beyond 256-parameter limit
 * @see AP_Param::GroupInfo for parameter metadata structure
 */
class Parameters {
public:
    /**
     * @brief Parameter layout format version for EEPROM storage compatibility
     * 
     * @details This version number tracks the parameter enumeration structure and
     *          must be incremented whenever incompatible changes are made to the
     *          parameter layout. The AP_Param system uses this version to detect
     *          when stored parameters are from an incompatible firmware version.
     * 
     * @warning CRITICAL SAFETY PARAMETER: Incorrect version handling can result in
     *          loading invalid parameters, causing unpredictable flight behavior.
     * 
     * Version Management Rules:
     * 1. Increment when parameter keys are reassigned or removed
     * 2. Increment when parameter types change incompatibly  
     * 3. Increment when parameter enumeration order changes
     * 4. Do NOT increment for new parameters at end of ranges
     * 
     * @note Current version 120 supports all ArduCopter 4.7+ parameter layouts
     * @note Version comparison enables automatic parameter reset on incompatibility
     * 
     * @see AP_Param::check_group_info() for version validation logic
     * @see Parameter migration code in setup() for upgrade handling
     */
    static const uint16_t        k_format_version = 120;

    /**
     * @enum Parameter Storage Identifiers
     * @brief Unique parameter identification system for EEPROM storage mapping
     * 
     * @details This enumeration provides the fundamental parameter identification
     *          system that maps each configurable parameter to a specific location
     *          in non-volatile storage (EEPROM/Flash). The AP_Param system uses
     *          these identifiers to persist and retrieve parameter values across
     *          power cycles, firmware updates, and system resets.
     * 
     * @warning CRITICAL STORAGE MAPPING: These values directly correspond to
     *          EEPROM storage addresses. Changing existing values will cause
     *          parameter data loss and potentially unsafe flight configurations.
     * 
     * PARAMETER ORGANIZATION STRATEGY:
     * 
     * 1. **Logical Grouping**: Related parameters are grouped together in
     *    numerical ranges to improve maintainability and reduce fragmentation.
     * 
     * 2. **Range Allocation**: Each subsystem is allocated a specific range:
     *    - 0-9: Core system parameters and format version
     *    - 10-19: Hardware abstraction and simulation
     *    - 20-89: Flight control and operational parameters  
     *    - 90-99: Motors, failsafes, and safety systems
     *    - 100-139: Navigation and control algorithms
     *    - 140-169: Sensor configuration and calibration
     *    - 170-199: Radio control and input management
     *    - 200-219: Flight modes and behavior settings
     *    - 220-256: PID controllers and advanced tuning
     *    - 257+: Extended parameters (ParametersG2 class)
     * 
     * 3. **Version Migration**: Deprecated parameters are marked but preserved
     *    to maintain backward compatibility during firmware upgrades.
     * 
     * 4. **Compile-time Selection**: Many parameters are conditionally included
     *    based on enabled features to optimize memory usage.
     * 
     * SAFETY CONSIDERATIONS:
     * - Never reassign existing parameter IDs
     * - Always use "deprecated" comments instead of removal
     * - Test parameter migration thoroughly before release
     * - Validate parameter ranges in setup code
     * 
     * @note The k_param_* namespace is limited to 9-bit values (0-511)
     * @note Auto-increment is used where explicit values are not specified
     * @note Parameter groups (AP_Param::GroupInfo) allow hierarchical organization
     * 
     * @see AP_Param class for storage implementation details
     * @see ParametersG2 for extended parameter storage beyond 256 entries
     * @see setup() function for parameter validation and migration logic
     */
    enum {
        //
        // CORE SYSTEM PARAMETERS (0-9)
        // Fundamental system identification and library parameter groups
        //
        
        /// @brief Parameter layout version - MUST always be key zero for system integrity
        /// @details Reserved position 0 for parameter format version validation
        /// @warning Never change this position - AP_Param system dependency
        k_param_format_version = 0,
        
        /// @brief Software type identifier (DEPRECATED)
        /// @deprecated Legacy parameter for vehicle type identification - no longer used
        k_param_software_type, // deprecated
        
        /// @brief Legacy inertial sensor parameter group (DEPRECATED)  
        /// @deprecated Old INS parameter structure - remove with next EEPROM format change
        /// @warning Kept for parameter migration compatibility only
        k_param_ins_old,                        // *** Deprecated, remove with next eeprom number change
        
        /// @brief Inertial measurement unit parameter group
        /// @details Contains accelerometer, gyroscope, and IMU calibration parameters
        /// @see libraries/AP_InertialSensor for parameter definitions
        /// @note Critical for flight stability - handle calibration with extreme care
        k_param_ins,                            // libraries/AP_InertialSensor variables
        
        /// @brief Legacy Extended Kalman Filter v2 parameters (DEPRECATED)
        /// @deprecated Old EKF2 parameter group - remove when migration complete  
        k_param_NavEKF2_old, // deprecated - remove
        
        /// @brief Extended Kalman Filter v2 parameter group
        /// @details State estimation parameters for navigation and attitude control
        /// @warning Critical navigation parameters - incorrect values cause flyaways
        /// @see libraries/AP_NavEKF2 for detailed parameter documentation
        k_param_NavEKF2,
        
        /// @brief Extended parameter group 2 (ParametersG2 class)
        /// @details Secondary parameter block for parameters beyond 256-entry limit
        /// @note Enables parameter system expansion without EEPROM format breaking
        /// @see ParametersG2 class definition for contained parameters
        k_param_g2, // 2nd block of parameters
        
        /// @brief Extended Kalman Filter v3 parameter group  
        /// @details Advanced state estimation with visual odometry and enhanced features
        /// @note Preferred over EKF2 for platforms with sufficient computational resources
        /// @see libraries/AP_NavEKF3 for parameter documentation
        k_param_NavEKF3,
        
        /// @brief CAN bus manager parameter group
        /// @details DroneCAN/UAVCAN network configuration and device management
        /// @see libraries/AP_CANManager for CAN protocol parameters
        k_param_can_mgr,
        
        /// @brief On-screen display parameter group
        /// @details OSD overlay configuration for FPV flight operations
        /// @see libraries/AP_OSD for display element configuration
        k_param_osd,

        //
        // HARDWARE ABSTRACTION AND SIMULATION (10-19)
        // Core hardware interfaces and development/testing systems
        //
        
        /// @brief Software-in-the-loop simulation parameter group
        /// @details SITL physics simulation and virtual sensor configuration
        /// @note Essential for development, testing, and algorithm validation
        /// @see libraries/SITL for simulation framework parameters
        k_param_sitl = 10,

        /// @brief Barometric pressure sensor parameter group
        /// @details Altitude measurement and atmospheric pressure calibration
        /// @warning Critical for altitude control - verify sensor calibration regularly
        /// @note Required for SITL simulation environment
        /// @see libraries/AP_Baro for barometric sensor configuration
        k_param_barometer,

        /// @brief Real-time task scheduler parameter group  
        /// @details Debug parameters for task timing and performance monitoring
        /// @note Used primarily for development and performance tuning
        /// @see libraries/AP_Scheduler for timing configuration
        k_param_scheduler,

        /// @brief GPIO relay control parameter group
        /// @details External device control via digital output pins
        /// @note Commonly used for camera triggers, lights, and external actuators
        /// @see libraries/AP_Relay for relay configuration
        k_param_relay,

        /// @brief Legacy electro-permanent magnet parameter group (UNUSED)
        /// @deprecated Old EPM cargo release system - functionality moved to gripper
        /// @note Kept for parameter migration - not actively used
        k_param_epm_unused,

        /// @brief Board configuration parameter group
        /// @details Hardware-specific settings including pin assignments and features
        /// @warning Platform-critical parameters - verify compatibility with hardware
        /// @see libraries/AP_BoardConfig for board-specific configuration
        k_param_BoardConfig,

        /// @brief Global Navigation Satellite System parameter group
        /// @details GPS receiver configuration, protocols, and accuracy settings
        /// @warning Navigation-critical parameters - incorrect values cause position errors  
        /// @note Supports multiple GPS receivers and RTK precision positioning
        /// @see libraries/AP_GPS for GNSS configuration
        k_param_gps,

        /// @brief Emergency parachute deployment parameter group
        /// @details Configuration for pyrotechnic or servo-actuated parachute systems
        /// @warning Safety-critical system - test deployment mechanisms regularly
        /// @note Manual and automatic deployment options available
        /// @see libraries/AP_Parachute for deployment configuration
        k_param_parachute,

        /// @brief Retractable landing gear parameter group
        /// @details Servo-controlled landing gear deployment and retraction
        /// @note Improves aerodynamics for fixed-wing and VTOL applications
        /// @see libraries/AP_LandingGear for gear control configuration
        k_param_landinggear,    // 18

        /// @brief Input management parameter group
        /// @details Advanced input processing and channel mapping configuration
        /// @note Provides enhanced RC input processing beyond basic channel mapping
        /// @see libraries/AP_InputManager for input processing configuration
        k_param_input_manager,  // 19

        //
        // FLIGHT CONTROL AND OPERATIONAL PARAMETERS (20-64)
        // Core flight behavior, logging, and operational configuration
        //
        
        /// @brief Legacy data logging bitmask (DEPRECATED)
        /// @deprecated Old logging configuration - functionality moved to AP_Logger
        /// @warning Kept for parameter migration only - do not modify
        k_param_log_bitmask_old = 20,           // Deprecated
        /// @brief Legacy log file numbering (DEPRECATED)
        /// @deprecated Historical log file management - remove with format change
        /// @warning Migration compatibility only - functionality superseded
        k_param_log_last_filenumber,            // *** Deprecated - remove
                                                // with next eeprom number
                                                // change
        
        /// @brief Legacy toy mode yaw rate parameter (DEPRECATED)
        /// @deprecated Toy flight mode configuration - remove when safe
        k_param_toy_yaw_rate,                   // deprecated - remove
        
        /// @brief Legacy cross-track minimum distance (DEPRECATED) 
        /// @deprecated Navigation cross-track following - remove with format change
        k_param_crosstrack_min_distance,    // deprecated - remove with next eeprom number change
        
        /// @brief Legacy RSSI input pin assignment (UNUSED)
        /// @deprecated Signal strength monitoring - replaced by RSSI library parameters
        k_param_rssi_pin,                   // unused, replaced by rssi_ library parameters
        
        /// @brief Legacy throttle acceleration enable flag (DEPRECATED)
        /// @deprecated Throttle response configuration - functionality integrated
        k_param_throttle_accel_enabled,     // deprecated - remove
        
        /// @brief Waypoint navigation yaw behavior configuration
        /// @details Controls aircraft heading during autonomous waypoint navigation
        /// @note Options: face next waypoint, hold heading, face along track
        /// @warning Affects mission execution behavior and flight path efficiency
        k_param_wp_yaw_behavior,
        
        /// @brief Acrobatic flight trainer assistance level
        /// @details Training aid that limits aggressive maneuvers for learning pilots
        /// @note Levels: disabled, leveling assistance, angle limiting, automatic recovery
        /// @see Mode::ACRO for acrobatic flight mode implementation
        k_param_acro_trainer,
        
        /// @brief Maximum pilot-commanded vertical ascent velocity (cm/s)
        /// @details Safety limit for upward velocity commanded via pilot input
        /// @warning High values may exceed motor capability and cause altitude loss
        /// @note Renamed from k_param_pilot_velocity_z_max for clarity
        /// @range 50-1000 cm/s, typical: 250-500 cm/s
        k_param_pilot_speed_up,         // renamed from k_param_pilot_velocity_z_max
        
        /// @brief Legacy circle flight mode rate parameter (DEPRECATED)
        /// @deprecated Circle flight mode angular rate - functionality moved
        k_param_circle_rate,            // deprecated - remove
        
        /// @brief Legacy rangefinder gain parameter (DEPRECATED)
        /// @deprecated Distance sensor scaling - moved to rangefinder library
        k_param_rangefinder_gain,       // deprecated - remove
        
        /// @brief Legacy auxiliary channel 8 option (DEPRECATED)
        /// @deprecated RC channel 8 function assignment - moved to RC_Channels
        k_param_ch8_option_old,         // deprecated
        
        /// @brief Legacy arming safety check configuration (DEPRECATED)
        /// @deprecated Pre-flight safety validation - moved to AP_Arming library
        k_param_arming_check_old,       // deprecated - remove
        /// @brief Agricultural sprayer system parameter group
        /// @details Configuration for precision agriculture spray systems
        /// @note Includes flow rate, pressure monitoring, and spray pattern control
        /// @see libraries/AC_Sprayer for agricultural spraying configuration
        k_param_sprayer,
        
        /// @brief Maximum lean angle limit in centidegrees
        /// @details Physical angle limit to prevent dangerous attitudes
        /// @warning SAFETY CRITICAL: Excessive angles cause loss of lift and crashes
        /// @range 1000-8000 centidegrees (10-80 degrees), typical: 4500 (45°)
        /// @note Applies to all flight modes except acrobatic modes
        k_param_angle_max,
        
        /// @brief GPS horizontal dilution of precision threshold
        /// @details Minimum GPS accuracy required for navigation mode entry
        /// @warning Navigation safety parameter - loose values allow inaccurate positioning
        /// @range 100-1000 (1.0-10.0 HDOP), typical: 230 (2.3 HDOP)
        k_param_gps_hdop_good,
        
        /// @brief Battery monitoring parameter group
        /// @details Voltage, current, and capacity monitoring configuration
        /// @warning SAFETY CRITICAL: Incorrect values cause unexpected power loss
        /// @see libraries/AP_BattMonitor for battery monitoring configuration
        k_param_battery,
        
        /// @brief Legacy battery failsafe mAh threshold (UNUSED)
        /// @deprecated Battery capacity failsafe - moved to AP_BattMonitor library
        k_param_fs_batt_mah,            // unused - moved to AP_BattMonitor
        
        /// @brief Legacy maximum angular rate parameter (DEPRECATED)
        /// @deprecated Rate controller limits - moved to attitude control library
        k_param_angle_rate_max,         // remove
        
        /// @brief Legacy RSSI range parameter (UNUSED)
        /// @deprecated Signal strength scaling - replaced by RSSI library parameters
        k_param_rssi_range,             // unused, replaced by rssi_ library parameters
        
        /// @brief Legacy RC feel parameter for roll/pitch (DEPRECATED)
        /// @deprecated Stick response characteristics - functionality integrated
        k_param_rc_feel_rp,             // deprecated
        
        /// @brief Legacy navigation Extended Kalman Filter (DEPRECATED)
        /// @deprecated Original EKF implementation - superseded by EKF2/EKF3
        k_param_NavEKF,                 // deprecated - remove
        
        /// @brief Mission planning and execution parameter group
        /// @details Waypoint navigation, mission commands, and autonomous behavior
        /// @note Essential for AUTO flight mode and complex mission execution
        /// @see libraries/AP_Mission for mission planning configuration
        k_param_mission,                // mission library
        
        /// @brief Legacy RC channel 13 configuration (DEPRECATED)
        /// @deprecated Direct RC channel parameters - moved to RC_Channels library
        k_param_rc_13_old,
        
        /// @brief Legacy RC channel 14 configuration (DEPRECATED)  
        /// @deprecated Direct RC channel parameters - moved to RC_Channels library
        k_param_rc_14_old,
        
        /// @brief Rally point navigation parameter group
        /// @details Alternative landing sites for emergency return-to-launch
        /// @note Provides safer alternatives when home position is unsuitable
        /// @see libraries/AP_Rally for rally point configuration
        k_param_rally,
        
        /// @brief Position hold brake angular rate in degrees/second
        /// @details Rotation rate during aggressive braking in POSHOLD mode
        /// @warning Aggressive values may cause instability during rapid stops
        /// @range 10-100 deg/s, typical: 50 deg/s
        k_param_poshold_brake_rate_degs,
        
        /// @brief Position hold maximum brake lean angle in centidegrees
        /// @details Maximum tilt angle allowed during aggressive braking
        /// @warning Excessive angles reduce braking effectiveness and stability
        /// @range 0-4500 centidegrees (0-45°), typical: 3000 (30°)
        k_param_poshold_brake_angle_max,
        
        /// @brief Maximum pilot-commanded vertical acceleration (cm/s²)
        /// @details Acceleration limit for altitude changes via pilot stick input
        /// @note Higher values provide more responsive altitude control
        /// @range 50-500 cm/s², typical: 100-250 cm/s²
        k_param_pilot_accel_z,
        /// @brief Legacy serial port 0 baud rate (DEPRECATED)
        /// @deprecated Serial communication configuration - moved to serial manager
        k_param_serial0_baud,           // deprecated - remove
        
        /// @brief Legacy serial port 1 baud rate (DEPRECATED)
        /// @deprecated Serial communication configuration - moved to serial manager
        k_param_serial1_baud,           // deprecated - remove
        
        /// @brief Legacy serial port 2 baud rate (DEPRECATED)
        /// @deprecated Serial communication configuration - moved to serial manager
        k_param_serial2_baud,           // deprecated - remove
        
        /// @brief Landing position repositioning enable flag
        /// @details Allows lateral movement during final landing approach
        /// @note Improves landing accuracy in windy conditions
        /// @warning May cause unexpected movement during landing - test thoroughly
        k_param_land_repositioning,
        
        /// @brief Distance sensor (rangefinder) parameter group
        /// @details Ultrasonic, laser, and radar distance measurement configuration
        /// @note Critical for precision landing and obstacle avoidance
        /// @see libraries/AP_RangeFinder for distance sensor configuration
        k_param_rangefinder, // rangefinder object
        
        /// @brief Extended Kalman Filter failsafe threshold
        /// @details EKF variance threshold that triggers navigation failsafe
        /// @warning SAFETY CRITICAL: Too sensitive causes false failsafes, too loose allows flyaways
        /// @range 0.1-2.0, typical: 0.8
        k_param_fs_ekf_thresh,
        
        /// @brief Terrain following and awareness parameter group
        /// @details Ground elevation database and terrain-relative navigation
        /// @note Enables terrain following and ground proximity awareness
        /// @see libraries/AP_Terrain for terrain database configuration
        k_param_terrain,
        
        /// @brief Legacy acrobatic roll/pitch exponential curve (DEPRECATED)
        /// @deprecated Stick response shaping - moved to command model system
        k_param_acro_rp_expo,           // deprecated - remove
        
        /// @brief Throttle stick deadzone size in PWM units
        /// @details Neutral zone around throttle center where no response occurs
        /// @note Prevents unintended throttle changes from stick jitter
        /// @range 0-200 PWM units, typical: 30-100
        k_param_throttle_deadzone,
        
        /// @brief Optical flow navigation parameter group
        /// @details Ground-tracking camera system for GPS-denied navigation
        /// @note Enables position hold without GPS in good lighting conditions
        /// @see libraries/AP_OpticalFlow for optical flow configuration
        k_param_optflow,
        
        /// @brief Legacy DCM health check threshold (DEPRECATED)
        /// @deprecated Direction cosine matrix validation - functionality removed
        k_param_dcmcheck_thresh,        // deprecated - remove
        
        /// @brief Data logging system configuration bitmask
        /// @details Selects which data streams are recorded to flight logs
        /// @note Essential for post-flight analysis and debugging
        /// @see libraries/AP_Logger for logging configuration options
        k_param_log_bitmask,
        
        /// @brief Legacy command line interface enable flag (DEPRECATED)
        /// @deprecated CLI functionality - removed for security and simplicity
        k_param_cli_enabled_old,        // deprecated - remove
        
        /// @brief Throttle input filtering time constant
        /// @details Low-pass filter applied to throttle stick input for smoothness
        /// @note Higher values provide smoother response but slower reaction
        /// @range 0.0-2.0 seconds, typical: 0.0-0.5
        k_param_throttle_filt,
        
        /// @brief Throttle stick behavior configuration  
        /// @details Defines throttle stick center position and response curve
        /// @note Options: center stick hover, full range, spring-loaded center
        k_param_throttle_behavior,
        
        /// @brief Automatic takeoff target altitude in centimeters
        /// @details Default climb altitude for auto takeoff operations
        /// @warning Verify adequate clearance for obstacles and airspace restrictions
        /// @range 100-10000 cm (1-100m), typical: 250-1000 cm (2.5-10m)
        k_param_pilot_takeoff_alt, // 64

        //
        // LEGACY LIMITS LIBRARY (65-71) - ALL DEPRECATED
        // Historical flight envelope protection system - functionality distributed
        //
        
        /// @brief Legacy limits system parameter group (DEPRECATED)
        /// @deprecated AP_Limits library functionality - superseded by individual systems
        /// @warning Kept for parameter migration - do not use in new code
        k_param_limits = 65,            // deprecated - remove
        
        /// @brief Legacy GPS lock requirement limit (DEPRECATED)
        /// @deprecated GPS signal quality enforcement - moved to arming checks
        k_param_gpslock_limit,          // deprecated - remove
        
        /// @brief Legacy geofence limit configuration (DEPRECATED)
        /// @deprecated Boundary protection system - replaced by AC_Fence library
        k_param_geofence_limit,         // deprecated - remove
        
        /// @brief Legacy altitude limit configuration (DEPRECATED)
        /// @deprecated Height ceiling enforcement - replaced by AC_Fence altitude limits
        k_param_altitude_limit,         // deprecated - remove
        
        /// @brief Legacy fence configuration (DEPRECATED)
        /// @deprecated Old geofence system - only used for parameter migration
        /// @note Converted to modern AC_Fence parameters during upgrade
        k_param_fence_old,              // only used for conversion
        
        /// @brief Legacy GPS glitch detection configuration (DEPRECATED)
        /// @deprecated GPS signal validation - moved to EKF failsafe system
        k_param_gps_glitch,             // deprecated
        
        /// @brief Legacy barometer glitch detection configuration (DEPRECATED)
        /// @deprecated Barometric pressure validation - moved to EKF failsafe system
        k_param_baro_glitch,            // 71 - deprecated

        //
        // TRAFFIC AND NOTIFICATION SYSTEMS (72-73)
        // Aircraft collision avoidance and status notification
        //
        
        /// @brief Automatic Dependent Surveillance-Broadcast parameter group
        /// @details ADS-B transponder integration for collision avoidance
        /// @note Provides traffic awareness and regulatory compliance
        /// @see libraries/AP_ADSB for traffic monitoring configuration
        k_param_adsb,                   // 72
        
        /// @brief System notification and alert parameter group
        /// @details LED, buzzer, and status indication configuration
        /// @note Essential for pilot awareness and system status communication
        /// @see libraries/AP_Notify for notification system configuration  
        k_param_notify,                 // 73

        //
        // PRECISION LANDING SYSTEM (74)
        // Vision-based precision landing capability
        //
        
        /// @brief Precision landing system parameter group
        /// @details Vision-based landing target detection and tracking
        /// @note Enables automated precision landing on marked targets
        /// @warning Requires adequate lighting and target visibility
        /// @see libraries/AC_PrecLand for precision landing configuration
        k_param_precland = 74,

        //
        // LEGACY SINGLE/COAXIAL COPTER CONFIGURATION (75-78) - ALL DEPRECATED
        // Historical servo-based single and coaxial rotor helicopter parameters
        //
        
        /// @brief Legacy singlecopter servo 1 configuration (DEPRECATED)
        /// @deprecated Single-rotor helicopter control surface - functionality removed
        k_param_single_servo_1 = 75,    // remove
        
        /// @brief Legacy singlecopter servo 2 configuration (DEPRECATED)
        /// @deprecated Single-rotor helicopter control surface - functionality removed
        k_param_single_servo_2,         // remove
        
        /// @brief Legacy singlecopter servo 3 configuration (DEPRECATED)
        /// @deprecated Single-rotor helicopter control surface - functionality removed
        k_param_single_servo_3,         // remove
        
        /// @brief Legacy singlecopter servo 4 configuration (DEPRECATED)
        /// @deprecated Single-rotor helicopter control surface - functionality removed
        k_param_single_servo_4,         // 78 - remove

        //
        // LEGACY HELICOPTER CONFIGURATION (80-89) - ALL DEPRECATED  
        // Historical traditional helicopter parameters - functionality removed
        //
        
        /// @brief Legacy helicopter servo 1 configuration (DEPRECATED)
        /// @deprecated Traditional helicopter control - functionality removed
        k_param_heli_servo_1 = 80,  // remove
        
        /// @brief Legacy helicopter servo 2 configuration (DEPRECATED)
        /// @deprecated Traditional helicopter control - functionality removed
        k_param_heli_servo_2,       // remove
        
        /// @brief Legacy helicopter servo 3 configuration (DEPRECATED)
        /// @deprecated Traditional helicopter control - functionality removed
        k_param_heli_servo_3,       // remove
        
        /// @brief Legacy helicopter servo 4 configuration (DEPRECATED)
        /// @deprecated Traditional helicopter control - functionality removed
        k_param_heli_servo_4,       // remove
        
        /// @brief Legacy helicopter pitch feedforward (DEPRECATED)
        /// @deprecated Traditional helicopter control tuning - functionality removed
        k_param_heli_pitch_ff,      // remove
        
        /// @brief Legacy helicopter roll feedforward (DEPRECATED)
        /// @deprecated Traditional helicopter control tuning - functionality removed
        k_param_heli_roll_ff,       // remove
        
        /// @brief Legacy helicopter yaw feedforward (DEPRECATED)
        /// @deprecated Traditional helicopter control tuning - functionality removed
        k_param_heli_yaw_ff,        // remove
        
        /// @brief Legacy helicopter stabilizing collective minimum (DEPRECATED)
        /// @deprecated Traditional helicopter collective control - functionality removed
        k_param_heli_stab_col_min,  // remove
        
        /// @brief Legacy helicopter stabilizing collective maximum (DEPRECATED)
        /// @deprecated Traditional helicopter collective control - functionality removed
        k_param_heli_stab_col_max,  // remove
        
        /// @brief Legacy helicopter rotor speed control servo (DEPRECATED)
        /// @deprecated Traditional helicopter RSC control - functionality removed
        k_param_heli_servo_rsc,     // 89 = full! - remove

        //
        // MOTORS AND SAFETY SYSTEMS (90-96)
        // Core motor control, failsafes, and operational safety parameters  
        //
        
        /// @brief Motor control and mixing parameter group
        /// @details ESC configuration, motor mixing, and output management
        /// @warning SAFETY CRITICAL: Incorrect values cause loss of control
        /// @see libraries/AP_Motors for motor control configuration
        k_param_motors = 90,
        
        /// @brief Automatic disarm delay in seconds after landing
        /// @details Time delay before motors automatically shut down after landing
        /// @note Prevents accidental motor restart while on ground
        /// @range 0-127 seconds, typical: 10-20 seconds
        k_param_disarm_delay,
        
        /// @brief Crash detection and failsafe enable flag
        /// @details Enables automatic disarm on crash detection
        /// @warning SAFETY FEATURE: Prevents motor damage and injury after crashes
        /// @note Uses IMU data to detect abnormal vehicle orientation
        k_param_fs_crash_check,
        
        /// @brief Throw mode motor start behavior configuration
        /// @details Motor startup behavior for throw-to-launch flight mode
        /// @note Options: immediate start, altitude-based start, throw detection
        /// @see Mode::THROW for throw mode implementation details
        k_param_throw_motor_start,
        
        /// @brief Return-to-launch altitude calculation method  
        /// @details Defines how RTL climb altitude is calculated
        /// @note Options: relative to home, relative to current, terrain-following
        /// @see Mode::RTL for return-to-launch implementation
        k_param_rtl_alt_type,
        
        /// @brief Object avoidance system parameter group
        /// @details Proximity sensor-based collision avoidance configuration
        /// @note Enables automatic avoidance of detected obstacles
        /// @see libraries/AC_Avoidance for avoidance system configuration
        k_param_avoid,
        
        /// @brief ADS-B traffic-based avoidance parameter group
        /// @details Aircraft collision avoidance using ADS-B transponder data
        /// @warning Collision avoidance system - verify proper operation regularly
        /// @see libraries/AC_Avoidance for traffic avoidance configuration
        k_param_avoidance_adsb,

        //
        // SIGNAL STRENGTH MONITORING (97)
        // Radio control link quality and telemetry strength monitoring
        //
        
        /// @brief Received Signal Strength Indicator parameter group
        /// @details RC transmitter and telemetry link signal strength monitoring
        /// @note Provides real-time link quality information for pilot awareness
        /// @see libraries/AP_RSSI for signal strength monitoring configuration
        k_param_rssi = 97,
                
        //
        // 100: Inertial Nav
        //
        k_param_inertial_nav = 100, // deprecated
        k_param_wp_nav,
        k_param_attitude_control,
        k_param_pos_control,
        k_param_circle_nav,
        k_param_loiter_nav,     // 105
        k_param_custom_control,

        // 110: Telemetry control
        //
        k_param_gcs0_unused = 110,   // unused in ArduPilot-4.7
        k_param_gcs1_unused,         // unused in ArduPilot-4.7
        k_param_sysid_this_mav_old,
        k_param_sysid_my_gcs_old,
        k_param_serial1_baud_old, // deprecated
        k_param_telem_delay_old,     // used for conversion in ArduPilot-4.7
        k_param_gcs2_unused,         // unused in ArduPilot-4.7
        k_param_serial2_baud_old, // deprecated
        k_param_serial2_protocol, // deprecated
        k_param_serial_manager_old,
        k_param_ch9_option_old,
        k_param_ch10_option_old,
        k_param_ch11_option_old,
        k_param_ch12_option_old,
        k_param_takeoff_trigger_dz_old,
        k_param_gcs3_unused,         // unused in ArduPilot-4.7
        k_param_gcs_pid_mask,    // 126
        k_param_gcs4_unused,         // unused in ArduPilot-4.7
        k_param_gcs5_unused,         // unused in ArduPilot-4.7
        k_param_gcs6_unused,         // unused in ArduPilot-4.7

        //
        // 135 : reserved for Solo until features merged with master
        //
        k_param_rtl_speed_cms = 135,
        k_param_fs_batt_curr_rtl,
        k_param_rtl_cone_slope, // 137

        //
        // 140: Sensor parameters
        //
        k_param_imu = 140, // deprecated - can be deleted
        k_param_battery_monitoring = 141,   // deprecated - can be deleted
        k_param_volt_div_ratio, // deprecated - can be deleted
        k_param_curr_amp_per_volt,  // deprecated - can be deleted
        k_param_input_voltage,  // deprecated - can be deleted
        k_param_pack_capacity,  // deprecated - can be deleted
        k_param_compass_enabled_deprecated,
        k_param_compass,
        k_param_rangefinder_enabled_old, // deprecated
        k_param_frame_type,
        k_param_optflow_enabled,    // deprecated
        k_param_fs_batt_voltage,    // unused - moved to AP_BattMonitor
        k_param_ch7_option_old,
        k_param_auto_slew_rate,     // deprecated - can be deleted
        k_param_rangefinder_type_old,     // deprecated
        k_param_super_simple = 155,
        k_param_axis_enabled = 157, // deprecated - remove with next eeprom number change
        k_param_copter_leds_mode,   // deprecated - remove with next eeprom number change
        k_param_ahrs, // AHRS group // 159

        //
        // 160: Navigation parameters
        //
        k_param_rtl_altitude = 160,
        k_param_crosstrack_gain,    // deprecated - remove with next eeprom number change
        k_param_rtl_loiter_time,
        k_param_rtl_alt_final,
        k_param_tilt_comp, // 164 deprecated - remove with next eeprom number change


        //
        // Camera and mount parameters
        //
        k_param_camera = 165,
        k_param_camera_mount,
        k_param_camera_mount2,      // deprecated

        //
        // Battery monitoring parameters
        //
        k_param_battery_volt_pin = 168, // deprecated - can be deleted
        k_param_battery_curr_pin,   // 169 deprecated - can be deleted

        //
        // 170: Radio settings
        //
        k_param_rc_1_old = 170,
        k_param_rc_2_old,
        k_param_rc_3_old,
        k_param_rc_4_old,
        k_param_rc_5_old,
        k_param_rc_6_old,
        k_param_rc_7_old,
        k_param_rc_8_old,
        k_param_rc_10_old,
        k_param_rc_11_old,
        k_param_throttle_min,           // remove
        k_param_throttle_max,           // remove
        k_param_failsafe_throttle,
        k_param_throttle_fs_action,     // remove
        k_param_failsafe_throttle_value,
        k_param_throttle_trim,          // remove
        k_param_esc_calibrate,
        k_param_rc_tuning_param,
        k_param_rc_tuning_param_high_old,   // unused
        k_param_rc_tuning_param_low_old,    // unused
        k_param_rc_speed = 192,
        k_param_failsafe_battery_enabled, // unused - moved to AP_BattMonitor
        k_param_throttle_mid,           // remove
        k_param_failsafe_gps_enabled,   // remove
        k_param_rc_9_old,
        k_param_rc_12_old,
        k_param_failsafe_gcs,
        k_param_rcmap, // 199

        //
        // 200: flight modes
        //
        k_param_flight_mode1 = 200,
        k_param_flight_mode2,
        k_param_flight_mode3,
        k_param_flight_mode4,
        k_param_flight_mode5,
        k_param_flight_mode6,
        k_param_simple_modes,
        k_param_flight_mode_chan,
        k_param_initial_mode,

        //
        // 210: Waypoint data
        //
        k_param_waypoint_mode = 210, // remove
        k_param_command_total,       // remove
        k_param_command_index,       // remove
        k_param_command_nav_index,   // remove
        k_param_waypoint_radius,     // remove
        k_param_circle_radius,       // remove
        k_param_waypoint_speed_max,  // remove
        k_param_land_speed,
        k_param_auto_velocity_z_min, // remove
        k_param_auto_velocity_z_max, // remove - 219
        k_param_land_speed_high,

        //
        // 220: PI/D Controllers
        //
        k_param_acro_rp_p = 221,    // remove
        k_param_axis_lock_p,        // remove
        k_param_pid_rate_roll,      // remove
        k_param_pid_rate_pitch,     // remove
        k_param_pid_rate_yaw,       // remove
        k_param_p_stabilize_roll,   // remove
        k_param_p_stabilize_pitch,  // remove
        k_param_p_stabilize_yaw,    // remove
        k_param_p_pos_xy,           // remove
        k_param_p_loiter_lon,       // remove
        k_param_pid_loiter_rate_lat,    // remove
        k_param_pid_loiter_rate_lon,    // remove
        k_param_pid_nav_lat,        // remove
        k_param_pid_nav_lon,        // remove
        k_param_p_alt_hold,             // remove
        k_param_p_vel_z,                // remove
        k_param_pid_optflow_roll,       // remove
        k_param_pid_optflow_pitch,      // remove
        k_param_acro_balance_roll_old,  // remove
        k_param_acro_balance_pitch_old, // remove
        k_param_pid_accel_z,            // remove
        k_param_acro_balance_roll,
        k_param_acro_balance_pitch,
        k_param_acro_yaw_p,             // remove
        k_param_autotune_axis_bitmask, // remove
        k_param_autotune_aggressiveness, // remove
        k_param_pi_vel_xy,              // remove
        k_param_fs_ekf_action,
        k_param_rtl_climb_min,
        k_param_rpm_sensor,
        k_param_autotune_min_d, // remove
        k_param_arming, // 252  - AP_Arming
        k_param_logger = 253, // 253 - Logging Group

        // 254,255: reserved

        k_param_vehicle = 257, // vehicle common block of parameters
        k_param_throw_altitude_min,
        k_param_throw_altitude_max,
        k_param__gcs,
        k_param_throw_altitude_descend,
        k_param_throw_altitude_ascend,

        // the k_param_* space is 9-bits in size
        // 511: reserved
        // the k_param_* space is 9-bits in size
        // 511: reserved
    };

    //
    // PARAMETER DECLARATIONS
    // Actual parameter variables that store user-configurable values
    //

    /// @brief Parameter format version for EEPROM compatibility validation
    /// @details Automatically managed version number ensuring parameter compatibility
    /// @warning Never modify directly - system managed for data integrity
    /// @note Used by AP_Param to detect incompatible parameter layouts
    AP_Int16        format_version;

    /// @brief Throttle input low-pass filter time constant
    /// @details Smoothing filter applied to pilot throttle stick input
    /// @param value Filter time constant in seconds
    /// @range 0.0 to 2.0 seconds
    /// @default 0.0 (no filtering)
    /// @note Higher values create smoother response but add input delay
    /// @warning Excessive filtering may prevent rapid throttle response in emergencies
    AP_Float        throttle_filt;
    
    /// @brief Throttle stick behavior and center position configuration
    /// @details Defines throttle stick interpretation and response characteristics
    /// @param value Throttle behavior mode selector
    /// @values 0:Center stick provides zero thrust, 1:Center stick hovers, 2:Spring-loaded center
    /// @default 1 (center stick hover)
    /// @note Affects pilot throttle control feel and auto-takeoff behavior
    /// @warning Incorrect setting may cause unexpected throttle response
    AP_Int16        throttle_behavior;
    
    /// @brief Automatic takeoff target altitude in centimeters
    /// @details Default climb altitude for autonomous takeoff operations
    /// @param value Target altitude above launch point
    /// @range 100 to 10000 centimeters (1m to 100m)
    /// @default 250 centimeters (2.5m)
    /// @units centimeters
    /// @warning SAFETY CRITICAL: Verify clearance above obstacles and airspace limits
    /// @note Used by AUTO mode takeoff commands and guided takeoff operations
    AP_Float        pilot_takeoff_alt;

    //
    // RETURN-TO-LAUNCH PARAMETERS (Conditionally compiled)
    // Critical failsafe system for autonomous return to home position
    //
#if MODE_RTL_ENABLED
    /// @brief Return-to-Launch altitude in centimeters
    /// @details Altitude vehicle climbs to during RTL before returning home
    /// @param value Target RTL altitude above launch point  
    /// @range 0 to 8000 centimeters (0 to 80m), 0=current altitude
    /// @default 1500 centimeters (15m)
    /// @units centimeters
    /// @warning SAFETY CRITICAL: Must clear all obstacles between vehicle and home
    /// @note Zero value maintains current altitude during return
    AP_Int32        rtl_altitude;
    
    /// @brief Return-to-Launch horizontal speed in centimeters/second
    /// @details Maximum horizontal velocity during autonomous return flight
    /// @param value RTL flight speed limit
    /// @range 100 to 2000 cm/s (1 to 20 m/s)
    /// @default 1500 cm/s (15 m/s)
    /// @units centimeters per second
    /// @note Lower speeds provide more stable flight, higher speeds faster return
    AP_Int16        rtl_speed_cms;
    
    /// @brief Return-to-Launch descent cone slope
    /// @details Cone angle for gradual descent during final RTL approach
    /// @param value Descent cone slope ratio (rise/run)
    /// @range 0.1 to 10.0
    /// @default 3.0 (approximately 70° cone)
    /// @note Higher values create steeper descent angles
    /// @warning Steep angles may cause altitude loss if underpowered
    AP_Float        rtl_cone_slope;
    
    /// @brief Return-to-Launch final altitude in centimeters
    /// @details Altitude maintained during final RTL loiter before landing
    /// @param value Final loiter altitude above launch point
    /// @range 0 to 1000 centimeters (0 to 10m)
    /// @default 0 centimeters (land immediately)
    /// @units centimeters  
    /// @note Zero value triggers immediate landing upon reaching home
    AP_Int16        rtl_alt_final;
    
    /// @brief Return-to-Launch minimum climb altitude in centimeters
    /// @details Minimum altitude gain before beginning horizontal RTL flight
    /// @param value Minimum climb distance from current position
    /// @range 0 to 3000 centimeters (0 to 30m)
    /// @default 0 centimeters (no minimum climb)
    /// @units centimeters
    /// @note Ensures obstacle clearance when RTL is triggered at low altitude
    AP_Int16        rtl_climb_min;              // rtl minimum climb in cm
    
    /// @brief Return-to-Launch loiter time in milliseconds
    /// @details Duration to hover at home position before initiating landing
    /// @param value Loiter time at RTL final altitude
    /// @range 0 to 60000 milliseconds (0 to 60 seconds)
    /// @default 5000 milliseconds (5 seconds)
    /// @units milliseconds
    /// @note Provides time for pilot to assess landing conditions
    AP_Int32        rtl_loiter_time;
    
    /// @brief Return-to-Launch altitude calculation method
    /// @details Determines how RTL altitude is interpreted and calculated
    /// @param value RTL altitude reference mode
    /// @values 0:Relative to launch altitude, 1:Relative to current altitude, 2:Terrain relative
    /// @default 0 (relative to home)
    /// @note Terrain mode requires terrain database or rangefinder
    /// @see ModeRTL::RTLAltType enumeration for detailed options
    AP_Enum<ModeRTL::RTLAltType> rtl_alt_type;
#endif

    //
    // GROUND CONTROL STATION FAILSAFE PARAMETERS
    // Communication loss detection and recovery behavior
    //
    
    /// @brief Ground Control Station communication failsafe behavior
    /// @details Action taken when GCS heartbeat communication is lost
    /// @param value Failsafe response mode
    /// @values 0:Disabled, 1:RTL, 2:Land, 3:SmartRTL or RTL, 4:SmartRTL or Land
    /// @default 1 (Return to Launch)
    /// @warning SAFETY CRITICAL: Defines behavior when ground control is lost
    /// @note Triggers after 5 seconds of missing GCS heartbeat messages
    AP_Int8         failsafe_gcs;               // ground station failsafe behavior
    
    /// @brief GPS horizontal dilution of precision quality threshold
    /// @details Maximum HDOP value considered acceptable for navigation
    /// @param value GPS accuracy threshold (HDOP * 100)
    /// @range 100 to 1000 (1.0 to 10.0 HDOP)
    /// @default 230 (2.3 HDOP)
    /// @units HDOP * 100
    /// @warning Navigation quality control - affects mode availability
    /// @note Lower values require better GPS accuracy for navigation modes
    AP_Int16        gps_hdop_good;              // GPS Hdop value at or below this value represent a good position

    //
    // FLIGHT ASSISTANCE FEATURES
    //
    
    /// @brief Super Simple flight mode enable flag
    /// @details Simplified control where forward/back always moves relative to launch heading
    /// @param value Super Simple mode enable bitmask
    /// @range 0 to 63 (bitmask for flight modes 1-6)
    /// @default 0 (disabled)
    /// @note Bit 0=Mode1, Bit 1=Mode2, etc. Set bit to enable for that mode
    /// @warning Changes vehicle orientation reference - train pilots before use
    AP_Int8         super_simple;

    /// @brief Waypoint navigation yaw behavior during missions
    /// @details Controls aircraft heading during autonomous waypoint navigation
    /// @param value Yaw control mode during missions
    /// @values 0:Never change yaw, 1:Face next waypoint, 2:Face along track, 3:Face away from launch, 4:Face toward launch
    /// @default 1 (face next waypoint)
    /// @note Affects mission execution efficiency and camera/sensor pointing
    /// @warning May conflict with payload pointing requirements
    AP_Int8         wp_yaw_behavior;            // controls how the autopilot controls yaw during missions

    //
    // POSITION HOLD MODE PARAMETERS (Conditionally compiled)
    // Precise position maintenance with intelligent braking
    //
#if MODE_POSHOLD_ENABLED
    /// @brief Position Hold brake rotation rate in degrees per second
    /// @details Maximum yaw rate during aggressive braking maneuvers
    /// @param value Angular rotation rate during position hold braking
    /// @range 10 to 100 degrees/second
    /// @default 50 degrees/second  
    /// @units degrees per second
    /// @warning High values may cause instability during rapid deceleration
    /// @note Used when vehicle needs to brake quickly while maintaining position
    AP_Int16        poshold_brake_rate_degs;    // PosHold flight mode's rotation rate during braking in deg/sec
    
    /// @brief Position Hold maximum brake lean angle in centidegrees
    /// @details Maximum tilt angle allowed during aggressive braking
    /// @param value Maximum lean angle during position hold braking
    /// @range 1000 to 4500 centidegrees (10° to 45°)
    /// @default 3000 centidegrees (30°)
    /// @units centidegrees
    /// @warning Excessive angles reduce braking effectiveness and may cause tip-over
    /// @note Balances braking performance with vehicle stability requirements
    AP_Int16        poshold_brake_angle_max;    // PosHold flight mode's max lean angle during braking in centi-degrees
#endif

    //
    // WAYPOINT AND VERTICAL MOTION PARAMETERS
    // Landing approach and pilot-commanded vertical velocity limits
    //
    
    /// @brief Final landing approach speed in centimeters per second
    /// @details Descent rate during final landing phase below LAND_SPEED_HIGH altitude
    /// @param value Final landing descent velocity
    /// @range 30 to 200 cm/s (0.3 to 2.0 m/s)
    /// @default 50 cm/s (0.5 m/s)
    /// @units centimeters per second
    /// @warning SAFETY CRITICAL: Too fast may cause hard landing, too slow extends landing time
    /// @note Slower speeds provide gentler landings but increase wind drift risk
    AP_Int16        land_speed;
    
    /// @brief High altitude landing approach speed in centimeters per second
    /// @details Descent rate during initial landing phase above LAND_SPEED_HIGH altitude
    /// @param value High altitude landing descent velocity  
    /// @range 100 to 500 cm/s (1.0 to 5.0 m/s)
    /// @default 200 cm/s (2.0 m/s)
    /// @units centimeters per second
    /// @note Faster descent at altitude reduces landing duration and wind exposure
    AP_Int16        land_speed_high;
    
    /// @brief Maximum pilot-commanded vertical ascent velocity in centimeters per second
    /// @details Velocity limit for upward motion via pilot stick input
    /// @param value Maximum pilot climb rate
    /// @range 50 to 1000 cm/s (0.5 to 10 m/s)
    /// @default 250 cm/s (2.5 m/s)
    /// @units centimeters per second
    /// @warning High values may exceed motor capability causing altitude loss
    /// @note Balances responsive climb with motor power limitations
    AP_Int16        pilot_speed_up;    // maximum vertical ascending velocity the pilot may request
    
    /// @brief Maximum pilot-commanded vertical acceleration in centimeters per second²
    /// @details Acceleration limit for altitude changes via pilot stick input
    /// @param value Maximum pilot vertical acceleration
    /// @range 50 to 500 cm/s² (0.5 to 5.0 m/s²)
    /// @default 100 cm/s² (1.0 m/s²)
    /// @units centimeters per second squared
    /// @note Higher values provide more responsive altitude control
    AP_Int16        pilot_accel_z;               // vertical acceleration the pilot may request

    //
    // THROTTLE FAILSAFE PARAMETERS  
    // Radio control signal loss detection and recovery
    //
    
    /// @brief Throttle failsafe enable and behavior configuration
    /// @details Action taken when RC throttle signal is lost or invalid
    /// @param value Failsafe behavior mode
    /// @values 0:Disabled, 1:Return to Launch, 2:Land immediately, 3:SmartRTL or Land  
    /// @default 1 (Return to Launch)
    /// @warning SAFETY CRITICAL: Defines behavior when manual control is lost
    /// @note Triggers when throttle PWM drops below failsafe threshold
    AP_Int8         failsafe_throttle;
    
    /// @brief RC throttle failsafe trigger threshold in PWM microseconds
    /// @details PWM value below which throttle failsafe is triggered
    /// @param value Failsafe trigger threshold
    /// @range 800 to 1200 microseconds PWM
    /// @default 975 microseconds
    /// @units PWM microseconds
    /// @warning Must be below normal throttle range to prevent false triggers
    /// @note Typically set 25-50μs below minimum expected throttle value
    AP_Int16        failsafe_throttle_value;
    
    /// @brief Throttle control stick deadzone in PWM microseconds
    /// @details Neutral zone around throttle center where no output change occurs
    /// @param value Deadzone size around throttle center
    /// @range 0 to 200 microseconds PWM
    /// @default 100 microseconds
    /// @units PWM microseconds
    /// @note Prevents unintended throttle changes from transmitter jitter or vibration
    AP_Int16        throttle_deadzone;

    // Flight modes
    //
    AP_Int8         flight_mode1;
    AP_Int8         flight_mode2;
    AP_Int8         flight_mode3;
    AP_Int8         flight_mode4;
    AP_Int8         flight_mode5;
    AP_Int8         flight_mode6;
    AP_Int8         simple_modes;
    AP_Int8         flight_mode_chan;
    AP_Int8         initial_mode;

    // Misc
    //
    AP_Int32        log_bitmask;
    AP_Int8         esc_calibrate;
    AP_Int8         rc_tuning_param;
    AP_Int8         frame_type;
    AP_Int8         disarm_delay;

    AP_Int8         land_repositioning;
    AP_Int8         fs_ekf_action;
    AP_Int8         fs_crash_check;
    AP_Float        fs_ekf_thresh;
    AP_Int16        gcs_pid_mask;

#if MODE_THROW_ENABLED
    AP_Enum<ModeThrow::PreThrowMotorState>         throw_motor_start;
    AP_Int16         throw_altitude_min; // minimum altitude in m above which a throw can be detected
    AP_Int16         throw_altitude_max; // maximum altitude in m below which a throw can be detected

    AP_Float         throw_altitude_descend;    // target altitude (meters) to descend during a drop, (must be positive)
    AP_Float         throw_altitude_ascend;     // target altitude (meters) to ascend during a throw upwards, (must be positive)
#endif

    AP_Int16                rc_speed; // speed of fast RC Channels in Hz

#if MODE_ACRO_ENABLED || MODE_SPORT_ENABLED
    // Acro parameters
    AP_Float                acro_balance_roll;
    AP_Float                acro_balance_pitch;
#endif

#if MODE_ACRO_ENABLED
    // Acro parameters
    AP_Int8                 acro_trainer;
#endif

    // Note: keep initializers here in the same order as they are declared
    // above.
    Parameters()
    {
    }
};

/**
 * @class ParametersG2  
 * @brief Extended parameter storage class for ArduCopter features beyond 256-parameter limit
 * 
 * @details This secondary parameter class provides storage for additional configurable
 *          parameters that were added after the original Parameters class reached the
 *          9-bit addressing limit (512 total keys, with practical limit around 256).
 *          The G2 system enables continued parameter expansion without breaking
 *          existing EEPROM storage compatibility.
 * 
 * ARCHITECTURAL BENEFITS:
 * - Maintains backward compatibility with existing parameter storage
 * - Enables unlimited parameter expansion through nested parameter groups
 * - Supports conditional compilation for memory optimization
 * - Provides logical grouping of related advanced features
 * 
 * PARAMETER ORGANIZATION:
 * - Advanced flight modes and features
 * - Extended sensor and actuator support
 * - Developer and debugging parameters
 * - Future feature expansion capability
 * 
 * @warning Parameter modifications require understanding of AP_Param GroupInfo system
 * @note Parameters in G2 are accessed through hierarchical parameter names (e.g., "G2_PARAM")
 * @note Conditional compilation extensively used to optimize memory usage
 * 
 * @see Parameters class for primary parameter storage
 * @see AP_Param::GroupInfo for parameter metadata system
 * @see setup() function for G2 parameter initialization
 */
class ParametersG2 {
public:
    /// @brief Constructor for extended parameter group
    /// @details Initializes G2 parameter structure with conditional feature support
    /// @note Constructor syntax accommodated for extensive conditional compilation
    ParametersG2(void);

    /// @brief Primary parameter metadata for AP_Param system
    /// @details Static structure defining parameter storage layout and access information
    /// @note Used by AP_Param to locate and manage parameter storage in EEPROM
    static const struct AP_Param::GroupInfo var_info[];
    
    /// @brief Secondary parameter metadata for additional parameter groups  
    /// @details Extended metadata structure for parameters requiring additional GroupInfo entries
    /// @note Enables hierarchical parameter organization beyond single GroupInfo limitations
    static const struct AP_Param::GroupInfo var_info2[];

    //
    // NAVIGATION PARAMETERS
    //
    
    /// @brief Minimum altitude for waypoint navigation control activation
    /// @details Altitude above launch point where autonomous navigation begins during takeoff
    /// @param value Minimum navigation altitude threshold
    /// @range 0.0 to 10.0 meters
    /// @default 0.0 meters (navigation active immediately)
    /// @units meters
    /// @note Prevents navigation commands until adequate altitude for safe maneuvering
    /// @warning Zero value allows immediate navigation - ensure adequate clearance
    AP_Float wp_navalt_min;

    /// @brief Unused integer for constructor compatibility
    /// @details Placeholder parameter enabling simplified ParametersG2 constructor syntax
    /// @note Required for clean conditional compilation with extensive #if blocks
    /// @warning Internal use only - not a user-configurable parameter
    uint8_t unused_integer;

    //
    // HARDWARE INTERFACE PARAMETERS
    //
    
    /// @brief Hardware button interface pointer (Conditionally compiled)
    /// @details Pointer to button input handler for hardware button support
    /// @note Only compiled when HAL_BUTTON_ENABLED is defined
    /// @see libraries/AP_Button for button input handling
#if HAL_BUTTON_ENABLED
    AP_Button *button_ptr;
#endif

    //  
    // THROW MODE PARAMETERS (Conditionally compiled)
    // Hand-launch detection and automatic flight mode transition
    //
#if MODE_THROW_ENABLED
    /// @brief Flight mode to enter after successful throw detection
    /// @details Automatic mode transition following throw-to-launch sequence  
    /// @param value Target flight mode after throw detection
    /// @range 0-255 (flight mode numbers)
    /// @default Mode::Number::LOITER
    /// @note Common options: Loiter, AltHold, Guided for safe post-throw flight
    /// @warning Ensure selected mode is appropriate for autonomous flight
    AP_Int8 throw_nextmode;
    
    /// @brief Throw detection and launch method configuration
    /// @details Type of throw launch detection algorithm to use
    /// @param value Throw detection method
    /// @see ModeThrow::ThrowType enumeration for available detection methods
    /// @note Different methods optimize for various launch techniques
    /// @warning Incorrect setting may prevent proper throw detection
    AP_Enum<ModeThrow::ThrowType> throw_type;
#endif

    //
    // FLIGHT DYNAMICS COMPENSATION PARAMETERS
    //
    
    /// @brief Ground effect compensation enable/disable flag
    /// @details Enables aerodynamic ground effect compensation during takeoff/landing
    /// @param value Ground effect compensation enable
    /// @values 0:Disabled, 1:Enabled
    /// @default 1 (Enabled)
    /// @note Improves altitude control accuracy near ground surface
    /// @warning Disable if experiencing altitude oscillations during landing
    AP_Int8 gndeffect_comp_enabled;

#if AP_TEMPCALIBRATION_ENABLED
    // temperature calibration handling
    AP_TempCalibration temp_calibration;
#endif

#if AP_BEACON_ENABLED
    // beacon (non-GPS positioning) library
    AP_Beacon beacon;
#endif

#if HAL_PROXIMITY_ENABLED
    // proximity (aka object avoidance) library
    AP_Proximity proximity;
#endif

#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    // advanced failsafe library
    AP_AdvancedFailsafe_Copter afs;
#endif

    //
    // DEVELOPER AND DEBUGGING PARAMETERS
    //
    
    /// @brief Developer options bitmask for advanced features and debugging
    /// @details Bitmask enabling developer-specific features and diagnostic modes
    /// @param value Developer options bitmask
    /// @bitmask 0:DevOptionADSBAVOID, 1:VFR_HUDRelativeAlt, 2:SetAttitudeTarget_ThrustAsThrust
    /// @default 0 (All developer options disabled)
    /// @note For advanced users and developers only
    /// @warning Enabling options may affect flight performance or safety
    AP_Int32 dev_options;

    //
    // ACRO MODE PARAMETERS (Conditionally compiled)
    //
#if MODE_ACRO_ENABLED
    /// @brief Acro mode throttle mid-point for attitude control
    /// @details Throttle value representing neutral/hover point in acro flight mode
    /// @param value Acro throttle mid-point
    /// @range 0.0 to 1.0 (normalized throttle)
    /// @default 0.5 (50% throttle)
    /// @units normalized
    /// @note Used for attitude control calculations in acro mode
    /// @warning Incorrect value affects acro mode responsiveness and safety
    AP_Float acro_thr_mid;
#endif

    //
    // VEHICLE CONFIGURATION PARAMETERS
    //
    
    /// @brief Vehicle frame class configuration
    /// @details Fundamental vehicle frame geometry classification
    /// @param value Frame class identifier
    /// @values 0:Quad, 1:Hexa, 2:Octa, 3:OctaQuad, 4:Y6, 5:Heli, 6:Tri, 7:SingleCopter, 8:CoaxCopter
    /// @default 0 (Quadcopter)
    /// @note Determines motor mixing algorithms and control behavior
    /// @warning Incorrect frame class causes unpredictable flight behavior
    /// @see FRAME_TYPE parameter for detailed frame configuration
    AP_Int8 frame_class;

    // RC input channels
    RC_Channels_Copter rc_channels;
    
    // control over servo output ranges
    SRV_Channels servo_channels;

#if MODE_SMARTRTL_ENABLED
    // Safe RTL library
    AP_SmartRTL smart_rtl;
#endif

    // wheel encoder and winch
#if AP_WINCH_ENABLED
    AP_Winch winch;
#endif

    //
    // PILOT VELOCITY CONTROL PARAMETERS
    //
    
    /// @brief Maximum pilot-commanded descent velocity  
    /// @details Maximum vertical descending velocity the pilot may request
    /// @param value Maximum descent velocity
    /// @range 50 to 500 cm/s
    /// @default 150 cm/s  
    /// @units cm/s
    /// @note Complements pilot_speed_up parameter for asymmetric vertical control
    /// @warning High values may exceed vehicle descent capability or safety limits
    AP_Int16    pilot_speed_dn;

    //
    // LANDING BEHAVIOR PARAMETERS
    //
    
    /// @brief Low altitude threshold for final landing stage
    /// @details Altitude below which final landing behavior is activated
    /// @param value Final landing stage altitude threshold
    /// @range 0 to 200 cm
    /// @default 20 cm
    /// @units cm
    /// @note Triggers final descent speed and motor behavior changes
    /// @warning Very low values may cause hard landings on uneven terrain
    AP_Int16 land_alt_low;

#if TOY_MODE_ENABLED
    ToyMode toy_mode;
#endif

#if MODE_FLOWHOLD_ENABLED
    // we need a pointer to the mode for the G2 table
    void *mode_flowhold_ptr;
#endif

#if MODE_FOLLOW_ENABLED
    // follow
    AP_Follow follow;
#endif

#if USER_PARAMS_ENABLED
    // User custom parameters
    UserParameters user_parameters;
#endif

#if AUTOTUNE_ENABLED
    // we need a pointer to autotune for the G2 table
    void *autotune_ptr;
#endif

    AP_Float tuning_min;
    AP_Float tuning_max;

#if AP_OAPATHPLANNER_ENABLED
    // object avoidance path planning
    AP_OAPathPlanner oa;
#endif

#if MODE_SYSTEMID_ENABLED
    // we need a pointer to the mode for the G2 table
    void *mode_systemid_ptr;
#endif

    //
    // VIBRATION FAILSAFE PARAMETERS  
    //
    
    /// @brief Vibration failsafe enable/disable flag
    /// @details Enables automatic failsafe response to excessive vibration levels
    /// @param value Vibration failsafe enable
    /// @values 0:Disabled, 1:Enabled, 2:LandMode
    /// @default 1 (Enabled)
    /// @note Excessive vibration can cause flight instability and sensor errors
    /// @warning Disable only if false triggers occur; vibration indicates mechanical issues
    /// @see IMU_ACCEL_VIBE_MAX and IMU_GYRO_VIBE_MAX for vibration thresholds
    AP_Int8 fs_vibe_enabled;

    /// @brief Failsafe behavior configuration bitmask  
    /// @details Advanced failsafe behavior modification options
    /// @param value Failsafe options bitmask (parameter #36)
    /// @bitmask 0:ContinueAutoOnRCFailsafe, 1:ContinueAutoOnGCSFailsafe, 2:ContinueAutoOnBattFailsafe
    /// @bitmask 3:DoNotDisarmOnLowBattery, 4:EnableModeChangeOnFailsafe, 5:IgnoreRCReceiver
    /// @default 0 (Default failsafe behaviors)
    /// @note Advanced feature - modify only with deep understanding of failsafe systems
    /// @warning Incorrect configuration may compromise flight safety
    AP_Int32 fs_options;

#if MODE_AUTOROTATE_ENABLED
    // Autonmous autorotation
    AC_Autorotation arot;
#endif

#if MODE_ZIGZAG_ENABLED
    // we need a pointer to the mode for the G2 table
    void *mode_zigzag_ptr;
#endif

    // command model parameters
#if MODE_ACRO_ENABLED || MODE_SPORT_ENABLED
    AC_CommandModel command_model_acro_rp;
#endif

#if MODE_ACRO_ENABLED || MODE_DRIFT_ENABLED
    AC_CommandModel command_model_acro_y;
#endif

    AC_CommandModel command_model_pilot_y;

#if MODE_ACRO_ENABLED
    AP_Int8 acro_options;
#endif

#if MODE_AUTO_ENABLED
    AP_Int32 auto_options;
#endif

#if MODE_GUIDED_ENABLED
    AP_Int32 guided_options;
#endif

    //
    // GROUND CONTROL STATION FAILSAFE PARAMETERS
    //
    
    /// @brief Ground Control Station communication timeout threshold
    /// @details Time without GCS heartbeat messages before triggering GCS failsafe
    /// @param value GCS communication timeout period
    /// @range 0.25 to 30.0 seconds  
    /// @default 5.0 seconds
    /// @units seconds
    /// @note Zero disables GCS failsafe functionality
    /// @warning Very short timeouts may cause false triggers due to network delays
    AP_Float fs_gcs_timeout;

    //
    // RETURN-TO-LAUNCH MODE OPTIONS (Conditionally compiled)
    //
#if MODE_RTL_ENABLED  
    /// @brief Return-to-Launch behavior configuration bitmask
    /// @details Advanced RTL behavior modification options
    /// @param value RTL options bitmask
    /// @bitmask 0:IgnorePilotYaw, 1:ClimbBeforeMove, 2:UseNonGPSPosition
    /// @default 0 (Standard RTL behavior)
    /// @note Advanced feature for customizing RTL flight behavior
    /// @warning Incorrect settings may affect safe return-to-home capability
    AP_Int32 rtl_options;
#endif

    //
    // GLOBAL FLIGHT BEHAVIOR OPTIONS
    //
    
    /// @brief General flight behavior configuration bitmask
    /// @details Global flight behavior modification options affecting all modes
    /// @param value Flight options bitmask
    /// @bitmask 0:FlightOption_DisableArmingCheck, 1:FlightOption_AllowSpoolUpInArmed
    /// @bitmask 2:FlightOption_AllowGPSBlending, 3:FlightOption_DisableFailsafeLEDs
    /// @default 0 (Standard flight behaviors)
    /// @note Advanced feature affecting fundamental flight control behavior
    /// @warning Modifications may impact flight safety and should be tested thoroughly
    AP_Int32 flight_options;

#if AP_RANGEFINDER_ENABLED
    AP_Float rangefinder_filt;
#endif

#if MODE_GUIDED_ENABLED
    AP_Float guided_timeout;
#endif

    AP_Int8                 surftrak_mode;
    AP_Int8                 failsafe_dr_enable;
    AP_Int16                failsafe_dr_timeout;
    AP_Float                surftrak_tc;

    //
    // TAKEOFF CONTROL PARAMETERS
    //
    
    /// @brief Throttle slew rate limiting during takeoff
    /// @details Time constant for throttle ramp-up during takeoff sequence
    /// @param value Takeoff throttle slew time
    /// @range 0.5 to 5.0 seconds
    /// @default 2.0 seconds
    /// @units seconds
    /// @note Prevents abrupt throttle increases that could damage propellers or cause tip-over
    /// @warning Too slow may prevent timely takeoff; too fast may cause mechanical stress
    AP_Float takeoff_throttle_slew_time;
    
    /// @brief Maximum throttle during takeoff sequence  
    /// @details Upper limit on throttle output during automatic takeoff
    /// @param value Maximum takeoff throttle
    /// @range 0.5 to 1.0 (normalized throttle)
    /// @default 0.9 (90% throttle)
    /// @units normalized
    /// @note Prevents over-throttle conditions during takeoff
    /// @warning Setting too low may prevent successful takeoff at high altitudes or heavy loads
    AP_Float takeoff_throttle_max;
    
    /// @brief Motor RPM monitoring during takeoff (Conditionally compiled)
    /// @details ESC telemetry-based motor speed validation for takeoff safety
    /// @note Only compiled when ESC telemetry available and not helicopter frame
#if HAL_WITH_ESC_TELEM && FRAME_CONFIG != HELI_FRAME
    /// @brief Minimum motor RPM required for takeoff
    /// @param value Minimum takeoff RPM threshold  
    /// @range 100 to 10000 RPM
    /// @default 1000 RPM
    /// @units RPM
    /// @note Prevents takeoff with failed or slow-spinning motors
    /// @warning Setting too high may prevent normal takeoff operation
    AP_Int16 takeoff_rpm_min;
    
    /// @brief Maximum allowable motor RPM during takeoff
    /// @param value Maximum takeoff RPM threshold
    /// @range 1000 to 50000 RPM  
    /// @default 10000 RPM
    /// @units RPM
    /// @note Protects against motor over-speed conditions during takeoff
    /// @warning Setting too low may limit takeoff performance
    AP_Int16 takeoff_rpm_max;
#endif

    // EKF variance filter cutoff
    AP_Float fs_ekf_filt_hz;

#if WEATHERVANE_ENABLED
    AC_WeatherVane weathervane;
#endif

    //
    // PAYLOAD PLACEMENT PARAMETERS
    // Configuration for autonomous payload deployment operations
    //
    
    /// @brief Thrust reduction fraction when payload placement detected
    /// @details Fraction of thrust reduction when payload placement is confirmed
    /// @param value Thrust reduction fraction
    /// @range 0.1 to 0.9
    /// @default 0.7 (70% thrust reduction)
    /// @units normalized
    /// @note Prevents excessive downward force during payload placement
    /// @warning Too low may cause altitude loss; too high may not detect placement
    AP_Float pldp_thrust_placed_fraction;
    
    /// @brief Maximum rangefinder distance for payload placement detection
    /// @details Maximum acceptable rangefinder reading to confirm successful placement
    /// @param value Maximum placement detection distance
    /// @range 0.1 to 10.0 meters
    /// @default 0.2 meters
    /// @units meters
    /// @note Distance threshold below which payload is considered successfully placed
    /// @warning Large values may cause false positive placement detection
    AP_Float pldp_range_finder_maximum_m;
    
    /// @brief Delay time after payload placement before mode change
    /// @details Hold time maintaining position after payload placement confirmation
    /// @param value Post-placement delay
    /// @range 0.5 to 10.0 seconds
    /// @default 1.0 seconds
    /// @units seconds  
    /// @note Allows payload to settle before departure
    /// @warning Too short may cause payload disturbance during departure
    AP_Float pldp_delay_s;
    
    /// @brief Descent speed during payload placement maneuver
    /// @details Controlled descent velocity during final payload deployment phase
    /// @param value Payload placement descent speed
    /// @range 0.1 to 2.0 m/s
    /// @default 0.3 m/s
    /// @units m/s
    /// @note Gentle descent prevents payload damage and improves placement accuracy
    /// @warning Too fast may damage payload; too slow increases operation time
    AP_Float pldp_descent_speed_ms;

    //
    // ATTITUDE LOGGING PARAMETERS
    // Configuration for high-rate attitude data logging
    //
    
    /// @brief High-rate attitude logging enable flag
    /// @details Enables high-frequency attitude data logging for analysis
    /// @param value Attitude logging enable
    /// @values 0:Disabled, 1:Enabled
    /// @default 0 (Disabled)
    /// @note High-rate logging increases SD card usage and processing load
    /// @warning May impact flight performance on resource-constrained hardware
    AP_Int8 att_enable;
    
    /// @brief Attitude logging decimation factor
    /// @details Frequency reduction factor for attitude logging (1 = full rate)
    /// @param value Logging decimation factor
    /// @range 1 to 20
    /// @default 4 (log every 4th sample)
    /// @units ratio
    /// @note Higher values reduce logging frequency and storage requirements
    /// @warning Very high values may miss important attitude transients
    AP_Int8 att_decimation;
};

/// @brief External declaration for ArduCopter parameter metadata table
/// @details Static parameter information table used by AP_Param system for
///          parameter discovery, validation, and EEPROM storage management
/// @note This table is automatically generated and contains metadata for all
///       parameters defined in the Parameters and ParametersG2 classes
/// @see setup.cpp for parameter table initialization and loading
/// @see AP_Param::Info structure for parameter metadata format
extern const AP_Param::Info        var_info[];
