/**
 * @file parameter_types.cpp
 * @brief Comprehensive examples of ArduPilot parameter types and usage patterns
 * 
 * @details This file demonstrates all supported parameter types, declaration patterns,
 *          and advanced usage scenarios in the ArduPilot parameter system. These
 *          examples show proper @Param tag usage, parameter validation, and
 *          integration with the AP_Param framework.
 * 
 * Source: libraries/AP_Param/docs/examples/parameter_types.cpp
 * 
 * @warning This is example code for documentation purposes. Do not include
 *          this file in actual firmware builds.
 */

#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>

//
// ============================================================================
// BASIC PARAMETER TYPE EXAMPLES
// ============================================================================
//

/**
 * @brief Example class demonstrating all basic parameter types
 * @details Shows proper declaration, documentation, and usage of scalar
 *          parameter types with comprehensive @Param tag examples
 */
class BasicParameterTypes {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    //
    // Integer Parameter Types
    //
    
    /**
     * @brief 8-bit signed integer parameter example
     * 
     * @details Demonstrates AP_Int8 usage for small integer values,
     *          boolean flags, and enumerated options. Ideal for
     *          parameters with limited range requirements.
     * 
     * @param[in] value Integer value from -128 to 127
     * 
     * @range -128 127
     * @units none
     * @increment 1
     * @user Standard
     * @group Example
     */
    AP_Int8 example_int8;
    
    /**
     * @brief Boolean enable/disable parameter
     * 
     * @details Common pattern using AP_Int8 for boolean parameters.
     *          Value 0 = disabled, value 1 = enabled. Uses @values
     *          tag for clear enumeration.
     * 
     * @param[in] enable 0=disabled, 1=enabled
     * 
     * @values 0:Disabled,1:Enabled
     * @user Standard
     * @group Control
     */
    AP_Int8 feature_enable;
    
    /**
     * @brief Flight mode enumeration parameter
     * 
     * @details Demonstrates enumerated parameter with multiple options.
     *          Each value corresponds to a specific flight mode with
     *          clear descriptions in @values tag.
     * 
     * @param[in] mode Flight mode selection
     * 
     * @values 0:Manual,1:Stabilize,2:AltHold,3:Auto,4:Guided,5:Loiter,6:RTL,7:Circle,8:Position,9:Land
     * @user Standard
     * @group FlightMode
     */
    AP_Int8 flight_mode_select;
    
    /**
     * @brief 16-bit signed integer parameter example
     * 
     * @details Demonstrates AP_Int16 usage for medium-range integer values.
     *          Common for PWM values, angles in centidegrees, and other
     *          parameters requiring precision beyond 8-bit range.
     * 
     * @param[in] value Integer value from -32,768 to 32,767
     * 
     * @range 800 2200
     * @units PWM
     * @increment 1
     * @user Standard
     * @group Servo
     */
    AP_Int16 servo_pwm_neutral;
    
    /**
     * @brief Angle parameter in centidegrees
     * 
     * @details Common pattern for storing angles with 0.01 degree precision.
     *          Centidegrees provide good resolution while staying within
     *          16-bit integer range for most angle applications.
     * 
     * @param[in] angle Angle in centidegrees (0.01 degrees)
     * 
     * @range -18000 18000
     * @units cdeg
     * @increment 10
     * @user Standard
     * @group Attitude
     */
    AP_Int16 max_bank_angle_cdeg;
    
    /**
     * @brief 32-bit signed integer parameter example
     * 
     * @details Demonstrates AP_Int32 usage for large integer values,
     *          bitmasks, GPS coordinates, and other parameters requiring
     *          extended range or precision.
     * 
     * @param[in] value Large integer value
     * 
     * @range 0 2147483647
     * @units none
     * @increment 1
     * @user Advanced
     * @group System
     */
    AP_Int32 large_counter;
    
    /**
     * @brief Bitmask parameter example
     * 
     * @details Demonstrates bitmask usage with AP_Int32 for selecting
     *          multiple options simultaneously. Each bit represents
     *          a different feature or option that can be enabled.
     * 
     * @param[in] mask Bitmask selecting enabled features
     * 
     * @bitmask 0:GPS,1:Compass,2:Barometer,3:Airspeed,4:OpticalFlow,5:Lidar,6:Beacon,7:VisualOdom,8:MotorTest,9:RangeFinder,10:Cameras,11:EKF,12:GPS_Raw,13:Compass_Raw,14:Baro_Raw
     * @user Advanced
     * @group Sensors
     */
    AP_Int32 sensor_enable_mask;
    
    //
    // Floating-Point Parameter Types
    //
    
    /**
     * @brief Single-precision floating-point parameter example
     * 
     * @details Demonstrates AP_Float usage for precise numeric values,
     *          physical measurements, ratios, and gain values. Provides
     *          full IEEE 754 single-precision range and accuracy.
     * 
     * @param[in] value Floating-point value
     * 
     * @range 0.1 100.0
     * @units m/s
     * @increment 0.1
     * @user Standard
     * @group Navigation
     */
    AP_Float maximum_speed;
    
    /**
     * @brief PID controller gain parameter
     * 
     * @details Common pattern for PID controller gains using AP_Float.
     *          Requires high precision for stable control performance.
     *          Range and increment chosen for typical control applications.
     * 
     * @param[in] gain Proportional gain value
     * 
     * @range 0.0 10.0
     * @units none
     * @increment 0.01
     * @user Standard
     * @group Control
     */
    AP_Float pid_p_gain;
    
    /**
     * @brief Physical measurement parameter
     * 
     * @details Example of parameter representing physical measurement
     *          with appropriate units, range, and precision. Shows
     *          proper documentation of measurement context.
     * 
     * @param[in] distance Distance measurement in meters
     * 
     * @range 0.1 1000.0
     * @units m
     * @increment 0.1
     * @user Standard
     * @group Sensors
     */
    AP_Float sensor_distance_offset;
    
    /**
     * @brief Percentage parameter example
     * 
     * @details Demonstrates parameter representing percentage values.
     *          Common for throttle settings, battery thresholds, and
     *          other parameters naturally expressed as percentages.
     * 
     * @param[in] percent Percentage value (0-100%)
     * 
     * @range 0 100
     * @units %
     * @increment 0.1
     * @user Standard
     * @group Power
     */
    AP_Float battery_low_percent;
};

// Parameter table for basic types
const AP_Param::GroupInfo BasicParameterTypes::var_info[] = {
    // Integer parameters
    AP_GROUPINFO("INT8_EXAMPLE", 1, BasicParameterTypes, example_int8, 42),
    AP_GROUPINFO("FEATURE_EN", 2, BasicParameterTypes, feature_enable, 0),
    AP_GROUPINFO("FLTMODE_SEL", 3, BasicParameterTypes, flight_mode_select, 1),
    
    AP_GROUPINFO("SERVO_NEUTRAL", 10, BasicParameterTypes, servo_pwm_neutral, 1500),
    AP_GROUPINFO("BANK_MAX", 11, BasicParameterTypes, max_bank_angle_cdeg, 4500),
    
    AP_GROUPINFO("BIG_COUNTER", 20, BasicParameterTypes, large_counter, 0),
    AP_GROUPINFO("SENSOR_MASK", 21, BasicParameterTypes, sensor_enable_mask, 0),
    
    // Floating-point parameters
    AP_GROUPINFO("SPEED_MAX", 30, BasicParameterTypes, maximum_speed, 15.0),
    AP_GROUPINFO("PID_P", 31, BasicParameterTypes, pid_p_gain, 1.0),
    AP_GROUPINFO("DIST_OFFSET", 32, BasicParameterTypes, sensor_distance_offset, 0.0),
    AP_GROUPINFO("BATT_LOW_PCT", 33, BasicParameterTypes, battery_low_percent, 20.0),
    
    AP_GROUPEND
};

//
// ============================================================================
// VECTOR PARAMETER TYPE EXAMPLES
// ============================================================================
//

/**
 * @brief Example class demonstrating vector parameter types
 * @details Shows proper declaration and usage of Vector3f parameters
 *          for 3D quantities like positions, offsets, and calibration values
 */
class VectorParameterTypes {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief 3D position offset vector
     * 
     * @details Demonstrates AP_Vector3f usage for 3D position offsets.
     *          Automatically generates three parameters with _X, _Y, _Z suffixes.
     *          Common for sensor mounting offsets and calibration corrections.
     * 
     * @param[in] x Forward offset in meters (body frame)
     * @param[in] y Right offset in meters (body frame)
     * @param[in] z Down offset in meters (body frame)
     * 
     * @range -5.0 5.0
     * @units m
     * @increment 0.01
     * @user Advanced
     * @group Position
     */
    AP_Vector3f position_offset;
    
    /**
     * @brief IMU accelerometer offset calibration
     * 
     * @details Calibrated accelerometer bias correction in body frame.
     *          Values determined through automated calibration procedure.
     *          Critical for accurate attitude and navigation estimation.
     * 
     * @param[in] x Forward axis bias correction in m/s²
     * @param[in] y Right axis bias correction in m/s²
     * @param[in] z Down axis bias correction in m/s²
     * 
     * @range -10.0 10.0
     * @units m/s/s
     * @increment 0.01
     * @user Advanced
     * @group IMU
     * @calibration
     */
    AP_Vector3f accel_offset;
    
    /**
     * @brief Magnetic declination vector
     * 
     * @details Magnetic field declination correction for compass heading.
     *          Accounts for difference between magnetic and true north
     *          based on geographic location and local magnetic variation.
     * 
     * @param[in] x North component of declination
     * @param[in] y East component of declination  
     * @param[in] z Down component of declination
     * 
     * @range -1.0 1.0
     * @units none
     * @increment 0.001
     * @user Advanced
     * @group Compass
     */
    AP_Vector3f magnetic_declination;
    
    /**
     * @brief Vibration limits vector
     * 
     * @details Maximum acceptable vibration levels for each axis.
     *          Used for vibration monitoring and health assessment.
     *          High vibration can degrade sensor performance.
     * 
     * @param[in] x Maximum X-axis vibration level
     * @param[in] y Maximum Y-axis vibration level
     * @param[in] z Maximum Z-axis vibration level
     * 
     * @range 0.1 50.0
     * @units m/s/s
     * @increment 0.1
     * @user Advanced
     * @group Health
     */
    AP_Vector3f vibration_limits;
    
    // Example of vector parameter usage in code
    void apply_position_offset() {
        Vector3f offset = position_offset.get();
        
        // Access individual components
        float forward_offset = offset.x;  // or position_offset.get().x
        float right_offset = offset.y;    // or position_offset.get().y  
        float down_offset = offset.z;     // or position_offset.get().z
        
        // Apply offset to sensor measurements
        apply_sensor_offset(forward_offset, right_offset, down_offset);
    }
};

// Parameter table for vector types
// Note: Vector parameters generate multiple actual parameters
const AP_Param::GroupInfo VectorParameterTypes::var_info[] = {
    // Each vector parameter creates 3 actual parameters with _X, _Y, _Z suffixes
    AP_GROUPINFO("POS_OFFSET", 1, VectorParameterTypes, position_offset, Vector3f(0,0,0)),
    AP_GROUPINFO("ACCL_OFFSET", 2, VectorParameterTypes, accel_offset, Vector3f(0,0,0)),
    AP_GROUPINFO("MAG_DECL", 3, VectorParameterTypes, magnetic_declination, Vector3f(0,0,0)),
    AP_GROUPINFO("VIB_LIMITS", 4, VectorParameterTypes, vibration_limits, Vector3f(30,30,30)),
    
    AP_GROUPEND
};

// Generated parameter names:
// VEC_POS_OFFSET_X, VEC_POS_OFFSET_Y, VEC_POS_OFFSET_Z
// VEC_ACCL_OFFSET_X, VEC_ACCL_OFFSET_Y, VEC_ACCL_OFFSET_Z  
// VEC_MAG_DECL_X, VEC_MAG_DECL_Y, VEC_MAG_DECL_Z
// VEC_VIB_LIMITS_X, VEC_VIB_LIMITS_Y, VEC_VIB_LIMITS_Z

//
// ============================================================================
// PARAMETER FLAGS EXAMPLES
// ============================================================================
//

/**
 * @brief Example class demonstrating parameter flags usage
 * @details Shows how parameter flags control visibility, behavior,
 *          and special handling of parameters in the system
 */
class ParameterFlagsExamples {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief Master enable parameter controlling subtree visibility
     * 
     * @details Uses AP_PARAM_FLAG_ENABLE to control visibility of
     *          dependent parameters. When this parameter is 0 (disabled),
     *          all subsequent parameters in the group are hidden from
     *          user interfaces and parameter enumeration.
     * 
     * @param[in] enable 0=disabled (hides dependent params), 1=enabled
     * 
     * @values 0:Disabled,1:Enabled
     * @user Standard
     * @group Enable
     */
    AP_Int8 advanced_features_enable;
    
    /**
     * @brief Advanced parameter visible only when enabled
     * 
     * @details This parameter is only visible when advanced_features_enable
     *          is set to 1. Demonstrates how enable flags create conditional
     *          parameter hierarchies for advanced features.
     * 
     * @param[in] gain Advanced control gain
     * 
     * @range 0.1 5.0
     * @units none
     * @increment 0.1
     * @user Advanced
     * @group Control
     */
    AP_Float advanced_gain;
    
    /**
     * @brief Internal system parameter (visible but not user-modifiable)
     * 
     * @details Uses AP_PARAM_FLAG_INTERNAL_USE_ONLY to mark parameter
     *          as internal system use. Visible via MAVLink for monitoring
     *          but should not be modified by users.
     * 
     * @param[in] status Internal system status code
     * 
     * @range 0 255
     * @units none
     * @user Developer
     * @readonly
     */
    AP_Int16 internal_status;
    
    /**
     * @brief Hidden parameter for debugging
     * 
     * @details Uses AP_PARAM_FLAG_HIDDEN to completely hide parameter
     *          from normal parameter enumeration and user interfaces.
     *          Useful for development and debugging parameters.
     * 
     * @param[in] flag Debug flag value
     * 
     * @values 0:Off,1:On
     * @user Developer
     */
    AP_Int8 debug_hidden_flag;
    
    /**
     * @brief Parameter with default value pointer
     * 
     * @details Demonstrates AP_PARAM_FLAG_DEFAULT_POINTER usage where
     *          default value is calculated at runtime based on other
     *          parameter values or system configuration.
     * 
     * @param[in] value Dynamic default parameter
     * 
     * @range 0.5 10.0
     * @units none
     * @increment 0.1
     * @user Advanced
     * @group Dynamic
     */
    AP_Float dynamic_default_param;
    
    // Reference parameter for dynamic default calculation
    AP_Float reference_param;
    
    // Method to calculate dynamic default
    float calculate_dynamic_default() const {
        return reference_param.get() * 2.0f;  // Example calculation
    }
};

// Parameter table demonstrating various flags
const AP_Param::GroupInfo ParameterFlagsExamples::var_info[] = {
    // Enable parameter - controls visibility of subsequent parameters
    AP_GROUPINFO_FLAGS("ADV_ENABLE", 1, ParameterFlagsExamples, 
                       advanced_features_enable, 0, AP_PARAM_FLAG_ENABLE),
    
    // This parameter only visible when ADV_ENABLE == 1
    AP_GROUPINFO("ADV_GAIN", 2, ParameterFlagsExamples, advanced_gain, 1.0),
    
    // Internal use parameter - visible but not user-modifiable
    AP_GROUPINFO_FLAGS("INT_STATUS", 10, ParameterFlagsExamples, 
                       internal_status, 0, AP_PARAM_FLAG_INTERNAL_USE_ONLY),
    
    // Hidden parameter - not visible in normal parameter lists
    AP_GROUPINFO_FLAGS("DBG_FLAG", 11, ParameterFlagsExamples, 
                       debug_hidden_flag, 0, AP_PARAM_FLAG_HIDDEN),
    
    // Reference parameter for dynamic default calculation
    AP_GROUPINFO("REF_PARAM", 20, ParameterFlagsExamples, reference_param, 2.0),
    
    // Parameter with dynamic default value
    AP_GROUPINFO_FLAGS_DEFAULT_POINTER("DYN_DEFAULT", 21, ParameterFlagsExamples, 
                                       dynamic_default_param, reference_param),
    
    AP_GROUPEND
};

//
// ============================================================================
// FRAME-TYPE FILTERING EXAMPLES
// ============================================================================
//

/**
 * @brief Example class demonstrating frame-type specific parameters
 * @details Shows how parameters can be made visible only on specific
 *          vehicle types using frame-type filtering flags
 */
class FrameTypeExamples {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief Copter-specific motor parameter
     * 
     * @details Parameter only visible on multirotor vehicles (copters).
     *          Uses AP_PARAM_FRAME_COPTER flag to restrict visibility.
     *          Not relevant for fixed-wing or ground vehicles.
     * 
     * @param[in] rate Motor spin rate when armed
     * 
     * @range 0.0 0.3  
     * @units normalized
     * @increment 0.01
     * @user Standard
     * @group Motors
     */
    AP_Float motor_spin_min;
    
    /**
     * @brief Fixed-wing specific airspeed parameter
     * 
     * @details Parameter only visible on fixed-wing aircraft (planes).
     *          Not applicable to multirotor or ground vehicles that
     *          don't use airspeed for control.
     * 
     * @param[in] speed Minimum safe airspeed
     * 
     * @range 8.0 50.0
     * @units m/s
     * @increment 0.1
     * @user Standard
     * @group Airspeed
     */
    AP_Float airspeed_minimum;
    
    /**
     * @brief Ground vehicle steering parameter
     * 
     * @details Parameter only visible on ground vehicles (rovers).
     *          Controls maximum steering angle for safe operation
     *          on various terrain types.
     * 
     * @param[in] angle Maximum steering angle
     * 
     * @range 0 45
     * @units deg
     * @increment 1
     * @user Standard
     * @group Steering
     */
    AP_Int8 max_steering_angle;
    
    /**
     * @brief Multi-vehicle parameter (copter and plane only)
     * 
     * @details Parameter visible on both multirotor and fixed-wing vehicles
     *          but not on ground or underwater vehicles. Demonstrates
     *          combining multiple frame type flags.
     * 
     * @param[in] altitude Maximum operating altitude
     * 
     * @range 10 1000
     * @units m
     * @increment 10
     * @user Standard
     * @group Altitude
     */
    AP_Int16 max_altitude;
    
    /**
     * @brief Helicopter-specific parameter
     * 
     * @details Parameter specific to helicopter configurations.
     *          Traditional helicopters have different control characteristics
     *          compared to multirotors.
     * 
     * @param[in] rate Collective pitch rate limit
     * 
     * @range 50 500
     * @units deg/s
     * @increment 10
     * @user Advanced
     * @group Helicopter
     */
    AP_Int16 heli_collective_rate;
    
    /**
     * @brief Underwater vehicle parameter
     * 
     * @details Parameter only visible on underwater vehicles (submarines).
     *          Controls depth-related behavior not applicable to
     *          surface or aerial vehicles.
     * 
     * @param[in] depth Maximum operating depth
     * 
     * @range 1 100
     * @units m
     * @increment 1
     * @user Standard
     * @group Depth
     */
    AP_Int8 max_depth;
};

// Parameter table with frame-type filtering
const AP_Param::GroupInfo FrameTypeExamples::var_info[] = {
    // Copter-only parameter
    AP_GROUPINFO_FRAME("MOT_SPIN_MIN", 1, FrameTypeExamples, motor_spin_min, 0.15,
                       AP_PARAM_FRAME_COPTER),
    
    // Plane-only parameter  
    AP_GROUPINFO_FRAME("ARSPD_MIN", 2, FrameTypeExamples, airspeed_minimum, 12.0,
                       AP_PARAM_FRAME_PLANE),
    
    // Rover-only parameter
    AP_GROUPINFO_FRAME("STEER_MAX", 3, FrameTypeExamples, max_steering_angle, 35,
                       AP_PARAM_FRAME_ROVER),
    
    // Multi-frame parameter (copter and plane)
    AP_GROUPINFO_FRAME("ALT_MAX", 4, FrameTypeExamples, max_altitude, 500,
                       AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_PLANE),
    
    // Helicopter-specific parameter
    AP_GROUPINFO_FRAME("HELI_COL_RATE", 5, FrameTypeExamples, heli_collective_rate, 180,
                       AP_PARAM_FRAME_HELI),
    
    // Submarine-only parameter
    AP_GROUPINFO_FRAME("DEPTH_MAX", 6, FrameTypeExamples, max_depth, 50,
                       AP_PARAM_FRAME_SUB),
    
    AP_GROUPEND
};

//
// ============================================================================
// HIERARCHICAL PARAMETER GROUP EXAMPLES
// ============================================================================
//

/**
 * @brief Reusable PID controller parameter group
 * @details Demonstrates creating reusable parameter groups that can be
 *          instantiated multiple times in different contexts
 */
class PIDController_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief Proportional gain
     * @range 0.01 10.0
     * @units none
     * @increment 0.01
     * @user Standard
     */
    AP_Float p_gain;
    
    /**
     * @brief Integral gain
     * @range 0.0 2.0
     * @units none
     * @increment 0.01
     * @user Standard
     */
    AP_Float i_gain;
    
    /**
     * @brief Derivative gain
     * @range 0.0 1.0
     * @units none
     * @increment 0.001
     * @user Standard
     */
    AP_Float d_gain;
    
    /**
     * @brief Integral term maximum
     * @range 0 100
     * @units %
     * @increment 1
     * @user Advanced
     */
    AP_Float i_max;
    
    /**
     * @brief Low-pass filter frequency
     * @range 1 100
     * @units Hz
     * @increment 1
     * @user Advanced
     */
    AP_Float filter_hz;
};

const AP_Param::GroupInfo PIDController_Params::var_info[] = {
    AP_GROUPINFO("P", 1, PIDController_Params, p_gain, 1.0),
    AP_GROUPINFO("I", 2, PIDController_Params, i_gain, 0.2),
    AP_GROUPINFO("D", 3, PIDController_Params, d_gain, 0.05),
    AP_GROUPINFO("IMAX", 4, PIDController_Params, i_max, 25.0),
    AP_GROUPINFO("FILT", 5, PIDController_Params, filter_hz, 20.0),
    
    AP_GROUPEND
};

/**
 * @brief Complex hierarchical parameter group example
 * @details Demonstrates nested parameter groups creating multi-level
 *          parameter hierarchies for complex subsystems
 */
class ComplexSubsystem_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    // Multiple instances of PID controller for different control loops
    PIDController_Params roll_rate_pid;     // Roll rate control
    PIDController_Params pitch_rate_pid;    // Pitch rate control
    PIDController_Params yaw_rate_pid;      // Yaw rate control
    
    PIDController_Params roll_angle_pid;    // Roll angle control
    PIDController_Params pitch_angle_pid;   // Pitch angle control
    
    /**
     * @brief Subsystem master enable
     * @values 0:Disabled,1:Enabled
     * @user Standard
     * @group Control
     */
    AP_Int8 subsystem_enable;
    
    /**
     * @brief Control loop update rate
     * @range 50 1000
     * @units Hz
     * @increment 10
     * @user Advanced
     * @group Performance
     */
    AP_Int16 update_rate_hz;
    
    /**
     * @brief System identification mode
     * @values 0:Normal,1:Sine,2:Chirp,3:Step
     * @user Developer
     * @group Testing
     */
    AP_Int8 sysid_mode;
};

const AP_Param::GroupInfo ComplexSubsystem_Params::var_info[] = {
    // Nested PID controller groups with unique prefixes
    AP_SUBGROUPINFO(roll_rate_pid, "RAT_RLL_", 1, ComplexSubsystem_Params, PIDController_Params),
    AP_SUBGROUPINFO(pitch_rate_pid, "RAT_PIT_", 2, ComplexSubsystem_Params, PIDController_Params),
    AP_SUBGROUPINFO(yaw_rate_pid, "RAT_YAW_", 3, ComplexSubsystem_Params, PIDController_Params),
    
    AP_SUBGROUPINFO(roll_angle_pid, "ANG_RLL_", 10, ComplexSubsystem_Params, PIDController_Params),
    AP_SUBGROUPINFO(pitch_angle_pid, "ANG_PIT_", 11, ComplexSubsystem_Params, PIDController_Params),
    
    // Direct subsystem parameters
    AP_GROUPINFO("ENABLE", 20, ComplexSubsystem_Params, subsystem_enable, 1),
    AP_GROUPINFO("RATE_HZ", 21, ComplexSubsystem_Params, update_rate_hz, 400),
    AP_GROUPINFO("SYSID_MODE", 22, ComplexSubsystem_Params, sysid_mode, 0),
    
    AP_GROUPEND
};

// Generated parameter hierarchy:
// SUBSYS_RAT_RLL_P, SUBSYS_RAT_RLL_I, SUBSYS_RAT_RLL_D, SUBSYS_RAT_RLL_IMAX, SUBSYS_RAT_RLL_FILT
// SUBSYS_RAT_PIT_P, SUBSYS_RAT_PIT_I, SUBSYS_RAT_PIT_D, SUBSYS_RAT_PIT_IMAX, SUBSYS_RAT_PIT_FILT
// SUBSYS_RAT_YAW_P, SUBSYS_RAT_YAW_I, SUBSYS_RAT_YAW_D, SUBSYS_RAT_YAW_IMAX, SUBSYS_RAT_YAW_FILT
// SUBSYS_ANG_RLL_P, SUBSYS_ANG_RLL_I, SUBSYS_ANG_RLL_D, SUBSYS_ANG_RLL_IMAX, SUBSYS_ANG_RLL_FILT
// SUBSYS_ANG_PIT_P, SUBSYS_ANG_PIT_I, SUBSYS_ANG_PIT_D, SUBSYS_ANG_PIT_IMAX, SUBSYS_ANG_PIT_FILT
// SUBSYS_ENABLE, SUBSYS_RATE_HZ, SUBSYS_SYSID_MODE

//
// ============================================================================
// ADVANCED PARAMETER USAGE EXAMPLES
// ============================================================================
//

/**
 * @brief Advanced parameter usage patterns and best practices
 * @details Demonstrates advanced techniques for parameter validation,
 *          cross-parameter relationships, and runtime parameter handling
 */
class AdvancedParameterUsage {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    // Related parameters that must maintain logical relationships
    AP_Float cruise_speed;     // Normal operating speed
    AP_Float max_speed;        // Maximum allowable speed  
    AP_Float min_speed;        // Minimum safe speed
    
    // Battery parameters with interdependencies
    AP_Float battery_capacity; // Battery capacity in Ah
    AP_Float low_voltage;      // Low voltage threshold
    AP_Float critical_voltage; // Critical voltage threshold
    
    // Example of parameter validation and cross-checking
    bool validate_speed_parameters() {
        float cruise = cruise_speed.get();
        float max_val = max_speed.get();
        float min_val = min_speed.get();
        
        // Ensure logical speed relationships
        if (min_val > cruise || cruise > max_val) {
            // Invalid relationships detected
            return false;
        }
        
        // Auto-correct if minor inconsistencies
        if (cruise > max_val * 0.9f) {
            cruise_speed.set(max_val * 0.8f);
            cruise_speed.save();
        }
        
        return true;
    }
    
    // Example of parameter-dependent behavior
    void update_flight_behavior() {
        // Adjust behavior based on parameter values
        float speed_ratio = cruise_speed.get() / max_speed.get();
        
        if (speed_ratio > 0.8f) {
            // High-speed configuration
            set_aggressive_flight_mode();
        } else if (speed_ratio < 0.3f) {
            // Conservative configuration  
            set_conservative_flight_mode();
        } else {
            // Balanced configuration
            set_balanced_flight_mode();
        }
    }
    
    // Example of conditional parameter loading
    void load_configuration_profile() {
        // Load different default values based on vehicle configuration
        if (is_racing_configuration()) {
            cruise_speed.set_and_save(25.0f);
            max_speed.set_and_save(35.0f);
        } else if (is_endurance_configuration()) {
            cruise_speed.set_and_save(12.0f);
            max_speed.set_and_save(18.0f);
        }
        
        // Validate after loading
        validate_speed_parameters();
    }
    
private:
    // Helper methods (implementation would be vehicle-specific)
    bool is_racing_configuration() { return false; }
    bool is_endurance_configuration() { return false; }
    void set_aggressive_flight_mode() {}
    void set_conservative_flight_mode() {}
    void set_balanced_flight_mode() {}
};

const AP_Param::GroupInfo AdvancedParameterUsage::var_info[] = {
    // Speed parameters with logical relationships
    AP_GROUPINFO("CRUISE_SPEED", 1, AdvancedParameterUsage, cruise_speed, 15.0),
    AP_GROUPINFO("MAX_SPEED", 2, AdvancedParameterUsage, max_speed, 20.0),
    AP_GROUPINFO("MIN_SPEED", 3, AdvancedParameterUsage, min_speed, 5.0),
    
    // Battery parameters with interdependencies
    AP_GROUPINFO("BATT_CAPACITY", 10, AdvancedParameterUsage, battery_capacity, 5.0),
    AP_GROUPINFO("BATT_LOW_V", 11, AdvancedParameterUsage, low_voltage, 3.5),
    AP_GROUPINFO("BATT_CRIT_V", 12, AdvancedParameterUsage, critical_voltage, 3.3),
    
    AP_GROUPEND
};

//
// ============================================================================
// COMPLETE VEHICLE INTEGRATION EXAMPLE
// ============================================================================
//

/**
 * @brief Complete vehicle parameter integration example
 * @details Demonstrates how multiple parameter groups are integrated
 *          into a complete vehicle parameter system with proper
 *          naming conventions and hierarchical organization
 */
class Vehicle_Parameters {
public:
    // Major subsystem parameter groups
    BasicParameterTypes       basic;
    VectorParameterTypes      vectors;
    ParameterFlagsExamples    flags;
    FrameTypeExamples         frame_specific;
    ComplexSubsystem_Params   attitude_control;
    AdvancedParameterUsage    advanced;
    
    // Top-level vehicle parameter table
    static const struct AP_Param::Info var_info[];
    
    // Parameter system initialization
    void setup_parameters() {
        // Set appropriate frame type flags for this vehicle
        AP_Param::set_frame_type_flags(AP_PARAM_FRAME_COPTER);
        
        // Initialize parameter system
        if (!AP_Param::setup()) {
            // Parameter system initialization failed
            return;
        }
        
        // Load all parameters from storage
        AP_Param::load_all();
        
        // Load default parameter file if available
        AP_Param::load_defaults_file("@ROMFS/defaults.parm", true);
        
        // Validate parameter relationships
        advanced.validate_speed_parameters();
    }
};

// Top-level vehicle parameter integration table
const AP_Param::Info Vehicle_Parameters::var_info[] = {
    // Integrate all subsystem parameter groups with appropriate prefixes
    GGROUP(basic, "BASIC_", BasicParameterTypes),
    GGROUP(vectors, "VEC_", VectorParameterTypes),
    GGROUP(flags, "FLAG_", ParameterFlagsExamples),
    GGROUP(frame_specific, "FRAME_", FrameTypeExamples),
    GGROUP(attitude_control, "ATT_", ComplexSubsystem_Params),
    GGROUP(advanced, "ADV_", AdvancedParameterUsage),
    
    // Table terminator
    AP_VAREND
};

//
// ============================================================================
// USAGE EXAMPLES AND BEST PRACTICES
// ============================================================================
//

/**
 * @brief Example function demonstrating parameter usage best practices
 * @details Shows proper parameter access patterns, validation, and
 *          error handling in real code
 */
void parameter_usage_examples() {
    
    // Example 1: Basic parameter access
    BasicParameterTypes basic_params;
    
    // Get parameter value
    float max_speed = basic_params.maximum_speed.get();
    
    // Set parameter value  
    basic_params.maximum_speed.set(25.0f);
    
    // Set and save parameter (triggers EEPROM write)
    basic_params.maximum_speed.set_and_save(25.0f);
    
    // Set only if value has changed (reduces EEPROM wear)
    basic_params.maximum_speed.set_and_save_ifchanged(25.0f);
    
    // Example 2: Vector parameter access
    VectorParameterTypes vector_params;
    
    // Get entire vector
    Vector3f offset = vector_params.position_offset.get();
    
    // Access individual components
    float x_offset = offset.x;
    float y_offset = offset.y;  
    float z_offset = offset.z;
    
    // Set entire vector
    vector_params.position_offset.set(Vector3f(1.0f, 0.5f, -0.2f));
    
    // Example 3: Parameter validation
    AdvancedParameterUsage advanced_params;
    
    // Validate parameter relationships before use
    if (!advanced_params.validate_speed_parameters()) {
        // Handle validation failure  
        // Reset to safe defaults or notify user
    }
    
    // Example 4: Parameter change notification
    // Set parameter and notify ground control station
    basic_params.maximum_speed.set_and_notify(20.0f);
    
    // Example 5: Conditional parameter behavior
    if (basic_params.feature_enable.get() == 1) {
        // Feature is enabled - use feature-specific parameters
        enable_advanced_features();
    } else {
        // Feature is disabled - use basic functionality
        disable_advanced_features();
    }
    
    // Example 6: Parameter range checking (manual validation)
    float requested_speed = 30.0f;  // From user input
    float max_allowed = basic_params.maximum_speed.get();
    
    if (requested_speed > max_allowed) {
        // Clamp to maximum allowed value
        requested_speed = max_allowed;
    }
    
    // Example 7: Parameter enumeration
    AP_Param::ParamToken token;
    AP_Param *param;
    enum ap_var_type ptype;
    
    // Iterate through all parameters
    for (param = AP_Param::first(&token, &ptype); param; 
         param = AP_Param::next(&token, &ptype)) {
        
        char name[AP_MAX_NAME_SIZE];
        param->copy_name_token(token, name, sizeof(name));
        
        // Process each parameter
        process_parameter(name, param, ptype);
    }
}

/**
 * @brief Helper function for parameter processing example
 */
void process_parameter(const char* name, AP_Param* param, enum ap_var_type ptype) {
    // Example parameter processing
    // Implementation would depend on specific requirements
}

void enable_advanced_features() {
    // Enable advanced feature implementation
}

void disable_advanced_features() {
    // Disable advanced feature implementation  
}

//
// ============================================================================
// PARAMETER CONVERSION AND MIGRATION EXAMPLES
// ============================================================================
//

/**
 * @brief Example parameter conversion and migration patterns
 * @details Shows how to handle parameter schema changes, name changes,
 *          and parameter migrations between firmware versions
 */
class ParameterMigrationExamples {
public:
    // Current parameter definitions
    AP_Float new_parameter_name;
    AP_Int16 converted_parameter;
    
    // Parameter conversion table for old parameter names
    static const AP_Param::ConversionInfo conversion_table[];
    
    // Method to apply parameter conversions
    static void apply_parameter_conversions() {
        // Apply conversions from old parameter names to new names
        AP_Param::convert_old_parameters(conversion_table, 
                                        ARRAY_SIZE(conversion_table));
    }
    
    // Example of parameter width conversion (INT8 -> INT16)
    void convert_parameter_width() {
        // Convert from 8-bit to 16-bit parameter
        if (converted_parameter.convert_parameter_width(AP_PARAM_INT8)) {
            // Conversion successful - old 8-bit value loaded
            // and converted to 16-bit parameter
        }
    }
    
    // Example of parameter scaling conversion  
    void convert_parameter_scaling() {
        // Convert parameter with scaling (e.g., degrees to centidegrees)
        if (converted_parameter.convert_centi_parameter(AP_PARAM_INT8)) {
            // Old parameter value converted from degrees to centidegrees
            // (multiplied by 100)
        }
    }
};

// Parameter conversion table example
const AP_Param::ConversionInfo ParameterMigrationExamples::conversion_table[] = {
    // Convert old parameter name to new name
    // { old_key, old_group_element, type, new_name }
    { 0, 0, AP_PARAM_FLOAT, "NEW_PARAMETER_NAME" },
    { 1, 0, AP_PARAM_INT8,  "CONVERTED_PARAMETER" },
};

// Note: This file is for documentation purposes only
// In actual implementation, these examples would be part of real ArduPilot subsystems

/**
 * @brief Documentation summary
 * 
 * This file demonstrates:
 * 
 * 1. All basic parameter types (AP_Int8, AP_Int16, AP_Int32, AP_Float)
 * 2. Vector parameter types (AP_Vector3f) 
 * 3. Parameter flags and special behaviors
 * 4. Frame-type filtering for vehicle-specific parameters
 * 5. Hierarchical parameter groups and nesting
 * 6. Advanced parameter usage patterns
 * 7. Parameter validation and cross-checking
 * 8. Parameter conversion and migration techniques
 * 9. Complete vehicle parameter integration
 * 10. Best practices for parameter access and modification
 * 
 * Each example includes comprehensive @Param tag documentation
 * demonstrating proper parameter schema definition according
 * to ArduPilot standards.
 */