/**
 * @file parameter_groups.cpp
 * @brief Advanced Parameter Group Organization Examples for ArduPilot
 * 
 * @details This file demonstrates sophisticated parameter organization patterns
 *          used throughout the ArduPilot codebase, including hierarchical parameter
 *          structures, nested groups, subgroups, and complex parameter management
 *          scenarios for autonomous vehicle control systems.
 * 
 * These examples showcase real-world parameter organization patterns used in
 * modules like AC_AttitudeControl, AP_Motors, AP_NavEKF, and other core
 * ArduPilot subsystems where complex parameter hierarchies are essential
 * for managing vehicle configuration and runtime behavior.
 * 
 * @section architecture Parameter Group Architecture Overview
 * 
 * ArduPilot's parameter system supports sophisticated organizational patterns:
 * - Hierarchical parameter groups with multiple nesting levels
 * - Polymorphic parameter structures using inheritance
 * - Conditional parameter visibility based on enable flags
 * - Dynamic parameter groups with pointer-based allocation
 * - Parameter group migration and version management
 * - Memory-optimized EEPROM storage organization
 * 
 * @warning These examples are for documentation purposes only and should not
 *          be compiled directly. They demonstrate patterns used in actual
 *          ArduPilot modules with simplified implementations for clarity.
 * 
 * @author ArduPilot Development Team
 * @since ArduPilot 4.0+
 * @version 1.0
 */

#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>

/**
 * @section example_01 Example 1: Complex Nested Parameter Hierarchies
 * 
 * @brief Demonstrates multi-level parameter group nesting with sensor groups,
 *        calibration subgroups, and configuration hierarchies typical of
 *        ArduPilot's sensor management systems.
 * 
 * This pattern is commonly used in modules like AP_InertialSensor, AP_Compass,
 * and AP_GPS where multiple sensors of the same type require individual
 * configuration with shared parameter structures.
 */

/// @brief Sensor calibration parameters - Level 3 nested group
class SensorCalibration {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /// @brief Sensor offset vector for bias compensation
    /// @details Applied as: corrected_value = raw_value - offset
    /// @units m/s² (accelerometer), rad/s (gyroscope), gauss (magnetometer)
    /// @range -10.0 to 10.0
    AP_Vector3f offset;
    
    /// @brief Sensor scaling matrix diagonal elements
    /// @details Applied as: scaled_value = raw_value * scale
    /// @units Dimensionless scaling factor
    /// @range 0.8 to 1.2
    AP_Vector3f scale;
    
    /// @brief Temperature compensation coefficient
    /// @details Linear temperature drift compensation: temp_comp = coeff * (temp - ref_temp)
    /// @units per-degree-celsius compensation
    /// @range -0.001 to 0.001
    AP_Float temp_compensation;
    
    /// @brief Calibration validity timestamp
    /// @details Unix timestamp when calibration was last performed
    /// @units seconds since epoch
    /// @flags AP_PARAM_FLAG_INTERNAL_USE_ONLY
    AP_Int32 calibration_timestamp;
};

const AP_Param::GroupInfo SensorCalibration::var_info[] = {
    // @Param: OFFSET
    // @DisplayName: Sensor Offset Vector
    // @Description: Calibrated sensor bias offset applied to raw measurements for error correction
    // @Units: varies
    // @User: Advanced
    AP_GROUPINFO("OFFSET", 0, SensorCalibration, offset, 0.0f),
    
    // @Param: SCALE  
    // @DisplayName: Sensor Scale Factor
    // @Description: Calibrated scaling factors applied to each sensor axis after offset correction
    // @Units: -
    // @Range: 0.8 1.2
    // @User: Advanced
    AP_GROUPINFO("SCALE", 1, SensorCalibration, scale, 1.0f),
    
    // @Param: TCOMP
    // @DisplayName: Temperature Compensation
    // @Description: Linear temperature drift compensation coefficient for thermal stability
    // @Units: /degC
    // @Range: -0.001 0.001
    // @User: Advanced
    AP_GROUPINFO("TCOMP", 2, SensorCalibration, temp_compensation, 0.0f),
    
    // @Param: CAL_TIME
    // @DisplayName: Calibration Timestamp
    // @Description: Unix timestamp indicating when sensor calibration was last performed
    // @Units: s
    // @User: Advanced
    // @ReadOnly: True
    AP_GROUPINFO_FLAGS("CAL_TIME", 3, SensorCalibration, calibration_timestamp, 0, 
                       AP_PARAM_FLAG_INTERNAL_USE_ONLY),
    
    AP_GROUPEND
};

/// @brief Individual sensor instance parameters - Level 2 nested group
class SensorInstance {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /// @brief Sensor enable/disable flag with conditional parameter visibility
    /// @details When disabled (0), all sensor-specific parameters become hidden
    /// @flags AP_PARAM_FLAG_ENABLE controls subtree visibility
    AP_Int8 enabled;
    
    /// @brief Sensor hardware type identifier
    /// @details Specifies the sensor hardware variant for driver selection
    /// @values 0:None, 1:MPU6000, 2:MPU6500, 3:MPU9250, 4:ICM20689, 5:ICM20948
    AP_Int8 sensor_type;
    
    /// @brief Sensor I2C/SPI bus configuration
    /// @details Hardware bus selection for multi-bus systems
    /// @values 0:Internal, 1:External1, 2:External2, 3:External3
    AP_Int8 bus_id;
    
    /// @brief Sensor rotation relative to vehicle frame
    /// @details Standard ArduPilot rotation enumeration for sensor orientation
    /// @values 0:None, 1:Yaw45, 2:Yaw90, 3:Yaw135, 4:Yaw180, etc.
    AP_Int8 orientation;
    
    /// @brief Nested calibration parameters subgroup
    /// @details Contains all calibration-related parameters for this sensor instance
    SensorCalibration calibration;
    
    /// @brief Sensor health monitoring parameters
    AP_Float noise_threshold;      ///< Maximum acceptable noise level for health check
    AP_Float consistency_threshold; ///< Cross-sensor consistency limit for health validation
    AP_Int16 failure_count;        ///< Cumulative failure counter for reliability tracking
};

const AP_Param::GroupInfo SensorInstance::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: Sensor Enable
    // @Description: Enable/disable this sensor instance. When disabled, all sensor parameters are hidden
    // @Values: 0:Disabled, 1:Enabled
    // @User: Standard  
    // @RebootRequired: True
    AP_GROUPINFO_FLAGS("ENABLE", 0, SensorInstance, enabled, 1, AP_PARAM_FLAG_ENABLE),
    
    // @Param: TYPE
    // @DisplayName: Sensor Hardware Type
    // @Description: Specifies the sensor hardware variant for automatic driver selection
    // @Values: 0:None, 1:MPU6000, 2:MPU6500, 3:MPU9250, 4:ICM20689, 5:ICM20948
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("TYPE", 1, SensorInstance, sensor_type, 0),
    
    // @Param: BUS
    // @DisplayName: Sensor Bus ID
    // @Description: Hardware communication bus selection for multi-bus sensor systems
    // @Values: 0:Internal, 1:External1, 2:External2, 3:External3
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("BUS", 2, SensorInstance, bus_id, 0),
    
    // @Param: ORIENT
    // @DisplayName: Sensor Orientation
    // @Description: Physical sensor orientation relative to vehicle frame using standard rotation codes
    // @Values: 0:None, 1:Yaw45, 2:Yaw90, 3:Yaw135, 4:Yaw180, 5:Yaw225, 6:Yaw270, 7:Yaw315
    // @User: Standard
    AP_GROUPINFO("ORIENT", 3, SensorInstance, orientation, 0),
    
    // @Group: CAL_
    // @Path: SensorCalibration
    // @Description: Sensor calibration parameters for bias and scale correction
    AP_SUBGROUPINFO(calibration, "CAL_", 4, SensorInstance, SensorCalibration),
    
    // @Param: NOISE_THR
    // @DisplayName: Noise Threshold
    // @Description: Maximum acceptable sensor noise level for health monitoring
    // @Units: varies
    // @Range: 0.1 10.0
    // @User: Advanced
    AP_GROUPINFO("NOISE_THR", 5, SensorInstance, noise_threshold, 1.0f),
    
    // @Param: CONS_THR
    // @DisplayName: Consistency Threshold  
    // @Description: Maximum allowable difference between sensors for cross-validation
    // @Units: varies
    // @Range: 0.1 5.0
    // @User: Advanced
    AP_GROUPINFO("CONS_THR", 6, SensorInstance, consistency_threshold, 2.0f),
    
    // @Param: FAIL_CNT
    // @DisplayName: Failure Count
    // @Description: Cumulative sensor failure counter for reliability analysis
    // @Units: failures
    // @User: Advanced
    // @ReadOnly: True
    AP_GROUPINFO_FLAGS("FAIL_CNT", 7, SensorInstance, failure_count, 0,
                       AP_PARAM_FLAG_INTERNAL_USE_ONLY),
    
    AP_GROUPEND
};

/// @brief Multi-sensor system manager - Level 1 group
class MultiSensorSystem {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /// @brief System-wide sensor enable flag
    /// @details Master enable controlling the entire sensor subsystem
    AP_Int8 system_enabled;
    
    /// @brief Primary sensor selection for sensor fusion
    /// @details Specifies which sensor instance to use as primary reference
    /// @values 0:Auto, 1:Sensor1, 2:Sensor2, 3:Sensor3
    AP_Int8 primary_sensor;
    
    /// @brief Sensor fusion algorithm selection
    /// @details Chooses the algorithm for combining multiple sensor inputs
    /// @values 0:Simple, 1:Weighted, 2:Kalman, 3:Complementary
    AP_Int8 fusion_algorithm;
    
    /// @brief Individual sensor instances - Level 2 nested groups
    /// @details Each sensor gets its own parameter namespace with full configuration
    SensorInstance sensor1;  ///< Primary sensor instance (SENS1_ prefix)
    SensorInstance sensor2;  ///< Secondary sensor instance (SENS2_ prefix)  
    SensorInstance sensor3;  ///< Tertiary sensor instance (SENS3_ prefix)
    
    /// @brief System health parameters
    AP_Float fusion_timeout;     ///< Maximum time between sensor updates before timeout
    AP_Float health_threshold;   ///< Minimum health score required for sensor selection
    AP_Int16 calibration_interval; ///< Time between automatic recalibration cycles
};

const AP_Param::GroupInfo MultiSensorSystem::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: Multi-Sensor System Enable
    // @Description: Master enable flag for the entire multi-sensor system
    // @Values: 0:Disabled, 1:Enabled
    // @User: Standard
    // @RebootRequired: True
    AP_GROUPINFO("ENABLE", 0, MultiSensorSystem, system_enabled, 1),
    
    // @Param: PRIMARY
    // @DisplayName: Primary Sensor Selection
    // @Description: Specifies which sensor instance to use as the primary reference for fusion
    // @Values: 0:Auto-select, 1:Sensor1, 2:Sensor2, 3:Sensor3
    // @User: Standard
    AP_GROUPINFO("PRIMARY", 1, MultiSensorSystem, primary_sensor, 0),
    
    // @Param: FUSION
    // @DisplayName: Sensor Fusion Algorithm
    // @Description: Algorithm used for combining multiple sensor inputs into final estimate
    // @Values: 0:Simple Average, 1:Weighted Average, 2:Kalman Filter, 3:Complementary Filter
    // @User: Advanced
    AP_GROUPINFO("FUSION", 2, MultiSensorSystem, fusion_algorithm, 1),
    
    // @Group: SENS1_
    // @Path: SensorInstance
    // @Description: Configuration parameters for primary sensor instance
    AP_SUBGROUPINFO(sensor1, "SENS1_", 3, MultiSensorSystem, SensorInstance),
    
    // @Group: SENS2_
    // @Path: SensorInstance  
    // @Description: Configuration parameters for secondary sensor instance
    AP_SUBGROUPINFO(sensor2, "SENS2_", 4, MultiSensorSystem, SensorInstance),
    
    // @Group: SENS3_
    // @Path: SensorInstance
    // @Description: Configuration parameters for tertiary sensor instance  
    AP_SUBGROUPINFO(sensor3, "SENS3_", 5, MultiSensorSystem, SensorInstance),
    
    // @Param: FUSE_TOUT
    // @DisplayName: Fusion Timeout
    // @Description: Maximum time between sensor updates before declaring sensor timeout
    // @Units: s
    // @Range: 0.1 2.0
    // @User: Advanced
    AP_GROUPINFO("FUSE_TOUT", 6, MultiSensorSystem, fusion_timeout, 0.5f),
    
    // @Param: HEALTH_THR
    // @DisplayName: Health Threshold
    // @Description: Minimum health score required for sensor to be used in fusion
    // @Units: %
    // @Range: 50 100
    // @User: Advanced
    AP_GROUPINFO("HEALTH_THR", 7, MultiSensorSystem, health_threshold, 80.0f),
    
    // @Param: CAL_INT
    // @DisplayName: Calibration Interval
    // @Description: Time interval between automatic sensor recalibration cycles
    // @Units: s
    // @Range: 300 86400
    // @User: Advanced
    AP_GROUPINFO("CAL_INT", 8, MultiSensorSystem, calibration_interval, 3600),
    
    AP_GROUPEND
};

/**
 * @section example_02 Example 2: Parameter Group Inheritance and Polymorphism
 * 
 * @brief Demonstrates parameter group inheritance patterns where derived classes
 *        extend base parameter sets while maintaining compatibility. This pattern
 *        is used extensively in ArduPilot's motor control hierarchy (AP_Motors).
 * 
 * Shows how base classes define common parameters while derived classes add
 * specialized parameters for specific hardware configurations.
 */

/// @brief Base controller parameters - inherited by all controllers
class BaseControllerParams {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /// @brief Controller enable flag
    AP_Int8 enabled;
    
    /// @brief Proportional gain
    /// @details Base P gain used by all controller variants
    AP_Float kp;
    
    /// @brief Integral gain
    /// @details Base I gain with anti-windup protection
    AP_Float ki;
    
    /// @brief Derivative gain
    /// @details Base D gain with noise filtering
    AP_Float kd;
    
    /// @brief Output limits for saturation protection
    AP_Float output_min;
    AP_Float output_max;
    
    /// @brief Filter cutoff frequency for derivative term
    AP_Float filter_hz;
};

const AP_Param::GroupInfo BaseControllerParams::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: Controller Enable
    // @Description: Enable/disable this controller instance
    // @Values: 0:Disabled, 1:Enabled
    // @User: Standard
    AP_GROUPINFO("ENABLE", 0, BaseControllerParams, enabled, 1),
    
    // @Param: P
    // @DisplayName: Proportional Gain
    // @Description: Proportional gain for error response
    // @Range: 0.0 10.0
    // @User: Standard
    AP_GROUPINFO("P", 1, BaseControllerParams, kp, 1.0f),
    
    // @Param: I
    // @DisplayName: Integral Gain
    // @Description: Integral gain for steady-state error elimination
    // @Range: 0.0 2.0
    // @User: Standard
    AP_GROUPINFO("I", 2, BaseControllerParams, ki, 0.1f),
    
    // @Param: D
    // @DisplayName: Derivative Gain  
    // @Description: Derivative gain for damping and stability
    // @Range: 0.0 1.0
    // @User: Standard
    AP_GROUPINFO("D", 3, BaseControllerParams, kd, 0.01f),
    
    // @Param: OUT_MIN
    // @DisplayName: Output Minimum
    // @Description: Minimum controller output for saturation protection
    // @Range: -100.0 0.0
    // @User: Advanced
    AP_GROUPINFO("OUT_MIN", 4, BaseControllerParams, output_min, -100.0f),
    
    // @Param: OUT_MAX  
    // @DisplayName: Output Maximum
    // @Description: Maximum controller output for saturation protection
    // @Range: 0.0 100.0
    // @User: Advanced
    AP_GROUPINFO("OUT_MAX", 5, BaseControllerParams, output_max, 100.0f),
    
    // @Param: FILT_HZ
    // @DisplayName: Filter Frequency
    // @Description: Low-pass filter cutoff frequency for derivative noise reduction
    // @Units: Hz
    // @Range: 1.0 100.0
    // @User: Advanced
    AP_GROUPINFO("FILT_HZ", 6, BaseControllerParams, filter_hz, 20.0f),
    
    AP_GROUPEND
};

/// @brief Advanced PID controller with additional parameters - inherits from base
class AdvancedPIDParams : public BaseControllerParams {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /// @brief Feed-forward gain for improved tracking
    AP_Float kff;
    
    /// @brief Integral windup limit to prevent saturation
    AP_Float imax;
    
    /// @brief Slew rate limit for smooth output transitions
    AP_Float slew_rate;
    
    /// @brief Deadband for small error immunity
    AP_Float deadband;
    
    /// @brief Advanced filtering options
    AP_Int8 filter_type;
    
    /// @brief Gain scheduling parameters
    AP_Float gain_schedule_min;
    AP_Float gain_schedule_max;
    AP_Float gain_schedule_rate;
};

const AP_Param::GroupInfo AdvancedPIDParams::var_info[] = {
    // @Group: 
    // @Path: BaseControllerParams
    // @Description: Inherited base controller parameters (P, I, D, limits, filtering)
    AP_NESTEDGROUPINFO(BaseControllerParams, 0),
    
    // @Param: FF
    // @DisplayName: Feed Forward Gain
    // @Description: Feed forward gain for improved setpoint tracking performance
    // @Range: 0.0 5.0
    // @User: Advanced
    AP_GROUPINFO("FF", 1, AdvancedPIDParams, kff, 0.0f),
    
    // @Param: IMAX
    // @DisplayName: Integral Maximum
    // @Description: Maximum integral accumulation to prevent windup
    // @Range: 0.0 100.0
    // @User: Advanced
    AP_GROUPINFO("IMAX", 2, AdvancedPIDParams, imax, 10.0f),
    
    // @Param: SLEW
    // @DisplayName: Slew Rate Limit
    // @Description: Maximum rate of change for output smoothing
    // @Units: units/s
    // @Range: 1.0 1000.0
    // @User: Advanced
    AP_GROUPINFO("SLEW", 3, AdvancedPIDParams, slew_rate, 100.0f),
    
    // @Param: DBAND
    // @DisplayName: Deadband
    // @Description: Error deadband for small error immunity and stability
    // @Range: 0.0 10.0
    // @User: Advanced
    AP_GROUPINFO("DBAND", 4, AdvancedPIDParams, deadband, 0.0f),
    
    // @Param: FILT_TYPE
    // @DisplayName: Filter Type
    // @Description: Type of filter applied to derivative term
    // @Values: 0:None, 1:LowPass, 2:Notch, 3:Adaptive
    // @User: Advanced
    AP_GROUPINFO("FILT_TYPE", 5, AdvancedPIDParams, filter_type, 1),
    
    // @Param: GSC_MIN
    // @DisplayName: Gain Schedule Minimum
    // @Description: Minimum gain scaling factor for adaptive control
    // @Range: 0.1 2.0
    // @User: Advanced
    AP_GROUPINFO("GSC_MIN", 6, AdvancedPIDParams, gain_schedule_min, 0.5f),
    
    // @Param: GSC_MAX
    // @DisplayName: Gain Schedule Maximum
    // @Description: Maximum gain scaling factor for adaptive control
    // @Range: 0.5 5.0
    // @User: Advanced
    AP_GROUPINFO("GSC_MAX", 7, AdvancedPIDParams, gain_schedule_max, 2.0f),
    
    // @Param: GSC_RATE
    // @DisplayName: Gain Schedule Rate
    // @Description: Rate of gain adaptation based on system conditions
    // @Range: 0.1 10.0
    // @User: Advanced
    AP_GROUPINFO("GSC_RATE", 8, AdvancedPIDParams, gain_schedule_rate, 1.0f),
    
    AP_GROUPEND
};

/**
 * @section example_03 Example 3: Pointer-Based Dynamic Parameter Groups
 * 
 * @brief Demonstrates dynamic parameter groups using pointer-based allocation,
 *        commonly used for optional hardware modules that may or may not be
 *        present at runtime. Based on patterns in AP_OpticalFlow, AP_Proximity.
 * 
 * This approach allows parameter structures to be allocated only when the
 * corresponding hardware is detected and configured.
 */

/// @brief Optional module parameters - allocated dynamically
class OptionalModuleParams {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /// @brief Module-specific configuration
    AP_Int8 module_type;
    AP_Float update_rate;
    AP_Float sensitivity;
    AP_Int8 debug_level;
    
    /// @brief Runtime state (not stored in EEPROM)
    bool module_detected;
    uint32_t last_update_ms;
    float health_score;
};

const AP_Param::GroupInfo OptionalModuleParams::var_info[] = {
    // @Param: TYPE
    // @DisplayName: Module Type
    // @Description: Specifies the optional module hardware variant
    // @Values: 0:None, 1:Type1, 2:Type2, 3:Type3
    // @User: Advanced
    AP_GROUPINFO("TYPE", 0, OptionalModuleParams, module_type, 0),
    
    // @Param: RATE
    // @DisplayName: Update Rate
    // @Description: Module update frequency for optimal performance
    // @Units: Hz
    // @Range: 1.0 50.0
    // @User: Advanced
    AP_GROUPINFO("RATE", 1, OptionalModuleParams, update_rate, 10.0f),
    
    // @Param: SENS
    // @DisplayName: Sensitivity
    // @Description: Module sensitivity adjustment for environmental conditions
    // @Range: 0.1 5.0
    // @User: Standard
    AP_GROUPINFO("SENS", 2, OptionalModuleParams, sensitivity, 1.0f),
    
    // @Param: DEBUG
    // @DisplayName: Debug Level
    // @Description: Debug output verbosity level for troubleshooting
    // @Values: 0:None, 1:Basic, 2:Verbose, 3:Full
    // @User: Advanced
    AP_GROUPINFO("DEBUG", 3, OptionalModuleParams, debug_level, 0),
    
    AP_GROUPEND
};

/// @brief System with optional modules using pointer-based groups
class SystemWithOptionalModules {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /// @brief System enable flag
    AP_Int8 system_enabled;
    
    /// @brief Pointers to optional module parameter sets
    /// @details These are allocated only when modules are detected
    OptionalModuleParams* optical_flow_params;
    OptionalModuleParams* proximity_params;
    OptionalModuleParams* rangefinder_params;
    
    /// @brief System management
    AP_Int8 auto_detect_modules;
    AP_Float module_timeout;
    
    /// @brief Constructor initializes pointers to nullptr
    SystemWithOptionalModules() :
        optical_flow_params(nullptr),
        proximity_params(nullptr),
        rangefinder_params(nullptr)
    {
        AP_Param::setup_object_defaults(this, var_info);
    }
    
    /// @brief Dynamic module parameter allocation
    void allocate_module_params(uint8_t module_type) {
        switch (module_type) {
            case 1: // Optical Flow
                if (optical_flow_params == nullptr) {
                    optical_flow_params = new OptionalModuleParams();
                    AP_Param::setup_object_defaults(optical_flow_params, 
                                                   OptionalModuleParams::var_info);
                }
                break;
            case 2: // Proximity
                if (proximity_params == nullptr) {
                    proximity_params = new OptionalModuleParams();
                    AP_Param::setup_object_defaults(proximity_params,
                                                   OptionalModuleParams::var_info);
                }
                break;
            case 3: // Rangefinder
                if (rangefinder_params == nullptr) {
                    rangefinder_params = new OptionalModuleParams();
                    AP_Param::setup_object_defaults(rangefinder_params,
                                                   OptionalModuleParams::var_info);
                }
                break;
        }
    }
    
    /// @brief Destructor cleans up allocated parameters
    ~SystemWithOptionalModules() {
        delete optical_flow_params;
        delete proximity_params; 
        delete rangefinder_params;
    }
};

const AP_Param::GroupInfo SystemWithOptionalModules::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: System Enable
    // @Description: Master enable for system with optional modules
    // @Values: 0:Disabled, 1:Enabled
    // @User: Standard
    AP_GROUPINFO("ENABLE", 0, SystemWithOptionalModules, system_enabled, 1),
    
    // @Param: AUTO_DETECT
    // @DisplayName: Auto-Detect Modules
    // @Description: Automatically detect and configure optional modules at startup
    // @Values: 0:Disabled, 1:Enabled
    // @User: Standard
    AP_GROUPINFO("AUTO_DETECT", 1, SystemWithOptionalModules, auto_detect_modules, 1),
    
    // @Param: TIMEOUT
    // @DisplayName: Module Communication Timeout
    // @Description: Maximum time to wait for module response before timeout
    // @Units: s
    // @Range: 0.1 5.0
    // @User: Advanced
    AP_GROUPINFO("TIMEOUT", 2, SystemWithOptionalModules, module_timeout, 1.0f),
    
    // @Group: OF_
    // @Path: OptionalModuleParams  
    // @Description: Optical flow sensor parameters (allocated dynamically)
    AP_SUBGROUPPTR(optical_flow_params, "OF_", 3, SystemWithOptionalModules, OptionalModuleParams),
    
    // @Group: PROX_
    // @Path: OptionalModuleParams
    // @Description: Proximity sensor parameters (allocated dynamically)
    AP_SUBGROUPPTR(proximity_params, "PROX_", 4, SystemWithOptionalModules, OptionalModuleParams),
    
    // @Group: RNGF_
    // @Path: OptionalModuleParams
    // @Description: Rangefinder sensor parameters (allocated dynamically)
    AP_SUBGROUPPTR(rangefinder_params, "RNGF_", 5, SystemWithOptionalModules, OptionalModuleParams),
    
    AP_GROUPEND
};

/**
 * @section example_04 Example 4: Parameter Group Migration and Versioning
 * 
 * @brief Demonstrates parameter migration patterns used when firmware updates
 *        require parameter structure changes while maintaining backward
 *        compatibility with existing configurations stored in EEPROM.
 * 
 * Shows versioning strategies, parameter renaming, and default value updates
 * used in real ArduPilot firmware evolution.
 */

/// @brief Version 1 parameter structure (legacy)
/// @deprecated Maintained for migration compatibility only
class LegacyControllerV1 {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /// @brief Legacy parameters (deprecated but must remain for migration)
    AP_Float old_gain;          // Migrated to new_proportional_gain
    AP_Float old_time_constant; // Migrated to new_integral_time  
    AP_Int8  old_enable_flag;   // Migrated to system_enabled
};

// Legacy parameter table - kept for migration purposes
const AP_Param::GroupInfo LegacyControllerV1::var_info[] = {
    // These entries are kept only for migration - not used in current firmware
    AP_GROUPINFO("GAIN", 0, LegacyControllerV1, old_gain, 1.0f),
    AP_GROUPINFO("TC", 1, LegacyControllerV1, old_time_constant, 0.1f),
    AP_GROUPINFO("EN", 2, LegacyControllerV1, old_enable_flag, 1),
    AP_GROUPEND
};

/// @brief Version 2 parameter structure (current)
class ModernControllerV2 {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /// @brief Modern parameter structure with improved organization
    AP_Int8 system_enabled;           // Replaces old_enable_flag
    AP_Float proportional_gain;       // Replaces old_gain with better scaling
    AP_Float integral_time;           // Replaces old_time_constant with clearer naming
    
    /// @brief New parameters not present in V1
    AP_Float derivative_gain;         // New in V2
    AP_Float filter_frequency;        // New in V2
    AP_Int8 algorithm_selection;      // New in V2
    
    /// @brief Version tracking for migration management
    AP_Int8 parameter_version;        // Internal version tracking
    
    /// @brief Migration function from V1 to V2 parameters
    /// @details Called automatically during firmware update to migrate old parameters
    /// @param legacy_params Pointer to legacy parameter structure
    /// @return true if migration successful, false if failed
    bool migrate_from_v1(const LegacyControllerV1* legacy_params) {
        if (legacy_params == nullptr) {
            return false;
        }
        
        // Migrate basic parameters with scaling adjustments
        system_enabled.set_and_save(legacy_params->old_enable_flag.get());
        proportional_gain.set_and_save(legacy_params->old_gain.get() * 2.0f); // Scale adjustment
        integral_time.set_and_save(1.0f / legacy_params->old_time_constant.get()); // Reciprocal conversion
        
        // Set new parameters to sensible defaults
        derivative_gain.set_and_save(0.01f);
        filter_frequency.set_and_save(20.0f);
        algorithm_selection.set_and_save(1); // Default to improved algorithm
        
        // Mark migration complete
        parameter_version.set_and_save(2);
        
        return true;
    }
    
    /// @brief Check if parameters need migration from older versions
    /// @return Migration version required, or 0 if no migration needed
    uint8_t check_migration_needed() {
        uint8_t current_version = parameter_version.get();
        
        if (current_version == 0 || current_version == 1) {
            return 1; // Need V1 to V2 migration
        }
        
        return 0; // No migration needed
    }
    
    /// @brief Validate parameter consistency after migration or loading
    /// @return true if parameters are consistent, false if correction needed
    bool validate_parameters() {
        bool changed = false;
        
        // Ensure gain values are within reasonable bounds
        if (proportional_gain.get() < 0.1f || proportional_gain.get() > 20.0f) {
            proportional_gain.set_and_save(1.0f);
            changed = true;
        }
        
        if (integral_time.get() < 0.01f || integral_time.get() > 10.0f) {
            integral_time.set_and_save(1.0f);
            changed = true;
        }
        
        if (derivative_gain.get() < 0.0f || derivative_gain.get() > 1.0f) {
            derivative_gain.set_and_save(0.01f);
            changed = true;
        }
        
        // Ensure filter frequency is reasonable
        if (filter_frequency.get() < 1.0f || filter_frequency.get() > 100.0f) {
            filter_frequency.set_and_save(20.0f);
            changed = true;
        }
        
        return !changed; // true if no changes were needed
    }
};

const AP_Param::GroupInfo ModernControllerV2::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: Controller System Enable
    // @Description: Master enable flag for the controller system
    // @Values: 0:Disabled, 1:Enabled
    // @User: Standard
    // @Version: 2.0
    AP_GROUPINFO("ENABLE", 0, ModernControllerV2, system_enabled, 1),
    
    // @Param: P_GAIN
    // @DisplayName: Proportional Gain
    // @Description: Primary control gain for error response (migrated from GAIN)
    // @Range: 0.1 20.0
    // @User: Standard
    // @Version: 2.0
    // @Migration: V1:GAIN scaled by 2.0
    AP_GROUPINFO("P_GAIN", 1, ModernControllerV2, proportional_gain, 2.0f),
    
    // @Param: I_TIME
    // @DisplayName: Integral Time Constant
    // @Description: Integration time constant for steady-state error correction (migrated from TC)
    // @Units: s
    // @Range: 0.01 10.0
    // @User: Standard
    // @Version: 2.0
    // @Migration: V1:TC converted to reciprocal (1/TC)
    AP_GROUPINFO("I_TIME", 2, ModernControllerV2, integral_time, 1.0f),
    
    // @Param: D_GAIN
    // @DisplayName: Derivative Gain
    // @Description: Derivative gain for damping and stability improvement
    // @Range: 0.0 1.0
    // @User: Advanced
    // @Version: 2.0
    // @New: Added in version 2.0
    AP_GROUPINFO("D_GAIN", 3, ModernControllerV2, derivative_gain, 0.01f),
    
    // @Param: FILT_HZ
    // @DisplayName: Filter Frequency
    // @Description: Low-pass filter cutoff frequency for noise reduction
    // @Units: Hz
    // @Range: 1.0 100.0
    // @User: Advanced
    // @Version: 2.0
    // @New: Added in version 2.0
    AP_GROUPINFO("FILT_HZ", 4, ModernControllerV2, filter_frequency, 20.0f),
    
    // @Param: ALG_SEL
    // @DisplayName: Algorithm Selection
    // @Description: Control algorithm variant selection for different applications
    // @Values: 0:Legacy, 1:Improved, 2:Adaptive, 3:Robust
    // @User: Advanced
    // @Version: 2.0
    // @New: Added in version 2.0
    AP_GROUPINFO("ALG_SEL", 5, ModernControllerV2, algorithm_selection, 1),
    
    // @Param: VERSION
    // @DisplayName: Parameter Version
    // @Description: Internal parameter structure version for migration tracking
    // @User: Advanced
    // @ReadOnly: True
    // @Version: 2.0
    AP_GROUPINFO_FLAGS("VERSION", 6, ModernControllerV2, parameter_version, 2,
                       AP_PARAM_FLAG_INTERNAL_USE_ONLY),
    
    AP_GROUPEND
};

/**
 * @section example_05 Example 5: Parameter Group Memory Layout and EEPROM Organization
 * 
 * @brief Demonstrates memory layout considerations for parameter groups,
 *        including EEPROM storage organization, key assignment strategies,
 *        and memory optimization techniques used in ArduPilot.
 * 
 * Shows how parameter indices map to EEPROM addresses and how group
 * hierarchies affect storage layout and access patterns.
 */

/// @brief Memory-efficient parameter group demonstrating storage optimization
class MemoryOptimizedParams {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /// @brief Critical parameters stored at low indices for fast access
    /// @details Index 0-7 reserved for most frequently accessed parameters
    AP_Int8 critical_enable;     // Index 0 - fastest EEPROM access
    AP_Float critical_gain;      // Index 1 - high-frequency parameter
    AP_Int8 critical_mode;       // Index 2 - mode switching parameter
    
    /// @brief Standard parameters with moderate access frequency
    /// @details Index 8-31 for normal operational parameters
    AP_Float standard_param1;    // Index 8
    AP_Float standard_param2;    // Index 9
    AP_Int16 standard_param3;    // Index 10
    
    /// @brief Advanced parameters accessed infrequently
    /// @details Index 32-62 for advanced/debugging parameters
    AP_Float advanced_param1;    // Index 32
    AP_Float advanced_param2;    // Index 33
    AP_Int8 debug_level;         // Index 62 - least critical
    
    /// @brief Memory layout analysis function
    /// @details Provides information about parameter storage organization
    void analyze_memory_layout() {
        // Calculate EEPROM usage for this parameter group
        size_t total_eeprom_bytes = 0;
        
        // Each parameter consumes specific EEPROM storage:
        // AP_Int8:  1 byte + 2 bytes key = 3 bytes per parameter
        // AP_Int16: 2 bytes + 2 bytes key = 4 bytes per parameter  
        // AP_Float: 4 bytes + 2 bytes key = 6 bytes per parameter
        
        total_eeprom_bytes += 3; // critical_enable (AP_Int8)
        total_eeprom_bytes += 6; // critical_gain (AP_Float)
        total_eeprom_bytes += 3; // critical_mode (AP_Int8)
        total_eeprom_bytes += 6; // standard_param1 (AP_Float)
        total_eeprom_bytes += 6; // standard_param2 (AP_Float)
        total_eeprom_bytes += 4; // standard_param3 (AP_Int16)
        total_eeprom_bytes += 6; // advanced_param1 (AP_Float)
        total_eeprom_bytes += 6; // advanced_param2 (AP_Float)
        total_eeprom_bytes += 3; // debug_level (AP_Int8)
        
        // Total: 43 bytes EEPROM storage for this parameter group
        
        // Note: Actual EEPROM usage may be higher due to:
        // - Alignment requirements on some platforms
        // - EEPROM wear leveling overhead
        // - Backup parameter storage regions
        // - Parameter index/key storage overhead
    }
    
    /// @brief Parameter access pattern optimization
    /// @details Groups frequently accessed parameters by index proximity
    void optimize_access_patterns() {
        // Fast access pattern (indices 0-7): Critical operational parameters
        // - Accessed during every control loop cycle (400-8000 Hz)
        // - Should be stored in low EEPROM addresses for fastest access
        // - Examples: enable flags, primary gains, mode selections
        
        // Standard access pattern (indices 8-31): Normal parameters
        // - Accessed during configuration or mode changes (1-10 Hz)
        // - Acceptable moderate EEPROM access latency
        // - Examples: secondary gains, limits, thresholds
        
        // Slow access pattern (indices 32-62): Advanced parameters
        // - Accessed during setup or debugging only (<1 Hz)
        // - Higher EEPROM access latency acceptable
        // - Examples: debug levels, advanced tuning, calibration data
    }
};

const AP_Param::GroupInfo MemoryOptimizedParams::var_info[] = {
    // Critical parameters (indices 0-7) - optimized for speed
    // @Param: ENABLE
    // @DisplayName: Critical System Enable
    // @Description: Master enable flag accessed at high frequency
    // @Values: 0:Disabled, 1:Enabled
    // @User: Standard
    // @AccessPattern: Critical (400-8000 Hz)
    AP_GROUPINFO("ENABLE", 0, MemoryOptimizedParams, critical_enable, 1),
    
    // @Param: GAIN
    // @DisplayName: Critical Control Gain
    // @Description: Primary control gain accessed every control cycle
    // @Range: 0.1 10.0
    // @User: Standard
    // @AccessPattern: Critical (400-8000 Hz)
    AP_GROUPINFO("GAIN", 1, MemoryOptimizedParams, critical_gain, 1.0f),
    
    // @Param: MODE
    // @DisplayName: Critical Mode Selection
    // @Description: Operating mode selection for real-time switching
    // @Values: 0:Mode1, 1:Mode2, 2:Mode3
    // @User: Standard
    // @AccessPattern: Critical (mode changes)
    AP_GROUPINFO("MODE", 2, MemoryOptimizedParams, critical_mode, 0),
    
    // Standard parameters (indices 8-31) - moderate access frequency
    // @Param: STD1
    // @DisplayName: Standard Parameter 1
    // @Description: Standard operational parameter with moderate access frequency
    // @Range: 0.0 100.0
    // @User: Standard
    // @AccessPattern: Standard (1-10 Hz)
    AP_GROUPINFO("STD1", 8, MemoryOptimizedParams, standard_param1, 10.0f),
    
    // @Param: STD2
    // @DisplayName: Standard Parameter 2
    // @Description: Secondary operational parameter
    // @Range: 0.0 50.0
    // @User: Standard
    // @AccessPattern: Standard (1-10 Hz)
    AP_GROUPINFO("STD2", 9, MemoryOptimizedParams, standard_param2, 5.0f),
    
    // @Param: STD3
    // @DisplayName: Standard Parameter 3
    // @Description: Integer configuration parameter
    // @Range: 0 1000
    // @User: Standard
    // @AccessPattern: Standard (configuration)
    AP_GROUPINFO("STD3", 10, MemoryOptimizedParams, standard_param3, 100),
    
    // Advanced parameters (indices 32-62) - infrequent access
    // @Param: ADV1
    // @DisplayName: Advanced Parameter 1
    // @Description: Advanced tuning parameter accessed infrequently
    // @Range: 0.01 1.0
    // @User: Advanced
    // @AccessPattern: Slow (<1 Hz, setup only)
    AP_GROUPINFO("ADV1", 32, MemoryOptimizedParams, advanced_param1, 0.1f),
    
    // @Param: ADV2
    // @DisplayName: Advanced Parameter 2
    // @Description: Secondary advanced tuning parameter
    // @Range: 0.1 10.0
    // @User: Advanced
    // @AccessPattern: Slow (<1 Hz, setup only)
    AP_GROUPINFO("ADV2", 33, MemoryOptimizedParams, advanced_param2, 1.0f),
    
    // @Param: DEBUG
    // @DisplayName: Debug Level
    // @Description: Debug output verbosity level for troubleshooting
    // @Values: 0:None, 1:Basic, 2:Verbose, 3:Full
    // @User: Advanced
    // @AccessPattern: Slow (debug only)
    AP_GROUPINFO("DEBUG", 62, MemoryOptimizedParams, debug_level, 0),
    
    AP_GROUPEND
};

/**
 * @section example_06 Example 6: Parameter Group Iteration and Enumeration
 * 
 * @brief Demonstrates parameter enumeration patterns used for ground control
 *        station integration, parameter validation, and system introspection.
 * 
 * Shows how to iterate through parameter groups programmatically for
 * MAVLink parameter protocol implementation and debugging tools.
 */

/// @brief Parameter enumeration and introspection utilities
class ParameterEnumerationExample {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /// @brief Sample parameters for enumeration demonstration
    AP_Float sample_float1;
    AP_Float sample_float2;
    AP_Int16 sample_int1;
    AP_Int8 sample_int2;
    AP_Vector3f sample_vector;
    
    /// @brief Nested subgroup for hierarchical enumeration
    SensorCalibration sensor_config;
    
    /// @brief Parameter enumeration function
    /// @details Demonstrates how to programmatically iterate through all parameters
    void enumerate_all_parameters() {
        AP_Param param;
        AP_Param::ParamToken token;
        char param_name[AP_MAX_NAME_SIZE];
        
        // Initialize enumeration
        token.key = 0;
        token.group_element = 0;
        token.idx = 0;
        
        // Iterate through all parameters in the system
        while (param.first(&token, &param_name[0], AP_MAX_NAME_SIZE)) {
            // Get parameter type information
            ap_var_type param_type = (ap_var_type)param.get_type();
            
            // Extract parameter value based on type
            switch (param_type) {
                case AP_PARAM_FLOAT: {
                    AP_Float* float_param = (AP_Float*)&param;
                    float value = float_param->get();
                    // Process float parameter: param_name, value
                    break;
                }
                
                case AP_PARAM_INT32: {
                    AP_Int32* int_param = (AP_Int32*)&param;
                    int32_t value = int_param->get();
                    // Process int32 parameter: param_name, value
                    break;
                }
                
                case AP_PARAM_INT16: {
                    AP_Int16* int_param = (AP_Int16*)&param;
                    int16_t value = int_param->get();
                    // Process int16 parameter: param_name, value
                    break;
                }
                
                case AP_PARAM_INT8: {
                    AP_Int8* int_param = (AP_Int8*)&param;
                    int8_t value = int_param->get();
                    // Process int8 parameter: param_name, value
                    break;
                }
                
                case AP_PARAM_VECTOR3F: {
                    AP_Vector3f* vec_param = (AP_Vector3f*)&param;
                    Vector3f value = vec_param->get();
                    // Process vector3f parameter: param_name, value.x, value.y, value.z
                    break;
                }
                
                case AP_PARAM_GROUP:
                    // Handle parameter groups (contains other parameters)
                    // Groups are enumerated recursively by the first() function
                    break;
                    
                default:
                    // Unknown parameter type
                    break;
            }
            
            // Continue to next parameter
            if (!param.next(&token, &param_name[0], AP_MAX_NAME_SIZE)) {
                break; // No more parameters
            }
        }
    }
    
    /// @brief Find parameter by name
    /// @param param_name Name of parameter to find
    /// @param param_value Output value if found
    /// @return true if parameter found, false otherwise
    bool find_parameter_by_name(const char* param_name, float& param_value) {
        AP_Param* param = AP_Param::find(param_name, nullptr);
        if (param == nullptr) {
            return false;
        }
        
        // Convert parameter value to float regardless of actual type
        ap_var_type param_type = (ap_var_type)param->get_type();
        switch (param_type) {
            case AP_PARAM_FLOAT:
                param_value = ((AP_Float*)param)->get();
                return true;
                
            case AP_PARAM_INT32:
                param_value = (float)((AP_Int32*)param)->get();
                return true;
                
            case AP_PARAM_INT16:
                param_value = (float)((AP_Int16*)param)->get();
                return true;
                
            case AP_PARAM_INT8:
                param_value = (float)((AP_Int8*)param)->get();
                return true;
                
            default:
                return false; // Unsupported type for float conversion
        }
    }
    
    /// @brief Parameter validation across all parameters in group
    /// @return true if all parameters are valid, false if any are out of range
    bool validate_all_parameters() {
        bool all_valid = true;
        
        // Validate individual parameters with range checking
        if (sample_float1.get() < 0.0f || sample_float1.get() > 100.0f) {
            sample_float1.set_and_save(constrain_float(sample_float1.get(), 0.0f, 100.0f));
            all_valid = false;
        }
        
        if (sample_float2.get() < -50.0f || sample_float2.get() > 50.0f) {
            sample_float2.set_and_save(constrain_float(sample_float2.get(), -50.0f, 50.0f));
            all_valid = false;
        }
        
        if (sample_int1.get() < 0 || sample_int1.get() > 1000) {
            sample_int1.set_and_save(constrain_int16(sample_int1.get(), 0, 1000));
            all_valid = false;
        }
        
        if (sample_int2.get() < 0 || sample_int2.get() > 10) {
            sample_int2.set_and_save(constrain_int16(sample_int2.get(), 0, 10));
            all_valid = false;
        }
        
        // Validate vector components
        Vector3f vec = sample_vector.get();
        bool vector_changed = false;
        
        if (vec.x < -10.0f || vec.x > 10.0f) {
            vec.x = constrain_float(vec.x, -10.0f, 10.0f);
            vector_changed = true;
        }
        
        if (vec.y < -10.0f || vec.y > 10.0f) {
            vec.y = constrain_float(vec.y, -10.0f, 10.0f);
            vector_changed = true;
        }
        
        if (vec.z < -10.0f || vec.z > 10.0f) {
            vec.z = constrain_float(vec.z, -10.0f, 10.0f);
            vector_changed = true;
        }
        
        if (vector_changed) {
            sample_vector.set_and_save(vec);
            all_valid = false;
        }
        
        return all_valid;
    }
    
    /// @brief Generate parameter documentation in MAVLink format
    /// @details Creates MAVLink PARAM_VALUE messages for ground control stations
    void generate_mavlink_param_documentation() {
        AP_Param param;
        AP_Param::ParamToken token;
        char param_name[AP_MAX_NAME_SIZE];
        
        // Start parameter enumeration
        token.key = 0;
        token.group_element = 0;
        token.idx = 0;
        
        uint16_t param_count = AP_Param::count_parameters();
        uint16_t param_index = 0;
        
        // Generate MAVLink parameter messages
        while (param.first(&token, &param_name[0], AP_MAX_NAME_SIZE)) {
            // Create MAVLink PARAM_VALUE message structure
            struct {
                float param_value;        // Parameter value as float
                uint16_t param_count;     // Total parameter count
                uint16_t param_index;     // Current parameter index
                char param_id[16];        // Parameter name
                uint8_t param_type;       // MAVLink parameter type
            } mavlink_param_msg;
            
            // Fill message fields
            mavlink_param_msg.param_count = param_count;
            mavlink_param_msg.param_index = param_index++;
            strncpy(mavlink_param_msg.param_id, param_name, 16);
            
            // Convert parameter value and type
            ap_var_type param_type = (ap_var_type)param.get_type();
            switch (param_type) {
                case AP_PARAM_FLOAT:
                    mavlink_param_msg.param_value = ((AP_Float*)&param)->get();
                    mavlink_param_msg.param_type = 9; // MAV_PARAM_TYPE_REAL32
                    break;
                    
                case AP_PARAM_INT32:
                    mavlink_param_msg.param_value = (float)((AP_Int32*)&param)->get();
                    mavlink_param_msg.param_type = 6; // MAV_PARAM_TYPE_INT32
                    break;
                    
                case AP_PARAM_INT16:
                    mavlink_param_msg.param_value = (float)((AP_Int16*)&param)->get();
                    mavlink_param_msg.param_type = 4; // MAV_PARAM_TYPE_INT16
                    break;
                    
                case AP_PARAM_INT8:
                    mavlink_param_msg.param_value = (float)((AP_Int8*)&param)->get();
                    mavlink_param_msg.param_type = 2; // MAV_PARAM_TYPE_INT8
                    break;
                    
                default:
                    continue; // Skip unsupported types
            }
            
            // Send MAVLink message to ground control station
            // (Implementation would call GCS send function here)
            
            // Continue enumeration
            if (!param.next(&token, &param_name[0], AP_MAX_NAME_SIZE)) {
                break;
            }
        }
    }
};

const AP_Param::GroupInfo ParameterEnumerationExample::var_info[] = {
    // @Param: FLOAT1
    // @DisplayName: Sample Float Parameter 1
    // @Description: Example float parameter for enumeration demonstration
    // @Range: 0.0 100.0
    // @User: Standard
    AP_GROUPINFO("FLOAT1", 0, ParameterEnumerationExample, sample_float1, 10.0f),
    
    // @Param: FLOAT2
    // @DisplayName: Sample Float Parameter 2
    // @Description: Second example float parameter
    // @Range: -50.0 50.0
    // @User: Standard
    AP_GROUPINFO("FLOAT2", 1, ParameterEnumerationExample, sample_float2, 0.0f),
    
    // @Param: INT1
    // @DisplayName: Sample Integer Parameter 1
    // @Description: Example integer parameter for enumeration
    // @Range: 0 1000
    // @User: Standard
    AP_GROUPINFO("INT1", 2, ParameterEnumerationExample, sample_int1, 100),
    
    // @Param: INT2
    // @DisplayName: Sample Integer Parameter 2
    // @Description: Second example integer parameter
    // @Range: 0 10
    // @User: Standard
    AP_GROUPINFO("INT2", 3, ParameterEnumerationExample, sample_int2, 5),
    
    // @Param: VECTOR
    // @DisplayName: Sample Vector Parameter
    // @Description: Example 3D vector parameter for enumeration
    // @User: Advanced
    AP_GROUPINFO("VECTOR", 4, ParameterEnumerationExample, sample_vector, 0.0f),
    
    // @Group: SENS_
    // @Path: SensorCalibration
    // @Description: Nested sensor calibration parameters for hierarchical enumeration
    AP_SUBGROUPINFO(sensor_config, "SENS_", 5, ParameterEnumerationExample, SensorCalibration),
    
    AP_GROUPEND
};

/**
 * @section memory_layout Parameter Group Memory Layout Documentation
 * 
 * @brief Technical details of parameter storage organization in EEPROM/Flash
 * 
 * ArduPilot's parameter system uses a sophisticated memory management scheme
 * that optimizes for both storage efficiency and access performance:
 * 
 * ### EEPROM Storage Structure
 * 
 * ```
 * EEPROM Layout (conceptual):
 * 
 * Address Range    | Content                    | Access Pattern
 * 0x0000-0x00FF   | Critical Parameters        | High frequency (400-8000 Hz)
 * 0x0100-0x07FF   | Standard Parameters        | Medium frequency (1-100 Hz)  
 * 0x0800-0x0FFF   | Advanced Parameters        | Low frequency (<1 Hz)
 * 0x1000-0x17FF   | Backup Parameter Region    | Error recovery only
 * 0x1800-0x1FFF   | Parameter Index/Metadata   | System initialization
 * ```
 * 
 * ### Parameter Key Encoding
 * 
 * Each parameter is identified by a 16-bit key structure:
 * - Bits 15-10: Top-level group ID (0-63)
 * - Bits 9-4:   Sub-group ID (0-63)  
 * - Bits 3-0:   Parameter index within group (0-15)
 * 
 * ### Group Hierarchy Memory Mapping
 * 
 * Multi-level parameter groups create nested key structures:
 * 
 * ```cpp
 * // Example: MultiSensorSystem.sensor1.calibration.offset
 * // Results in key encoding:
 * // Group ID: MultiSensorSystem (e.g., 5)
 * // Subgroup: sensor1 (index 3) -> calibration (index 4) 
 * // Parameter: offset (index 0)
 * // Final key: 0x5340 (binary: 0101001101000000)
 * ```
 * 
 * ### Storage Optimization Strategies
 * 
 * 1. **Frequency-Based Placement**: Critical parameters stored in low EEPROM
 *    addresses for fastest access during high-frequency operations
 * 
 * 2. **Type-Aware Packing**: Parameters grouped by data type to minimize
 *    storage overhead and improve cache locality
 * 
 * 3. **Wear Leveling**: Backup regions and write minimization protect against
 *    EEPROM wear from frequent parameter updates
 * 
 * 4. **Index Optimization**: Parameter indices chosen to minimize EEPROM
 *    fragmentation and enable efficient enumeration
 * 
 * ### Migration Considerations
 * 
 * When modifying parameter structures:
 * - Never change existing parameter indices (breaks EEPROM compatibility)
 * - Always increment EEPROM format version when changing structure
 * - Implement migration functions for backward compatibility
 * - Test migration with real EEPROM data from previous firmware versions
 * 
 * ### Performance Characteristics
 * 
 * | Operation | EEPROM Access Time | Flash Access Time | RAM Access Time |
 * |-----------|-------------------|-------------------|-----------------|
 * | Single Parameter Read | 100-500 μs | 1-10 μs | <1 μs |
 * | Parameter Write | 1-5 ms | 10-100 ms | <1 μs |
 * | Bulk Enumeration | 10-50 ms | 1-5 ms | <1 ms |
 * | Migration/Validation | 100-1000 ms | 50-200 ms | 10-50 ms |
 */

/**
 * @section conclusion Conclusion and Best Practices
 * 
 * These examples demonstrate the sophisticated parameter organization patterns
 * used throughout ArduPilot for managing complex autonomous vehicle configurations.
 * 
 * ### Key Design Principles Demonstrated:
 * 
 * 1. **Hierarchical Organization**: Multi-level parameter groups enable logical
 *    organization while maintaining manageable parameter counts per group
 * 
 * 2. **Conditional Visibility**: Enable flags (AP_PARAM_FLAG_ENABLE) reduce
 *    parameter list clutter by hiding irrelevant parameters
 * 
 * 3. **Dynamic Allocation**: Pointer-based groups (AP_SUBGROUPPTR) enable
 *    parameters for optional hardware that may not be present
 * 
 * 4. **Inheritance Patterns**: Parameter group inheritance enables code reuse
 *    while allowing specialization for different hardware variants
 * 
 * 5. **Migration Support**: Version tracking and migration functions maintain
 *    backward compatibility across firmware updates
 * 
 * 6. **Memory Optimization**: Strategic parameter index assignment optimizes
 *    EEPROM access patterns for real-time performance
 * 
 * ### Implementation Guidelines:
 * 
 * - Keep parameter groups under 63 entries (index limit)
 * - Use descriptive parameter names following ArduPilot conventions
 * - Implement comprehensive parameter validation
 * - Plan for future expansion when assigning parameter indices
 * - Test parameter enumeration and MAVLink integration
 * - Document all parameters with @Param tags for automatic documentation
 * 
 * ### Performance Considerations:
 * 
 * - Place frequently accessed parameters at low indices (0-7)
 * - Minimize parameter reads in real-time control loops
 * - Use parameter caching for computation-heavy operations
 * - Validate parameters during initialization, not runtime
 * 
 * These patterns have been proven in over 1 million ArduPilot installations
 * worldwide and provide a robust foundation for managing complex vehicle
 * configurations while maintaining real-time performance requirements.
 */