# AP_Param Usage Examples

This document provides comprehensive practical examples showing how to declare, access, and manage parameters in ArduPilot applications using the AP_Param system.

## Table of Contents

- [Basic Parameter Declaration](#basic-parameter-declaration)
- [Parameter Types](#parameter-types)
- [Parameter Groups](#parameter-groups)
- [Parameter Access Patterns](#parameter-access-patterns)
- [Default Value Handling](#default-value-handling)
- [Parameter Enumeration](#parameter-enumeration)
- [Vehicle Integration](#vehicle-integration)
- [Advanced Configuration](#advanced-configuration)
- [Best Practices](#best-practices)

## Basic Parameter Declaration

### Simple Parameter Declaration

The most basic parameter declaration involves defining parameter variables and creating a parameter information table:

```cpp
#include <AP_Param/AP_Param.h>

class MyController {
public:
    // Parameter enumeration for unique IDs  
    enum {
        k_param_gain_p = 0,
        k_param_gain_i,
        k_param_gain_d,
        k_param_max_output,
    };

    // Parameter variables
    AP_Float gain_p;
    AP_Float gain_i; 
    AP_Float gain_d;
    AP_Float max_output;

    // Parameter information table
    static const AP_Param::Info var_info[];
};

// Parameter table definition with metadata
const AP_Param::Info MyController::var_info[] = {
    // @Param: GAIN_P
    // @DisplayName: Proportional Gain
    // @Description: Proportional gain for controller
    // @Range: 0.0 10.0
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("GAIN_P", 0, MyController, gain_p, 1.0f),

    // @Param: GAIN_I  
    // @DisplayName: Integral Gain
    // @Description: Integral gain for controller
    // @Range: 0.0 5.0
    // @Increment: 0.01
    // @User: Standard
    AP_GROUPINFO("GAIN_I", 1, MyController, gain_i, 0.1f),

    // @Param: GAIN_D
    // @DisplayName: Derivative Gain  
    // @Description: Derivative gain for controller
    // @Range: 0.0 1.0
    // @Increment: 0.001
    // @User: Advanced
    AP_GROUPINFO("GAIN_D", 2, MyController, gain_d, 0.01f),

    // @Param: MAX_OUT
    // @DisplayName: Maximum Output
    // @Description: Maximum controller output value
    // @Range: 0 1000
    // @Units: pwm
    // @User: Standard
    AP_GROUPINFO("MAX_OUT", 3, MyController, max_output, 500.0f),

    AP_GROUPEND
};
```

### Parameter Initialization

Initialize parameters in your class constructor or setup function:

```cpp
class MyController {
private:
    AP_Param param_loader{var_info};

public:
    MyController() {
        // Parameters are automatically loaded from EEPROM during construction
        // if AP_Param::setup() has been called by the vehicle
    }

    void init() {
        // Optional: Set up object defaults
        AP_Param::setup_object_defaults(this, var_info);
        
        // Load any parameter defaults from files or embedded data
        // This is typically handled by the vehicle's parameter system
    }
};
```

## Parameter Types

### Scalar Parameter Types

```cpp
class ExampleParameters {
public:
    // Integer parameter types
    AP_Int8   small_int;      // 8-bit signed integer (-128 to 127)
    AP_Int16  medium_int;     // 16-bit signed integer (-32768 to 32767)  
    AP_Int32  large_int;      // 32-bit signed integer
    
    // Floating point parameters
    AP_Float  precise_value;  // 32-bit floating point
    
    // Enumeration parameters
    AP_Enum<MyEnum> mode_selection;
    
    // Vector parameters
    AP_Vector3f position_offset;  // 3D vector (x, y, z)

    static const AP_Param::Info var_info[];
};

enum class MyEnum : uint8_t {
    MODE_DISABLED = 0,
    MODE_BASIC    = 1,
    MODE_ADVANCED = 2,
};

const AP_Param::Info ExampleParameters::var_info[] = {
    // Integer parameters with ranges
    // @Param: SMALL_INT
    // @DisplayName: Small Integer Value
    // @Range: 0 100
    AP_GROUPINFO("SMALL_INT", 0, ExampleParameters, small_int, 50),

    // @Param: MEDIUM_INT  
    // @DisplayName: Medium Integer Value
    // @Range: -1000 1000
    AP_GROUPINFO("MEDIUM_INT", 1, ExampleParameters, medium_int, 0),

    // @Param: LARGE_INT
    // @DisplayName: Large Integer Value
    // @Range: -100000 100000  
    AP_GROUPINFO("LARGE_INT", 2, ExampleParameters, large_int, 10000),

    // Floating point with precision specification
    // @Param: PRECISE_VAL
    // @DisplayName: Precise Value
    // @Range: 0.0 100.0
    // @Increment: 0.01
    // @Units: m/s
    AP_GROUPINFO("PRECISE_VAL", 3, ExampleParameters, precise_value, 10.5f),

    // Enumeration parameter with value descriptions
    // @Param: MODE_SEL
    // @DisplayName: Mode Selection
    // @Values: 0:Disabled,1:Basic,2:Advanced
    // @User: Standard
    AP_GROUPINFO("MODE_SEL", 4, ExampleParameters, mode_selection, (uint8_t)MyEnum::MODE_BASIC),

    // Vector parameter (appears as separate X, Y, Z parameters)
    // @Param: POS_OFFSET
    // @DisplayName: Position Offset
    // @Description: XYZ offset from reference position
    // @Units: m
    // @Range: -100 100
    AP_GROUPINFO("POS_OFFSET", 5, ExampleParameters, position_offset, 0.0f),

    AP_GROUPEND
};
```

### Parameter Access Examples

```cpp
void ExampleParameters::update_controller() {
    // Direct access to parameter values
    float p_gain = gain_p.get();
    float i_gain = gain_i.get();
    float d_gain = gain_d.get();
    
    // Check if parameter has been configured by user
    if (gain_p.configured()) {
        // Use user-configured value
        apply_gains(p_gain, i_gain, d_gain);
    } else {
        // Use default behavior
        apply_default_gains();
    }
    
    // Access vector components
    Vector3f offset = position_offset.get();
    float x_offset = offset.x;
    float y_offset = offset.y; 
    float z_offset = offset.z;
    
    // Check enumeration value
    switch (mode_selection.get()) {
        case MyEnum::MODE_DISABLED:
            disable_controller();
            break;
        case MyEnum::MODE_BASIC:
            run_basic_controller();
            break;
        case MyEnum::MODE_ADVANCED:
            run_advanced_controller();
            break;
    }
}
```

## Parameter Groups

### Nested Parameter Groups

For complex subsystems, organize parameters into logical groups:

```cpp
class AdvancedController {
public:
    // Nested PID controller parameters
    class PIDParams {
    public:
        AP_Float kp;
        AP_Float ki;
        AP_Float kd;
        AP_Float imax;
        AP_Float filt_hz;
        
        static const AP_Param::GroupInfo var_info[];
    };
    
    // Multiple PID controllers
    PIDParams roll_pid;
    PIDParams pitch_pid;
    PIDParams yaw_pid;
    
    // Top-level parameters
    AP_Int8  enable;
    AP_Float update_rate;
    
    static const AP_Param::Info var_info[];
};

// PID parameter group definition
const AP_Param::GroupInfo AdvancedController::PIDParams::var_info[] = {
    // @Param: P
    // @DisplayName: Proportional Gain
    AP_GROUPINFO("P", 0, AdvancedController::PIDParams, kp, 1.0f),
    
    // @Param: I
    // @DisplayName: Integral Gain  
    AP_GROUPINFO("I", 1, AdvancedController::PIDParams, ki, 0.1f),
    
    // @Param: D
    // @DisplayName: Derivative Gain
    AP_GROUPINFO("D", 2, AdvancedController::PIDParams, kd, 0.01f),
    
    // @Param: IMAX
    // @DisplayName: Integral Maximum
    // @Description: Maximum integral windup value
    AP_GROUPINFO("IMAX", 3, AdvancedController::PIDParams, imax, 100.0f),
    
    // @Param: FILT
    // @DisplayName: Filter Frequency  
    // @Units: Hz
    AP_GROUPINFO("FILT", 4, AdvancedController::PIDParams, filt_hz, 20.0f),
    
    AP_GROUPEND
};

// Main controller parameter table
const AP_Param::Info AdvancedController::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: Controller Enable
    // @Values: 0:Disabled,1:Enabled
    AP_GROUPINFO("ENABLE", 0, AdvancedController, enable, 1),
    
    // @Param: RATE
    // @DisplayName: Update Rate
    // @Units: Hz
    // @Range: 10 1000
    AP_GROUPINFO("RATE", 1, AdvancedController, update_rate, 100.0f),
    
    // Nested parameter groups with prefixes
    // Creates parameters like: ROLL_P, ROLL_I, ROLL_D, etc.
    // @Group: ROLL_
    // @Path: PIDParams
    AP_SUBGROUPINFO(roll_pid, "ROLL_", 2, AdvancedController, PIDParams),
    
    // @Group: PITCH_
    // @Path: PIDParams  
    AP_SUBGROUPINFO(pitch_pid, "PITCH_", 3, AdvancedController, PIDParams),
    
    // @Group: YAW_
    // @Path: PIDParams
    AP_SUBGROUPINFO(yaw_pid, "YAW_", 4, AdvancedController, PIDParams),
    
    AP_GROUPEND
};
```

### Parameter Group Usage

```cpp
void AdvancedController::configure_pids() {
    // Configure roll PID
    configure_pid_controller(roll_controller, 
                           roll_pid.kp, 
                           roll_pid.ki, 
                           roll_pid.kd,
                           roll_pid.imax,
                           roll_pid.filt_hz);
    
    // Configure pitch PID
    configure_pid_controller(pitch_controller,
                           pitch_pid.kp,
                           pitch_pid.ki, 
                           pitch_pid.kd,
                           pitch_pid.imax,
                           pitch_pid.filt_hz);
    
    // Configure yaw PID  
    configure_pid_controller(yaw_controller,
                           yaw_pid.kp,
                           yaw_pid.ki,
                           yaw_pid.kd, 
                           yaw_pid.imax,
                           yaw_pid.filt_hz);
}

void AdvancedController::configure_pid_controller(PIDController& pid,
                                                 AP_Float& kp, AP_Float& ki, AP_Float& kd,
                                                 AP_Float& imax, AP_Float& filt_hz) {
    pid.set_gains(kp.get(), ki.get(), kd.get());
    pid.set_integrator_limits(imax.get());
    pid.set_filter_frequency(filt_hz.get());
}
```

## Parameter Access Patterns

### Reading Parameter Values

```cpp
class ParameterAccessExamples {
    AP_Float gain;
    AP_Int16 timeout_ms;
    AP_Vector3f position;
    
public:
    void demonstrate_reading() {
        // Basic value access
        float gain_value = gain.get();
        int16_t timeout_value = timeout_ms.get();
        
        // Vector access
        Vector3f pos = position.get();
        float x = pos.x;
        float y = pos.y; 
        float z = pos.z;
        
        // Direct access to underlying value (advanced usage)
        float direct_gain = gain;  // Automatic conversion
        
        // Check if parameter has been modified from default
        if (gain.configured()) {
            printf("Gain has been configured by user: %f\n", gain_value);
        } else {
            printf("Using default gain value: %f\n", gain_value);
        }
    }
};
```

### Modifying Parameters

```cpp
class ParameterModificationExamples {
    AP_Float gain;
    AP_Int8  mode;
    AP_Vector3f offset;
    
public:
    void demonstrate_modification() {
        // Set parameter value (RAM only)
        gain.set(2.5f);
        mode.set(3);
        
        // Set vector parameter
        Vector3f new_offset(1.0f, 2.0f, 3.0f);
        offset.set(new_offset);
        
        // Set and save to EEPROM immediately
        gain.set_and_save(3.0f);
        
        // Set and save only if value changed
        gain.set_and_save_ifchanged(3.5f);
        
        // Save current RAM value to EEPROM
        gain.save();
        
        // Force save even if value hasn't changed
        gain.save(true);
        
        // Set value and notify ground control station
        gain.set_and_notify(4.0f);
        
        // Set default value (only if not configured)
        gain.set_default(1.0f);
        
        // Set value and default simultaneously
        gain.set_and_default(2.0f);
    }
};
```

### Parameter Validation

```cpp
class ParameterValidationExamples {
    AP_Float rate;
    AP_Int16 count;
    
public:
    bool validate_parameters() {
        bool valid = true;
        
        // Validate numeric ranges
        if (rate.get() < 0.1f || rate.get() > 100.0f) {
            printf("Rate parameter out of range: %f\n", rate.get());
            rate.set_and_save(10.0f);  // Set to safe default
            valid = false;
        }
        
        // Validate integer ranges
        if (count.get() < 1 || count.get() > 1000) {
            printf("Count parameter out of range: %d\n", count.get());
            count.set_and_save(100);   // Set to safe default
            valid = false;
        }
        
        return valid;
    }
    
    void setup_parameter_limits() {
        // Parameters can include validation in their metadata:
        // @Range: 0.1 100.0    - for AP_Float rate
        // @Range: 1 1000       - for AP_Int16 count
        // Ground control stations use this for UI validation
    }
};
```

## Default Value Handling

### Setting Default Values

```cpp
class DefaultValueExamples {
    AP_Float pid_p;
    AP_Float pid_i;
    AP_Float pid_d;
    
public:
    void setup_defaults() {
        // Set defaults only if parameters haven't been configured
        pid_p.set_default(1.0f);
        pid_i.set_default(0.5f);
        pid_d.set_default(0.01f);
        
        // Alternative: set value and default together
        pid_p.set_and_default(1.0f);
        
        // Check if using default values
        if (!pid_p.configured()) {
            printf("Using default P gain: %f\n", pid_p.get());
        }
    }
    
    // Default values can also be specified in the parameter table
    static const AP_Param::Info var_info[];
};

const AP_Param::Info DefaultValueExamples::var_info[] = {
    // Default value as 4th parameter in AP_GROUPINFO
    // @Param: PID_P
    AP_GROUPINFO("PID_P", 0, DefaultValueExamples, pid_p, 1.0f),  // Default: 1.0
    
    // @Param: PID_I
    AP_GROUPINFO("PID_I", 1, DefaultValueExamples, pid_i, 0.5f),  // Default: 0.5
    
    // @Param: PID_D  
    AP_GROUPINFO("PID_D", 2, DefaultValueExamples, pid_d, 0.01f), // Default: 0.01
    
    AP_GROUPEND
};
```

### Loading Defaults from Files

```cpp
// ArduPilot can load parameter defaults from files
// File format: param_name,value
void load_parameter_defaults() {
    // Example default parameter file content:
    /*
    RATE_RLL_P,0.135
    RATE_RLL_I,0.090  
    RATE_RLL_D,0.004
    RATE_PIT_P,0.135
    RATE_PIT_I,0.090
    RATE_PIT_D,0.004
    RATE_YAW_P,0.180
    RATE_YAW_I,0.015
    PSC_VELXY_P,1.000
    PSC_VELXY_I,0.500
    */
    
    // Defaults are loaded automatically by AP_Param::setup()
    // Can also load manually:
    // AP_Param::load_defaults_file("/path/to/defaults.param");
}
```

## Parameter Enumeration

### Finding Parameters by Name

```cpp
void find_parameters_by_name() {
    // Find parameter by name
    enum ap_var_type ptype;
    AP_Param::ParamToken token;
    AP_Param *param = AP_Param::find_by_name("RATE_RLL_P", &ptype, &token);
    
    if (param != nullptr) {
        printf("Found parameter RATE_RLL_P, type: %d, value: %f\n", 
               ptype, param->cast_to_float());
    }
    
    // Find all parameters matching a prefix
    find_parameters_with_prefix("RATE_");
}

void find_parameters_with_prefix(const char* prefix) {
    AP_Param::ParamToken token;
    AP_Param *param;
    enum ap_var_type type;
    char name[AP_MAX_NAME_SIZE + 1];
    
    // Iterate through all parameters
    for (param = AP_Param::first(&token, &type); 
         param != nullptr; 
         param = AP_Param::next(&token, &type)) {
        
        // Get parameter name
        param->copy_name_token(token, name, sizeof(name), true);
        
        // Check if name starts with prefix
        if (strncmp(name, prefix, strlen(prefix)) == 0) {
            printf("Found parameter: %s = %f\n", name, param->cast_to_float());
        }
    }
}
```

### Parameter Enumeration

```cpp
class ParameterEnumerationExamples {
public:
    void list_all_parameters() {
        AP_Param::ParamToken token;
        AP_Param *param;
        enum ap_var_type type;
        char name[AP_MAX_NAME_SIZE + 1];
        uint16_t count = 0;
        
        printf("=== All Parameters ===\n");
        
        // Iterate through all parameters
        for (param = AP_Param::first(&token, &type);
             param != nullptr;
             param = AP_Param::next(&token, &type)) {
            
            // Get parameter name
            param->copy_name_token(token, name, sizeof(name), true);
            
            // Display parameter information
            printf("%-16s = ", name);
            
            switch (type) {
                case AP_PARAM_INT8:
                    printf("%d (int8)\n", (int8_t)param->cast_to_float());
                    break;
                case AP_PARAM_INT16:
                    printf("%d (int16)\n", (int16_t)param->cast_to_float());
                    break;
                case AP_PARAM_INT32:
                    printf("%ld (int32)\n", (int32_t)param->cast_to_float());
                    break;
                case AP_PARAM_FLOAT:
                    printf("%.6f (float)\n", param->cast_to_float());
                    break;
                default:
                    printf("(unknown type %d)\n", type);
                    break;
            }
            
            count++;
        }
        
        printf("Total parameters: %u\n", count);
    }
    
    void count_parameter_types() {
        uint16_t total_params = AP_Param::count_parameters();
        printf("Total parameter count: %u\n", total_params);
        
        // Count by type
        uint16_t int8_count = 0, int16_count = 0, int32_count = 0, float_count = 0;
        
        AP_Param::ParamToken token;
        AP_Param *param;
        enum ap_var_type type;
        
        for (param = AP_Param::first(&token, &type);
             param != nullptr;
             param = AP_Param::next(&token, &type)) {
            
            switch (type) {
                case AP_PARAM_INT8:   int8_count++;  break;
                case AP_PARAM_INT16:  int16_count++; break;
                case AP_PARAM_INT32:  int32_count++; break;
                case AP_PARAM_FLOAT:  float_count++; break;
                default: break;
            }
        }
        
        printf("Parameter counts by type:\n");
        printf("  INT8:  %u\n", int8_count);
        printf("  INT16: %u\n", int16_count);
        printf("  INT32: %u\n", int32_count);
        printf("  FLOAT: %u\n", float_count);
    }
};
```

## Vehicle Integration

### Integrating with Vehicle Parameter System

```cpp
class MyVehicle : public AP_Vehicle {
private:
    // Your subsystem with parameters
    MyController controller;
    
    // Vehicle-level parameters
    AP_Int8  vehicle_mode;
    AP_Float max_speed;
    
public:
    // Vehicle parameter table including subsystem parameters
    static const AP_Param::Info var_info[];
    
    // Parameter loader instance
    AP_Param param_loader{var_info};
    
    void load_parameters() override {
        // Load all parameters from EEPROM
        AP_Param::setup_object_defaults(this, var_info);
        
        // Set up subsystem parameters
        AP_Param::setup_object_defaults(&controller, MyController::var_info);
        
        // Load parameter defaults if available
        load_embedded_param_defaults();
    }
    
    void init_ardupilot() override {
        // Initialize parameter system first
        AP_Param::setup();
        
        // Then load parameters
        load_parameters();
        
        // Initialize subsystems using parameter values
        controller.init();
        
        // Vehicle initialization continues...
    }
};

// Vehicle parameter table
const AP_Param::Info MyVehicle::var_info[] = {
    // Vehicle-level parameters
    // @Param: MODE
    // @DisplayName: Vehicle Mode
    // @Values: 0:Manual,1:Auto,2:RTL
    AP_GROUPINFO("MODE", 0, MyVehicle, vehicle_mode, 0),
    
    // @Param: MAX_SPEED
    // @DisplayName: Maximum Speed
    // @Units: m/s
    // @Range: 0 50
    AP_GROUPINFO("MAX_SPEED", 1, MyVehicle, max_speed, 10.0f),
    
    // Include subsystem parameters with prefix
    // @Group: CTRL_
    // @Path: MyController
    AP_SUBGROUPINFO(controller, "CTRL_", 2, MyVehicle, MyController),
    
    AP_GROUPEND
};
```

### Parameter Naming Conventions

```cpp
// ArduPilot parameter naming follows these conventions:

// 1. Vehicle-specific prefixes (automatically added):
//    - Copter: No prefix (legacy)
//    - Plane: No prefix (legacy) 
//    - Rover: No prefix (legacy)
//    - Sub: No prefix (legacy)

// 2. Subsystem prefixes:
//    - ACRO_*     - Acrobatic mode parameters
//    - BATT*_*    - Battery monitor parameters  
//    - COMPASS_*  - Compass parameters
//    - EK2_*      - EKF2 parameters
//    - EK3_*      - EKF3 parameters
//    - FLTMODE*   - Flight mode channel parameters
//    - GPS_*      - GPS parameters
//    - INS_*      - Inertial navigation parameters
//    - LOG_*      - Logging parameters
//    - MIS_*      - Mission parameters
//    - MOT_*      - Motor parameters
//    - PILOT_*    - Pilot input parameters
//    - PSC_*      - Position controller parameters
//    - RATE_*     - Rate controller parameters
//    - RC*_*      - RC input parameters
//    - SERVO*_*   - Servo output parameters
//    - SR*_*      - Telemetry stream rate parameters
//    - WP_*       - Waypoint parameters

void demonstrate_naming_conventions() {
    // Good parameter names:
    // RATE_RLL_P      - Roll rate controller P gain
    // PSC_VELXY_I     - XY velocity controller I gain  
    // PILOT_THR_BHV   - Pilot throttle behavior
    // MOT_SPIN_MIN    - Motor minimum spin value
    // BATT_MONITOR    - Battery monitor type
    
    // Parameter names should be:
    // - Maximum 16 characters including prefix
    // - Use underscores to separate words
    // - Use abbreviations for common terms
    // - Be descriptive but concise
}
```

## Advanced Configuration

### Conditional Parameter Compilation

```cpp
class ConditionalParameters {
public:
    // Always included parameters
    AP_Float basic_gain;
    
#if ADVANCED_FEATURES_ENABLED
    // Only included if advanced features enabled
    AP_Float advanced_gain;
    AP_Vector3f advanced_offset;
#endif

#if GPS_ENABLED
    // GPS-specific parameters
    AP_Int8 gps_type;
    AP_Float gps_accuracy_threshold;
#endif

    static const AP_Param::Info var_info[];
};

const AP_Param::Info ConditionalParameters::var_info[] = {
    // @Param: BASIC_GAIN
    AP_GROUPINFO("BASIC_GAIN", 0, ConditionalParameters, basic_gain, 1.0f),
    
#if ADVANCED_FEATURES_ENABLED
    // @Param: ADV_GAIN
    AP_GROUPINFO("ADV_GAIN", 1, ConditionalParameters, advanced_gain, 2.0f),
    
    // @Param: ADV_OFFSET
    AP_GROUPINFO("ADV_OFFSET", 2, ConditionalParameters, advanced_offset, 0.0f),
#endif

#if GPS_ENABLED
    // @Param: GPS_TYPE
    // @Values: 0:None,1:uBlox,2:MTK
    AP_GROUPINFO("GPS_TYPE", 3, ConditionalParameters, gps_type, 1),
    
    // @Param: GPS_ACC_THR
    // @Units: m
    AP_GROUPINFO("GPS_ACC_THR", 4, ConditionalParameters, gps_accuracy_threshold, 2.0f),
#endif

    AP_GROUPEND
};
```

### Parameter Flags and Attributes

```cpp
// Advanced parameter declaration with flags
const AP_Param::Info AdvancedFlags::var_info[] = {
    // Hidden parameter (not shown in ground control stations)
    // @Param: HIDDEN_VAL
    AP_GROUPINFO_FLAGS("HIDDEN_VAL", 0, AdvancedFlags, hidden_value, 0.0f, 
                       AP_PARAM_FLAG_HIDDEN),
    
    // Parameter that requires restart to take effect
    // @Param: RESTART_VAL  
    AP_GROUPINFO_FLAGS("RESTART_VAL", 1, AdvancedFlags, restart_value, 10, 
                       AP_PARAM_FLAG_ENABLE),
    
    // Frame-specific parameter (only shown for certain vehicle frames)
    // @Param: FRAME_VAL
    AP_GROUPINFO_FLAGS("FRAME_VAL", 2, AdvancedFlags, frame_value, 1.0f,
                       AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_HELI),
    
    AP_GROUPEND
};
```

### Dynamic Parameters (Scripting Integration)

```cpp
#if AP_PARAM_DYNAMIC_ENABLED
void setup_dynamic_parameters() {
    // Dynamic parameters can be added at runtime (typically by scripting)
    
    // Add a dynamic parameter table
    AP_Param::DynamicParams dynamic_params;
    if (AP_Param::add_table(dynamic_params.get_table(), 
                           dynamic_params.get_table_size(),
                           "SCRIPT_")) {
        printf("Added dynamic parameter table with prefix SCRIPT_\n");
    }
    
    // Add individual dynamic parameters
    static AP_Float script_gain;
    if (AP_Param::add_param("SCRIPT_GAIN", &script_gain, AP_PARAM_FLOAT)) {
        script_gain.set_default(1.0f);
        printf("Added dynamic parameter SCRIPT_GAIN\n");
    }
}
#endif
```

## Best Practices

### Parameter Organization

```cpp
// 1. Group related parameters together
class WellOrganizedController {
public:
    // Input parameters
    AP_Float input_gain;
    AP_Float input_filter_hz;
    AP_Int8  input_source;
    
    // Processing parameters  
    AP_Float process_rate;
    AP_Int16 process_buffer_size;
    AP_Int8  process_algorithm;
    
    // Output parameters
    AP_Float output_scale;
    AP_Int16 output_min;
    AP_Int16 output_max;
    AP_Int8  output_enable;
};

// 2. Use descriptive names within character limits
// Good: RATE_RLL_P, PSC_VELXY_I, MOT_SPIN_MIN
// Bad:  P1, GAIN, X

// 3. Include comprehensive metadata
const AP_Param::Info WellOrganizedController::var_info[] = {
    // @Param: INPUT_GAIN
    // @DisplayName: Input Gain
    // @Description: Gain applied to input signal before processing
    // @Range: 0.1 10.0
    // @Increment: 0.1
    // @Units: 
    // @User: Standard
    // @RebootRequired: False
    AP_GROUPINFO("INPUT_GAIN", 0, WellOrganizedController, input_gain, 1.0f),
    
    AP_GROUPEND
};
```

### Error Handling

```cpp
class ParameterErrorHandling {
    AP_Float critical_value;
    AP_Int16 safety_limit;
    
public:
    bool validate_and_apply_parameters() {
        bool success = true;
        
        // Validate critical parameters
        if (critical_value.get() <= 0.0f) {
            printf("ERROR: Critical value must be positive, got %f\n", 
                   critical_value.get());
            critical_value.set_and_save(1.0f);  // Set safe default
            success = false;
        }
        
        // Check parameter relationships
        if (safety_limit.get() > 1000) {
            printf("WARNING: Safety limit very high: %d\n", safety_limit.get());
            // Could force to max safe value or just warn
        }
        
        return success;
    }
    
    void setup_parameter_monitoring() {
        // Monitor for parameter changes
        float last_critical = critical_value.get();
        
        // In main loop:
        if (fabsf(critical_value.get() - last_critical) > 0.001f) {
            printf("Critical value changed from %f to %f\n", 
                   last_critical, critical_value.get());
            validate_and_apply_parameters();
            last_critical = critical_value.get();
        }
    }
};
```

### Performance Considerations

```cpp
class PerformanceOptimizedParameters {
    AP_Float frequently_used;
    AP_Int16 cached_value;
    
    // Cache for frequently accessed parameters
    float cached_frequently_used;
    uint32_t last_update_ms;
    
public:
    void optimize_parameter_access() {
        uint32_t now = AP_HAL::millis();
        
        // Cache frequently accessed parameters
        if (now - last_update_ms > 100) {  // Update cache every 100ms
            cached_frequently_used = frequently_used.get();
            last_update_ms = now;
        }
        
        // Use cached value in high-frequency loops
        float value = cached_frequently_used;  // Fast access
        
        // Direct access for infrequently used parameters is fine
        int16_t limit = cached_value.get();    // Occasional access OK
    }
    
    void efficient_parameter_updates() {
        // Batch parameter updates when possible
        float new_gain = calculate_optimal_gain();
        
        // Only update if value actually changed
        if (fabsf(new_gain - frequently_used.get()) > 0.001f) {
            frequently_used.set_and_save_ifchanged(new_gain);
        }
        
        // Use set_and_notify sparingly (generates MAVLink traffic)  
        if (user_requested_update) {
            frequently_used.set_and_notify(new_gain);
        }
    }
};
```

### Documentation and Metadata

```cpp
// Complete parameter metadata example
const AP_Param::Info CompleteExample::var_info[] = {
    // @Param: EXAMPLE_GAIN
    // @DisplayName: Example Gain Parameter
    // @Description: This parameter controls the gain applied to the input signal. Higher values increase sensitivity but may cause oscillation. Lower values provide more stable operation but reduced responsiveness.
    // @Range: 0.1 10.0
    // @Increment: 0.1
    // @Units: 
    // @User: Standard
    // @RebootRequired: False
    // @Values: 1.0:Conservative,2.5:Moderate,5.0:Aggressive
    // @Bitmask: 0:Enable X,1:Enable Y,2:Enable Z
    // @Calibration: 1
    // @Volatile: True
    AP_GROUPINFO("EXAMPLE_GAIN", 0, CompleteExample, example_gain, 2.5f),
    
    AP_GROUPEND
};

/*
Parameter metadata tags:
- @Param: Parameter name (exactly as it appears to users)
- @DisplayName: Human-readable name for GCS display
- @Description: Detailed description of parameter function and usage
- @Range: Minimum and maximum allowed values
- @Increment: Suggested increment for GCS controls
- @Units: Physical units (m, m/s, deg, rad, Hz, etc.)
- @User: User level (Standard, Advanced, Developer)
- @RebootRequired: True/False if reboot needed for changes
- @Values: Enumerated values with descriptions
- @Bitmask: Bit field descriptions for integer parameters
- @Calibration: Set to 1 if parameter requires calibration
- @Volatile: True if parameter changes frequently
- @Path: Path to grouped parameter definition
- @ReadOnly: True if parameter should not be modified by users
*/
```

This comprehensive guide covers the essential patterns for using the AP_Param system effectively in ArduPilot applications. The examples demonstrate both basic usage and advanced techniques for creating maintainable, well-documented parameter systems.
