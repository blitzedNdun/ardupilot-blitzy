# ArduPilot Parameter Schema Documentation

## Table of Contents

1. [Overview](#overview)
2. [Parameter Types](#parameter-types)  
3. [@Param Tag Syntax](#param-tag-syntax)
4. [Parameter Flags](#parameter-flags)
5. [Parameter Groups](#parameter-groups)
6. [Naming Conventions](#naming-conventions)
7. [Range Validation and Units](#range-validation-and-units)
8. [Frame-Type Filtering](#frame-type-filtering)
9. [Schema Validation](#schema-validation)
10. [Storage and Persistence](#storage-and-persistence)
11. [Examples](#examples)

## Overview

ArduPilot's parameter system provides persistent storage and management of configuration values across the entire autopilot software stack. The system supports hierarchical parameter organization, type safety, automatic validation, and seamless integration with ground control stations via MAVLink protocol.

The parameter schema defines the structure, types, metadata, and validation rules for all configurable values in ArduPilot. Parameters are organized into groups corresponding to subsystems and features, with strict naming conventions and type safety enforced at compile time.

**Key Design Principles:**
- **Type Safety**: Strongly typed parameters prevent runtime errors and invalid assignments
- **Hierarchical Organization**: Parameters grouped by subsystem for logical organization
- **Persistent Storage**: Automatic EEPROM/Flash storage with backup and recovery mechanisms
- **Real-time Updates**: Dynamic parameter changes without requiring reboots
- **MAVLink Integration**: Seamless ground control station synchronization
- **Validation Framework**: Range checking, units, and consistency validation

## Parameter Types

ArduPilot supports six fundamental parameter types defined in the `ap_var_type` enumeration:

### Scalar Types

#### AP_PARAM_INT8
- **C++ Type**: `int8_t` (-128 to 127)
- **Storage Size**: 1 byte
- **Template Class**: `AP_ParamT<int8_t, AP_PARAM_INT8>`
- **Typedef**: `AP_Int8`
- **Use Cases**: Boolean flags, small enumeration values, limited range counters

```cpp
/**
 * @brief Enable/disable automatic takeoff mode
 * 
 * @details Controls whether the vehicle will automatically initiate takeoff
 *          sequence when armed in AUTO mode with a takeoff waypoint
 * 
 * @param[in] value 0=disabled, 1=enabled
 * 
 * @range 0 1
 * @increment 1
 * @user Standard
 * @group Auto
 */
AP_Int8 auto_takeoff_enable;
```

#### AP_PARAM_INT16  
- **C++ Type**: `int16_t` (-32,768 to 32,767)
- **Storage Size**: 2 bytes
- **Template Class**: `AP_ParamT<int16_t, AP_PARAM_INT16>`
- **Typedef**: `AP_Int16`
- **Use Cases**: Medium range values, angles in centidegrees, PWM values

```cpp
/**
 * @brief Maximum roll angle in centidegrees
 * 
 * @details Limits maximum commanded roll angle to prevent aggressive
 *          maneuvers that could lead to loss of control
 * 
 * @param[in] value Maximum roll angle in centidegrees (0.01 degrees)
 * 
 * @range 0 4500
 * @units cdeg
 * @increment 10
 * @user Standard
 * @group Attitude
 */
AP_Int16 max_roll_angle;
```

#### AP_PARAM_INT32
- **C++ Type**: `int32_t` (-2,147,483,648 to 2,147,483,647)
- **Storage Size**: 4 bytes  
- **Template Class**: `AP_ParamT<int32_t, AP_PARAM_INT32>`
- **Typedef**: `AP_Int32`
- **Use Cases**: Large counters, timestamps, GPS coordinates, bitmasks

```cpp
/**
 * @brief Flight mode selection bitmask
 * 
 * @details Bitmask defining which flight modes are available for selection
 *          via RC transmitter mode switch or ground control commands
 * 
 * @param[in] value Bitmask where each bit represents an available flight mode
 * 
 * @bitmask 0:Stabilize,1:Acro,2:AltHold,3:Auto,4:Guided,5:Loiter,6:RTL,7:Circle,8:Land,9:Drift,10:Sport,11:Flip,12:AutoTune,13:PosHold,14:Brake,15:Throw,16:Avoid_ADSB,17:Guided_NoGPS,18:Smart_RTL,19:FlowHold,20:Follow,21:ZigZag,22:SystemID,23:Heli_Autorotate,24:Auto_RTL
 * @user Standard
 * @group FlightMode
 */
AP_Int32 flight_mode_mask;
```

#### AP_PARAM_FLOAT
- **C++ Type**: `float` (IEEE 754 single precision)
- **Storage Size**: 4 bytes
- **Template Class**: `AP_ParamT<float, AP_PARAM_FLOAT>` 
- **Typedef**: `AP_Float`
- **Use Cases**: Physical measurements, ratios, gains, floating-point calculations

```cpp
/**
 * @brief Throttle hover value as percentage
 * 
 * @details Estimated throttle percentage required to maintain hover in no-wind
 *          conditions. Used as baseline for altitude control algorithms.
 * 
 * @param[in] value Throttle percentage (0-100%)
 * 
 * @range 0 100
 * @units %
 * @increment 0.1
 * @user Standard
 * @group Throttle
 */
AP_Float throttle_hover;
```

### Vector Types

#### AP_PARAM_VECTOR3F
- **C++ Type**: `Vector3f` (three float components: x, y, z)  
- **Storage Size**: 12 bytes (3 × 4 bytes)
- **Template Class**: `AP_ParamV<Vector3f, AP_PARAM_VECTOR3F>`
- **Use Cases**: 3D vectors (position, velocity, acceleration), IMU offsets, magnetic declination

```cpp
/**
 * @brief IMU accelerometer offset correction vector
 * 
 * @details Calibrated offset values to compensate for accelerometer bias
 *          in body frame coordinates (forward, right, down)
 * 
 * @param[in] x Forward axis offset in m/s²
 * @param[in] y Right axis offset in m/s²  
 * @param[in] z Down axis offset in m/s²
 * 
 * @range -10 10
 * @units m/s/s
 * @increment 0.01
 * @user Advanced
 * @group IMU
 */
AP_Vector3f accel_offset;
```

**Vector3f Parameter Naming:**
Vector parameters automatically generate three sub-parameters with suffixes:
- `PARAM_NAME_X` - X component (forward/north)
- `PARAM_NAME_Y` - Y component (right/east)  
- `PARAM_NAME_Z` - Z component (down/up)

### Group Types

#### AP_PARAM_GROUP
- **Purpose**: Hierarchical parameter organization
- **Storage**: Variable size depending on group contents
- **Use Cases**: Subsystem parameter collections, nested configurations

```cpp
/**
 * @brief Motor control parameter group
 * 
 * @details Contains all parameters related to motor control including
 *          spin rates, PWM ranges, and safety configurations
 * 
 * @group Motors
 */
class AP_Motors_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief Minimum motor spin rate when armed
     * @range 0.0 0.3
     * @units normalized
     */
    AP_Float spin_min;
    
    /**
     * @brief Maximum motor spin rate  
     * @range 0.7 1.0
     * @units normalized
     */
    AP_Float spin_max;
};
```

## @Param Tag Syntax

ArduPilot uses Doxygen-style `@Param` tags embedded in C++ comments to define parameter metadata. These tags are processed by build tools to generate documentation and validation code.

### Basic @Param Tag Format

```cpp
/**
 * @brief Short parameter description (required)
 * 
 * @details Detailed explanation of parameter purpose, behavior, and effects.
 *          Multiple lines allowed for comprehensive documentation.
 * 
 * @param[in] name Parameter name and description
 * 
 * @tag_name value_or_description
 * @tag_name value_or_description  
 */
AP_ParameterType parameter_name;
```

### Standard @Param Tags

#### @brief (Required)
Concise one-line description displayed in ground control stations.

```cpp
/**
 * @brief Maximum climb rate in auto modes
 */
```

#### @details (Optional)
Extended description explaining parameter purpose, algorithm details, safety considerations, and usage guidelines.

```cpp
/**
 * @details Controls the maximum vertical climb rate when executing autonomous
 *          missions. Higher values enable faster climbs but may stress the
 *          propulsion system and reduce battery efficiency. Consider aircraft
 *          performance limits and mission requirements when setting this value.
 */
```

#### @range (Recommended)
Defines valid parameter value range with minimum and maximum bounds.

```cpp
/**
 * @range 0.5 10.0        // Min: 0.5, Max: 10.0
 * @range 0 1             // Boolean: 0=disabled, 1=enabled  
 * @range -180 180        // Angle range in degrees
 */
```

#### @units (Recommended)
Physical units for the parameter value using standard abbreviations.

**Common Unit Abbreviations:**
- **Distance**: `m`, `cm`, `mm`, `km`, `ft`, `in`
- **Angle**: `deg` (degrees), `rad` (radians), `cdeg` (centidegrees)
- **Speed**: `m/s`, `cm/s`, `km/h`, `mph`, `kts` (knots)
- **Acceleration**: `m/s/s`, `g` (gravity units)
- **Time**: `s`, `ms`, `us`, `Hz`
- **Electrical**: `V` (volts), `A` (amperes), `mAh`, `W` (watts)
- **Dimensionless**: `%`, `rad/s`, `normalized`

```cpp
/**
 * @units m/s             // Velocity in meters per second
 * @units deg             // Angle in degrees
 * @units %               // Percentage (0-100)
 * @units PWM             // PWM pulse width
 */
```

#### @increment (Optional)
Suggested increment value for ground control station adjustment interfaces.

```cpp
/**
 * @increment 0.1         // Adjust in 0.1 unit steps
 * @increment 1           // Integer increments only
 * @increment 0.01        // Fine adjustment resolution
 */
```

#### @user (Recommended)
Parameter visibility and complexity level for user interface organization.

**User Access Levels:**
- **Standard**: Basic parameters that typical users need to configure
- **Advanced**: Parameters requiring deeper understanding of vehicle systems  
- **Developer**: Internal parameters for debugging and development

```cpp
/**
 * @user Standard         // Show in basic parameter lists
 * @user Advanced         // Show in advanced configuration
 * @user Developer        // Hidden from normal users
 */
```

#### @group (Optional)
Logical grouping for parameter organization in ground control stations.

```cpp
/**
 * @group Navigation      // Group with navigation-related parameters
 * @group Safety          // Safety and failsafe parameters
 * @group Tuning          // Performance tuning parameters  
 */
```

#### @values (Enumeration)
Defines discrete parameter values with descriptions for enumerated types.

```cpp
/**
 * @values 0:Disabled,1:Enabled,2:Auto
 * @values 0:None,1:Stabilize,2:AltHold,3:Auto,4:Guided,5:Loiter,6:RTL
 */
```

#### @bitmask (Bitmask)
Defines bitmask parameter values where each bit represents a boolean option.

```cpp
/**
 * @bitmask 0:GPS,1:Compass,2:Barometer,3:OpticalFlow,4:IMU,5:Airspeed
 */
```

#### @readonly (Optional)
Marks parameters as read-only, preventing modification via MAVLink or user interfaces.

```cpp
/**
 * @readonly              // Parameter cannot be modified by users
 */
```

#### @reboot (Optional)  
Indicates that parameter changes require system reboot to take effect.

```cpp
/**
 * @reboot                // Reboot required for changes to take effect
 */
```

### Advanced @Param Tags

#### @calibration (Optional)
Marks parameters as calibration values that should be set through automated procedures.

```cpp
/**
 * @calibration           // Set via accelerometer calibration procedure
 */
```

#### @volatile (Optional)
Indicates parameters that change frequently and shouldn't be saved automatically.

```cpp
/**
 * @volatile              // High-frequency updates, minimal EEPROM writes
 */
```

### Complete @Param Example

```cpp
/**
 * @brief Loiter navigation speed in centimeters per second
 * 
 * @details Maximum horizontal speed when navigating between waypoints in
 *          Loiter and other position-controlled flight modes. Lower values
 *          provide more precise positioning but slower response. Higher values
 *          enable faster navigation but may overshoot targets in windy conditions.
 *          
 *          This parameter affects battery consumption and flight time. Consider
 *          mission requirements and wind conditions when configuring.
 * 
 * @param[in] speed Maximum navigation speed in cm/s
 * 
 * @range 20 2000
 * @units cm/s
 * @increment 10
 * @user Standard
 * @group Navigation
 */
AP_Int16 loiter_speed;
```

## Parameter Flags

Parameter flags control special behaviors, visibility, and processing rules. Flags are defined as bit constants and can be combined using bitwise OR operations.

### Core Parameter Flags

#### AP_PARAM_FLAG_NESTED_OFFSET (0x01)
**Purpose**: Indicates nested parameter groups that are not derived classes
**Usage**: Internal flag for parameter table processing
**Application**: Used by AP_SUBGROUPINFO macro for embedded parameter groups

```cpp
// Parameter group nested within another class
#define AP_SUBGROUPINFO(element, name, idx, thisclazz, elclazz) \
    { name, AP_VAROFFSET(thisclazz, element), \
      { group_info : elclazz::var_info }, \
      AP_PARAM_FLAG_NESTED_OFFSET, idx, AP_PARAM_GROUP }
```

#### AP_PARAM_FLAG_POINTER (0x02)
**Purpose**: Marks parameters that reference dynamically allocated objects
**Usage**: For parameters in objects created at runtime
**Safety**: Ensures proper pointer validation before parameter access

```cpp
// Pointer-based parameter group
#define AP_SUBGROUPPTR(element, name, idx, thisclazz, elclazz) \
    { name, AP_VAROFFSET(thisclazz, element), \
      { group_info : elclazz::var_info }, \
      AP_PARAM_FLAG_POINTER, idx, AP_PARAM_GROUP }
```

#### AP_PARAM_FLAG_ENABLE (0x04)
**Purpose**: Creates enable/disable hierarchy for parameter subtrees
**Usage**: Parent parameter controls visibility of child parameters
**Behavior**: When parent is 0 (disabled), child parameters are hidden

```cpp
/**
 * @brief Enable advanced navigation features
 * @values 0:Disabled,1:Enabled
 */
AP_Int8 nav_advanced_enable;  // Controls subtree visibility

// Child parameters only visible when nav_advanced_enable == 1
/**
 * @brief Advanced navigation option A (hidden if nav_advanced_enable == 0)
 */  
AP_Float nav_advanced_option_a;
```

#### AP_PARAM_FLAG_NO_SHIFT (0x08)
**Purpose**: Prevents automatic index shifting for parameter conflict resolution
**Usage**: When parameter index conflicts are manually resolved
**Risk**: Use carefully to avoid parameter index collisions

#### AP_PARAM_FLAG_INFO_POINTER (0x10)
**Purpose**: Indicates dynamic var_info table pointer
**Usage**: For runtime-generated parameter tables (e.g., scripting)
**Implementation**: Combined with AP_PARAM_FLAG_POINTER for dynamic objects

#### AP_PARAM_FLAG_INTERNAL_USE_ONLY (0x20)
**Purpose**: Marks parameters for internal code use only
**Visibility**: Visible to MAVLink but should not be modified by users
**Safety**: Prevents accidental modification of critical system parameters

```cpp
/**
 * @brief Internal EKF health status (do not modify)
 * @readonly
 * @user Developer
 */
AP_Int8 ekf_internal_health;  // AP_PARAM_FLAG_INTERNAL_USE_ONLY
```

#### AP_PARAM_FLAG_HIDDEN (0x40)
**Purpose**: Completely hides parameters from MAVLink and user interfaces
**Usage**: For deprecated parameters or internal debugging values
**Security**: Prevents exposure of sensitive system information

#### AP_PARAM_FLAG_DEFAULT_POINTER (0x80)
**Purpose**: Indicates default value is stored as offset pointer
**Usage**: For complex default value calculations  
**Implementation**: Default value computed at runtime using offset reference

### Frame-Type Filtering Flags

Frame-type flags control parameter visibility based on vehicle configuration. These flags are stored in the upper byte of the flags field (shifted by AP_PARAM_FRAME_TYPE_SHIFT = 8).

#### Supported Frame Types

```cpp
#define AP_PARAM_FRAME_COPTER       (1<<0)  // Multirotor vehicles
#define AP_PARAM_FRAME_ROVER        (1<<1)  // Ground vehicles  
#define AP_PARAM_FRAME_PLANE        (1<<2)  // Fixed-wing aircraft
#define AP_PARAM_FRAME_SUB          (1<<3)  // Underwater vehicles
#define AP_PARAM_FRAME_TRICOPTER    (1<<4)  // Tricopter configuration
#define AP_PARAM_FRAME_HELI         (1<<5)  // Helicopter configuration
#define AP_PARAM_FRAME_BLIMP        (1<<6)  // Lighter-than-air vehicles
```

#### Frame-Type Macros

```cpp
// Parameter visible only on multirotor vehicles
#define AP_GROUPINFO_FRAME(name, idx, clazz, element, def, frame_flags) \
    AP_GROUPINFO_FLAGS(name, idx, clazz, element, def, \
                       (frame_flags)<<AP_PARAM_FRAME_TYPE_SHIFT)

// Example: Parameter only for copter and plane
AP_GROUPINFO_FRAME("WPNAV_SPEED", 1, Copter, wp_nav_speed, 500, 
                   AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_PLANE);
```

#### Flag Combination Example

```cpp
// Advanced parameter for copters only, hidden from basic users
AP_GROUPINFO_FLAGS_FRAME("ADVANCED_PARAM", 5, Vehicle, advanced_param, 0.0,
                         AP_PARAM_FLAG_INTERNAL_USE_ONLY,  // Internal use
                         AP_PARAM_FRAME_COPTER);           // Copter only
```

### Flag Usage in Parameter Declarations

```cpp
class Motors_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    // Standard parameter - no special flags
    AP_Float spin_min;
    
    // Hidden parameter for internal diagnostics
    AP_Int16 internal_state;  // Will use AP_PARAM_FLAG_HIDDEN
    
    // Enable parameter controlling subtree visibility  
    AP_Int8 advanced_enable;  // Will use AP_PARAM_FLAG_ENABLE
    
    // Parameters only visible when advanced_enable == 1
    AP_Float advanced_gain_p;
    AP_Float advanced_gain_i;
};

// Parameter table with flags
const AP_Param::GroupInfo Motors_Params::var_info[] = {
    AP_GROUPINFO("SPIN_MIN", 1, Motors_Params, spin_min, 0.15),
    
    AP_GROUPINFO_FLAGS("INTERNAL_STATE", 2, Motors_Params, internal_state, 0,
                       AP_PARAM_FLAG_HIDDEN),
                       
    AP_GROUPINFO_FLAGS("ADV_ENABLE", 3, Motors_Params, advanced_enable, 0,
                       AP_PARAM_FLAG_ENABLE),
                       
    AP_GROUPINFO("ADV_GAIN_P", 4, Motors_Params, advanced_gain_p, 1.0),
    AP_GROUPINFO("ADV_GAIN_I", 5, Motors_Params, advanced_gain_i, 0.5),
    
    AP_GROUPEND
};
```

## Parameter Groups

Parameter groups provide hierarchical organization of related parameters into logical subsystems. Groups enable code modularity, namespace management, and intuitive parameter organization for users.

### Group Definition Structure

Parameter groups are defined using C++ classes with static `var_info` tables that describe the group's parameter layout:

```cpp
class SubsystemParams {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    // Parameter declarations
    AP_Float param1;
    AP_Int16 param2;
    AP_Vector3f param3;
    
    // Optional methods for parameter validation and processing
    void update_parameters();
    bool validate_configuration();
};
```

### Group Information Table

The `var_info` table defines metadata for each parameter in the group:

```cpp
const AP_Param::GroupInfo SubsystemParams::var_info[] = {
    // AP_GROUPINFO(name, index, class, element, default)
    AP_GROUPINFO("PARAM1", 1, SubsystemParams, param1, 1.5),
    AP_GROUPINFO("PARAM2", 2, SubsystemParams, param2, 100),
    AP_GROUPINFO("PARAM3", 3, SubsystemParams, param3, Vector3f(0,0,0)),
    
    // Group terminator (required)
    AP_GROUPEND
};
```

### Group Declaration Macros

#### AP_GROUPINFO - Basic Parameter Entry
```cpp
AP_GROUPINFO(name, idx, clazz, element, def)
```
- **name**: Parameter name string (e.g., "SPEED_MAX")
- **idx**: Unique index within group (1-63)
- **clazz**: Class name containing the parameter
- **element**: Parameter member variable name
- **def**: Default value

#### AP_GROUPINFO_FLAGS - Parameter with Flags
```cpp
AP_GROUPINFO_FLAGS(name, idx, clazz, element, def, flags)
```
Adds behavior flags like AP_PARAM_FLAG_HIDDEN or AP_PARAM_FLAG_ENABLE.

#### AP_GROUPINFO_FRAME - Frame-Specific Parameters
```cpp
AP_GROUPINFO_FRAME(name, idx, clazz, element, def, frame_flags)
```
Makes parameters visible only on specific vehicle types (copter, plane, rover, etc.).

#### AP_NESTEDGROUPINFO - Nested Group Reference
```cpp
AP_NESTEDGROUPINFO(clazz, idx)
```
Embeds another parameter group as a nested structure.

#### AP_SUBGROUPINFO - Subgroup Integration
```cpp
AP_SUBGROUPINFO(element, name, idx, thisclazz, elclazz)
```
Integrates parameters from another class as a named subgroup.

### Group Integration Patterns

#### Top-Level Vehicle Integration

```cpp
// In vehicle-specific Parameters.h
class Parameters {
public:
    // Top-level parameter groups
    NavParams navigation;
    MotorParams motors;  
    SafetyParams safety;
    
    static const struct AP_Param::Info var_info[];
};

// In vehicle-specific Parameters.cpp  
const AP_Param::Info Parameters::var_info[] = {
    GGROUP(navigation, "NAV_", NavParams),
    GGROUP(motors, "MOT_", MotorParams),
    GGROUP(safety, "SAFE_", SafetyParams),
    
    AP_VAREND
};
```

#### Nested Group Example

```cpp
class AttitudeParams {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    // Nested PID controller groups
    PIDParams roll_pid;
    PIDParams pitch_pid; 
    PIDParams yaw_pid;
    
    // Direct attitude parameters
    AP_Float max_angle;
    AP_Int16 slew_rate;
};

const AP_Param::GroupInfo AttitudeParams::var_info[] = {
    // Nested PID parameter groups
    AP_SUBGROUPINFO(roll_pid, "ROLL_", 1, AttitudeParams, PIDParams),
    AP_SUBGROUPINFO(pitch_pid, "PITCH_", 2, AttitudeParams, PIDParams), 
    AP_SUBGROUPINFO(yaw_pid, "YAW_", 3, AttitudeParams, PIDParams),
    
    // Direct parameters
    AP_GROUPINFO("MAX_ANGLE", 4, AttitudeParams, max_angle, 45.0),
    AP_GROUPINFO("SLEW_RATE", 5, AttitudeParams, slew_rate, 150),
    
    AP_GROUPEND
};
```

#### Dynamic Group Example (Scripting)

```cpp
#if AP_PARAM_DYNAMIC_ENABLED
class ScriptParams {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    // Dynamic parameters added at runtime
    AP_Float script_param_1;
    AP_Float script_param_2;
    AP_Int8 script_enable;
};

// Register dynamic parameter table
bool add_script_parameters() {
    return AP_Param::add_table(SCRIPT_PARAM_KEY, "SCR_", 3) &&
           AP_Param::add_param(SCRIPT_PARAM_KEY, 1, "PARAM1", 0.0) &&
           AP_Param::add_param(SCRIPT_PARAM_KEY, 2, "PARAM2", 1.0) &&  
           AP_Param::add_param(SCRIPT_PARAM_KEY, 3, "ENABLE", 0);
}
#endif
```

### Group Naming Conventions

#### Prefix Standards
Parameter groups use consistent prefixes to create logical namespaces:

- **NAV_**: Navigation and waypoint parameters
- **MOT_**: Motor and propulsion parameters  
- **SAFE_**: Safety and failsafe parameters
- **TUNE_**: Performance tuning parameters
- **SIM_**: Simulation-specific parameters
- **LOG_**: Data logging configuration
- **RC_**: Radio control input parameters
- **SERIAL_**: Serial port configuration
- **CAN_**: CAN bus and DroneCAN parameters

#### Hierarchical Naming
Nested groups create hierarchical parameter names automatically:

```cpp
// Group: AttitudeParams with prefix "ATT_"  
// Subgroup: PIDParams with prefix "ROLL_"
// Parameter: "P" with default 0.5
// Result: "ATT_ROLL_P" = 0.5

GGROUP(attitude, "ATT_", AttitudeParams)
  └─ AP_SUBGROUPINFO(roll_pid, "ROLL_", 1, AttitudeParams, PIDParams)
      └─ AP_GROUPINFO("P", 1, PIDParams, p_gain, 0.5)
```

### Group Validation and Consistency

#### Parameter Cross-Validation

```cpp
class FlightParams {
public:
    AP_Float max_speed;
    AP_Float cruise_speed;
    AP_Float min_speed;
    
    // Validation method called after parameter updates
    bool validate_speeds() {
        // Ensure logical speed relationships
        if (cruise_speed > max_speed) {
            cruise_speed.set(max_speed * 0.8f);
        }
        if (min_speed > cruise_speed) {
            min_speed.set(cruise_speed * 0.5f);
        }
        return min_speed <= cruise_speed && cruise_speed <= max_speed;
    }
};
```

#### Group Enable/Disable Logic

```cpp
class AdvancedNavParams {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    AP_Int8 advanced_enable;    // Master enable flag
    AP_Float precision_param;   // Only used when enabled
    AP_Int16 complex_option;    // Only used when enabled
};

const AP_Param::GroupInfo AdvancedNavParams::var_info[] = {
    // Enable flag controls visibility of dependent parameters
    AP_GROUPINFO_FLAGS("ENABLE", 1, AdvancedNavParams, advanced_enable, 0,
                       AP_PARAM_FLAG_ENABLE),
                       
    // These parameters hidden when advanced_enable == 0                   
    AP_GROUPINFO("PRECISION", 2, AdvancedNavParams, precision_param, 0.1),
    AP_GROUPINFO("COMPLEX_OPT", 3, AdvancedNavParams, complex_option, 5),
    
    AP_GROUPEND
};
```

## Naming Conventions

ArduPilot enforces strict parameter naming conventions to ensure consistency, prevent conflicts, and maintain compatibility across firmware versions.

### Parameter Name Rules

#### Length Constraints
```cpp
#define AP_MAX_NAME_SIZE 16  // Maximum parameter name length including null terminator
```
- **Maximum Length**: 15 characters plus null terminator
- **Recommendation**: Use 12 characters or fewer for readability
- **Truncation**: Names exceeding limits are automatically truncated

#### Character Set Restrictions
- **Allowed Characters**: A-Z, 0-9, underscore (_)
- **Case Sensitivity**: All parameter names are uppercase
- **No Special Characters**: Spaces, hyphens, or other punctuation not allowed
- **Leading Character**: Must start with a letter (A-Z)

```cpp
// Valid parameter names
"SPEED_MAX"      ✓ 9 characters, valid format
"TUNE_P"         ✓ 6 characters, clear meaning  
"RC1_MAX"        ✓ 7 characters, indexed naming
"GPS_TYPE"       ✓ 8 characters, subsystem prefix

// Invalid parameter names  
"speed-max"      ✗ Contains hyphen
"1ST_PARAM"      ✗ Starts with number
"very_long_param_name" ✗ Exceeds 15 character limit
"param with spaces"    ✗ Contains spaces
```

#### Prefix Requirements
All parameters must use established subsystem prefixes for namespace organization:

```cpp
// Subsystem prefixes (official)
"AHRS_"          // Attitude and Heading Reference System
"ARMING_"        // Arming checks and safety
"BATT_"          // Battery monitoring  
"COMPASS_"       // Magnetometer/compass
"EKF_"           // Extended Kalman Filter
"FENCE_"         // Geofencing system
"GPS_"           // Global Positioning System
"IMU_"           // Inertial Measurement Unit
"LOG_"           // Data logging system
"MOT_"           // Motor control
"NAV_"           // Navigation algorithms
"RC_"            // Radio control inputs  
"SERIAL_"        // Serial port configuration
"SERVO_"         // Servo outputs
"TUNE_"          // Performance tuning
```

### Hierarchical Naming Structure

#### Group Hierarchy
Parameter names reflect the organizational hierarchy from vehicle level down to individual parameters:

```cpp
Vehicle Level:     No prefix (top-level parameters)
│
├─ Subsystem:      "NAV_" prefix (navigation subsystem)
│  │
│  ├─ Component:   "NAV_WP_" prefix (waypoint navigation)  
│  │  │
│  │  └─ Param:    "NAV_WP_SPEED" (waypoint navigation speed)
│  │
│  └─ Component:   "NAV_LOIT_" prefix (loiter navigation)
│     │
│     └─ Param:    "NAV_LOIT_RADIUS" (loiter radius)
│
└─ Subsystem:      "MOT_" prefix (motor subsystem)
   │
   ├─ Component:   "MOT_PWM_" prefix (PWM settings)
   │  │
   │  └─ Param:    "MOT_PWM_MIN" (minimum PWM value)
   │
   └─ Component:   "MOT_SPIN_" prefix (spin settings)
      │
      └─ Param:    "MOT_SPIN_MAX" (maximum spin rate)
```

#### Vector Parameter Expansion
Vector3f parameters automatically generate three component parameters:

```cpp
// Declaration in code
AP_Vector3f accel_offset;

// Generated parameter names
"ACCEL_OFS_X"    // X-axis component (forward)
"ACCEL_OFS_Y"    // Y-axis component (right)  
"ACCEL_OFS_Z"    // Z-axis component (down)
```

#### Array Parameter Indexing
Array parameters use numeric suffixes for individual elements:

```cpp
// Declaration for RC channels (array of 16)
AP_Int16 rc_min[RC_MAX_CHANNELS];

// Generated parameter names
"RC1_MIN"        // First RC channel minimum
"RC2_MIN"        // Second RC channel minimum
"RC3_MIN"        // Third RC channel minimum
...
"RC16_MIN"       // Sixteenth RC channel minimum
```

### Semantic Naming Guidelines

#### Action-Oriented Names
Parameters should clearly indicate their function and effect:

```cpp
// Good: Clear action and scope
"LAND_SPEED"     // Landing descent speed
"TAKEOFF_ALT"    // Takeoff target altitude  
"RTL_ALT"        // Return-to-launch altitude
"WPNAV_SPEED"    // Waypoint navigation speed

// Poor: Ambiguous or unclear
"PARAM1"         // Meaningless generic name
"VALUE"          // No indication of purpose
"CONFIG"         // Too vague
```

#### Unit Indication
Include unit abbreviations in parameter names when helpful for clarity:

```cpp
// Distance parameters
"FENCE_RADIUS"   // Radius (units in @units tag)
"WP_DIST_MAX"    // Maximum waypoint distance
"ALT_HOLD_RTL"   // RTL hold altitude

// Rate parameters  
"TUNE_RATE_P"    // Rate controller P gain
"CLIMB_RATE"     // Maximum climb rate
"TURN_RATE"      // Maximum turn rate

// Time parameters
"TIMEOUT_LAND"   // Landing timeout
"DELAY_ARM"      // Arming delay
"HOLD_TIME"      // Position hold time
```

#### State and Mode Names
Use consistent terminology for states, modes, and options:

```cpp
// Enable/Disable parameters
"GPS_AUTO_SWITCH"    // Use "AUTO" for automatic modes
"ARMING_CHECK"       // Use "CHECK" for validation features
"FENCE_ENABLE"       // Use "ENABLE" for on/off features

// Mode selection parameters  
"FLTMODE_CH"         // Flight mode channel
"FAILSAFE_ACTION"    // Failsafe response action
"LAND_TYPE"          // Landing mode type
```

### Naming Conflict Resolution

#### Index Shifting
When parameter index conflicts occur, the system automatically shifts indices to maintain uniqueness:

```cpp
// Original parameter at index 0
"PARAM_ORIGINAL"  // Index: 0

// New parameter added at index 0
"PARAM_NEW"       // Index: 0 (takes precedence)
"PARAM_ORIGINAL"  // Index: 63 (automatically shifted)
```

#### Flag Override
Use `AP_PARAM_FLAG_NO_SHIFT` to prevent automatic index shifting when manual conflict resolution is preferred:

```cpp
AP_GROUPINFO_FLAGS("PARAM_FIXED", 0, Class, param, 0.0,
                   AP_PARAM_FLAG_NO_SHIFT)  // Prevent auto-shift
```

### Migration and Compatibility

#### Parameter Renaming
When parameters are renamed, use conversion tables to maintain backward compatibility:

```cpp
const AP_Param::ConversionInfo conversion_table[] = {
    // old_key, old_group_element, type, new_name
    { Parameters::k_param_old_name, 0, AP_PARAM_FLOAT, "NEW_NAME" },
    { Parameters::k_param_old_array, 5, AP_PARAM_INT16, "NEW_ARRAY_5" },
};

// Apply conversions during parameter loading
AP_Param::convert_old_parameters(conversion_table, ARRAY_SIZE(conversion_table));
```

#### Deprecated Parameter Handling
Mark deprecated parameters with special flags and documentation:

```cpp
/**
 * @brief Legacy parameter - use NEW_PARAM instead  
 * @deprecated Replace with NEW_PARAM for improved functionality
 * @user Developer
 */
AP_GROUPINFO_FLAGS("OLD_PARAM", 99, Class, old_param, 0.0,
                   AP_PARAM_FLAG_HIDDEN)  // Hide from normal view
```

### Validation Tools

#### Build-Time Validation
The build system validates parameter names during compilation:

```cpp
// Automatic validation in AP_Param::check_var_info()
static void check_var_info(void) {
    // Verify name length constraints
    // Check for duplicate indices  
    // Validate character set compliance
    // Ensure prefix consistency
}
```

#### Runtime Validation  
Parameter operations include runtime name validation:

```cpp
bool validate_parameter_name(const char* name) {
    if (strlen(name) >= AP_MAX_NAME_SIZE) return false;
    if (!isalpha(name[0])) return false;
    
    for (const char* p = name; *p; p++) {
        if (!isalnum(*p) && *p != '_') return false;
    }
    return true;
}
```

## Range Validation and Units

ArduPilot's parameter system provides comprehensive range validation and unit specification to ensure safe parameter values and clear documentation of physical quantities.

### Range Validation Framework

#### @range Tag Syntax
The `@range` tag specifies minimum and maximum allowable values for parameters:

```cpp
/**
 * @range min_value max_value
 */
```

#### Basic Range Examples

```cpp
/**
 * @brief Throttle hover percentage
 * @range 0 100
 * @units %
 */
AP_Float throttle_hover;

/**
 * @brief Maximum bank angle  
 * @range 0 80
 * @units deg
 */
AP_Int8 max_bank_angle;

/**
 * @brief GPS update rate
 * @range 1 20  
 * @units Hz
 */
AP_Int8 gps_rate;
```

#### Range Validation Types

##### Bounded Ranges
Most parameters use bounded ranges with explicit minimum and maximum values:

```cpp
/**
 * @brief PID proportional gain
 * @range 0.0 10.0    // Positive values only, max gain of 10.0
 * @units none
 */
AP_Float pid_p_gain;

/**
 * @brief Servo PWM output  
 * @range 800 2200    // Standard PWM range in microseconds
 * @units PWM
 */
AP_Int16 servo_pwm;
```

##### Signed Ranges
Parameters that accept negative values use symmetric or asymmetric ranges:

```cpp
/**
 * @brief Elevator trim adjustment
 * @range -100 100    // Symmetric trim range
 * @units %
 */
AP_Int8 elevator_trim;

/**
 * @brief Altitude offset from barometer
 * @range -1000 1000  // Altitude correction range  
 * @units m
 */
AP_Float altitude_offset;
```

##### Unbounded Ranges
Some parameters have theoretical or practical limits but no enforced bounds:

```cpp
/**
 * @brief Mission waypoint altitude
 * @range 0 10000     // Practical flight ceiling limit
 * @units m
 */
AP_Float waypoint_alt;

/**
 * @brief Log file size limit
 * @range 1 1000      // Megabytes, limited by storage capacity
 * @units MB  
 */
AP_Int16 log_size_mb;
```

#### Range Enforcement Mechanisms

##### Compile-Time Validation
Parameter ranges are validated during firmware compilation:

```cpp
// Compile-time range checking (conceptual)
template<typename T>
bool validate_range(T value, T min_val, T max_val) {
    static_assert(std::is_arithmetic<T>::value, "Numeric type required");
    return (value >= min_val && value <= max_val);
}
```

##### Runtime Validation
Parameter setting functions enforce range limits:

```cpp
void AP_ParamT<float, AP_PARAM_FLOAT>::set_and_save(float value) {
    // Runtime range enforcement
    if (range_defined && (value < min_value || value > max_value)) {
        // Clamp to valid range or reject invalid value
        value = constrain_float(value, min_value, max_value);
    }
    set(value);
    save();
}
```

##### Ground Control Station Validation
MAVLink parameter protocol includes range information for GCS validation:

```cpp
// MAVLink parameter metadata includes range bounds
mavlink_param_ext_set_t param_set;
param_set.param_id = "PARAM_NAME";
param_set.param_value = constrain_value(requested_value, min_val, max_val);
```

### Unit Specification System

#### @units Tag Syntax
The `@units` tag specifies physical units using standardized abbreviations:

```cpp
/**
 * @units unit_abbreviation
 */
```

#### Standard Unit Categories

##### Distance Units
```cpp
/**
 * @units m       // Meters
 * @units cm      // Centimeters  
 * @units mm      // Millimeters
 * @units km      // Kilometers
 * @units ft      // Feet
 * @units in      // Inches
 */
```

**Distance Examples:**
```cpp
/**
 * @brief Loiter radius in meters
 * @range 1 1000
 * @units m
 */
AP_Float loiter_radius;

/**
 * @brief Landing flare height
 * @range 0.5 10.0  
 * @units m
 */
AP_Float land_flare_alt;
```

##### Angular Units
```cpp
/**
 * @units deg     // Degrees (-180 to 180)
 * @units rad     // Radians (-π to π)  
 * @units cdeg    // Centidegrees (0.01 degrees)
 * @units rad/s   // Radians per second
 * @units deg/s   // Degrees per second
 */
```

**Angular Examples:**
```cpp
/**
 * @brief Maximum roll angle in degrees
 * @range 0 60
 * @units deg
 */
AP_Int8 max_roll_deg;

/**
 * @brief Compass declination angle
 * @range -180 180
 * @units deg  
 */
AP_Float compass_declination;

/**
 * @brief Gyroscope bias in centidegrees
 * @range -1800 1800
 * @units cdeg
 */
AP_Int16 gyro_bias_x;
```

##### Velocity Units
```cpp
/**
 * @units m/s     // Meters per second
 * @units cm/s    // Centimeters per second
 * @units km/h    // Kilometers per hour  
 * @units mph     // Miles per hour
 * @units kts     // Knots (nautical miles per hour)
 */
```

**Velocity Examples:**
```cpp
/**
 * @brief Maximum horizontal speed
 * @range 0.5 25.0
 * @units m/s
 */
AP_Float speed_max;

/**
 * @brief Wind speed estimate
 * @range 0 50
 * @units m/s
 */  
AP_Float wind_speed;
```

##### Acceleration Units
```cpp
/**
 * @units m/s/s   // Meters per second squared
 * @units g       // Earth gravity units (9.81 m/s²)
 * @units cm/s/s  // Centimeters per second squared
 */
```

**Acceleration Examples:**
```cpp
/**
 * @brief Maximum acceleration limit
 * @range 0.5 20.0
 * @units m/s/s
 */
AP_Float accel_max;

/**
 * @brief IMU accelerometer scale factor
 * @range 0.95 1.05
 * @units g
 */
AP_Float imu_accel_scale;
```

##### Time Units
```cpp
/**
 * @units s       // Seconds
 * @units ms      // Milliseconds  
 * @units us      // Microseconds
 * @units Hz      // Hertz (cycles per second)
 */
```

**Time Examples:**
```cpp
/**
 * @brief Landing timeout duration  
 * @range 5 300
 * @units s
 */
AP_Int16 land_timeout;

/**
 * @brief Control loop update rate
 * @range 50 1000  
 * @units Hz
 */
AP_Int16 loop_rate;
```

##### Electrical Units
```cpp
/**
 * @units V       // Volts
 * @units A       // Amperes
 * @units mA      // Milliamperes
 * @units mAh     // Milliamp-hours (battery capacity)
 * @units W       // Watts
 * @units mW      // Milliwatts
 */
```

**Electrical Examples:**
```cpp
/**
 * @brief Battery low voltage threshold
 * @range 3.0 4.5
 * @units V
 */
AP_Float battery_low_volt;

/**
 * @brief Maximum current draw limit
 * @range 0 200
 * @units A  
 */
AP_Float current_max;

/**
 * @brief Battery capacity
 * @range 100 50000
 * @units mAh
 */
AP_Int32 battery_capacity;
```

##### Dimensionless Units
```cpp
/**
 * @units %       // Percentage (0-100)
 * @units ratio   // Dimensionless ratio
 * @units none    // No units (pure number)
 * @units PWM     // PWM pulse width (microseconds)
 */
```

**Dimensionless Examples:**
```cpp
/**
 * @brief Throttle percentage at hover
 * @range 0 100
 * @units %
 */
AP_Float throttle_hover_pct;

/**
 * @brief PID integral gain (dimensionless)
 * @range 0 5.0
 * @units none
 */
AP_Float pid_i_gain;

/**
 * @brief Servo PWM neutral position
 * @range 800 2200
 * @units PWM
 */
AP_Int16 servo_neutral;
```

### Advanced Range and Unit Handling

#### Conditional Ranges
Some parameters have ranges that depend on other parameter values or system configuration:

```cpp
/**
 * @brief Landing approach speed (depends on stall speed)
 * @range 1.2*STALL_SPEED 2.0*STALL_SPEED  
 * @units m/s
 */
AP_Float land_speed;

/**
 * @brief Battery failsafe threshold (percentage of full capacity)  
 * @range 5 50
 * @units %
 * @note Range depends on BATT_CAPACITY setting
 */
AP_Float battery_failsafe_pct;
```

#### Unit Conversion Helpers
The parameter system provides automatic unit conversion for common cases:

```cpp
// Internal storage in centidegrees, user interface in degrees
class AngleParam {
    AP_Int16 angle_cdeg;  // Stored as centidegrees
    
    float get_degrees() const { return angle_cdeg * 0.01f; }
    void set_degrees(float deg) { angle_cdeg = deg * 100.0f; }
};
```

#### Range Documentation Examples

```cpp
/**
 * @brief Complete parameter with comprehensive range and unit documentation
 * 
 * @details Maximum climb rate used in autonomous flight modes. Higher values
 *          enable faster climbs but increase power consumption and may exceed
 *          aircraft performance limits. Consider propulsion system capabilities
 *          and mission altitude requirements when setting this parameter.
 *          
 *          Typical values:
 *          - Small multirotor: 2.5-5.0 m/s  
 *          - Large multirotor: 5.0-10.0 m/s
 *          - Fixed wing: 2.0-8.0 m/s
 *          
 * @param[in] rate Maximum climb rate in meters per second
 * 
 * @range 0.5 15.0
 * @units m/s
 * @increment 0.1
 * @user Standard
 * @group Navigation
 * 
 * @warning Values above 10 m/s may cause aggressive climbs unsuitable for
 *          passenger comfort or structural limits
 */
AP_Float climb_rate_max;
```

#### Validation Error Handling

```cpp
/**
 * @brief Parameter validation with detailed error reporting
 */
bool validate_parameter_range(const char* name, float value, float min_val, float max_val) {
    if (value < min_val) {
        gcs().send_text(MAV_SEVERITY_ERROR, 
            "Parameter %s value %.2f below minimum %.2f", 
            name, value, min_val);
        return false;
    }
    
    if (value > max_val) {
        gcs().send_text(MAV_SEVERITY_ERROR,
            "Parameter %s value %.2f above maximum %.2f",
            name, value, max_val);
        return false;
    }
    
    return true;
}
```

## Frame-Type Filtering

ArduPilot supports multiple vehicle types (copter, plane, rover, sub, etc.) sharing a common codebase. Frame-type filtering enables parameters to be visible only on relevant vehicle configurations, reducing clutter and preventing invalid configurations.

### Frame-Type System Overview

#### Supported Frame Types
Frame types are defined as bit flags that can be combined to make parameters visible on multiple vehicle types:

```cpp
// Frame type bit definitions (from AP_Param.h)
#define AP_PARAM_FRAME_COPTER       (1<<0)  // 0x01 - Multirotor vehicles
#define AP_PARAM_FRAME_ROVER        (1<<1)  // 0x02 - Ground vehicles
#define AP_PARAM_FRAME_PLANE        (1<<2)  // 0x04 - Fixed-wing aircraft  
#define AP_PARAM_FRAME_SUB          (1<<3)  // 0x08 - Underwater vehicles
#define AP_PARAM_FRAME_TRICOPTER    (1<<4)  // 0x10 - Tricopter configuration
#define AP_PARAM_FRAME_HELI         (1<<5)  // 0x20 - Helicopter configuration
#define AP_PARAM_FRAME_BLIMP        (1<<6)  // 0x40 - Lighter-than-air vehicles
```

#### Frame Type Activation
Vehicle firmware sets appropriate frame type flags during initialization:

```cpp
// In vehicle-specific startup code
void setup_frame_type() {
    // Copter firmware sets copter frame flags
    AP_Param::set_frame_type_flags(AP_PARAM_FRAME_COPTER);
    
    // Plane firmware sets plane frame flags  
    AP_Param::set_frame_type_flags(AP_PARAM_FRAME_PLANE);
    
    // Rover firmware sets rover frame flags
    AP_Param::set_frame_type_flags(AP_PARAM_FRAME_ROVER);
}
```

### Frame-Specific Parameter Declaration

#### Single Frame Type
Parameters visible on only one vehicle type:

```cpp
/**
 * @brief Copter-only parameter for multirotor stabilization
 * @range 0 1
 * @user Standard  
 * @group Copter
 */
AP_GROUPINFO_FRAME("STABILIZE_YAW", 10, CopterParams, stabilize_yaw, 1,
                   AP_PARAM_FRAME_COPTER);
                   
/**
 * @brief Plane-only parameter for fixed-wing navigation
 * @range 5.0 50.0
 * @units m/s
 * @user Standard
 * @group Plane
 */                   
AP_GROUPINFO_FRAME("CRUISE_SPEED", 15, PlaneParams, cruise_speed, 12.0,
                   AP_PARAM_FRAME_PLANE);

/**
 * @brief Rover-only parameter for ground vehicle steering  
 * @range 0 100
 * @units %
 * @user Standard
 * @group Rover
 */
AP_GROUPINFO_FRAME("STEER_MAX", 20, RoverParams, steer_max, 80,
                   AP_PARAM_FRAME_ROVER);
```

#### Multiple Frame Types
Parameters visible on several related vehicle types:

```cpp
/**
 * @brief GPS parameters common to air and ground vehicles
 * @range 1 10
 * @units Hz
 * @user Advanced
 * @group GPS
 */
AP_GROUPINFO_FRAME("GPS_RATE", 5, GPSParams, update_rate, 5,
                   AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_PLANE | AP_PARAM_FRAME_ROVER);

/**
 * @brief Attitude control parameters for flying vehicles
 * @range 0.1 5.0  
 * @units deg/s
 * @user Standard
 * @group Attitude
 */
AP_GROUPINFO_FRAME("RATE_MAX", 8, AttitudeParams, max_rate, 180.0,
                   AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_PLANE | AP_PARAM_FRAME_HELI);
```

#### Combined Flags and Frame Types
Parameters with both behavioral flags and frame-type restrictions:

```cpp
/**
 * @brief Advanced copter parameter for expert users only
 * @range 0.01 1.0
 * @units normalized
 * @user Developer
 * @group Advanced
 */
AP_GROUPINFO_FLAGS_FRAME("ADVANCED_GAIN", 25, CopterParams, advanced_gain, 0.5,
                         AP_PARAM_FLAG_INTERNAL_USE_ONLY,  // Internal use flag
                         AP_PARAM_FRAME_COPTER);           // Copter only
```

### Frame-Specific Parameter Groups

#### Vehicle-Specific Subsystems
Some entire parameter groups are relevant only to specific vehicle types:

```cpp
// Copter-specific motor control parameters
class CopterMotorParams {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    AP_Float spin_min;      // Minimum motor spin rate
    AP_Float spin_max;      // Maximum motor spin rate  
    AP_Int8 pwm_type;       // PWM output type
    AP_Float slew_rate;     // Motor acceleration limit
};

const AP_Param::GroupInfo CopterMotorParams::var_info[] = {
    // All parameters in this group inherit copter frame restriction
    AP_GROUPINFO_FRAME("SPIN_MIN", 1, CopterMotorParams, spin_min, 0.15,
                       AP_PARAM_FRAME_COPTER),
    AP_GROUPINFO_FRAME("SPIN_MAX", 2, CopterMotorParams, spin_max, 0.95,
                       AP_PARAM_FRAME_COPTER),
    AP_GROUPINFO_FRAME("PWM_TYPE", 3, CopterMotorParams, pwm_type, 0,
                       AP_PARAM_FRAME_COPTER),
    AP_GROUPINFO_FRAME("SLEW_RATE", 4, CopterMotorParams, slew_rate, 1000.0,
                       AP_PARAM_FRAME_COPTER),
    AP_GROUPEND
};
```

```cpp
// Plane-specific aerodynamic parameters  
class PlaneAeroParams {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    AP_Float airspeed_min;    // Minimum safe airspeed
    AP_Float airspeed_max;    // Maximum airspeed  
    AP_Float stall_speed;     // Stall speed
    AP_Int8 flap_enable;      // Flap control enable
};

const AP_Param::GroupInfo PlaneAeroParams::var_info[] = {
    AP_GROUPINFO_FRAME("AIRSPEED_MIN", 1, PlaneAeroParams, airspeed_min, 10.0,
                       AP_PARAM_FRAME_PLANE),
    AP_GROUPINFO_FRAME("AIRSPEED_MAX", 2, PlaneAeroParams, airspeed_max, 25.0,
                       AP_PARAM_FRAME_PLANE),  
    AP_GROUPINFO_FRAME("STALL_SPEED", 3, PlaneAeroParams, stall_speed, 8.0,
                       AP_PARAM_FRAME_PLANE),
    AP_GROUPINFO_FRAME("FLAP_ENABLE", 4, PlaneAeroParams, flap_enable, 0,
                       AP_PARAM_FRAME_PLANE),
    AP_GROUPEND
};
```

### Conditional Parameter Behavior

#### Runtime Frame Type Checking
Parameters can check frame type at runtime to modify behavior:

```cpp
void update_navigation_parameters() {
    // Different navigation logic based on vehicle type
    if (AP_Param::check_frame_type(AP_PARAM_FRAME_COPTER)) {
        // Copter-specific navigation updates
        nav_speed = nav_speed_copter.get();
        use_vertical_navigation = true;
        
    } else if (AP_Param::check_frame_type(AP_PARAM_FRAME_PLANE)) {
        // Plane-specific navigation updates  
        nav_speed = nav_speed_plane.get();
        use_vertical_navigation = false;
        
    } else if (AP_Param::check_frame_type(AP_PARAM_FRAME_ROVER)) {
        // Rover-specific navigation updates
        nav_speed = nav_speed_rover.get(); 
        use_vertical_navigation = false;
    }
}
```

#### Frame-Dependent Validation
Parameter validation can vary based on vehicle type:

```cpp
bool validate_speed_parameter(float speed) {
    if (AP_Param::check_frame_type(AP_PARAM_FRAME_COPTER)) {
        // Copter speed limits (m/s)
        return (speed >= 0.5f && speed <= 20.0f);
        
    } else if (AP_Param::check_frame_type(AP_PARAM_FRAME_PLANE)) {
        // Plane speed limits - must maintain airspeed  
        return (speed >= 8.0f && speed <= 50.0f);
        
    } else if (AP_Param::check_frame_type(AP_PARAM_FRAME_ROVER)) {
        // Rover speed limits
        return (speed >= 0.1f && speed <= 15.0f);
    }
    
    return false;  // Unknown frame type
}
```

### Frame Type Examples by Vehicle

#### Copter-Specific Parameters

```cpp
/**
 * @brief Multirotor landing detection sensitivity
 * @details Sensitivity of landing detection algorithm. Lower values
 *          make landing detection more sensitive but may trigger
 *          false positives in turbulence.
 * @range 0.1 2.0
 * @units none
 * @user Standard
 * @group Landing
 */
AP_GROUPINFO_FRAME("LAND_DETECT", 30, CopterParams, land_detect_sens, 1.0,
                   AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_HELI);

/**
 * @brief Altitude hold deadband in centimeters  
 * @details Dead zone around target altitude where altitude corrections
 *          are not applied. Prevents oscillation in hover.
 * @range 1 100
 * @units cm  
 * @user Standard
 * @group Altitude
 */
AP_GROUPINFO_FRAME("ALT_DEADBAND", 31, CopterParams, alt_deadband, 10,
                   AP_PARAM_FRAME_COPTER);
```

#### Plane-Specific Parameters

```cpp
/**
 * @brief Airspeed sensor enable and configuration
 * @details Enables airspeed sensor for fixed-wing flight control.
 *          Required for energy management and stall prevention.
 * @values 0:Disabled,1:Enabled,2:EnabledWithoutStallPrevention
 * @user Standard  
 * @group Airspeed
 */
AP_GROUPINFO_FRAME("ARSPD_ENABLE", 40, PlaneParams, airspeed_enable, 1,
                   AP_PARAM_FRAME_PLANE);

/**
 * @brief Automatic flap deployment speed
 * @details Airspeed below which flaps are automatically deployed
 *          to improve low-speed handling and landing performance.
 * @range 8.0 25.0
 * @units m/s
 * @user Advanced
 * @group Flaps  
 */
AP_GROUPINFO_FRAME("FLAP_SPEED", 41, PlaneParams, flap_speed, 12.0,
                   AP_PARAM_FRAME_PLANE);
```

#### Rover-Specific Parameters

```cpp
/**
 * @brief Maximum steering angle for ground vehicles
 * @details Limits maximum steering angle to prevent rollover
 *          and maintain vehicle stability at speed.
 * @range 0 45
 * @units deg
 * @user Standard
 * @group Steering
 */
AP_GROUPINFO_FRAME("STEER_ANGLE", 50, RoverParams, max_steer_angle, 35,
                   AP_PARAM_FRAME_ROVER);

/**
 * @brief Wheel encoder pulses per meter
 * @details Number of encoder pulses per meter of travel.
 *          Used for odometry-based navigation when GPS is unavailable.
 * @range 1 10000
 * @units pulse/m
 * @user Advanced
 * @group Encoder
 */
AP_GROUPINFO_FRAME("ENC_PPM", 51, RoverParams, encoder_ppm, 100,
                   AP_PARAM_FRAME_ROVER);
```

### Frame Type Management

#### Dynamic Frame Type Updates
Some vehicles support multiple configurations that can change at runtime:

```cpp
void update_frame_configuration() {
    // Check current vehicle configuration
    bool is_vtol = detect_vtol_configuration();
    
    if (is_vtol) {
        // Enable both plane and copter parameters for VTOL
        AP_Param::set_frame_type_flags(AP_PARAM_FRAME_PLANE | 
                                       AP_PARAM_FRAME_COPTER);
    } else {
        // Standard fixed-wing configuration
        AP_Param::set_frame_type_flags(AP_PARAM_FRAME_PLANE);
    }
    
    // Invalidate parameter count to trigger re-enumeration
    AP_Param::invalidate_count();
}
```

#### Frame Type Debugging
Tools for verifying frame type filtering behavior:

```cpp
#if AP_PARAM_KEY_DUMP
void show_frame_specific_parameters() {
    AP_Param::ParamToken token;
    AP_Param *param;
    enum ap_var_type ptype;
    
    hal.console->printf("Frame type flags: 0x%04X\n", 
                       AP_Param::get_frame_type_flags());
    
    // Enumerate all visible parameters
    for (param = AP_Param::first(&token, &ptype); param; 
         param = AP_Param::next(&token, &ptype)) {
        
        char name[AP_MAX_NAME_SIZE];
        param->copy_name_token(token, name, sizeof(name));
        
        hal.console->printf("Parameter: %s (type: %d)\n", name, ptype);
    }
}
#endif
```

## Schema Validation

ArduPilot implements comprehensive schema validation to ensure parameter system integrity, prevent configuration errors, and maintain compatibility across firmware versions.

### Validation Framework Overview

#### Multi-Level Validation
The parameter system validates schemas at multiple stages:

1. **Compile-Time Validation**: Static analysis during firmware build
2. **Initialization Validation**: Runtime checks during system startup  
3. **Parameter Access Validation**: Dynamic validation during parameter operations
4. **Schema Consistency Validation**: Cross-parameter relationship verification

#### Validation Scope
Schema validation covers:
- Parameter table structure and consistency
- Index uniqueness and collision detection
- Name length and character set compliance  
- Range and type constraint verification
- Cross-parameter dependency validation
- Frame-type filter consistency

### Compile-Time Schema Validation

#### Parameter Table Structure Validation

The build system validates parameter tables using static analysis:

```cpp
/**
 * @brief Compile-time parameter table validation
 * @details Validates GroupInfo table structure, index assignments,
 *          and naming conventions during firmware compilation
 */
static void check_var_info(void) {
    // Validate each parameter table entry
    for (uint16_t i = 0; i < _num_vars; i++) {
        const struct Info &info = var_info(i);
        
        // Check parameter name constraints
        validate_parameter_name(info.name);
        
        // Verify index uniqueness
        check_for_duplicate_keys(info.key);
        
        // Validate parameter type consistency  
        verify_parameter_type(info.type);
        
        // Check group structure for nested parameters
        if (info.type == AP_PARAM_GROUP) {
            check_group_info(get_group_info(info), nullptr, 0, 0);
        }
    }
}
```

#### Index Collision Detection

```cpp
/**
 * @brief Detect parameter index collisions during compilation
 * @param vindex Vehicle parameter index
 * @param key Parameter key to check
 * @return true if collision detected
 */
static bool duplicate_key(uint16_t vindex, uint16_t key) {
    // Scan all existing parameters for key conflicts
    for (uint16_t i = 0; i < vindex; i++) {
        const struct Info &existing = var_info(i);
        if (existing.key == key) {
            // Key collision detected
            AP_HAL::panic("Duplicate parameter key %u at index %u (conflicts with index %u)", 
                         key, vindex, i);
            return true;
        }
    }
    return false;
}
```

#### Group Structure Validation

```cpp
/**
 * @brief Validate parameter group structure and nesting
 * @param group_info Pointer to group information table
 * @param total_size Cumulative size tracking  
 * @param max_bits Maximum bits available for indexing
 * @param prefix_length Current prefix string length
 */
static void check_group_info(const struct GroupInfo *group_info,
                            uint16_t *total_size,
                            uint8_t max_bits, 
                            uint8_t prefix_length) {
    if (group_info == nullptr) return;
    
    for (uint8_t i = 0; group_info[i].type != AP_PARAM_NONE; i++) {
        const struct GroupInfo &ginfo = group_info[i];
        
        // Validate group element index range
        if (ginfo.idx >= (1U << _group_level_shift)) {
            AP_HAL::panic("Group element index %u exceeds maximum %u",
                         ginfo.idx, (1U << _group_level_shift) - 1);
        }
        
        // Check parameter name length including prefix
        uint8_t name_len = strlen(ginfo.name);
        if (prefix_length + name_len >= AP_MAX_NAME_SIZE) {
            AP_HAL::panic("Parameter name too long: prefix=%u + name=%u >= %u",
                         prefix_length, name_len, AP_MAX_NAME_SIZE);
        }
        
        // Recursively validate nested groups
        if (ginfo.type == AP_PARAM_GROUP) {
            const struct GroupInfo *nested = get_group_info(ginfo);
            check_group_info(nested, total_size, max_bits - _group_level_shift,
                           prefix_length + name_len + 1);
        }
        
        // Track total parameter storage requirements
        if (total_size) {
            *total_size += type_size((enum ap_var_type)ginfo.type);
        }
    }
}
```

### Runtime Schema Validation

#### Parameter System Initialization Validation

```cpp
/**
 * @brief Runtime parameter system validation during startup
 * @return true if validation successful
 */
bool AP_Param::setup() {
    // Validate EEPROM header and format
    if (!validate_eeprom_header()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Parameter EEPROM format invalid");
        return false;
    }
    
    // Verify parameter table consistency
    check_var_info();
    
    // Validate stored parameters against current schema
    if (!validate_stored_parameters()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Parameter schema mismatch detected");
        // Attempt parameter migration if possible
        migrate_parameter_schema();
    }
    
    // Verify frame type configuration
    validate_frame_type_settings();
    
    return true;
}
```

#### EEPROM Header Validation

```cpp
/**
 * @brief Validate EEPROM parameter storage header
 * @return true if header is valid and compatible
 */
bool validate_eeprom_header() {
    struct EEPROM_header header;
    
    // Read header from storage
    if (!_storage.read_block(&header, 0, sizeof(header))) {
        return false;
    }
    
    // Check magic number
    if (header.magic[0] != k_EEPROM_magic0 || 
        header.magic[1] != k_EEPROM_magic1) {
        gcs().send_text(MAV_SEVERITY_INFO, "Parameter storage not initialized");
        return false;
    }
    
    // Verify format revision compatibility
    if (header.revision != k_EEPROM_revision) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Parameter format v%u, expected v%u",
                       header.revision, k_EEPROM_revision);
        
        // Check if migration is possible
        return is_revision_compatible(header.revision);
    }
    
    return true;
}
```

#### Stored Parameter Validation

```cpp
/**
 * @brief Validate stored parameters against current schema
 * @return true if all stored parameters are valid
 */
bool validate_stored_parameters() {
    uint16_t offset = sizeof(struct EEPROM_header);
    struct Param_header header;
    bool validation_passed = true;
    uint16_t invalid_count = 0;
    
    // Scan all stored parameters
    while (offset < _storage.size()) {
        if (!_storage.read_block(&header, offset, sizeof(header))) {
            break;
        }
        
        // Check for sentinel (end of parameters)
        if (is_sentinal(header)) {
            break;
        }
        
        // Validate parameter header
        uint16_t key = get_key(header);
        if (!validate_parameter_key(key, header.type, header.group_element)) {
            gcs().send_text(MAV_SEVERITY_WARNING,
                           "Invalid stored parameter: key=%u type=%u",
                           key, header.type);
            invalid_count++;
            validation_passed = false;
        }
        
        // Move to next parameter
        offset += sizeof(header) + type_size((enum ap_var_type)header.type);
    }
    
    if (invalid_count > 0) {
        gcs().send_text(MAV_SEVERITY_WARNING,
                       "Found %u invalid stored parameters", invalid_count);
    }
    
    return validation_passed;
}
```

### Parameter Access Validation

#### Real-Time Parameter Validation

```cpp
/**
 * @brief Validate parameter access during runtime operations
 * @param name Parameter name
 * @param value Proposed parameter value
 * @param ptype Parameter type
 * @return true if parameter access is valid
 */
bool validate_parameter_access(const char *name, float value, enum ap_var_type ptype) {
    // Find parameter definition
    AP_Param *param = find(name, &ptype);
    if (param == nullptr) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Parameter %s not found", name);
        return false;
    }
    
    // Get parameter metadata
    ParamToken token;
    if (!find_by_name(name, &ptype, &token)) {
        return false;
    }
    
    // Validate against schema constraints
    return validate_parameter_constraints(param, value, token);
}
```

#### Constraint Validation

```cpp
/**
 * @brief Validate parameter value against schema constraints
 * @param param Parameter object
 * @param value Proposed value
 * @param token Parameter token for metadata access
 * @return true if value satisfies all constraints
 */
bool validate_parameter_constraints(AP_Param *param, float value, const ParamToken &token) {
    // Get parameter information
    const struct Info *info;
    const struct GroupInfo *ginfo;
    struct GroupNesting group_nesting;
    uint8_t idx;
    uint32_t group_element;
    
    info = find_var_info_token(token, &group_element, &ginfo, group_nesting, &idx);
    if (info == nullptr) {
        return false;
    }
    
    // Check range constraints (if defined)
    if (has_range_constraint(ginfo)) {
        float min_val = get_min_value(ginfo);
        float max_val = get_max_value(ginfo);
        
        if (value < min_val || value > max_val) {
            gcs().send_text(MAV_SEVERITY_ERROR,
                           "Parameter value %.2f out of range [%.2f, %.2f]",
                           value, min_val, max_val);
            return false;
        }
    }
    
    // Check type-specific constraints
    if (!validate_type_constraints(param, value, ginfo->type)) {
        return false;
    }
    
    // Check frame-type visibility
    if (!check_frame_type(ginfo->flags >> AP_PARAM_FRAME_TYPE_SHIFT)) {
        gcs().send_text(MAV_SEVERITY_ERROR,
                       "Parameter not available for current frame type");
        return false;
    }
    
    return true;
}
```

### Cross-Parameter Validation

#### Dependency Validation

```cpp
/**
 * @brief Validate cross-parameter dependencies and relationships
 * @return true if all parameter relationships are consistent
 */
bool validate_parameter_dependencies() {
    bool validation_passed = true;
    
    // Example: Validate speed parameter relationships
    AP_Param *cruise_speed = find("CRUISE_SPEED", nullptr);
    AP_Param *max_speed = find("MAX_SPEED", nullptr);
    AP_Param *min_speed = find("MIN_SPEED", nullptr);
    
    if (cruise_speed && max_speed && min_speed) {
        float cruise = cruise_speed->cast_to_float(AP_PARAM_FLOAT);
        float max_val = max_speed->cast_to_float(AP_PARAM_FLOAT);
        float min_val = min_speed->cast_to_float(AP_PARAM_FLOAT);
        
        if (cruise > max_val || cruise < min_val) {
            gcs().send_text(MAV_SEVERITY_WARNING,
                           "Cruise speed %.1f not between min %.1f and max %.1f",
                           cruise, min_val, max_val);
            validation_passed = false;
        }
    }
    
    // Example: Validate battery failsafe thresholds
    validate_battery_parameters();
    
    // Example: Validate navigation parameter consistency
    validate_navigation_parameters();
    
    return validation_passed;
}
```

#### Configuration Consistency Validation

```cpp
/**
 * @brief Validate overall system configuration consistency
 * @return true if configuration is consistent and safe
 */
bool validate_system_configuration() {
    bool config_valid = true;
    
    // Check critical parameter combinations
    if (!validate_safety_configuration()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Safety configuration invalid");
        config_valid = false;
    }
    
    if (!validate_control_configuration()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Control configuration invalid");
        config_valid = false;
    }
    
    if (!validate_sensor_configuration()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Sensor configuration suboptimal");
        // Don't fail validation for sensor warnings
    }
    
    return config_valid;
}
```

### Schema Migration and Compatibility

#### Parameter Schema Migration

```cpp
/**
 * @brief Migrate parameter schema when format changes are detected
 * @return true if migration successful
 */
bool migrate_parameter_schema() {
    // Determine migration path based on stored revision
    uint8_t stored_revision = get_stored_revision();
    uint8_t current_revision = k_EEPROM_revision;
    
    gcs().send_text(MAV_SEVERITY_INFO,
                   "Migrating parameters from v%u to v%u",
                   stored_revision, current_revision);
    
    // Apply migration steps
    for (uint8_t rev = stored_revision; rev < current_revision; rev++) {
        if (!apply_migration_step(rev, rev + 1)) {
            gcs().send_text(MAV_SEVERITY_ERROR,
                           "Migration failed at step v%u -> v%u", rev, rev + 1);
            return false;
        }
    }
    
    // Update stored revision
    update_stored_revision(current_revision);
    
    gcs().send_text(MAV_SEVERITY_INFO, "Parameter migration completed");
    return true;
}
```

### Validation Tools and Utilities

#### Schema Validation Tools

ArduPilot provides tools for offline parameter schema validation:

```python
# tools/param_schema_validator.py (conceptual)
def validate_parameter_schema(param_file):
    """Validate parameter file against schema definition"""
    
    schema_errors = []
    
    # Load parameter definitions
    params = load_parameter_file(param_file)
    
    # Validate each parameter
    for param_name, param_info in params.items():
        # Check naming conventions
        if not validate_parameter_name(param_name):
            schema_errors.append(f"Invalid parameter name: {param_name}")
        
        # Validate range constraints
        if not validate_parameter_range(param_info):
            schema_errors.append(f"Invalid range for {param_name}")
        
        # Check type consistency
        if not validate_parameter_type(param_info):
            schema_errors.append(f"Type mismatch for {param_name}")
    
    return schema_errors
```

#### Runtime Validation Commands

Ground control stations can trigger validation through MAVLink commands:

```cpp
/**
 * @brief Handle MAVLink parameter validation request
 * @param msg MAVLink command message
 */
void handle_param_validation_command(const mavlink_command_long_t &msg) {
    if (msg.command == MAV_CMD_PREFLIGHT_CALIBRATION &&
        msg.param7 == 1) {  // Parameter validation requested
        
        bool validation_passed = true;
        
        // Run comprehensive parameter validation
        validation_passed &= validate_parameter_dependencies();
        validation_passed &= validate_system_configuration();
        validation_passed &= validate_stored_parameters();
        
        // Send validation result
        mavlink_command_ack_t ack {};
        ack.command = msg.command;
        ack.result = validation_passed ? 
                    MAV_RESULT_ACCEPTED : MAV_RESULT_FAILED;
        
        gcs().send_message(MSG_COMMAND_ACK, (char *)&ack);
        
        if (validation_passed) {
            gcs().send_text(MAV_SEVERITY_INFO, "Parameter validation passed");
        } else {
            gcs().send_text(MAV_SEVERITY_ERROR, "Parameter validation failed");
        }
    }
}
```

## Storage and Persistence

ArduPilot's parameter system implements a sophisticated storage architecture that ensures reliable persistence of configuration data across power cycles, with backup mechanisms and data integrity protection.

### Storage Architecture Overview

#### Multi-Tier Storage System
The parameter system uses a hierarchical storage approach with different storage media optimized for different access patterns:

```cpp
// Storage hierarchy (from fastest to most persistent)
1. RAM Cache:      Active parameter values for fast access
2. Primary EEPROM: Main parameter storage with wear leveling
3. Backup EEPROM:  Redundant storage for critical parameters
4. External Files: Default values and bulk parameter sets
```

#### Storage Manager Integration
Parameters use the ArduPilot StorageManager for hardware abstraction:

```cpp
// Storage region allocation
static StorageAccess _storage(StorageManager::StorageParam);         // Primary
static StorageAccess _storage_bak(StorageManager::StorageParamBak);  // Backup

// Storage regions defined in StorageManager
enum StorageType {
    StorageParam = 0,        // Primary parameter storage (16KB typical)
    StorageParamBak = 1,     // Backup parameter storage (16KB typical)  
    StorageMission = 2,      // Mission waypoint storage
    StorageFence = 3,        // Geofence storage
    StorageRally = 4,        // Rally point storage
};
```

### EEPROM Storage Format

#### EEPROM Header Structure
Every parameter storage region begins with a standardized header:

```cpp
/**
 * @brief EEPROM header structure for parameter storage validation
 * @details Placed at the beginning of parameter storage to identify
 *          valid ArduPilot parameter data and format version
 */
struct EEPROM_header {
    uint8_t magic[2];    // Magic bytes: 0x50, 0x41 ("PA" = "Parameter/ArduPilot")
    uint8_t revision;    // Format version for compatibility checking
    uint8_t spare;       // Reserved for future use
};
static_assert(sizeof(struct EEPROM_header) == 4, "Bad EEPROM_header size!");

// Header constants
static const uint8_t k_EEPROM_magic0      = 0x50;  // 'P'
static const uint8_t k_EEPROM_magic1      = 0x41;  // 'A'  
static const uint8_t k_EEPROM_revision    = 6;     // Current format version
```

#### Parameter Header Structure
Each stored parameter includes metadata for identification and validation:

```cpp
/**
 * @brief Parameter header structure for individual parameter storage
 * @details Prepended to each parameter value in EEPROM storage
 * 
 * Storage format allows for:
 * - 9-bit parameter keys (512 unique top-level parameters)
 * - 5-bit type identification (32 parameter types) 
 * - 18-bit group element addressing (3 levels × 6 bits = 262,144 elements)
 */
struct Param_header {
    uint32_t key_low : 8;        // Lower 8 bits of parameter key
    uint32_t type : 5;           // Parameter type (ap_var_type)
    uint32_t key_high : 1;       // Upper bit of parameter key (9 bits total)
    uint32_t group_element : 18; // Hierarchical group element identifier
};
static_assert(sizeof(struct Param_header) == 4, "Bad Param_header size!");
```

#### Group Element Encoding
The 18-bit group_element field encodes hierarchical parameter addressing:

```cpp
/**
 * @brief Group element hierarchical encoding
 * @details Supports 3 levels of parameter nesting with 6 bits per level
 * 
 * Bit allocation:
 * - Bits 0-5:   Level 1 group index (0-63)
 * - Bits 6-11:  Level 2 group index (0-63)  
 * - Bits 12-17: Level 3 group index (0-63)
 * 
 * This allows addressing like: Vehicle[5].Subsystem[12].Component[23]
 */
static const uint8_t _group_level_shift = 6;  // 6 bits per level
static const uint8_t _group_bits = 18;        // Total group bits

// Group ID calculation
static uint32_t group_id(const struct GroupInfo *grpinfo, uint32_t base, 
                        uint8_t i, uint8_t shift) {
    return base + (((uint32_t)i) << shift);
}
```

### Storage Operations

#### Parameter Storage Process

```cpp
/**
 * @brief Save parameter to persistent storage
 * @param force_save If true, save even if value equals default
 * @param send_to_gcs If true, notify ground control station
 */
void AP_Param::save_sync(bool force_save, bool send_to_gcs) {
    // Find parameter metadata
    const struct Info *info;
    const struct GroupInfo *ginfo;  
    struct GroupNesting group_nesting;
    uint8_t idx;
    uint32_t group_element;
    
    info = find_var_info(&group_element, &ginfo, group_nesting, &idx);
    if (info == nullptr) {
        return;  // Parameter not found in schema
    }
    
    // Check if save is required
    if (!force_save && !configured()) {
        return;  // Don't save unconfigured default values
    }
    
    // Calculate storage requirements
    uint8_t size = type_size((enum ap_var_type)ginfo->type);
    
    // Find existing parameter in EEPROM or allocate new space
    uint16_t offset;
    if (!find_parameter_offset(info->key, group_element, &offset)) {
        // Allocate new storage space
        offset = allocate_parameter_space(size);
        if (offset == 0) {
            eeprom_full = true;
            return;  // Storage exhausted
        }
    }
    
    // Prepare parameter header
    struct Param_header header;
    set_key(header, info->key);
    header.type = ginfo->type;
    header.group_element = group_element;
    
    // Write header and data to EEPROM
    eeprom_write_check(&header, offset, sizeof(header));
    eeprom_write_check(this, offset + sizeof(header), size);
    
    // Update sentinel position
    write_sentinal(offset + sizeof(header) + size);
    
    // Notify GCS if requested
    if (send_to_gcs && HAL_GCS_ENABLED) {
        send_parameter(info, ginfo, group_nesting, idx);
    }
}
```

#### Asynchronous Storage System

To minimize real-time impact, parameter saves use an asynchronous queue:

```cpp
/**
 * @brief Asynchronous parameter save queue
 * @details Parameters are queued for background saving to prevent
 *          blocking real-time control loops during EEPROM writes
 */
struct PACKED param_save {
    AP_Param *param;     // Parameter to save
    bool force_save;     // Force save even if default value
};

static ObjectBuffer_TS<struct param_save> save_queue;

/**
 * @brief Queue parameter for asynchronous save
 * @param force_save Force save even if value is default
 */
void AP_Param::save(bool force_save) {
    struct param_save save_request;
    save_request.param = this;
    save_request.force_save = force_save;
    
    // Add to save queue (thread-safe)
    if (!save_queue.push(save_request)) {
        // Queue full - perform synchronous save
        save_sync(force_save, true);
    }
}

/**
 * @brief Background I/O handler for parameter saves
 * @details Called periodically by HAL scheduler to process save queue
 */
void AP_Param::save_io_handler(void) {
    struct param_save save_request;
    
    // Process multiple saves per call (batch processing)
    for (uint8_t i = 0; i < 5 && save_queue.pop(save_request); i++) {
        save_request.param->save_sync(save_request.force_save, true);
    }
}
```

### Storage Reliability and Data Integrity

#### Write Verification System

```cpp
/**
 * @brief Verified write operation with integrity checking
 * @param ptr Data to write
 * @param offset EEPROM offset  
 * @param size Number of bytes to write
 */
static void eeprom_write_check(const void *ptr, uint16_t offset, uint8_t size) {
    const uint8_t *data = (const uint8_t *)ptr;
    
    // Write data to primary storage
    for (uint8_t i = 0; i < size; i++) {
        uint8_t current_value;
        
        // Read current value
        if (!_storage.read_byte(&current_value, offset + i)) {
            continue;  // Read failed, skip verification
        }
        
        // Only write if value has changed (reduces wear)
        if (current_value != data[i]) {
            if (!_storage.write_byte(data[i], offset + i)) {
                // Write failed - mark EEPROM issue
                gcs().send_text(MAV_SEVERITY_ERROR, 
                               "EEPROM write failed at offset %u", offset + i);
                return;
            }
            
            // Verify write operation
            uint8_t verify_value;
            if (!_storage.read_byte(&verify_value, offset + i) || 
                verify_value != data[i]) {
                gcs().send_text(MAV_SEVERITY_ERROR,
                               "EEPROM write verification failed at offset %u", offset + i);
            }
        }
    }
    
    // Update backup storage if enabled
    #if AP_PARAM_STORAGE_BAK_ENABLED
    write_to_backup_storage(ptr, offset, size);
    #endif
}
```

#### Backup Storage System

```cpp
#if AP_PARAM_STORAGE_BAK_ENABLED
/**
 * @brief Write parameter data to backup storage region
 * @param ptr Data to backup
 * @param offset Primary storage offset
 * @param size Data size in bytes
 */
static void write_to_backup_storage(const void *ptr, uint16_t offset, uint8_t size) {
    // Write to backup storage with same offset
    for (uint8_t i = 0; i < size; i++) {
        const uint8_t *data = (const uint8_t *)ptr;
        if (!_storage_bak.write_byte(data[i], offset + i)) {
            gcs().send_text(MAV_SEVERITY_WARNING,
                           "Backup storage write failed at offset %u", offset + i);
        }
    }
}

/**
 * @brief Restore parameters from backup storage
 * @return true if restoration successful
 */
static bool restore_from_backup() {
    gcs().send_text(MAV_SEVERITY_INFO, "Restoring parameters from backup");
    
    // Copy entire backup region to primary storage
    uint8_t buffer[256];  // Transfer in chunks
    uint16_t backup_size = _storage_bak.size();
    
    for (uint16_t offset = 0; offset < backup_size; offset += sizeof(buffer)) {
        uint16_t chunk_size = MIN(sizeof(buffer), backup_size - offset);
        
        // Read from backup
        if (!_storage_bak.read_block(buffer, offset, chunk_size)) {
            gcs().send_text(MAV_SEVERITY_ERROR,
                           "Backup read failed at offset %u", offset);
            return false;
        }
        
        // Write to primary
        if (!_storage.write_block(buffer, offset, chunk_size)) {
            gcs().send_text(MAV_SEVERITY_ERROR,
                           "Primary restore write failed at offset %u", offset);
            return false;
        }
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Parameter restoration completed");
    return true;
}
#endif
```

### Parameter Loading System

#### Boot-Time Parameter Loading

```cpp
/**
 * @brief Load all parameters from storage during system initialization
 * @return true if all parameters loaded successfully
 */
bool AP_Param::load_all() {
    bool success = true;
    uint16_t failed_loads = 0;
    
    // Load parameters for each vehicle/group
    for (uint16_t i = 0; i < _num_vars; i++) {
        const struct Info &info = var_info(i);
        
        if (info.type == AP_PARAM_GROUP) {
            // Load group parameters recursively
            if (!load_group_parameters(&info)) {
                failed_loads++;
                success = false;
            }
        } else {
            // Load individual parameter
            AP_Param *param = (AP_Param *)info.ptr;
            if (param && !param->load()) {
                failed_loads++;
                success = false;
            }
        }
    }
    
    if (failed_loads > 0) {
        gcs().send_text(MAV_SEVERITY_WARNING,
                       "Failed to load %u parameters", failed_loads);
    }
    
    return success;
}
```

#### Individual Parameter Loading

```cpp
/**
 * @brief Load single parameter from storage
 * @return true if parameter loaded successfully
 */
bool AP_Param::load(void) {
    // Find parameter metadata
    const struct Info *info;
    const struct GroupInfo *ginfo;
    struct GroupNesting group_nesting;
    uint8_t idx;
    uint32_t group_element;
    
    info = find_var_info(&group_element, &ginfo, group_nesting, &idx);
    if (info == nullptr) {
        return false;  // Parameter not found in schema
    }
    
    // Search for parameter in EEPROM
    struct Param_header header;
    uint16_t offset;
    
    if (!scan_parameter_storage(info->key, group_element, &header, &offset)) {
        // Parameter not found in storage - use default value
        setup_default_value(info, ginfo);
        return true;  // Default value is valid
    }
    
    // Validate stored parameter
    if (header.type != ginfo->type) {
        gcs().send_text(MAV_SEVERITY_WARNING,
                       "Parameter type mismatch: stored=%d expected=%d",
                       header.type, ginfo->type);
        
        // Attempt type conversion if possible
        if (!convert_parameter_type(header.type, ginfo->type, offset)) {
            setup_default_value(info, ginfo);
            return false;
        }
    }
    
    // Load parameter value from storage
    uint8_t size = type_size((enum ap_var_type)header.type);
    if (!_storage.read_block(this, offset + sizeof(header), size)) {
        gcs().send_text(MAV_SEVERITY_ERROR,
                       "Failed to read parameter data at offset %u", offset);
        setup_default_value(info, ginfo);
        return false;
    }
    
    return true;
}
```

### Storage Space Management

#### Storage Utilization Tracking

```cpp
/**
 * @brief Track parameter storage utilization
 */
static uint16_t sentinal_offset = 0;  // End of used storage

/**
 * @brief Get current storage utilization
 * @return Number of bytes used in parameter storage
 */
static uint16_t storage_used() { 
    return sentinal_offset; 
}

/**
 * @brief Get total available storage space  
 * @return Total storage capacity in bytes
 */
static uint16_t storage_size() { 
    return _storage.size(); 
}

/**
 * @brief Check if storage is approaching capacity
 * @return true if storage is >90% full
 */
static bool storage_nearly_full() {
    return (storage_used() * 10) > (storage_size() * 9);  // >90% full
}
```

#### Storage Defragmentation

```cpp
/**
 * @brief Defragment parameter storage to reclaim deleted parameter space
 * @return Number of bytes reclaimed
 */
static uint16_t defragment_storage() {
    gcs().send_text(MAV_SEVERITY_INFO, "Defragmenting parameter storage");
    
    uint16_t read_offset = sizeof(struct EEPROM_header);
    uint16_t write_offset = sizeof(struct EEPROM_header);
    uint16_t bytes_reclaimed = 0;
    
    struct Param_header header;
    uint8_t data_buffer[32];  // Buffer for parameter data
    
    // Scan and compact storage
    while (read_offset < storage_used()) {
        // Read parameter header
        if (!_storage.read_block(&header, read_offset, sizeof(header))) {
            break;
        }
        
        // Check for sentinel
        if (is_sentinal(header)) {
            break;
        }
        
        // Check if parameter still exists in current schema
        if (parameter_exists_in_schema(get_key(header), header.group_element)) {
            // Keep this parameter - copy to compacted location
            uint8_t param_size = type_size((enum ap_var_type)header.type);
            
            if (read_offset != write_offset) {
                // Copy header
                _storage.write_block(&header, write_offset, sizeof(header));
                
                // Copy parameter data
                _storage.read_block(data_buffer, read_offset + sizeof(header), param_size);
                _storage.write_block(data_buffer, write_offset + sizeof(header), param_size);
            }
            
            write_offset += sizeof(header) + param_size;
        } else {
            // Parameter no longer exists - skip it (reclaim space)
            uint8_t param_size = type_size((enum ap_var_type)header.type);
            bytes_reclaimed += sizeof(header) + param_size;
        }
        
        read_offset += sizeof(header) + type_size((enum ap_var_type)header.type);
    }
    
    // Update sentinel position
    write_sentinal(write_offset);
    sentinal_offset = write_offset;
    
    gcs().send_text(MAV_SEVERITY_INFO,
                   "Storage defragmentation reclaimed %u bytes", bytes_reclaimed);
    
    return bytes_reclaimed;
}
```

### Default Value Management

#### Default Value Sources
ArduPilot supports multiple sources for parameter default values:

1. **Compiled Defaults**: Hard-coded defaults in parameter declarations
2. **Default Files**: External `.parm` files loaded at boot  
3. **ROMFS Defaults**: Embedded defaults in firmware ROMFS
4. **Runtime Defaults**: Dynamically calculated based on hardware/configuration

#### Default File Loading

```cpp
/**
 * @brief Load default parameter values from file system
 * @param filename Parameter file path (e.g., "@ROMFS/defaults.parm")
 * @param last_pass True if this is the final default loading pass
 * @return true if file loaded successfully
 */
bool AP_Param::load_defaults_file(const char *filename, bool last_pass) {
    if (!AP_PARAM_DEFAULTS_FILE_PARSING_ENABLED) {
        return false;
    }
    
    gcs().send_text(MAV_SEVERITY_INFO, "Loading parameter defaults from %s", filename);
    
    // Open parameter file
    int fd = AP::FS().open(filename, O_RDONLY);
    if (fd == -1) {
        return false;
    }
    
    char line_buffer[128];
    uint16_t loaded_count = 0;
    uint16_t line_number = 0;
    
    // Process each line in the file
    while (AP::FS().fgets(line_buffer, sizeof(line_buffer), fd)) {
        line_number++;
        
        // Parse parameter line
        char *param_name;
        float param_value;
        bool read_only;
        
        if (!parse_param_line(line_buffer, &param_name, param_value, read_only)) {
            continue;  // Skip invalid lines
        }
        
        // Set parameter default value
        if (set_default_by_name(param_name, param_value)) {
            loaded_count++;
            
            // Track read-only parameters
            if (read_only) {
                mark_parameter_readonly(param_name);
            }
        } else {
            gcs().send_text(MAV_SEVERITY_WARNING,
                           "Unknown parameter %s at line %u in %s",
                           param_name, line_number, filename);
        }
    }
    
    AP::FS().close(fd);
    
    gcs().send_text(MAV_SEVERITY_INFO,
                   "Loaded %u parameter defaults from %s", loaded_count, filename);
    
    return true;
}
```

## Examples

This section provides comprehensive examples demonstrating parameter schema usage across different ArduPilot subsystems, from basic parameter declarations to complex hierarchical configurations.

### Basic Parameter Examples

#### Simple Scalar Parameters

```cpp
/**
 * @brief Basic floating-point parameter example
 * @file libraries/AP_Vehicle/AP_Vehicle.cpp
 * @subsystem Core Vehicle
 */
class VehicleParams {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief Maximum ground speed in meters per second
     * 
     * @details Controls the maximum horizontal speed when operating in
     *          autonomous modes. Higher values enable faster mission execution
     *          but may reduce precision and increase power consumption.
     * 
     * @param[in] speed Maximum ground speed in m/s
     * 
     * @range 0.5 30.0
     * @units m/s
     * @increment 0.1
     * @user Standard
     * @group Navigation
     */
    AP_Float ground_speed_max;
    
    /**
     * @brief Flight mode channel selection
     * 
     * @details RC channel used for flight mode selection. Channel value
     *          is mapped to configured flight modes based on PWM ranges.
     * 
     * @param[in] channel RC channel number (1-16)
     * 
     * @range 1 16
     * @increment 1
     * @user Standard
     * @group FlightMode
     */
    AP_Int8 flight_mode_channel;
    
    /**
     * @brief System identification bitmask
     * 
     * @details Bitmask controlling system identification logging for
     *          performance analysis and parameter tuning assistance.
     * 
     * @param[in] mask Bitmask selecting logging options
     * 
     * @bitmask 0:Rate P&D,1:Rate I,2:Angle P,3:Angle I,4:Velocity,5:Position
     * @user Developer
     * @group SystemID
     */
    AP_Int32 sysid_logging_mask;
};

// Parameter table definition
const AP_Param::GroupInfo VehicleParams::var_info[] = {
    AP_GROUPINFO("GND_SPEED_MAX", 1, VehicleParams, ground_speed_max, 15.0),
    AP_GROUPINFO("FLTMODE_CH", 2, VehicleParams, flight_mode_channel, 5),
    AP_GROUPINFO("SYSID_LOG_MASK", 3, VehicleParams, sysid_logging_mask, 0),
    
    AP_GROUPEND
};
```

#### Vector Parameter Example

```cpp
/**
 * @brief IMU sensor parameter group with vector calibration
 * @file libraries/AP_InertialSensor/AP_InertialSensor.cpp
 * @subsystem Inertial Measurement
 */
class IMU_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief Accelerometer offset calibration vector
     * 
     * @details Calibrated bias correction for accelerometer measurements
     *          in body frame coordinates. Values determined through
     *          accelerometer calibration procedure.
     * 
     * @param[in] x Forward axis offset in m/s²
     * @param[in] y Right axis offset in m/s²
     * @param[in] z Down axis offset in m/s²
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
     * @brief Gyroscope offset calibration vector
     * 
     * @details Calibrated bias correction for gyroscope measurements
     *          in body frame coordinates. Compensates for sensor bias
     *          and temperature drift effects.
     * 
     * @param[in] x Roll rate offset in rad/s
     * @param[in] y Pitch rate offset in rad/s
     * @param[in] z Yaw rate offset in rad/s
     * 
     * @range -0.5 0.5
     * @units rad/s
     * @increment 0.001
     * @user Advanced
     * @group IMU
     * @calibration
     */
    AP_Vector3f gyro_offset;
};

const AP_Param::GroupInfo IMU_Params::var_info[] = {
    // Vector parameters automatically generate _X, _Y, _Z suffixes
    AP_GROUPINFO("ACCOFFS", 10, IMU_Params, accel_offset, Vector3f(0,0,0)),
    AP_GROUPINFO("GYROFFS", 11, IMU_Params, gyro_offset, Vector3f(0,0,0)),
    
    AP_GROUPEND
};

// Generated parameter names:
// IMU_ACCOFFS_X, IMU_ACCOFFS_Y, IMU_ACCOFFS_Z
// IMU_GYROFFS_X, IMU_GYROFFS_Y, IMU_GYROFFS_Z
```

### Hierarchical Parameter Groups

#### Nested Parameter Group Example

```cpp
/**
 * @brief Complete attitude control parameter hierarchy
 * @file libraries/AC_AttitudeControl/AC_AttitudeControl.cpp
 * @subsystem Attitude Control
 */

// PID controller parameter group (reusable component)
class PID_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief Proportional gain
     * @range 0.01 2.0
     * @units none
     * @user Standard
     */
    AP_Float p_gain;
    
    /**
     * @brief Integral gain
     * @range 0.0 1.0
     * @units none
     * @user Standard
     */
    AP_Float i_gain;
    
    /**
     * @brief Derivative gain
     * @range 0.0 0.1
     * @units none
     * @user Standard
     */
    AP_Float d_gain;
    
    /**
     * @brief Integral term maximum
     * @range 0 100
     * @units %
     * @user Advanced
     */
    AP_Float i_max;
    
    /**
     * @brief Low-pass filter frequency
     * @range 5 100
     * @units Hz
     * @user Advanced
     */
    AP_Float filt_hz;
};

const AP_Param::GroupInfo PID_Params::var_info[] = {
    AP_GROUPINFO("P", 1, PID_Params, p_gain, 0.5),
    AP_GROUPINFO("I", 2, PID_Params, i_gain, 0.1),
    AP_GROUPINFO("D", 3, PID_Params, d_gain, 0.01),
    AP_GROUPINFO("IMAX", 4, PID_Params, i_max, 20.0),
    AP_GROUPINFO("FILT", 5, PID_Params, filt_hz, 20.0),
    
    AP_GROUPEND
};

// Main attitude control parameter group
class AttitudeControl_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    // Nested PID controller groups for each axis
    PID_Params rate_roll_pid;      // Roll rate controller
    PID_Params rate_pitch_pid;     // Pitch rate controller  
    PID_Params rate_yaw_pid;       // Yaw rate controller
    
    PID_Params angle_roll_pid;     // Roll angle controller
    PID_Params angle_pitch_pid;    // Pitch angle controller
    PID_Params angle_yaw_pid;      // Yaw angle controller
    
    /**
     * @brief Maximum roll/pitch angle
     * @range 10 80
     * @units deg
     * @user Standard
     * @group Limits
     */
    AP_Int8 angle_max;
    
    /**
     * @brief Maximum yaw rate
     * @range 10 360
     * @units deg/s
     * @user Standard
     * @group Limits
     */
    AP_Int16 yaw_rate_max;
};

const AP_Param::GroupInfo AttitudeControl_Params::var_info[] = {
    // Nested PID groups with hierarchical naming
    AP_SUBGROUPINFO(rate_roll_pid, "RAT_RLL_", 10, AttitudeControl_Params, PID_Params),
    AP_SUBGROUPINFO(rate_pitch_pid, "RAT_PIT_", 11, AttitudeControl_Params, PID_Params),
    AP_SUBGROUPINFO(rate_yaw_pid, "RAT_YAW_", 12, AttitudeControl_Params, PID_Params),
    
    AP_SUBGROUPINFO(angle_roll_pid, "ANG_RLL_", 20, AttitudeControl_Params, PID_Params),
    AP_SUBGROUPINFO(angle_pitch_pid, "ANG_PIT_", 21, AttitudeControl_Params, PID_Params),
    AP_SUBGROUPINFO(angle_yaw_pid, "ANG_YAW_", 22, AttitudeControl_Params, PID_Params),
    
    // Direct parameters  
    AP_GROUPINFO("ANGLE_MAX", 30, AttitudeControl_Params, angle_max, 45),
    AP_GROUPINFO("RATE_YAW_MAX", 31, AttitudeControl_Params, yaw_rate_max, 180),
    
    AP_GROUPEND
};

// Generated parameter hierarchy:
// ATT_RAT_RLL_P, ATT_RAT_RLL_I, ATT_RAT_RLL_D, ATT_RAT_RLL_IMAX, ATT_RAT_RLL_FILT
// ATT_RAT_PIT_P, ATT_RAT_PIT_I, ATT_RAT_PIT_D, ATT_RAT_PIT_IMAX, ATT_RAT_PIT_FILT  
// ATT_RAT_YAW_P, ATT_RAT_YAW_I, ATT_RAT_YAW_D, ATT_RAT_YAW_IMAX, ATT_RAT_YAW_FILT
// ATT_ANG_RLL_P, ATT_ANG_RLL_I, ATT_ANG_RLL_D, ATT_ANG_RLL_IMAX, ATT_ANG_RLL_FILT
// ATT_ANG_PIT_P, ATT_ANG_PIT_I, ATT_ANG_PIT_D, ATT_ANG_PIT_IMAX, ATT_ANG_PIT_FILT
// ATT_ANG_YAW_P, ATT_ANG_YAW_I, ATT_ANG_YAW_D, ATT_ANG_YAW_IMAX, ATT_ANG_YAW_FILT
// ATT_ANGLE_MAX, ATT_RATE_YAW_MAX
```

### Frame-Specific Parameter Examples

#### Multi-Vehicle Parameter Configuration

```cpp
/**
 * @brief Navigation parameter group with vehicle-specific configurations
 * @file libraries/AC_WPNav/AC_WPNav.cpp
 * @subsystem Waypoint Navigation
 */
class Navigation_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief Waypoint navigation speed for multirotor vehicles
     * 
     * @details Maximum horizontal speed during waypoint navigation.
     *          Copters can stop precisely at waypoints, allowing
     *          higher approach speeds.
     * 
     * @range 50 2000
     * @units cm/s
     * @user Standard
     * @group Copter
     */
    AP_Int16 speed_copter;
    
    /**
     * @brief Waypoint navigation speed for fixed-wing vehicles
     * 
     * @details Cruise speed during waypoint navigation. Must maintain
     *          minimum airspeed for stable flight and account for
     *          turning radius limitations.
     * 
     * @range 800 5000
     * @units cm/s
     * @user Standard
     * @group Plane
     */
    AP_Int16 speed_plane;
    
    /**
     * @brief Waypoint navigation speed for ground vehicles
     * 
     * @details Maximum speed during autonomous navigation. Consider
     *          terrain conditions and vehicle stability limits.
     * 
     * @range 10 1500
     * @units cm/s
     * @user Standard
     * @group Rover
     */
    AP_Int16 speed_rover;
    
    /**
     * @brief Waypoint radius for copter precision landing
     * 
     * @details Distance from waypoint at which it is considered reached.
     *          Smaller values provide higher precision but may cause
     *          waypoint oscillation in windy conditions.
     * 
     * @range 10 1000
     * @units cm
     * @user Standard
     * @group Copter
     */
    AP_Int16 radius_copter;
    
    /**
     * @brief Waypoint radius for fixed-wing turning
     * 
     * @details Turning radius for waypoint navigation. Must account for
     *          aircraft speed and bank angle limitations. Smaller values
     *          may cause overshoot and oscillation.
     * 
     * @range 500 10000
     * @units cm
     * @user Standard
     * @group Plane
     */
    AP_Int16 radius_plane;
};

const AP_Param::GroupInfo Navigation_Params::var_info[] = {
    // Frame-specific parameters visible only on relevant vehicle types
    AP_GROUPINFO_FRAME("SPEED", 1, Navigation_Params, speed_copter, 500,
                       AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_HELI),
                       
    AP_GROUPINFO_FRAME("SPEED", 1, Navigation_Params, speed_plane, 1200,
                       AP_PARAM_FRAME_PLANE),
                       
    AP_GROUPINFO_FRAME("SPEED", 1, Navigation_Params, speed_rover, 200,
                       AP_PARAM_FRAME_ROVER),
    
    AP_GROUPINFO_FRAME("RADIUS", 2, Navigation_Params, radius_copter, 200,
                       AP_PARAM_FRAME_COPTER | AP_PARAM_FRAME_HELI),
                       
    AP_GROUPINFO_FRAME("RADIUS", 2, Navigation_Params, radius_plane, 3000,
                       AP_PARAM_FRAME_PLANE),
    
    AP_GROUPEND
};

// Runtime frame-type checking
void update_navigation_speed() {
    float nav_speed;
    
    if (AP_Param::check_frame_type(AP_PARAM_FRAME_COPTER)) {
        nav_speed = speed_copter.get() * 0.01f;  // Convert cm/s to m/s
    } else if (AP_Param::check_frame_type(AP_PARAM_FRAME_PLANE)) {
        nav_speed = speed_plane.get() * 0.01f;
    } else if (AP_Param::check_frame_type(AP_PARAM_FRAME_ROVER)) {
        nav_speed = speed_rover.get() * 0.01f;
    }
    
    set_maximum_navigation_speed(nav_speed);
}
```

### Advanced Parameter Features

#### Enable/Disable Parameter Hierarchies

```cpp
/**
 * @brief Advanced feature parameter group with enable hierarchy
 * @file libraries/AP_AdvancedFailsafe/AP_AdvancedFailsafe.cpp
 * @subsystem Advanced Safety Features
 */
class AdvancedSafety_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief Enable advanced failsafe features
     * 
     * @details Master enable for advanced failsafe subsystem. When disabled,
     *          all advanced failsafe parameters are hidden and features
     *          are not active. Requires proper configuration before enabling.
     * 
     * @values 0:Disabled,1:Enabled
     * @user Advanced
     * @group Safety
     */
    AP_Int8 advanced_failsafe_enable;
    
    /**
     * @brief Heartbeat timeout threshold
     * 
     * @details Time in seconds after which loss of GCS heartbeat triggers
     *          advanced failsafe actions. Only visible when advanced
     *          failsafe is enabled.
     * 
     * @range 1 300
     * @units s
     * @user Advanced
     * @group Failsafe
     */
    AP_Int16 heartbeat_timeout;
    
    /**
     * @brief Emergency action selection
     * 
     * @details Action to take when advanced failsafe is triggered.
     *          Only configurable when advanced failsafe is enabled.
     * 
     * @values 0:RTL,1:Land,2:Terminate,3:Hold
     * @user Advanced
     * @group Emergency
     */
    AP_Int8 emergency_action;
    
    /**
     * @brief Geofence integration enable
     * 
     * @details Enable integration with geofence system for advanced
     *          boundary monitoring and breach responses.
     * 
     * @values 0:Disabled,1:Enabled
     * @user Advanced
     * @group Geofence
     */
    AP_Int8 geofence_integration;
};

const AP_Param::GroupInfo AdvancedSafety_Params::var_info[] = {
    // Master enable parameter with FLAG_ENABLE
    AP_GROUPINFO_FLAGS("ENABLE", 1, AdvancedSafety_Params, 
                       advanced_failsafe_enable, 0, AP_PARAM_FLAG_ENABLE),
    
    // Dependent parameters (hidden when ENABLE == 0)
    AP_GROUPINFO("HEARTBEAT_TIMEOUT", 10, AdvancedSafety_Params, 
                 heartbeat_timeout, 30),
    AP_GROUPINFO("EMERGENCY_ACTION", 11, AdvancedSafety_Params, 
                 emergency_action, 0),
    AP_GROUPINFO("GEOFENCE_INT", 12, AdvancedSafety_Params, 
                 geofence_integration, 0),
    
    AP_GROUPEND
};

// Runtime enable/disable logic
void update_advanced_safety() {
    if (advanced_failsafe_enable.get() == 0) {
        // Advanced failsafe disabled - dependent parameters hidden
        disable_advanced_failsafe_monitoring();
        return;
    }
    
    // Advanced failsafe enabled - use configured parameters
    set_heartbeat_timeout(heartbeat_timeout.get());
    set_emergency_action(emergency_action.get());
    
    if (geofence_integration.get()) {
        enable_geofence_integration();
    }
}
```

#### Internal-Use and Hidden Parameters

```cpp
/**
 * @brief System diagnostic parameter group with restricted access
 * @file libraries/AP_SystemDiag/AP_SystemDiag.cpp
 * @subsystem System Diagnostics
 */
class SystemDiag_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];
    
    /**
     * @brief System health status code (internal use only)
     * 
     * @details Composite health status updated by system monitor.
     *          Visible to MAVLink for diagnostics but should not
     *          be modified by users.
     * 
     * @bitmask 0:GPS,1:IMU,2:Compass,3:Baro,4:RC,5:Battery,6:Motors,7:EKF
     * @user Developer
     * @readonly
     */
    AP_Int32 system_health_status;
    
    /**
     * @brief Debug flag for internal testing (hidden from users)
     * 
     * @details Internal debugging flag used during development.
     *          Hidden from normal parameter lists to avoid confusion.
     * 
     * @values 0:Disabled,1:Enabled
     * @user Developer
     */
    AP_Int8 debug_flag;
    
    /**
     * @brief Performance counter (read-only status)
     * 
     * @details Real-time performance metric updated by system.
     *          Visible for monitoring but cannot be modified by users.
     * 
     * @range 0 1000
     * @units Hz
     * @user Developer
     * @readonly
     */
    AP_Int16 loop_rate_counter;
};

const AP_Param::GroupInfo SystemDiag_Params::var_info[] = {
    // Internal use parameter - visible but not user-modifiable
    AP_GROUPINFO_FLAGS("HEALTH_STATUS", 1, SystemDiag_Params, 
                       system_health_status, 0, AP_PARAM_FLAG_INTERNAL_USE_ONLY),
    
    // Hidden parameter - not visible in normal parameter lists
    AP_GROUPINFO_FLAGS("DEBUG_FLAG", 2, SystemDiag_Params, 
                       debug_flag, 0, AP_PARAM_FLAG_HIDDEN),
    
    // Read-only parameter for status monitoring
    AP_GROUPINFO_FLAGS("LOOP_RATE", 3, SystemDiag_Params, 
                       loop_rate_counter, 400, AP_PARAM_FLAG_INTERNAL_USE_ONLY),
    
    AP_GROUPEND
};
```

### Complete Vehicle Integration Example

#### Top-Level Vehicle Parameter Integration

```cpp
/**
 * @brief Complete vehicle parameter system integration
 * @file ArduCopter/Parameters.cpp
 * @vehicle Copter
 */

class Copter_Parameters {
public:
    // Subsystem parameter groups
    VehicleParams         vehicle;
    AttitudeControl_Params attitude;
    Navigation_Params     navigation;
    AdvancedSafety_Params safety;
    SystemDiag_Params     diagnostics;
    
    // Vehicle-specific parameter groups
    CopterMotors_Params   motors;
    CopterLanding_Params  landing;
    
    // Top-level parameter table
    static const struct AP_Param::Info var_info[];
};

const AP_Param::Info Copter_Parameters::var_info[] = {
    // Integrate subsystem parameter groups with prefixes
    GGROUP(vehicle, "VEH_", VehicleParams),
    GGROUP(attitude, "ATT_", AttitudeControl_Params),
    GGROUP(navigation, "NAV_", Navigation_Params),
    GGROUP(safety, "SAFE_", AdvancedSafety_Params),
    GGROUP(diagnostics, "DIAG_", SystemDiag_Params),
    
    // Copter-specific groups (only visible on copter)
    GGROUP(motors, "MOT_", CopterMotors_Params),
    GGROUP(landing, "LAND_", CopterLanding_Params),
    
    // Top-level vehicle information
    PARAM_VEHICLE_INFO,
    
    // Table terminator
    AP_VAREND
};

// Parameter system initialization
void setup_parameters() {
    // Initialize AP_Param with vehicle parameter table
    AP_Param param_manager(Copter_Parameters::var_info);
    
    // Set copter frame type flags
    AP_Param::set_frame_type_flags(AP_PARAM_FRAME_COPTER);
    
    // Initialize parameter storage
    if (!AP_Param::setup()) {
        AP_HAL::panic("Parameter system initialization failed");
    }
    
    // Load all parameters from storage
    AP_Param::load_all();
    
    // Load default parameter file if available
    AP_Param::load_defaults_file("@ROMFS/copter_defaults.parm", true);
}
```

This comprehensive documentation provides the foundation for understanding and implementing ArduPilot's parameter schema system. The examples demonstrate real-world usage patterns that can be adapted to new subsystems and features while maintaining consistency with the established parameter architecture.

---

**Source References:**
- Source: libraries/AP_Param/AP_Param.h:178-186 (ap_var_type enumeration)  
- Source: libraries/AP_Param/AP_Param.h:78-122 (parameter flags definitions)
- Source: libraries/AP_Param/AP_Param.h:133-175 (parameter declaration macros)
- Source: libraries/AP_Param/AP_Param.cpp:setup() (parameter initialization)
- Source: libraries/AP_Param/AP_ParamT.cpp (parameter template implementations)

This documentation serves as the authoritative guide for ArduPilot parameter schema definitions, enabling developers to create robust, type-safe, and well-documented parameter configurations throughout the autopilot software stack.