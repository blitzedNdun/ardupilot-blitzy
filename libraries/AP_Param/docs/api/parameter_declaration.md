# Parameter Declaration API Reference

## Overview

The AP_Param parameter declaration system provides a comprehensive framework for defining persistent parameters in ArduPilot. This API enables developers to declare parameters within classes, organize them hierarchically, and manage their storage in EEPROM with automatic versioning and migration support.

The parameter declaration system uses C++ macros to generate metadata structures that describe parameter names, types, memory locations, and behavioral flags. This metadata drives the parameter storage, retrieval, and Ground Control Station (GCS) integration systems.

## Core Concepts

### Parameter Metadata Structures

The parameter system relies on three fundamental metadata structures that describe parameter organization and properties:

#### GroupInfo Structure

```cpp
/**
 * @brief Parameter group information structure
 * 
 * Defines metadata for parameters within a class or group, including
 * memory layout, type information, and behavioral flags.
 */
struct GroupInfo {
    const char *name;           ///< Parameter name (e.g., "ROLL_P")
    ptrdiff_t offset;          ///< Memory offset within containing object
    union {
        const struct GroupInfo *group_info;        ///< Nested group information
        const struct GroupInfo **group_info_ptr;   ///< Dynamic group pointer
        const float def_value;                     ///< Default scalar value
        ptrdiff_t def_value_offset;               ///< Default value offset
    };
    uint16_t flags;            ///< Parameter behavior flags
    uint8_t idx;              ///< Index within group (0-63)
    uint8_t type;             ///< Parameter type (ap_var_type)
};
```

#### Info Structure

```cpp
/**
 * @brief Top-level parameter information structure
 * 
 * Defines metadata for parameters in the main vehicle parameter table,
 * providing direct memory pointers and persistent key assignments.
 */
struct Info {
    const char *name;           ///< Parameter name or group prefix
    const void *ptr;           ///< Direct pointer to parameter variable
    union {
        const struct GroupInfo *group_info;        ///< Group information
        const struct GroupInfo **group_info_ptr;   ///< Dynamic group pointer
        const float def_value;                     ///< Default scalar value
        ptrdiff_t def_value_offset;               ///< Default value offset
    };
    uint16_t flags;            ///< Parameter behavior flags
    uint16_t key;             ///< Persistent parameter key (k_param_*)
    uint8_t type;             ///< Parameter type (ap_var_type)
};
```

#### ConversionInfo Structure

```cpp
/**
 * @brief Parameter conversion information for firmware migration
 * 
 * Enables automatic parameter migration when parameter organization
 * changes between firmware versions.
 */
struct ConversionInfo {
    uint16_t old_key;                ///< Previous parameter key
    uint32_t old_group_element;      ///< Previous group element index
    enum ap_var_type type;           ///< Parameter type
    const char *new_name;            ///< New parameter name
};
```

### Parameter Types

The system supports the following parameter types defined in `ap_var_type`:

| Type | Description | Size | Template Class |
|------|-------------|------|----------------|
| `AP_PARAM_INT8` | 8-bit signed integer | 1 byte | `AP_Int8` |
| `AP_PARAM_INT16` | 16-bit signed integer | 2 bytes | `AP_Int16` |
| `AP_PARAM_INT32` | 32-bit signed integer | 4 bytes | `AP_Int32` |
| `AP_PARAM_FLOAT` | Single-precision float | 4 bytes | `AP_Float` |
| `AP_PARAM_VECTOR3F` | 3D vector of floats | 12 bytes | `AP_Vector3f` |
| `AP_PARAM_GROUP` | Parameter group container | Variable | Group metadata |

## Parameter Declaration Macros

### Group Parameter Macros

These macros are used within class definitions to declare parameters that belong to a parameter group.

#### AP_GROUPINFO

```cpp
/**
 * @brief Declare a standard parameter within a group
 * 
 * @param name Parameter name string (e.g., "P_GAIN")
 * @param idx Group index (0-63)
 * @param clazz Class containing the parameter
 * @param element Class member variable name
 * @param def Default value
 * 
 * @details Creates a GroupInfo entry with standard flags and frame compatibility.
 *          The parameter will be accessible via GCS and stored in EEPROM.
 * 
 * @code{.cpp}
 * // Example: Declare a proportional gain parameter
 * AP_GROUPINFO("P", 0, AC_PID, _kp, 0.0f),
 * @endcode
 */
#define AP_GROUPINFO(name, idx, clazz, element, def)
```

#### AP_GROUPINFO_FLAGS

```cpp
/**
 * @brief Declare a parameter with specific behavioral flags
 * 
 * @param name Parameter name string
 * @param idx Group index (0-63)
 * @param clazz Class containing the parameter
 * @param element Class member variable name
 * @param def Default value
 * @param flags Behavioral flags (AP_PARAM_FLAG_*)
 * 
 * @details Allows specification of custom parameter behavior through flags.
 *          Common flags include ENABLE, INTERNAL_USE_ONLY, and HIDDEN.
 * 
 * @code{.cpp}
 * // Example: Internal-use parameter hidden from GCS
 * AP_GROUPINFO_FLAGS("DEBUG", 10, MyClass, _debug_val, 0, 
 *                    AP_PARAM_FLAG_INTERNAL_USE_ONLY),
 * @endcode
 */
#define AP_GROUPINFO_FLAGS(name, idx, clazz, element, def, flags)
```

#### AP_GROUPINFO_FRAME

```cpp
/**
 * @brief Declare a parameter with vehicle frame type restrictions
 * 
 * @param name Parameter name string
 * @param idx Group index (0-63)
 * @param clazz Class containing the parameter
 * @param element Class member variable name
 * @param def Default value
 * @param frame_flags Frame type mask (AP_PARAM_FRAME_*)
 * 
 * @details Parameter only visible when specified frame types are active.
 *          Enables vehicle-specific parameter sets within shared libraries.
 * 
 * @code{.cpp}
 * // Example: Helicopter-specific parameter
 * AP_GROUPINFO_FRAME("H_RSC_PWM_MIN", 5, AP_MotorsHeli, _rsc_pwm_min, 1000,
 *                    AP_PARAM_FRAME_HELI),
 * @endcode
 */
#define AP_GROUPINFO_FRAME(name, idx, clazz, element, def, frame_flags)
```

#### AP_GROUPINFO_FLAGS_FRAME

```cpp
/**
 * @brief Declare a parameter with both flags and frame restrictions
 * 
 * @param name Parameter name string
 * @param idx Group index (0-63)
 * @param clazz Class containing the parameter
 * @param element Class member variable name
 * @param def Default value
 * @param flags Behavioral flags
 * @param frame_flags Frame type mask
 * 
 * @details Combines custom behavioral flags with frame type filtering.
 *          Useful for advanced parameter configuration scenarios.
 * 
 * @code{.cpp}
 * // Example: Hidden copter-specific debug parameter
 * AP_GROUPINFO_FLAGS_FRAME("DBG_RATE", 15, FlightMode, _debug_rate, 0,
 *                          AP_PARAM_FLAG_HIDDEN, AP_PARAM_FRAME_COPTER),
 * @endcode
 */
#define AP_GROUPINFO_FLAGS_FRAME(name, idx, clazz, element, def, flags, frame_flags)
```

### Nested Group Macros

These macros handle hierarchical parameter organization with nested groups and subgroups.

#### AP_NESTEDGROUPINFO

```cpp
/**
 * @brief Declare a nested parameter group
 * 
 * @param clazz Class containing nested parameters
 * @param idx Group index (0-63)
 * 
 * @details Creates a nested group entry that includes all parameters
 *          from another class's var_info table without offset adjustment.
 *          Used for inheritance-based parameter organization.
 * 
 * @code{.cpp}
 * // Example: Include base class parameters
 * AP_NESTEDGROUPINFO(AC_PID, 0),
 * @endcode
 */
#define AP_NESTEDGROUPINFO(clazz, idx)
```

#### AP_SUBGROUPINFO

```cpp
/**
 * @brief Declare a subgroup with object member offset
 * 
 * @param element Member object containing parameters
 * @param name Subgroup name prefix
 * @param idx Group index (0-63)
 * @param thisclazz Container class
 * @param elclazz Element class type
 * 
 * @details Creates a subgroup entry for a member object, adjusting
 *          memory offsets to account for object containment.
 * 
 * @code{.cpp}
 * // Example: PID controller subgroup
 * AP_SUBGROUPINFO(pid_controller, "PID_", 5, FlightMode, AC_PID),
 * @endcode
 */
#define AP_SUBGROUPINFO(element, name, idx, thisclazz, elclazz)
```

#### AP_SUBGROUPPTR

```cpp
/**
 * @brief Declare a pointer-based subgroup
 * 
 * @param element Pointer member to parameter object
 * @param name Subgroup name prefix
 * @param idx Group index (0-63)
 * @param thisclazz Container class
 * @param elclazz Pointed-to class type
 * 
 * @details Creates a subgroup entry for a dynamically allocated object.
 *          The object must be allocated before parameter initialization.
 * 
 * @code{.cpp}
 * // Example: Dynamic motor controller
 * AP_SUBGROUPPTR(motors, "MOT_", 10, Copter, AP_Motors),
 * @endcode
 */
#define AP_SUBGROUPPTR(element, name, idx, thisclazz, elclazz)
```

#### AP_SUBGROUPVARPTR

```cpp
/**
 * @brief Declare a pointer-based subgroup with variable info table
 * 
 * @param element Pointer member to parameter object
 * @param name Subgroup name prefix
 * @param idx Group index (0-63)
 * @param thisclazz Container class
 * @param var_info Variable info table pointer
 * 
 * @details Enables dynamic parameter table selection at runtime.
 *          Useful for polymorphic parameter structures.
 * 
 * @code{.cpp}
 * // Example: Dynamic backend with variable parameters
 * AP_SUBGROUPVARPTR(backend, "BACKEND_", 20, System, get_var_info()),
 * @endcode
 */
#define AP_SUBGROUPVARPTR(element, name, idx, thisclazz, var_info)
```

### Vehicle-Level Parameter Macros

These macros are used in the main vehicle parameter table to define top-level parameters and groups.

#### GSCALAR

```cpp
/**
 * @brief Declare a top-level scalar parameter
 * 
 * @param v Parameter variable name (from g structure)
 * @param name Parameter name string
 * @param def Default value
 * 
 * @details Creates a top-level parameter entry for scalar values.
 *          Uses the vehicle's g structure for parameter storage.
 * 
 * @code{.cpp}
 * // Example: Vehicle altitude hold default
 * GSCALAR(rtl_altitude, "RTL_ALT", 15000),
 * @endcode
 */
#define GSCALAR(v, name, def)
```

#### GARRAY

```cpp
/**
 * @brief Declare a top-level array parameter element
 * 
 * @param v Array parameter variable name
 * @param index Array element index
 * @param name Parameter name string
 * @param def Default value
 * 
 * @details Creates individual parameter entries for array elements.
 *          Each array index gets a unique parameter key.
 * 
 * @code{.cpp}
 * // Example: First RC channel trim value
 * GARRAY(channel_trim, 0, "TRIM_CH1", 1500),
 * @endcode
 */
#define GARRAY(v, index, name, def)
```

#### GGROUP

```cpp
/**
 * @brief Declare a top-level parameter group from g structure
 * 
 * @param v Group variable name (from g structure)
 * @param name Group name prefix
 * @param class Group class type
 * 
 * @details Creates a top-level group entry for structured parameters.
 *          The group's var_info table defines internal organization.
 * 
 * @code{.cpp}
 * // Example: PID controller group
 * GGROUP(pid_rate_roll, "RATE_RLL_", AC_PID),
 * @endcode
 */
#define GGROUP(v, name, class)
```

#### GOBJECT

```cpp
/**
 * @brief Declare a top-level object parameter group
 * 
 * @param v Object variable name (from vehicle class)
 * @param name Group name prefix
 * @param class Object class type
 * 
 * @details Creates a top-level group entry for object parameters.
 *          Object exists as direct vehicle class member.
 * 
 * @code{.cpp}
 * // Example: Battery monitor object
 * GOBJECT(battery, "BATT_", AP_BattMonitor),
 * @endcode
 */
#define GOBJECT(v, name, class)
```

#### GOBJECTPTR

```cpp
/**
 * @brief Declare a top-level pointer-based object group
 * 
 * @param v Object pointer variable name
 * @param name Group name prefix
 * @param class Pointed-to class type
 * 
 * @details Creates a top-level group entry for dynamically allocated objects.
 *          Object must be allocated before parameter system initialization.
 * 
 * @code{.cpp}
 * // Example: Dynamic sensor array
 * GOBJECTPTR(rangefinder, "RNGFND_", RangeFinder),
 * @endcode
 */
#define GOBJECTPTR(v, name, class)
```

## Parameter Flags

The parameter system supports various behavioral flags that modify parameter behavior:

### Core Behavioral Flags

```cpp
/**
 * @brief Parameter behavioral control flags
 * 
 * These flags modify how parameters are handled by the system,
 * affecting storage, access, and presentation behavior.
 */

/// Nested offset flag for subgroups that are not subclasses
#define AP_PARAM_FLAG_NESTED_OFFSET (1<<0)

/// Pointer variable flag for dynamically allocated objects  
#define AP_PARAM_FLAG_POINTER       (1<<1)

/// Enable variable allows subtree visibility control
#define AP_PARAM_FLAG_ENABLE        (1<<2)

/// Don't shift index 0 to index 63 (advanced usage)
#define AP_PARAM_FLAG_NO_SHIFT      (1<<3)

/// Variable info is a pointer (dynamic table selection)
#define AP_PARAM_FLAG_INFO_POINTER  (1<<4)

/// Internal use only - visible to GCS but not user-settable
#define AP_PARAM_FLAG_INTERNAL_USE_ONLY (1<<5)

/// Hidden parameter - not included in parameter downloads
#define AP_PARAM_FLAG_HIDDEN        (1<<6)

/// Default value is an offset from base object
#define AP_PARAM_FLAG_DEFAULT_POINTER (1<<7)
```

### Frame Type Flags

```cpp
/**
 * @brief Vehicle frame type filtering flags
 * 
 * These flags enable vehicle-specific parameter visibility,
 * allowing shared libraries to include frame-specific parameters.
 */

/// Multirotor/copter frame types
#define AP_PARAM_FRAME_COPTER       (1<<0)
#define AP_PARAM_FRAME_TRICOPTER    (1<<4)
#define AP_PARAM_FRAME_HELI         (1<<5)

/// Ground vehicle frame type
#define AP_PARAM_FRAME_ROVER        (1<<1)

/// Fixed-wing frame type
#define AP_PARAM_FRAME_PLANE        (1<<2)

/// Underwater vehicle frame type
#define AP_PARAM_FRAME_SUB          (1<<3)

/// Lighter-than-air frame type
#define AP_PARAM_FRAME_BLIMP        (1<<6)
```

## Parameter Organization Examples

### Basic Parameter Group

```cpp
/**
 * @brief Example PID controller parameter group
 * 
 * Demonstrates standard parameter group organization with
 * scalar parameters and appropriate indexing.
 */
class AC_PID {
public:
    // Parameter declarations
    AP_Float _kp;           ///< Proportional gain
    AP_Float _ki;           ///< Integral gain  
    AP_Float _kd;           ///< Derivative gain
    AP_Float _imax;         ///< Integral windup limit
    AP_Int16 _filt_T_hz;    ///< Low-pass filter cutoff
    
    // Parameter table
    static const AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo AC_PID::var_info[] = {
    // @Param: P
    // @DisplayName: PID Proportional Gain
    // @Description: P gain controls the response to current error
    // @Range: 0.000 10.000
    // @Increment: 0.001
    AP_GROUPINFO("P", 0, AC_PID, _kp, 0.0f),
    
    // @Param: I  
    // @DisplayName: PID Integral Gain
    // @Description: I gain controls response to accumulated error
    // @Range: 0.000 1.000
    // @Increment: 0.001
    AP_GROUPINFO("I", 1, AC_PID, _ki, 0.0f),
    
    // @Param: D
    // @DisplayName: PID Derivative Gain  
    // @Description: D gain controls response to rate of change
    // @Range: 0.000 0.100
    // @Increment: 0.001
    AP_GROUPINFO("D", 2, AC_PID, _kd, 0.0f),
    
    // @Param: IMAX
    // @DisplayName: PID Integral Maximum
    // @Description: Maximum integral windup value
    // @Range: 0 4500
    // @Increment: 1
    // @Units: d%
    AP_GROUPINFO("IMAX", 3, AC_PID, _imax, 0.0f),
    
    // @Param: FILT
    // @DisplayName: PID Input Filter
    // @Description: Low-pass filter cutoff frequency
    // @Range: 1 100
    // @Increment: 1  
    // @Units: Hz
    AP_GROUPINFO("FILT", 4, AC_PID, _filt_T_hz, 20),
    
    AP_GROUPEND
};
```

### Hierarchical Parameter Organization

```cpp
/**
 * @brief Example hierarchical parameter structure
 * 
 * Demonstrates nested groups, subgroups, and frame-specific parameters
 * in a flight controller architecture.
 */
class FlightController {
public:
    // Nested controller objects
    AC_PID  pid_roll;          ///< Roll rate controller
    AC_PID  pid_pitch;         ///< Pitch rate controller
    AC_PID  pid_yaw;           ///< Yaw rate controller
    
    // Direct parameters
    AP_Float hover_throttle;    ///< Hover throttle estimate
    AP_Int8  flight_mode;      ///< Default flight mode
    
    // Frame-specific parameters
    AP_Float heli_rsc_ramp;    ///< Helicopter rotor ramp rate
    AP_Int16 plane_airspeed;   ///< Plane cruise airspeed
    
    static const AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo FlightController::var_info[] = {
    // Nested PID controller groups
    AP_SUBGROUPINFO(pid_roll, "ATC_RATE_RLL_", 0, FlightController, AC_PID),
    AP_SUBGROUPINFO(pid_pitch, "ATC_RATE_PIT_", 1, FlightController, AC_PID),  
    AP_SUBGROUPINFO(pid_yaw, "ATC_RATE_YAW_", 2, FlightController, AC_PID),
    
    // Direct flight controller parameters
    // @Param: HOVER_THR
    // @DisplayName: Hover Throttle
    // @Description: Throttle required for hover
    // @Range: 0.1 0.9
    // @Increment: 0.01
    AP_GROUPINFO("HOVER_THR", 10, FlightController, hover_throttle, 0.5f),
    
    // @Param: FLTMODE1
    // @DisplayName: Flight Mode 1
    // @Description: Default flight mode on startup
    // @Values: 0:Stabilize,1:Acro,2:AltHold,3:Auto
    AP_GROUPINFO("FLTMODE1", 11, FlightController, flight_mode, 0),
    
    // Frame-specific parameters
    // @Param: H_RSC_RAMP
    // @DisplayName: Helicopter Rotor Ramp Rate
    // @Description: Rotor acceleration rate in RSC mode
    // @Range: 1 10
    // @Increment: 1
    // @Units: s
    AP_GROUPINFO_FRAME("H_RSC_RAMP", 20, FlightController, heli_rsc_ramp, 
                       3.0f, AP_PARAM_FRAME_HELI),
    
    // @Param: CRUISE_SPEED
    // @DisplayName: Plane Cruise Speed
    // @Description: Target airspeed for cruise flight
    // @Range: 5 50
    // @Increment: 1
    // @Units: m/s
    AP_GROUPINFO_FRAME("CRUISE_SPEED", 21, FlightController, plane_airspeed,
                       12, AP_PARAM_FRAME_PLANE),
    
    AP_GROUPEND
};
```

### Vehicle Parameter Table

```cpp
/**
 * @brief Example vehicle-level parameter table
 * 
 * Demonstrates top-level parameter organization using vehicle-specific
 * macros for scalar parameters and object groups.
 */
class Copter : public AP_Vehicle {
public:
    // Parameter storage structures
    struct {
        AP_Float rtl_altitude;     ///< RTL altitude
        AP_Int8  simple_mode;      ///< Simple mode enable
        AP_Float land_speed;       ///< Landing descent rate
    } g;
    
    // Object instances
    FlightController attitude_control;  ///< Attitude controller
    AP_Motors *motors;                 ///< Motor control object
    
    static const AP_Param::Info var_info[];
};

const AP_Param::Info Copter::var_info[] = {
    // Scalar parameters from g structure
    // @Param: RTL_ALT
    // @DisplayName: RTL Altitude
    // @Description: Altitude for return-to-launch
    // @Range: 200 8000
    // @Increment: 1
    // @Units: cm
    GSCALAR(rtl_altitude, "RTL_ALT", 1500),
    
    // @Param: SIMPLE
    // @DisplayName: Simple Mode Enable
    // @Description: Enable simple flight mode
    // @Values: 0:Disabled,1:Enabled
    GSCALAR(simple_mode, "SIMPLE", 0),
    
    // @Param: LAND_SPEED
    // @DisplayName: Land Speed
    // @Description: Descent rate during landing
    // @Range: 30 200
    // @Increment: 10
    // @Units: cm/s
    GSCALAR(land_speed, "LAND_SPEED", 50.0f),
    
    // Object parameter groups
    GOBJECT(attitude_control, "ATC_", FlightController),
    GOBJECTPTR(motors, "MOT_", AP_Motors),
    
    // Vehicle base class parameters
    PARAM_VEHICLE_INFO,
    
    AP_VAREND
};
```

## Parameter Indexing and Key Management

### Index Organization

Parameters within groups use a hierarchical indexing scheme that supports up to three levels of nesting:

```cpp
/**
 * @brief Parameter indexing scheme
 * 
 * The parameter system uses a hierarchical indexing approach where
 * each level gets 6 bits of index space, allowing 64 parameters
 * per group level.
 */

// Group element calculation for nested parameters
#define AP_GROUP_ELEM_IDX(subgrp_idx, grp_idx) (grp_idx << 6 | subgrp_idx)

// Maximum parameters per group level
static const uint8_t MAX_GROUP_PARAMS = 64;

// Index bit allocation
// Level 1: bits 0-5   (64 parameters)
// Level 2: bits 6-11  (64 parameters) 
// Level 3: bits 12-17 (64 parameters)
```

### Key Assignment

Top-level parameters use persistent keys defined in the vehicle's Parameters enum:

```cpp
/**
 * @brief Example parameter key definitions
 * 
 * Persistent keys ensure parameter storage compatibility
 * across firmware versions and enable migration support.
 */
class Parameters {
public:
    enum {
        k_param_rtl_altitude = 100,     ///< RTL altitude parameter
        k_param_simple_mode,            ///< Simple mode enable
        k_param_attitude_control,       ///< Attitude controller group
        k_param_motors,                 ///< Motor controller group
        k_param_vehicle = 200,          ///< Vehicle base parameters
    };
};
```

## Advanced Features

### Enable Parameters

Parameters can be configured as "enable" parameters that control the visibility of entire parameter subtrees:

```cpp
/**
 * @brief Enable parameter example
 * 
 * When an enable parameter is set to 0, all parameters in its
 * subtree become hidden from the Ground Control Station.
 */

// @Param: ENABLE
// @DisplayName: Feature Enable  
// @Description: Enable this feature and its parameters
// @Values: 0:Disabled,1:Enabled
AP_GROUPINFO_FLAGS("ENABLE", 0, MyFeature, _enable, 0, AP_PARAM_FLAG_ENABLE),

// Dependent parameters (hidden when ENABLE=0)
// @Param: PARAM1
// @DisplayName: Feature Parameter 1
// @Description: Configuration for feature  
AP_GROUPINFO("PARAM1", 1, MyFeature, _param1, 10.0f),
```

### Dynamic Parameter Tables

Advanced applications can use dynamic parameter tables for runtime configuration:

```cpp
/**
 * @brief Dynamic parameter table example
 * 
 * Enables runtime selection of parameter tables based on
 * hardware configuration or operating mode.
 */
class AdaptiveController {
public:
    // Select parameter table based on configuration
    static const AP_Param::GroupInfo* get_var_info() {
        if (hardware_config == ADVANCED) {
            return advanced_var_info;
        }
        return basic_var_info;
    }
    
    static const AP_Param::GroupInfo basic_var_info[];
    static const AP_Param::GroupInfo advanced_var_info[];
};

// Usage in parent class
AP_SUBGROUPVARPTR(controller, "CTRL_", 5, System, 
                  AdaptiveController::get_var_info()),
```

## Best Practices

### Parameter Naming Conventions

- Use descriptive, consistent naming patterns
- Include units in parameter descriptions 
- Group related parameters with common prefixes
- Follow existing ArduPilot naming conventions

### Index Management

- Assign indices sequentially within groups
- Reserve index ranges for related parameters
- Document index assignments in header comments
- Avoid changing indices after release (breaks compatibility)

### Default Value Guidelines

- Choose safe, conservative default values
- Consider typical use cases and hardware ranges
- Document rationale for non-obvious defaults
- Test defaults across supported hardware platforms

### Frame Type Usage

- Use frame type flags sparingly for truly vehicle-specific parameters
- Prefer generic parameters that work across vehicle types
- Document frame type restrictions clearly
- Test parameter visibility with different frame configurations

## Migration and Versioning

The parameter system supports automatic parameter migration when firmware updates change parameter organization:

```cpp
/**
 * @brief Parameter conversion example
 * 
 * Enables automatic migration of parameters when names or
 * organization changes between firmware versions.
 */
static const AP_Param::ConversionInfo conversion_table[] = {
    // Old parameter -> New parameter mapping
    { Parameters::k_param_old_pid_p, 0, AP_PARAM_FLOAT, "ATC_RATE_RLL_P" },
    { Parameters::k_param_old_pid_i, 0, AP_PARAM_FLOAT, "ATC_RATE_RLL_I" },  
    { Parameters::k_param_old_pid_d, 0, AP_PARAM_FLOAT, "ATC_RATE_RLL_D" },
};

// Apply conversions during parameter initialization
AP_Param::convert_old_parameters(conversion_table, ARRAY_SIZE(conversion_table));
```

## Error Handling and Validation

The parameter system includes comprehensive validation and error handling:

- **Range Validation**: Parameters are validated against @Range specifications
- **Type Safety**: Template system prevents type mismatches
- **Memory Protection**: Bounds checking prevents buffer overruns
- **Corruption Detection**: Checksums detect storage corruption
- **Recovery Mechanisms**: Default values used when parameters are corrupted

## Performance Considerations

- Parameter access is optimized for real-time performance
- EEPROM writes are asynchronous to avoid blocking control loops
- Parameter caching minimizes storage access overhead
- Group organization enables efficient bulk operations

## Integration with Ground Control Stations

The parameter declaration system automatically integrates with Ground Control Station software:

- Parameter metadata enables intelligent user interfaces
- @Param tags provide documentation and validation constraints
- Frame type filtering shows only relevant parameters
- Enable parameters provide conditional parameter visibility

This comprehensive parameter declaration API provides the foundation for ArduPilot's flexible and robust parameter management system.