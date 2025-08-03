# AP_Param Integration Guide

This comprehensive guide provides step-by-step instructions for developers on how to integrate the ArduPilot parameter system (AP_Param) into new modules, define parameter groups, and follow established best practices for parameter management.

## Table of Contents

1. [Overview](#overview)
2. [Quick Start Guide](#quick-start-guide)
3. [Parameter Declaration Patterns](#parameter-declaration-patterns)
4. [AP_GROUPINFO Macro Usage](#ap_groupinfo-macro-usage)
5. [Parameter Types and @Param Tag Syntax](#parameter-types-and-param-tag-syntax)
6. [Parameter Validation and Range Checking](#parameter-validation-and-range-checking)
7. [Nested Parameter Groups and Subgroups](#nested-parameter-groups-and-subgroups)
8. [GCS Integration and MAVLink Synchronization](#gcs-integration-and-mavlink-synchronization)
9. [Best Practices](#best-practices)
10. [Troubleshooting Guide](#troubleshooting-guide)
11. [Advanced Topics](#advanced-topics)

## Overview

The ArduPilot parameter system (AP_Param) provides a unified framework for managing configuration parameters that can be:
- Stored persistently in EEPROM/Flash memory
- Modified via Ground Control Station (GCS) interfaces
- Synchronized across MAVLink connections
- Validated for range and type safety
- Documented with standardized metadata

### Key Benefits

- **Persistent Storage**: Parameters survive power cycles and firmware updates
- **Type Safety**: Strongly typed parameter objects prevent configuration errors
- **GCS Integration**: Automatic discovery and editing via Mission Planner, QGroundControl
- **Documentation**: Self-documenting code with @Param tags
- **Validation**: Built-in range checking and validation mechanisms
- **Versioning**: Schema evolution support for firmware upgrades

### Core Architecture

The parameter system consists of three main components:

1. **Parameter Declaration**: Using AP_GROUPINFO macros in header files
2. **Parameter Storage**: Persistent storage in EEPROM with key-based indexing
3. **Parameter Access**: Runtime get/set operations with validation

## Quick Start Guide

### Step 1: Include Required Headers

```cpp
#include <AP_Param/AP_Param.h>
```

### Step 2: Define Parameter Keys (Vehicle-Level)

Add unique parameter keys to your vehicle's `Parameters.h` file:

```cpp
// In ArduCopter/Parameters.h, ArduPlane/Parameters.h, etc.
enum {
    // ... existing parameters
    k_param_my_new_module = 350,  // Choose unique unused key
    // ... more parameters
};
```

### Step 3: Declare Parameters in Your Module

```cpp
// MyModule.h
#include <AP_Param/AP_Param.h>

class MyModule {
public:
    MyModule();
    
    // Parameter declarations
    AP_Float    gain_p;
    AP_Float    gain_i; 
    AP_Float    gain_d;
    AP_Int16    max_output;
    AP_Int8     enable;
    
    // Parameter table - must be public and static
    static const struct AP_Param::GroupInfo var_info[];

private:
    // Private members...
};
```

### Step 4: Define Parameter Table

```cpp
// MyModule.cpp
#include "MyModule.h"

// Parameter table definition
const AP_Param::GroupInfo MyModule::var_info[] = {
    // @Param: GAIN_P
    // @DisplayName: Proportional Gain
    // @Description: Proportional gain for the control loop
    // @Range: 0.1 2.0
    // @Units: 1/s
    // @User: Standard
    AP_GROUPINFO("GAIN_P", 0, MyModule, gain_p, 1.0f),
    
    // @Param: GAIN_I
    // @DisplayName: Integral Gain
    // @Description: Integral gain for the control loop
    // @Range: 0.0 1.0
    // @Units: 1/s^2
    // @User: Advanced
    AP_GROUPINFO("GAIN_I", 1, MyModule, gain_i, 0.5f),
    
    // @Param: GAIN_D
    // @DisplayName: Derivative Gain
    // @Description: Derivative gain for the control loop
    // @Range: 0.0 0.5
    // @Units: s
    // @User: Advanced
    AP_GROUPINFO("GAIN_D", 2, MyModule, gain_d, 0.1f),
    
    // @Param: MAX_OUT
    // @DisplayName: Maximum Output
    // @Description: Maximum output value for the control system
    // @Range: 100 4000
    // @Units: PWM
    // @User: Standard
    AP_GROUPINFO("MAX_OUT", 3, MyModule, max_output, 2000),
    
    // @Param: ENABLE
    // @DisplayName: Module Enable
    // @Description: Enable or disable this module
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("ENABLE", 4, MyModule, enable, 1),
    
    AP_GROUPEND
};

// Constructor
MyModule::MyModule() {
    // Initialize parameter table
    AP_Param::setup_object_defaults(this, var_info);
}
```

### Step 5: Register with Vehicle Parameter System

```cpp
// In vehicle's Parameters.cpp file
#include "MyModule.h"

// Add to vehicle's parameter table
const AP_Param::GroupInfo ParametersG2::var_info[] = {
    // ... existing parameters
    
    // @Group: MYMOD_
    // @Path: ../libraries/MyModule/MyModule.h
    AP_SUBGROUPINFO(my_module, "MYMOD_", 25, ParametersG2, MyModule),
    
    // ... more parameters
    AP_GROUPEND
};
```

## Parameter Declaration Patterns

### Basic Parameter Types

The AP_Param system supports several fundamental parameter types:

```cpp
class MyModule {
public:
    // Floating point parameters (most common)
    AP_Float    gain;           // 32-bit float
    
    // Integer parameters
    AP_Int8     small_int;      // 8-bit signed integer (-128 to 127)
    AP_Int16    medium_int;     // 16-bit signed integer (-32768 to 32767)
    AP_Int32    large_int;      // 32-bit signed integer
    
    // Vector parameters
    AP_Vector3f position;       // 3D vector of floats
    AP_Vector6f matrix_6d;      // 6D vector for advanced applications
    
    // Nested groups (covered in detail later)
    AP_SubGroupParameterData nested_group;
    
    static const struct AP_Param::GroupInfo var_info[];
};
```

### Parameter Naming Conventions

Parameter names must follow ArduPilot conventions for consistency:

```cpp
// CORRECT naming patterns:
AP_GROUPINFO("GAIN_P", 0, MyModule, gain_p, 1.0f),      // Proportional gain
AP_GROUPINFO("FILT_HZ", 1, MyModule, filter_hz, 20.0f), // Filter frequency
AP_GROUPINFO("MAX_VEL", 2, MyModule, max_velocity, 5.0f), // Maximum velocity

// INCORRECT naming patterns (avoid these):
AP_GROUPINFO("gainP", 0, MyModule, gain_p, 1.0f),       // Use underscores, not camelCase
AP_GROUPINFO("gain-p", 1, MyModule, gain_p, 1.0f),      // Avoid hyphens
AP_GROUPINFO("Gain_P", 2, MyModule, gain_p, 1.0f),      // All caps for param names
```

### Parameter Index Management

Each parameter within a group must have a unique index:

```cpp
const AP_Param::GroupInfo MyModule::var_info[] = {
    // Indices must be unique within this group and start from 0
    AP_GROUPINFO("PARAM_A", 0, MyModule, param_a, 1.0f),   // Index 0
    AP_GROUPINFO("PARAM_B", 1, MyModule, param_b, 2.0f),   // Index 1
    AP_GROUPINFO("PARAM_C", 2, MyModule, param_c, 3.0f),   // Index 2
    // Index 3 - reserved for future use
    AP_GROUPINFO("PARAM_D", 4, MyModule, param_d, 4.0f),   // Index 4 (skipping 3 is OK)
    
    AP_GROUPEND  // Always end with AP_GROUPEND
};
```

**Important Notes:**
- Indices must be unique within each parameter group
- Indices can be non-consecutive (gaps are allowed)
- Once assigned, indices should not be changed to maintain EEPROM compatibility
- Maximum index value is 63 for most groups

## AP_GROUPINFO Macro Usage

### Standard AP_GROUPINFO Macros

The parameter system provides several macros for different use cases:

#### AP_GROUPINFO - Basic Parameter Declaration

```cpp
// Syntax: AP_GROUPINFO(name, index, class, element, default_value)
AP_GROUPINFO("GAIN_P", 0, MyModule, gain_p, 1.0f)
```

**Parameters:**
- `name`: Parameter name as it appears in GCS (string literal)
- `index`: Unique index within this parameter group (0-63)
- `class`: Name of the containing class
- `element`: Member variable name in the class
- `default_value`: Default value assigned if parameter not found in EEPROM

#### AP_GROUPINFO_FLAGS - Parameter with Behavior Flags

```cpp
// Advanced parameter with flags
AP_GROUPINFO_FLAGS("DEBUG_LVL", 5, MyModule, debug_level, 0, AP_PARAM_FLAG_ENABLE)
```

**Available Flags:**
- `AP_PARAM_FLAG_ENABLE`: Parameter controls visibility of sub-parameters
- `AP_PARAM_FLAG_INTERNAL_USE_ONLY`: Hidden from GCS, for internal use only
- `AP_PARAM_FLAG_HIDDEN`: Parameter exists but not shown in GCS parameter lists

#### AP_SUBGROUPINFO - Nested Parameter Groups

```cpp
// For nested parameter groups (submodules)
AP_SUBGROUPINFO(sub_module, "SUB_", 10, MyModule, SubModuleClass)
```

### Advanced Macro Examples

#### Parameter Arrays and Vectors

```cpp
class MyModule {
public:
    AP_Vector3f     waypoint_pos;   // 3D position vector
    AP_Float        pid_gains[3];   // Array of PID gains
    
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo MyModule::var_info[] = {
    // Vector parameter (single entry for all 3 components)
    // @Param: WP_POS
    // @DisplayName: Waypoint Position
    // @Description: Target waypoint position in NED frame
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("WP_POS", 0, MyModule, waypoint_pos, Vector3f(0,0,0)),
    
    // Array parameters (separate entries for each element)
    // @Param: PID_P
    // @DisplayName: PID Proportional Gain
    // @Description: Proportional gain for PID controller
    // @Range: 0.1 5.0
    // @User: Standard
    AP_GROUPINFO("PID_P", 1, MyModule, pid_gains[0], 1.0f),
    
    // @Param: PID_I
    // @DisplayName: PID Integral Gain
    // @Description: Integral gain for PID controller
    // @Range: 0.0 2.0
    // @User: Standard
    AP_GROUPINFO("PID_I", 2, MyModule, pid_gains[1], 0.5f),
    
    // @Param: PID_D
    // @DisplayName: PID Derivative Gain
    // @Description: Derivative gain for PID controller
    // @Range: 0.0 1.0
    // @User: Advanced
    AP_GROUPINFO("PID_D", 3, MyModule, pid_gains[2], 0.1f),
    
    AP_GROUPEND
};
```

#### Frame-Type Specific Parameters

```cpp
// Parameters that only apply to specific vehicle frames
const AP_Param::GroupInfo MyModule::var_info[] = {
    // Parameter only visible on multicopter frames
    // @Param: MULTI_GAIN
    // @DisplayName: Multicopter Gain
    // @Description: Gain specific to multicopter operations
    // @Range: 0.5 2.0
    // @User: Standard
    AP_GROUPINFO_FRAME("MULTI_GAIN", 0, MyModule, multi_gain, 1.0f, AP_PARAM_FRAME_COPTER),
    
    // Parameter only visible on fixed-wing frames
    // @Param: PLANE_GAIN
    // @DisplayName: Fixed Wing Gain
    // @Description: Gain specific to fixed-wing operations
    // @Range: 0.1 1.5
    // @User: Standard
    AP_GROUPINFO_FRAME("PLANE_GAIN", 1, MyModule, plane_gain, 0.8f, AP_PARAM_FRAME_PLANE),
    
    AP_GROUPEND
};
```

## Parameter Types and @Param Tag Syntax

### Complete @Param Tag Reference

Each parameter should be documented with comprehensive @Param tags that provide metadata for Ground Control Stations:

```cpp
// @Param: EXAMPLE_PARAM
// @DisplayName: Human Readable Name
// @Description: Detailed description of what this parameter controls
// @Range: 0.1 10.0
// @Increment: 0.1
// @Units: m/s
// @Values: 0:Disabled,1:Enabled,2:Auto
// @Bitmask: 0:EnableX,1:EnableY,2:EnableZ
// @User: Standard
// @Calibration: 1
// @RebootRequired: True
// @Volatile: True
AP_GROUPINFO("EXAMPLE_PARAM", 0, MyModule, example_param, 1.0f),
```

#### Required Tags

**@Param**: Parameter name (must match the first argument to AP_GROUPINFO)
```cpp
// @Param: GAIN_P
AP_GROUPINFO("GAIN_P", 0, MyModule, gain_p, 1.0f),
```

**@DisplayName**: Human-friendly name shown in GCS
```cpp
// @DisplayName: Proportional Gain
```

**@Description**: Detailed explanation of parameter function
```cpp
// @Description: Proportional gain for the attitude control loop. Higher values result in faster response but may cause oscillations.
```

#### Optional Tags

**@Range**: Valid numerical range for the parameter
```cpp
// @Range: 0.1 5.0          // Min: 0.1, Max: 5.0
// @Range: -180 180         // Angle range in degrees
// @Range: 0 1              // Boolean-like range
```

**@Units**: Physical units for the parameter value
```cpp
// @Units: m                // Meters
// @Units: m/s              // Meters per second
// @Units: deg              // Degrees
// @Units: deg/s            // Degrees per second
// @Units: PWM              // PWM microseconds
// @Units: Hz               // Hertz (frequency)
// @Units: s                // Seconds
// @Units: A                // Amperes (current)
// @Units: V                // Volts
// @Units: %                // Percentage
```

**@Values**: Enumerated values for discrete parameters
```cpp
// @Values: 0:Disabled,1:Enabled
// @Values: 0:Manual,1:Stabilize,2:AltHold,3:Auto,4:Guided,5:Loiter,6:RTL,7:Circle,8:Land
// @Values: 1:GPS,2:Baro,3:GPS+Baro
```

**@Bitmask**: Bit field definitions for flag parameters
```cpp
// @Bitmask: 0:EnableX,1:EnableY,2:EnableZ,3:EnableRotation
// @Bitmask: 0:GPS,1:Compass,2:Baro,3:Optical Flow,4:Rangefinder
```

**@User**: Parameter complexity level for GCS filtering
```cpp
// @User: Standard          // Most common parameters
// @User: Advanced          // Advanced tuning parameters
// @User: Developer         // Development and debugging only
```

**@Increment**: Suggested increment value for GCS spinboxes
```cpp
// @Increment: 0.1          // Increment by 0.1 units
// @Increment: 1            // Increment by 1 unit
// @Increment: 50           // Increment by 50 units (e.g., for PWM)
```

**@Calibration**: Indicates parameter requires calibration procedure
```cpp
// @Calibration: 1          // Parameter set during calibration
```

**@RebootRequired**: Parameter change requires system reboot
```cpp
// @RebootRequired: True    // Reboot needed for changes to take effect
```

**@Volatile**: Parameter changes frequently during operation
```cpp
// @Volatile: True          // Parameter updated frequently by code
```

### Parameter Type Examples

#### Floating Point Parameters

```cpp
class FlightController {
public:
    // Standard precision gains
    AP_Float    pitch_rate_p;
    AP_Float    pitch_rate_i;
    AP_Float    pitch_rate_d;
    
    // High precision navigation
    AP_Float    gps_accuracy_threshold;
    
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo FlightController::var_info[] = {
    // @Param: PTCH_RAT_P
    // @DisplayName: Pitch Rate P Gain
    // @Description: Proportional gain for pitch rate controller
    // @Range: 0.08 0.35  
    // @Increment: 0.005
    // @Units: 1/s
    // @User: Standard
    AP_GROUPINFO("PTCH_RAT_P", 0, FlightController, pitch_rate_p, 0.15f),
    
    // @Param: PTCH_RAT_I
    // @DisplayName: Pitch Rate I Gain
    // @Description: Integral gain for pitch rate controller
    // @Range: 0.01 0.6
    // @Increment: 0.01
    // @Units: 1/s^2
    // @User: Standard
    AP_GROUPINFO("PTCH_RAT_I", 1, FlightController, pitch_rate_i, 0.1f),
    
    // @Param: GPS_ACC_THR
    // @DisplayName: GPS Accuracy Threshold
    // @Description: Minimum GPS accuracy required for navigation
    // @Range: 0.5 10.0
    // @Increment: 0.1
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("GPS_ACC_THR", 2, FlightController, gps_accuracy_threshold, 2.5f),
    
    AP_GROUPEND
};
```

#### Integer Parameters

```cpp
class SensorManager {
public:
    AP_Int8     imu_sample_rate_div;    // 8-bit integer (0-255)
    AP_Int16    baro_alt_offset;        // 16-bit integer (-32768 to 32767)
    AP_Int32    gps_update_timeout;     // 32-bit integer
    
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo SensorManager::var_info[] = {
    // @Param: IMU_SMPL_RT
    // @DisplayName: IMU Sample Rate Divider
    // @Description: Divider for IMU sample rate (0=1kHz, 1=500Hz, 2=333Hz, etc.)
    // @Range: 0 10
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("IMU_SMPL_RT", 0, SensorManager, imu_sample_rate_div, 0),
    
    // @Param: BARO_ALT_OFS
    // @DisplayName: Barometer Altitude Offset
    // @Description: Altitude offset applied to barometer readings
    // @Range: -1000 1000
    // @Increment: 1
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("BARO_ALT_OFS", 1, SensorManager, baro_alt_offset, 0),
    
    // @Param: GPS_TIMEOUT
    // @DisplayName: GPS Update Timeout
    // @Description: Time in milliseconds to wait for GPS update before timeout
    // @Range: 500 10000
    // @Increment: 100
    // @Units: ms
    // @User: Advanced
    AP_GROUPINFO("GPS_TIMEOUT", 2, SensorManager, gps_update_timeout, 2000),
    
    AP_GROUPEND
};
```

#### Vector Parameters

```cpp
class NavigationController {
public:
    AP_Vector3f home_position;      // 3D position vector
    AP_Vector3f velocity_limits;    // Maximum velocities in each axis
    
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo NavigationController::var_info[] = {
    // @Param: HOME_POS
    // @DisplayName: Home Position
    // @Description: Home position in NED coordinate frame
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("HOME_POS", 0, NavigationController, home_position, Vector3f(0,0,0)),
    
    // @Param: VEL_LIMITS
    // @DisplayName: Velocity Limits
    // @Description: Maximum velocity limits for North, East, Down axes
    // @Range: 1 20
    // @Units: m/s
    // @User: Standard
    AP_GROUPINFO("VEL_LIMITS", 1, NavigationController, velocity_limits, Vector3f(5,5,3)),
    
    AP_GROUPEND
};
```

#### Enumerated Parameters with Values

```cpp
class FlightModeManager {
public:
    AP_Int8     auto_mode_behavior;
    AP_Int8     rtl_altitude_type;
    
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo FlightModeManager::var_info[] = {
    // @Param: AUTO_BEHAVIOR
    // @DisplayName: Auto Mode Behavior
    // @Description: Behavior when entering auto mode
    // @Values: 0:Resume Mission,1:Restart Mission,2:Hold Position
    // @User: Standard
    AP_GROUPINFO("AUTO_BEHAVIOR", 0, FlightModeManager, auto_mode_behavior, 0),
    
    // @Param: RTL_ALT_TYPE
    // @DisplayName: RTL Altitude Type
    // @Description: How RTL altitude is determined
    // @Values: 0:Current,1:Maximum,2:Specified,3:Terrain
    // @User: Standard
    AP_GROUPINFO("RTL_ALT_TYPE", 1, FlightModeManager, rtl_altitude_type, 1),
    
    AP_GROUPEND
};
```

#### Bitmask Parameters

```cpp
class SystemMonitor {
public:
    AP_Int32    enabled_sensors;
    AP_Int16    logging_bitmask;
    
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo SystemMonitor::var_info[] = {
    // @Param: SENS_ENABLE
    // @DisplayName: Enabled Sensors
    // @Description: Bitmask of enabled sensors for redundancy
    // @Bitmask: 0:GPS1,1:GPS2,2:Compass1,3:Compass2,4:Baro1,5:Baro2,6:IMU1,7:IMU2
    // @User: Advanced
    AP_GROUPINFO("SENS_ENABLE", 0, SystemMonitor, enabled_sensors, 0xFF),
    
    // @Param: LOG_BITMASK
    // @DisplayName: Logging Bitmask
    // @Description: Bitmask of data to include in logs
    // @Bitmask: 0:Attitude,1:GPS,2:Motors,3:RC,4:IMU,5:Mission,6:Camera,7:Mount
    // @User: Standard
    AP_GROUPINFO("LOG_BITMASK", 1, SystemMonitor, logging_bitmask, 0x7F),
    
    AP_GROUPEND
};
```

## Parameter Validation and Range Checking

### Built-in Validation

The AP_Param system provides automatic validation based on @Range tags:

```cpp
class MotorController {
public:
    AP_Float    throttle_min;
    AP_Float    throttle_max;
    AP_Int16    pwm_frequency;
    
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo MotorController::var_info[] = {
    // @Param: THR_MIN
    // @DisplayName: Minimum Throttle
    // @Description: Minimum throttle output value
    // @Range: 0 100
    // @Units: %
    // @User: Standard
    AP_GROUPINFO("THR_MIN", 0, MotorController, throttle_min, 5.0f),
    
    // @Param: THR_MAX
    // @DisplayName: Maximum Throttle
    // @Description: Maximum throttle output value
    // @Range: 0 100
    // @Units: %
    // @User: Standard
    AP_GROUPINFO("THR_MAX", 1, MotorController, throttle_max, 95.0f),
    
    // @Param: PWM_FREQ
    // @DisplayName: PWM Frequency
    // @Description: Motor PWM output frequency
    // @Range: 50 8000
    // @Units: Hz
    // @User: Advanced
    AP_GROUPINFO("PWM_FREQ", 2, MotorController, pwm_frequency, 400),
    
    AP_GROUPEND
};
```

### Custom Validation Functions

For complex validation logic, implement custom validation in your module:

```cpp
class FlightController {
public:
    AP_Float    pid_p_gain;
    AP_Float    pid_i_gain;
    AP_Float    pid_d_gain;
    
    // Validation method called when parameters change
    bool validate_parameters();
    
    static const struct AP_Param::GroupInfo var_info[];
    
private:
    void parameter_changed_callback();
};

bool FlightController::validate_parameters() {
    // Ensure P gain is positive
    if (pid_p_gain < 0.001f) {
        pid_p_gain.set(0.001f);
        return false;
    }
    
    // Ensure I gain doesn't exceed P gain (stability constraint)
    if (pid_i_gain > pid_p_gain * 2.0f) {
        pid_i_gain.set(pid_p_gain * 2.0f);
        return false;
    }
    
    // Warn if D gain is too high relative to P gain
    if (pid_d_gain > pid_p_gain * 0.5f) {
        // Log warning but don't modify
        gcs().send_text(MAV_SEVERITY_WARNING, "FlightController: D gain high relative to P gain");
    }
    
    return true;
}

// Optional: Register for parameter change notifications
void FlightController::parameter_changed_callback() {
    validate_parameters();
    // Recalculate dependent values
    update_control_gains();
}
```

### Range Validation Examples

```cpp
// Percentage ranges (0-100%)
// @Range: 0 100
AP_GROUPINFO("EFFICIENCY", 0, MyModule, efficiency_percent, 85.0f),

// Angle ranges in degrees (-180 to +180)
// @Range: -180 180
AP_GROUPINFO("HEADING", 1, MyModule, target_heading, 0.0f),

// Rate ranges (0 to maximum)
// @Range: 0 500
AP_GROUPINFO("MAX_RATE", 2, MyModule, maximum_rate, 180.0f),

// Frequency ranges (positive only)
// @Range: 0.1 100
AP_GROUPINFO("FILTER_HZ", 3, MyModule, filter_frequency, 20.0f),

// PWM ranges (typical servo/ESC values)
// @Range: 800 2200
AP_GROUPINFO("PWM_MIN", 4, MyModule, pwm_minimum, 1000),

// Time ranges in seconds
// @Range: 0.1 60.0
AP_GROUPINFO("TIMEOUT", 5, MyModule, timeout_seconds, 5.0f),
```

### Validation Best Practices

1. **Always specify @Range tags** for numerical parameters
2. **Use meaningful default values** that represent safe operating conditions
3. **Implement custom validation** for interdependent parameters
4. **Log warnings** for borderline parameter values
5. **Provide clear descriptions** explaining valid ranges and their effects

```cpp
// GOOD: Complete validation and documentation
// @Param: MAX_ACCEL
// @DisplayName: Maximum Acceleration  
// @Description: Maximum acceleration limit in m/s^2. Higher values allow more aggressive maneuvering but may cause instability. Recommended range for most vehicles is 5-15 m/s^2.
// @Range: 1 50
// @Increment: 0.5
// @Units: m/s^2
// @User: Standard
AP_GROUPINFO("MAX_ACCEL", 0, MyModule, max_acceleration, 10.0f),

// POOR: Minimal documentation and validation
// @Param: MAX_ACCEL
// @DisplayName: Max Accel
AP_GROUPINFO("MAX_ACCEL", 0, MyModule, max_acceleration, 10.0f),
```

## Nested Parameter Groups and Subgroups

### Creating Nested Parameter Structures

ArduPilot supports hierarchical parameter organization through nested groups, allowing logical grouping of related parameters:

```cpp
// PID Controller submodule
class PIDController {
public:
    AP_Float    p_gain;
    AP_Float    i_gain;
    AP_Float    d_gain;
    AP_Float    i_max;
    AP_Float    filter_hz;
    
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo PIDController::var_info[] = {
    // @Param: P
    // @DisplayName: Proportional Gain
    // @Description: Proportional gain for PID controller
    // @Range: 0.001 2.0
    // @User: Standard
    AP_GROUPINFO("P", 0, PIDController, p_gain, 0.5f),
    
    // @Param: I
    // @DisplayName: Integral Gain
    // @Description: Integral gain for PID controller
    // @Range: 0.0 1.0
    // @User: Standard
    AP_GROUPINFO("I", 1, PIDController, i_gain, 0.1f),
    
    // @Param: D
    // @DisplayName: Derivative Gain
    // @Description: Derivative gain for PID controller
    // @Range: 0.0 0.5
    // @User: Advanced
    AP_GROUPINFO("D", 2, PIDController, d_gain, 0.05f),
    
    // @Param: IMAX
    // @DisplayName: Integral Maximum
    // @Description: Maximum integral accumulation
    // @Range: 0.0 1.0
    // @User: Advanced
    AP_GROUPINFO("IMAX", 3, PIDController, i_max, 0.3f),
    
    // @Param: FILT_HZ
    // @DisplayName: Filter Frequency
    // @Description: Derivative filter frequency in Hz
    // @Range: 1 100
    // @Units: Hz
    // @User: Advanced
    AP_GROUPINFO("FILT_HZ", 4, PIDController, filter_hz, 20.0f),
    
    AP_GROUPEND
};

// Main flight controller with nested PID controllers
class FlightController {
public:
    PIDController   roll_rate_pid;      // Roll rate PID controller
    PIDController   pitch_rate_pid;     // Pitch rate PID controller
    PIDController   yaw_rate_pid;       // Yaw rate PID controller
    PIDController   altitude_pid;       // Altitude hold PID controller
    
    AP_Float        motor_spin_min;     // Non-nested parameter
    AP_Int16        motor_pwm_type;     // Non-nested parameter
    
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo FlightController::var_info[] = {
    // Nested PID controller groups
    // Parameters will appear as: FLCTRL_RLL_RT_P, FLCTRL_RLL_RT_I, etc.
    
    // @Group: RLL_RT_
    // @Path: PIDController.h
    AP_SUBGROUPINFO(roll_rate_pid, "RLL_RT_", 0, FlightController, PIDController),
    
    // @Group: PTC_RT_
    // @Path: PIDController.h
    AP_SUBGROUPINFO(pitch_rate_pid, "PTC_RT_", 1, FlightController, PIDController),
    
    // @Group: YAW_RT_
    // @Path: PIDController.h
    AP_SUBGROUPINFO(yaw_rate_pid, "YAW_RT_", 2, FlightController, PIDController),
    
    // @Group: ALT_
    // @Path: PIDController.h
    AP_SUBGROUPINFO(altitude_pid, "ALT_", 3, FlightController, PIDController),
    
    // Regular parameters at this level
    // @Param: MOT_SPIN_MIN
    // @DisplayName: Motor Spin Minimum
    // @Description: Minimum motor spin percentage when armed
    // @Range: 0 20
    // @Units: %
    // @User: Standard
    AP_GROUPINFO("MOT_SPIN_MIN", 4, FlightController, motor_spin_min, 5.0f),
    
    // @Param: MOT_PWM_TYPE
    // @DisplayName: Motor PWM Type
    // @Description: Motor PWM output type
    // @Values: 0:Normal,1:OneShot,2:DShot150,3:DShot300,4:DShot600,5:DShot1200
    // @User: Advanced
    AP_GROUPINFO("MOT_PWM_TYPE", 5, FlightController, motor_pwm_type, 0),
    
    AP_GROUPEND
};
```

### Multi-Level Nesting

You can create multiple levels of nesting for complex system hierarchies:

```cpp
// Level 3: Individual sensor
class GPSSensor {
public:
    AP_Int8     type;
    AP_Float    accuracy_threshold;
    
    static const struct AP_Param::GroupInfo var_info[];
};

// Level 2: Sensor group  
class NavigationSensors {
public:
    GPSSensor   gps_primary;
    GPSSensor   gps_secondary;
    AP_Int8     gps_auto_switch;
    
    static const struct AP_Param::GroupInfo var_info[];
};

// Level 1: Main navigation system
class NavigationSystem {
public:
    NavigationSensors   sensors;
    AP_Float           position_accuracy_req;
    
    static const struct AP_Param::GroupInfo var_info[];
};

// Implementation of nested groups
const AP_Param::GroupInfo GPSSensor::var_info[] = {
    // @Param: TYPE
    // @DisplayName: GPS Type
    // @Description: GPS receiver type
    // @Values: 0:None,1:UBLOX,2:NMEA,3:SiRF,4:HIL
    // @User: Advanced
    AP_GROUPINFO("TYPE", 0, GPSSensor, type, 1),
    
    // @Param: ACC_THR
    // @DisplayName: Accuracy Threshold
    // @Description: Required GPS accuracy in meters
    // @Range: 0.5 10.0
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("ACC_THR", 1, GPSSensor, accuracy_threshold, 2.5f),
    
    AP_GROUPEND
};

const AP_Param::GroupInfo NavigationSensors::var_info[] = {
    // @Group: GPS1_
    // @Path: GPSSensor.h
    AP_SUBGROUPINFO(gps_primary, "GPS1_", 0, NavigationSensors, GPSSensor),
    
    // @Group: GPS2_
    // @Path: GPSSensor.h  
    AP_SUBGROUPINFO(gps_secondary, "GPS2_", 1, NavigationSensors, GPSSensor),
    
    // @Param: GPS_AUTO_SW
    // @DisplayName: GPS Auto Switch
    // @Description: Enable automatic GPS switching
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("GPS_AUTO_SW", 2, NavigationSensors, gps_auto_switch, 1),
    
    AP_GROUPEND
};

const AP_Param::GroupInfo NavigationSystem::var_info[] = {
    // @Group: SENS_
    // @Path: NavigationSensors.h
    AP_SUBGROUPINFO(sensors, "SENS_", 0, NavigationSystem, NavigationSensors),
    
    // @Param: POS_ACC_REQ
    // @DisplayName: Position Accuracy Required
    // @Description: Required position accuracy for navigation
    // @Range: 1.0 20.0
    // @Units: m
    // @User: Standard
    AP_GROUPINFO("POS_ACC_REQ", 1, NavigationSystem, position_accuracy_req, 5.0f),
    
    AP_GROUPEND
};

// Final parameter names will be:
// NAV_SENS_GPS1_TYPE
// NAV_SENS_GPS1_ACC_THR
// NAV_SENS_GPS2_TYPE
// NAV_SENS_GPS2_ACC_THR
// NAV_SENS_GPS_AUTO_SW
// NAV_POS_ACC_REQ
```

### Dynamic Parameter Groups

For systems that need runtime-configurable parameter groups:

```cpp
#include <AP_Param/AP_Param_Dynamic.h>

class MultiInstanceController {
public:
    // Dynamic array of PID controllers
    static const uint8_t MAX_INSTANCES = 6;
    
    struct Instance {
        AP_Float    p_gain;
        AP_Float    i_gain;
        AP_Float    d_gain;
        AP_Int8     enabled;
    };
    
    Instance instances[MAX_INSTANCES];
    AP_Int8  num_instances;
    
    static const struct AP_Param::GroupInfo var_info[];
    
private:
    void setup_dynamic_parameters();
};

const AP_Param::GroupInfo MultiInstanceController::var_info[] = {
    // @Param: NUM_INST
    // @DisplayName: Number of Instances
    // @Description: Number of active controller instances
    // @Range: 1 6
    // @User: Advanced
    AP_GROUPINFO("NUM_INST", 0, MultiInstanceController, num_instances, 1),
    
    // Dynamic instance parameters are set up programmatically
    AP_GROUPEND
};

void MultiInstanceController::setup_dynamic_parameters() {
    // This would typically be called during initialization
    for (uint8_t i = 0; i < num_instances; i++) {
        char prefix[16];
        snprintf(prefix, sizeof(prefix), "INST%u_", (unsigned)i+1);
        
        // Register dynamic parameter group for this instance
        // (Advanced topic - requires additional framework support)
    }
}
```

### Parameter Group Best Practices

1. **Use meaningful group prefixes** that clearly indicate the subsystem
2. **Keep nesting depth reasonable** (typically 2-3 levels maximum)
3. **Document @Group and @Path tags** correctly for automatic documentation generation
4. **Use consistent naming conventions** across nested groups
5. **Consider parameter name length limits** (total parameter name should be ≤ 16 characters)

```cpp
// GOOD: Clear hierarchy and naming
// @Group: STAB_
// @Path: AttitudeController.h
AP_SUBGROUPINFO(attitude_controller, "STAB_", 0, FlightController, AttitudeController),

// Parameters appear as: FLCTRL_STAB_P, FLCTRL_STAB_I, etc.

// POOR: Unclear or overly long naming
// @Group: ATTITUDE_CONTROLLER_
// @Path: AttitudeController.h  
AP_SUBGROUPINFO(attitude_controller, "ATTITUDE_CONTROLLER_", 0, FlightController, AttitudeController),

// Results in overly long parameter names that may be truncated
```

## GCS Integration and MAVLink Synchronization

### Automatic Parameter Discovery

The ArduPilot parameter system automatically integrates with Ground Control Stations through the MAVLink protocol. Parameters declared with proper @Param tags are automatically discoverable and editable in GCS software.

#### Parameter List Request Handling

```cpp
// The system automatically handles these MAVLink messages:
// - PARAM_REQUEST_LIST: Requests all parameters
// - PARAM_REQUEST_READ: Requests specific parameter
// - PARAM_SET: Sets parameter value
// - PARAM_VALUE: Returns parameter value

class MyModule {
public:
    AP_Float    control_gain;
    
    static const struct AP_Param::GroupInfo var_info[];
    
    // Optional: Custom parameter change handler
    void handle_param_change();
};

const AP_Param::GroupInfo MyModule::var_info[] = {
    // @Param: CTRL_GAIN
    // @DisplayName: Control Gain
    // @Description: Main control loop gain parameter
    // @Range: 0.1 5.0
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("CTRL_GAIN", 0, MyModule, control_gain, 1.0f),
    
    AP_GROUPEND
};

// Optional: Handle parameter changes
void MyModule::handle_param_change() {
    // Called automatically when parameter changes via GCS
    gcs().send_text(MAV_SEVERITY_INFO, "MyModule: Control gain updated to %.2f", 
                    (double)control_gain.get());
    
    // Recalculate dependent values
    update_control_system();
}
```

### Parameter Metadata for GCS Display

The @Param tags provide rich metadata that Ground Control Stations use for user interface generation:

```cpp
// Complete metadata example for optimal GCS integration
const AP_Param::GroupInfo FlightController::var_info[] = {
    // @Param: ANGLE_MAX
    // @DisplayName: Maximum Tilt Angle
    // @Description: Maximum lean angle in all flight modes except ACRO. Increase for more aggressive flying, decrease for smoother flight.
    // @Range: 1000 8000
    // @Increment: 100
    // @Units: cdeg
    // @User: Standard
    // @Values: 1000:10deg,1500:15deg,2000:20deg,2500:25deg,3000:30deg,4500:45deg
    AP_GROUPINFO("ANGLE_MAX", 0, FlightController, angle_max, 4500),
    
    // @Param: PILOT_ACCEL_Z
    // @DisplayName: Pilot Vertical Acceleration
    // @Description: Maximum vertical acceleration in cm/s/s while in Altitude Hold or Loiter mode
    // @Range: 50 500
    // @Increment: 10
    // @Units: cm/s/s
    // @User: Standard
    AP_GROUPINFO("PILOT_ACCEL_Z", 1, FlightController, pilot_accel_z, 250),
    
    // @Param: PILOT_THR_BHV
    // @DisplayName: Pilot Throttle Behavior
    // @Description: Behavior of throttle stick in altitude controlled modes
    // @Values: 0:Feedback from mid stick,1:High throttle cancels landing,2:RC_FEEL_RP also controls throttle
    // @User: Standard
    AP_GROUPINFO("PILOT_THR_BHV", 2, FlightController, pilot_throttle_behavior, 0),
    
    AP_GROUPEND
};
```

### GCS Integration Features

#### Parameter Grouping in GCS

Ground Control Stations use parameter prefixes to organize parameters into logical groups:

```cpp
// Parameters with the same prefix are grouped together in GCS
const AP_Param::GroupInfo MotorController::var_info[] = {
    // All these parameters appear under "MOT_" group in GCS
    // @Param: SPIN_MIN
    AP_GROUPINFO("SPIN_MIN", 0, MotorController, spin_min, 5.0f),
    
    // @Param: SPIN_MAX  
    AP_GROUPINFO("SPIN_MAX", 1, MotorController, spin_max, 95.0f),
    
    // @Param: SPIN_ARM
    AP_GROUPINFO("SPIN_ARM", 2, MotorController, spin_armed, 10.0f),
    
    // @Param: PWM_TYPE
    AP_GROUPINFO("PWM_TYPE", 3, MotorController, pwm_type, 0),
    
    AP_GROUPEND
};

// In vehicle parameter table - establishes "MOT_" prefix
// @Group: MOT_
// @Path: ../libraries/MotorController/MotorController.h
AP_SUBGROUPINFO(motor_controller, "MOT_", 15, ParametersG2, MotorController),
```

#### Parameter Search and Filtering

GCS software can filter parameters based on @User tags:

```cpp
// @User: Standard - Shown in basic parameter view
AP_GROUPINFO("BASIC_GAIN", 0, MyModule, basic_gain, 1.0f),

// @User: Advanced - Shown only in advanced parameter view
AP_GROUPINFO("ADV_FILTER", 1, MyModule, advanced_filter, 20.0f),

// @User: Developer - Shown only in developer mode
AP_GROUPINFO("DBG_LEVEL", 2, MyModule, debug_level, 0),
```

### Parameter File Import/Export

Ground Control Stations can save and load parameter files for backup and configuration management:

```cpp
// Parameters are saved in .param files with this format:
// PARAMETER_NAME,VALUE

// Example .param file content:
/*
MOT_SPIN_MIN,5.0
MOT_SPIN_MAX,95.0
MOT_PWM_TYPE,0
ANGLE_MAX,4500
PILOT_ACCEL_Z,250
*/

// The parameter system automatically handles:
// 1. Loading parameters from .param files during initialization
// 2. Exporting current parameters to files via GCS requests
// 3. Validating parameter values during import
// 4. Handling missing or invalid parameters gracefully
```

### Real-time Parameter Updates

Parameters can be modified in real-time during flight with immediate effect:

```cpp
class FlightController {
private:
    // Cache for frequently accessed parameters
    float cached_angle_max;
    uint32_t last_param_update;
    
public:
    AP_Float angle_max;
    
    void update_parameters() {
        // Check if parameters have been updated via GCS
        uint32_t param_time = angle_max.last_update_time();
        if (param_time != last_param_update) {
            last_param_update = param_time;
            cached_angle_max = angle_max.get();
            
            // Apply parameter change immediately
            update_angle_limits();
            
            // Log parameter change
            gcs().send_text(MAV_SEVERITY_INFO, 
                          "FlightController: Angle max updated to %.0f cdeg", 
                          (double)cached_angle_max);
        }
    }
    
    void update_angle_limits() {
        // Apply new angle limits to control system
        set_angle_max_cd(cached_angle_max);
    }
};
```

### MAVLink Parameter Protocol Details

The parameter system implements the full MAVLink parameter protocol:

```cpp
// MAVLink messages automatically handled by AP_Param:

// PARAM_REQUEST_LIST - Request all parameters
// - Triggers transmission of all parameters to GCS
// - Includes parameter count and metadata

// PARAM_REQUEST_READ - Request specific parameter by name or index
// - Returns PARAM_VALUE message with current value
// - Includes parameter type and metadata

// PARAM_SET - Set parameter value
// - Validates parameter name and value
// - Returns PARAM_VALUE message confirming new value
// - Triggers parameter change callbacks

// PARAM_VALUE - Parameter value message (response)
// - Contains parameter name, value, type, count, index
// - Sent in response to requests or after parameter changes

// Example parameter change sequence:
// 1. GCS sends PARAM_SET with name="MOT_SPIN_MIN", value=8.0
// 2. ArduPilot validates parameter exists and value is in range
// 3. ArduPilot updates parameter value in memory and EEPROM
// 4. ArduPilot sends PARAM_VALUE confirming new value
// 5. Parameter change callback is triggered (if registered)
```

### Parameter Synchronization Best Practices

1. **Use descriptive parameter names** that clearly indicate function
2. **Provide comprehensive @Description tags** for GCS tooltip display
3. **Set appropriate @User levels** to avoid overwhelming basic users
4. **Include @Units tags** for all physical quantities
5. **Use @Values tags** for enumerated parameters to provide GCS dropdown menus
6. **Test parameter changes** in GCS to verify proper synchronization

```cpp
// EXCELLENT GCS integration example:
// @Param: WP_SPEED
// @DisplayName: Waypoint Speed
// @Description: Maximum speed between waypoints in m/s. Higher values reduce flight time but may overshoot waypoints. Set to 0 to use default speed calculation.
// @Range: 0 50
// @Increment: 0.5
// @Units: m/s
// @User: Standard
// @Values: 0:Auto,5:Slow,10:Normal,15:Fast,20:Very Fast
AP_GROUPINFO("WP_SPEED", 0, Navigator, waypoint_speed, 10.0f),

// POOR GCS integration example:
// @Param: WP_SPEED
AP_GROUPINFO("WP_SPEED", 0, Navigator, waypoint_speed, 10.0f),
```

## Best Practices

### Parameter Naming Guidelines

#### Naming Conventions

Follow established ArduPilot naming patterns for consistency:

```cpp
// CORRECT naming patterns:
"GAIN_P"        // Proportional gain
"FILT_HZ"       // Filter frequency  
"MAX_VEL"       // Maximum velocity
"MIN_ALT"       // Minimum altitude
"TRIM_ROLL"     // Roll trim
"OFFSET_X"      // X-axis offset
"THR_MAX"       // Throttle maximum
"PWM_MIN"       // PWM minimum

// INCORRECT naming patterns:
"gainP"         // Use underscores, not camelCase
"gain-p"        // Avoid hyphens
"Gain_P"        // Use all caps
"P_GAIN"        // Put descriptive part first
"GAIN_PROP"     // Use standard abbreviations (P not PROP)
```

#### Parameter Name Length Limits

Keep parameter names within ArduPilot's constraints:

```cpp
// Maximum parameter name length is 16 characters including prefix
// If vehicle prefix is "COPTER_" (7 chars), parameter name can be 9 chars max

// GOOD: Total length = 7 + 8 = 15 characters
"GAIN_MAX"      // With prefix: "COPTER_GAIN_MAX" 

// BAD: Total length = 7 + 12 = 19 characters (too long)
"GAIN_MAXIMUM"  // With prefix: "COPTER_GAIN_MAXIMUM"

// For nested groups, consider the full parameter path:
// COPTER_STAB_ROLL_P  (total: 18 chars - may be truncated)
// COPTER_STAB_R_P     (total: 15 chars - better)
```

### Code Organization

#### Header File Structure

Organize parameter declarations clearly in header files:

```cpp
// MyModule.h
#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_Common/AP_Common.h>

class MyModule {
public:
    MyModule();
    
    // Constructor and main methods
    void init();
    void update();
    
    // Parameter access methods
    float get_control_gain() const { return control_gain; }
    bool is_enabled() const { return enable > 0; }
    
    // Public parameters (can be accessed directly)
    AP_Float    control_gain;
    AP_Float    filter_frequency;
    AP_Int16    output_max;
    AP_Int8     enable;
    
    // Parameter table - must be public and static
    static const struct AP_Param::GroupInfo var_info[];

private:
    // Private member variables
    uint32_t last_update_ms;
    float filtered_output;
    
    // Private methods
    void apply_parameters();
    void validate_settings();
};
```

#### Implementation File Structure

```cpp
// MyModule.cpp
#include "MyModule.h"
#include <GCS_MAVLink/GCS.h>

// Parameter table definition (place at top of file)
const AP_Param::GroupInfo MyModule::var_info[] = {
    // @Param: CTRL_GAIN
    // @DisplayName: Control Gain
    // @Description: Primary control loop gain
    // @Range: 0.1 5.0
    // @User: Standard
    AP_GROUPINFO("CTRL_GAIN", 0, MyModule, control_gain, 1.0f),
    
    // @Param: FILT_HZ
    // @DisplayName: Filter Frequency
    // @Description: Low-pass filter frequency in Hz
    // @Range: 1 100
    // @Units: Hz
    // @User: Advanced
    AP_GROUPINFO("FILT_HZ", 1, MyModule, filter_frequency, 20.0f),
    
    // @Param: OUT_MAX
    // @DisplayName: Output Maximum
    // @Description: Maximum output value
    // @Range: 100 4000
    // @Units: PWM
    // @User: Standard
    AP_GROUPINFO("OUT_MAX", 2, MyModule, output_max, 2000),
    
    // @Param: ENABLE
    // @DisplayName: Enable Module
    // @Description: Enable or disable this module
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("ENABLE", 3, MyModule, enable, 1),
    
    AP_GROUPEND
};

// Constructor
MyModule::MyModule() :
    last_update_ms(0),
    filtered_output(0.0f)
{
    // Setup parameter defaults
    AP_Param::setup_object_defaults(this, var_info);
}

void MyModule::init() {
    // Initialize module
    apply_parameters();
    validate_settings();
}

void MyModule::update() {
    // Main update loop
    if (enable <= 0) {
        return;  // Module disabled
    }
    
    // Update logic here...
}

void MyModule::apply_parameters() {
    // Apply parameter changes
    // This method called when parameters change
}

void MyModule::validate_settings() {
    // Validate parameter combinations
    if (control_gain < 0.1f) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "MyModule: Control gain too low, setting to minimum");
        control_gain.set(0.1f);
    }
}
```

### Performance Optimization

#### Parameter Access Patterns

Optimize parameter access for real-time performance:

```cpp
class HighFrequencyController {
private:
    // Cache frequently accessed parameters
    float cached_gain_p;
    float cached_gain_i;
    float cached_gain_d;
    uint32_t param_update_time;
    
public:
    AP_Float gain_p;
    AP_Float gain_i;
    AP_Float gain_d;
    
    void update_1000hz() {
        // High-frequency loop - use cached values
        float output = calculate_pid(cached_gain_p, cached_gain_i, cached_gain_d);
        set_motor_output(output);
    }
    
    void update_50hz() {
        // Medium-frequency loop - check for parameter updates
        uint32_t current_time = AP_HAL::millis();
        if (current_time - param_update_time > 20) {  // Check every 20ms
            param_update_time = current_time;
            
            // Update cache only if parameters changed
            if (gain_p.configured_in_storage() || gain_p.changed()) {
                cached_gain_p = gain_p.get();
            }
            if (gain_i.configured_in_storage() || gain_i.changed()) {
                cached_gain_i = gain_i.get();
            }
            if (gain_d.configured_in_storage() || gain_d.changed()) {
                cached_gain_d = gain_d.get();
            }
        }
    }
};
```

#### Memory Usage Optimization

```cpp
// GOOD: Appropriate parameter types for value ranges
AP_Int8     enable;          // 0-1 values (1 byte)
AP_Int8     mode_selection;  // 0-10 values (1 byte)
AP_Int16    pwm_output;      // 1000-2000 values (2 bytes)
AP_Float    gain_value;      // Fractional values (4 bytes)

// POOR: Oversized parameter types
AP_Int32    enable;          // 0-1 values in 4-byte int (wasteful)
AP_Float    mode_selection;  // Integer values in float (wasteful)
```

### Documentation Standards

#### Complete Documentation Example

```cpp
const AP_Param::GroupInfo FlightController::var_info[] = {
    // @Param: ANGLE_MAX
    // @DisplayName: Maximum Tilt Angle
    // @Description: Maximum lean angle in Stabilize, AltHold, and Loiter modes. Increase this value to allow more aggressive flying in all modes. Decrease for gentler flight characteristics.
    // @Range: 1000 8000
    // @Increment: 100
    // @Units: cdeg
    // @User: Standard
    // @Values: 1000:10 degrees,1500:15 degrees,2000:20 degrees,2500:25 degrees,3000:30 degrees,4500:45 degrees
    AP_GROUPINFO("ANGLE_MAX", 0, FlightController, angle_max, 4500),
    
    // @Param: ACRO_YAW_P
    // @DisplayName: Acro Yaw P gain
    // @Description: Rate at which pilot yaw input is converted to desired yaw rate in ACRO mode. Higher values mean faster response but may lead to oscillations
    // @Range: 1 10
    // @Increment: 0.1
    // @Units: 1/s
    // @User: Standard
    AP_GROUPINFO("ACRO_YAW_P", 1, FlightController, acro_yaw_p, 4.5f),
    
    AP_GROUPEND
};
```

#### Documentation Checklist

For each parameter, ensure you have:

- [ ] **@Param**: Exact parameter name matching AP_GROUPINFO
- [ ] **@DisplayName**: Clear, human-readable name
- [ ] **@Description**: Detailed explanation of function and effects
- [ ] **@Range**: Valid minimum and maximum values
- [ ] **@Units**: Physical units where applicable
- [ ] **@User**: Appropriate complexity level (Standard/Advanced/Developer)
- [ ] **@Values**: Enumerated values for discrete parameters
- [ ] **@Increment**: Suggested increment for GCS spinboxes
- [ ] **@Bitmask**: Bit definitions for flag parameters

### Version Compatibility

#### Parameter Schema Evolution

Plan for parameter changes across firmware versions:

```cpp
// Version 1.0 parameters
const AP_Param::GroupInfo MyModule::var_info[] = {
    AP_GROUPINFO("OLD_PARAM", 0, MyModule, old_parameter, 1.0f),
    AP_GROUPEND
};

// Version 2.0 parameters - add new parameter
const AP_Param::GroupInfo MyModule::var_info[] = {
    AP_GROUPINFO("OLD_PARAM", 0, MyModule, old_parameter, 1.0f),    // Keep existing
    AP_GROUPINFO("NEW_PARAM", 1, MyModule, new_parameter, 2.0f),    // Add new
    AP_GROUPEND
};

// Version 3.0 parameters - replace old parameter
const AP_Param::GroupInfo MyModule::var_info[] = {
    // Don't remove old parameter immediately - mark as deprecated
    // @Param: OLD_PARAM
    // @DisplayName: Old Parameter (Deprecated)
    // @Description: This parameter is deprecated. Use NEW_PARAM instead.
    // @User: Developer
    AP_GROUPINFO("OLD_PARAM", 0, MyModule, old_parameter, 1.0f),
    
    AP_GROUPINFO("NEW_PARAM", 1, MyModule, new_parameter, 2.0f),
    AP_GROUPEND
};

// Handle parameter migration in constructor
MyModule::MyModule() {
    AP_Param::setup_object_defaults(this, var_info);
    
    // Migrate old parameter to new parameter if old one is set
    if (old_parameter.configured_in_storage()) {
        if (!new_parameter.configured_in_storage()) {
            new_parameter.set(old_parameter.get() * 2.0f);  // Convert value
            new_parameter.save();
            gcs().send_text(MAV_SEVERITY_INFO, 
                          "MyModule: Migrated OLD_PARAM to NEW_PARAM");
        }
    }
}
```

## Troubleshooting Guide

### Common Integration Issues

#### Issue 1: Parameter Not Appearing in GCS

**Symptoms:**
- Parameter defined in code but not visible in Ground Control Station
- PARAM_REQUEST_LIST doesn't include the parameter

**Possible Causes:**
1. Parameter not registered with vehicle parameter system
2. Missing AP_GROUPEND in parameter table
3. Incorrect parameter table registration
4. Parameter index conflicts

**Solutions:**

```cpp
// Check 1: Ensure parameter table is properly terminated
const AP_Param::GroupInfo MyModule::var_info[] = {
    AP_GROUPINFO("TEST_PARAM", 0, MyModule, test_param, 1.0f),
    // Must end with AP_GROUPEND
    AP_GROUPEND  // <- Make sure this is present
};

// Check 2: Ensure module is registered in vehicle parameters
// In vehicle's ParametersG2 or similar:
// @Group: MYMOD_
// @Path: ../libraries/MyModule/MyModule.h  
AP_SUBGROUPINFO(my_module, "MYMOD_", 25, ParametersG2, MyModule),  // <- Check this exists

// Check 3: Verify constructor calls setup_object_defaults
MyModule::MyModule() {
    AP_Param::setup_object_defaults(this, var_info);  // <- Must be called
}

// Check 4: Check for index conflicts within parameter group
const AP_Param::GroupInfo MyModule::var_info[] = {
    AP_GROUPINFO("PARAM_A", 0, MyModule, param_a, 1.0f),  // Index 0
    AP_GROUPINFO("PARAM_B", 0, MyModule, param_b, 2.0f),  // ERROR: Index 0 used twice!
    AP_GROUPEND
};
```

#### Issue 2: Parameter Values Not Persisting

**Symptoms:**
- Parameter changes don't survive power cycles
- Parameter resets to default value after reboot

**Possible Causes:**
1. EEPROM/Storage system not initialized
2. Parameter not being saved to storage
3. Storage corruption or insufficient space
4. Parameter being overwritten during initialization

**Solutions:**

```cpp
// Check 1: Verify storage system initialization
void MyModule::init() {
    // Ensure storage is ready before accessing parameters
    if (!AP::storage().healthy()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "MyModule: Storage not healthy");
        return;
    }
    
    // Load parameters from storage
    load_parameters();
}

// Check 2: Explicitly save critical parameters
void MyModule::set_important_parameter(float value) {
    important_param.set(value);
    important_param.save();  // Force immediate save
    gcs().send_text(MAV_SEVERITY_INFO, "MyModule: Parameter saved");
}

// Check 3: Check storage space usage
void MyModule::check_storage_health() {
    if (AP::storage().get_free_space() < 100) {  // Less than 100 bytes free
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "MyModule: Low storage space, parameters may not save");
    }
}

// Check 4: Avoid overwriting parameters during init
MyModule::MyModule() {
    AP_Param::setup_object_defaults(this, var_info);
    
    // DON'T do this - overwrites stored values:
    // important_param.set(1.0f);
    
    // DO this instead - only set if not configured:
    if (!important_param.configured_in_storage()) {
        important_param.set(1.0f);
    }
}
```

#### Issue 3: Parameter Range Validation Not Working

**Symptoms:**
- GCS allows setting parameter values outside specified @Range
- Invalid parameter values cause system instability

**Possible Causes:**
1. @Range tag syntax errors
2. Parameter type mismatch with range values
3. Missing parameter validation in code
4. GCS not respecting range metadata

**Solutions:**

```cpp
// Check 1: Correct @Range syntax
// CORRECT:
// @Range: 0.1 5.0
AP_GROUPINFO("GAIN", 0, MyModule, gain, 1.0f),

// INCORRECT:
// @Range: 0.1-5.0        // Wrong format
// @Range: 0.1 to 5.0     // Wrong format
// @Range: 0.1, 5.0       // Wrong format

// Check 2: Implement runtime validation
void MyModule::update() {
    // Validate parameters before use
    if (gain < 0.1f || gain > 5.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "MyModule: Gain %.2f out of range, clamping", 
                       (double)gain.get());
        gain.set(CLAMP(gain.get(), 0.1f, 5.0f));
        gain.save();
    }
}

// Check 3: Parameter change callback with validation
class MyModule {
    void param_change_callback() {
        // Called when parameter changes via GCS
        validate_all_parameters();
    }
    
    void validate_all_parameters() {
        bool changed = false;
        
        if (gain < 0.1f) {
            gain.set(0.1f);
            changed = true;
        }
        if (gain > 5.0f) {
            gain.set(5.0f);
            changed = true;
        }
        
        if (changed) {
            gain.save();
            gcs().send_text(MAV_SEVERITY_INFO, "MyModule: Parameters validated");
        }
    }
};
```

#### Issue 4: Parameter Names Too Long or Truncated

**Symptoms:**
- Parameter names appear truncated in GCS
- Parameters not accessible due to name length issues

**Solutions:**

```cpp
// Check parameter name length limits
// Total parameter name = Vehicle prefix + Group prefix + Parameter name
// Example: "COPTER_" + "MYMOD_" + "VERY_LONG_PARAMETER_NAME"
//          = "COPTER_MYMOD_VERY_LONG_PARAMETER_NAME" (35 chars - too long!)

// GOOD: Short, descriptive names
const AP_Param::GroupInfo MyModule::var_info[] = {
    // Total: "COPTER_MYMOD_GAIN_P" = 18 chars (OK)
    AP_GROUPINFO("GAIN_P", 0, MyModule, gain_p, 1.0f),
    
    // Total: "COPTER_MYMOD_MAX_VEL" = 19 chars (borderline)
    AP_GROUPINFO("MAX_VEL", 1, MyModule, max_velocity, 5.0f),
    
    AP_GROUPEND
};

// BAD: Names too long
const AP_Param::GroupInfo MyModule::var_info[] = {
    // Total: "COPTER_MYMOD_MAXIMUM_VELOCITY_LIMIT" = 33 chars (too long!)
    AP_GROUPINFO("MAXIMUM_VELOCITY_LIMIT", 0, MyModule, max_velocity, 5.0f),
    
    AP_GROUPEND
};

// Use abbreviations when necessary:
// "CTRL" instead of "CONTROL"
// "MAX" instead of "MAXIMUM"  
// "MIN" instead of "MINIMUM"
// "FILT" instead of "FILTER"
// "THR" instead of "THROTTLE"
// "VEL" instead of "VELOCITY"
```

### Debugging Parameter Issues

#### Enable Parameter Debugging

```cpp
// Add to your module for debugging parameter access
class MyModule {
    void debug_parameters() {
        #if AP_PARAM_KEY_DUMP
        // Enable key dumping in AP_Param_config.h
        AP_Param::show_all(hal.console, true);
        #endif
        
        // Manual parameter debugging
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "MyModule param states: gain=%.2f (stored=%d), enable=%d (stored=%d)",
                       (double)gain.get(), (int)gain.configured_in_storage(),
                       (int)enable.get(), (int)enable.configured_in_storage());
    }
};
```

#### Parameter Access Testing

```cpp
// Test parameter access patterns
void MyModule::test_parameter_access() {
    // Test 1: Basic read/write
    float old_value = gain.get();
    gain.set(old_value + 0.1f);
    float new_value = gain.get();
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "Param test: %.2f -> %.2f", (double)old_value, (double)new_value);
    
    // Test 2: Storage operations
    gain.save();
    if (gain.configured_in_storage()) {
        gcs().send_text(MAV_SEVERITY_INFO, "Parameter saved successfully");
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "Parameter save failed");
    }
    
    // Test 3: Parameter metadata
    AP_Param::ParamToken token;
    AP_Param *param = AP_Param::find("MYMOD_GAIN", &token);
    if (param != nullptr) {
        gcs().send_text(MAV_SEVERITY_INFO, "Parameter found in system");
    } else {
        gcs().send_text(MAV_SEVERITY_ERROR, "Parameter not found in system");
    }
}
```

## Advanced Topics

### Dynamic Parameter Management

#### Runtime Parameter Creation

For advanced applications requiring dynamic parameter sets:

```cpp
#if AP_PARAM_DYNAMIC_ENABLED
#include <AP_Param/AP_Param_Dynamic.h>

class DynamicModule {
public:
    // Static parameters
    AP_Int8 num_instances;
    
    // Dynamic parameters created at runtime
    struct DynamicInstance {
        AP_Float gain;
        AP_Int16 output_max;
        AP_Int8  enabled;
    };
    
    static const uint8_t MAX_INSTANCES = 8;
    DynamicInstance* instances[MAX_INSTANCES];
    
    void setup_dynamic_parameters();
    
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo DynamicModule::var_info[] = {
    // @Param: NUM_INST
    // @DisplayName: Number of Instances
    // @Description: Number of dynamic parameter instances to create
    // @Range: 1 8
    // @User: Advanced
    AP_GROUPINFO("NUM_INST", 0, DynamicModule, num_instances, 4),
    
    AP_GROUPEND
};

void DynamicModule::setup_dynamic_parameters() {
    uint8_t count = constrain_int16(num_instances, 1, MAX_INSTANCES);
    
    for (uint8_t i = 0; i < count; i++) {
        // Allocate instance
        instances[i] = new DynamicInstance();
        
        // Create parameter group name
        char group_name[16];
        snprintf(group_name, sizeof(group_name), "INST%u_", (unsigned)(i+1));
        
        // Register dynamic parameter group
        // This requires advanced AP_Param framework support
        AP_Param::register_dynamic_group(instances[i], group_name, i+100);
    }
}
#endif // AP_PARAM_DYNAMIC_ENABLED
```

#### Parameter Conditional Visibility

Create parameters that appear/disappear based on other parameter values:

```cpp
class ConditionalModule {
public:
    AP_Int8     mode_selection;
    AP_Float    basic_gain;
    
    // Advanced parameters only shown when mode > 0
    AP_Float    advanced_gain;
    AP_Float    filter_frequency;
    AP_Int16    debug_level;
    
    static const struct AP_Param::GroupInfo var_info[];
};

const AP_Param::GroupInfo ConditionalModule::var_info[] = {
    // @Param: MODE
    // @DisplayName: Operation Mode
    // @Description: Basic or advanced operation mode
    // @Values: 0:Basic,1:Advanced,2:Expert
    // @User: Standard
    AP_GROUPINFO_FLAGS("MODE", 0, ConditionalModule, mode_selection, 0, AP_PARAM_FLAG_ENABLE),
    
    // Always visible
    // @Param: BASIC_GAIN
    // @DisplayName: Basic Gain
    // @Description: Basic control gain
    // @Range: 0.1 2.0
    // @User: Standard
    AP_GROUPINFO("BASIC_GAIN", 1, ConditionalModule, basic_gain, 1.0f),
    
    // Only visible when MODE > 0 (Advanced or Expert)
    // @Param: ADV_GAIN
    // @DisplayName: Advanced Gain
    // @Description: Advanced control gain (requires Advanced mode)
    // @Range: 0.01 5.0
    // @User: Advanced
    AP_GROUPINFO_FLAGS("ADV_GAIN", 2, ConditionalModule, advanced_gain, 1.5f, 
                       AP_PARAM_FLAG_ENABLE),
    
    // Only visible when MODE > 1 (Expert)
    // @Param: FILT_HZ
    // @DisplayName: Filter Frequency
    // @Description: Filter frequency (requires Expert mode)
    // @Range: 1 100
    // @Units: Hz
    // @User: Developer
    AP_GROUPINFO_FLAGS("FILT_HZ", 3, ConditionalModule, filter_frequency, 20.0f,
                       AP_PARAM_FLAG_ENABLE),
    
    AP_GROUPEND
};
```

### Parameter Scripting Integration

#### Lua Script Parameter Access

ArduPilot's Lua scripting system can access and modify parameters:

```lua
-- Lua script example for parameter manipulation
function update()
    -- Read parameter value
    local gain_value = param:get("MYMOD_GAIN_P")
    if gain_value == nil then
        gcs:send_text(0, "Parameter not found")
        return
    end
    
    -- Modify parameter based on conditions
    if some_condition then
        local new_value = gain_value * 1.1  -- Increase by 10%
        param:set("MYMOD_GAIN_P", new_value)
        gcs:send_text(0, string.format("Updated gain to %.2f", new_value))
    end
    
    return update, 1000  -- Run every 1000ms
end

return update()
```

```cpp
// C++ side - expose parameters to scripting
#if AP_SCRIPTING_ENABLED
class ScriptableModule {
public:
    AP_Float adaptive_gain;
    
    // Method called by Lua scripts
    bool set_adaptive_gain(float value) {
        if (value >= 0.1f && value <= 5.0f) {
            adaptive_gain.set(value);
            return true;
        }
        return false;
    }
    
    float get_adaptive_gain() const {
        return adaptive_gain.get();
    }
    
    static const struct AP_Param::GroupInfo var_info[];
};
#endif
```

### Parameter Performance Analysis

#### Memory Usage Analysis

```cpp
class ParameterProfiler {
public:
    static void analyze_memory_usage() {
        #if AP_PARAM_KEY_DUMP
        // Count total parameters
        uint16_t param_count = 0;
        size_t total_memory = 0;
        
        AP_Param::ParamToken token;
        AP_Param *param;
        
        for (param = AP_Param::first(&token, nullptr); 
             param != nullptr; 
             param = AP_Param::next_scalar(&token, nullptr)) {
            param_count++;
            total_memory += param->get_size();
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, 
                       "Parameter analysis: %u parameters, %u bytes total",
                       (unsigned)param_count, (unsigned)total_memory);
        #endif
    }
    
    static void analyze_access_patterns() {
        // Track parameter access frequency
        static uint32_t last_check = 0;
        static uint32_t access_count = 0;
        
        uint32_t now = AP_HAL::millis();
        if (now - last_check > 10000) {  // Every 10 seconds
            gcs().send_text(MAV_SEVERITY_INFO,
                           "Parameter accesses: %u in last 10s",
                           (unsigned)access_count);
            access_count = 0;
            last_check = now;
        }
        access_count++;
    }
};
```

This comprehensive integration guide provides developers with everything needed to successfully integrate the ArduPilot parameter system into new modules. The examples progress from basic parameter declaration through advanced topics like dynamic parameters and scripting integration, ensuring developers can implement robust, maintainable parameter systems that integrate seamlessly with the broader ArduPilot ecosystem.

Remember to test parameter integration thoroughly using both SITL simulation and actual hardware, and always validate that parameters appear correctly in Ground Control Station software before deploying to production systems.