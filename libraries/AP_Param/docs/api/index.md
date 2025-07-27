# AP_Param API Reference

**Version**: ArduPilot 4.x  
**Module**: libraries/AP_Param  
**Purpose**: Persistent parameter management system for ArduPilot autonomous vehicle control

## Overview

The AP_Param system provides a comprehensive, type-safe parameter management framework for ArduPilot, enabling persistent storage, Ground Control Station integration, and hierarchical parameter organization across all vehicle types. This system manages over 1000+ configurable parameters that control every aspect of autonomous vehicle behavior, from basic PID control gains to complex mission execution parameters.

### Core Architecture

The AP_Param system implements a sophisticated parameter architecture with the following key characteristics:

- **Type Safety**: Template-based parameter classes providing compile-time type checking
- **Persistent Storage**: Automatic EEPROM/Flash storage with checksum validation and wear leveling
- **Hierarchical Organization**: Nested parameter groups supporting complex object relationships
- **MAVLink Integration**: Seamless Ground Control Station parameter access and configuration
- **Vehicle Agnostic**: Single codebase supporting planes, multirotors, rovers, boats, and submarines
- **Real-time Performance**: Optimized for embedded systems with microsecond-level access times

```mermaid
graph TB
    subgraph "AP_Param Architecture"
        A[AP_Param Base Class] --> B[Parameter Storage Engine]
        A --> C[Type System]
        A --> D[GCS Integration]
        
        C --> E[AP_ParamT&lt;Scalar&gt;]
        C --> F[AP_ParamV&lt;Vector&gt;]
        C --> G[AP_Enum&lt;Enum&gt;]
        
        E --> H[AP_Float]
        E --> I[AP_Int8/16/32]
        F --> J[AP_Vector3f]
        G --> K[Vehicle-Specific Enums]
        
        B --> L[EEPROM Storage]
        B --> M[Parameter Validation]
        B --> N[Default Management]
        
        D --> O[MAVLink Protocol]
        D --> P[Parameter Upload/Download]
        D --> Q[Real-time Updates]
    end
```

## Quick Start Guide

### Basic Parameter Declaration

```cpp
// In your class header (.h file)
class MyController {
public:
    // Declare parameter variables
    AP_Float gain_p;
    AP_Float gain_i; 
    AP_Float gain_d;
    AP_Int16 output_limit;
    AP_Enum<control_mode_t> mode;
    
    // Parameter metadata table
    static const AP_Param::GroupInfo var_info[];
};

// In your implementation (.cpp file)
const AP_Param::GroupInfo MyController::var_info[] = {
    AP_GROUPINFO("GAIN_P",    0, MyController, gain_p,     0.5f),
    AP_GROUPINFO("GAIN_I",    1, MyController, gain_i,     0.1f),
    AP_GROUPINFO("GAIN_D",    2, MyController, gain_d,     0.05f),
    AP_GROUPINFO("OUT_LIM",   3, MyController, output_limit, 100),
    AP_GROUPINFO("MODE",      4, MyController, mode,        MODE_MANUAL),
    AP_GROUPEND
};
```

### Parameter Usage Patterns

```cpp
// Reading parameter values
float current_gain = gain_p.get();
if (gain_p > 1.0f) {  // Implicit conversion supported
    // Handle high gain scenario
}

// Setting parameter values
gain_p.set(0.75f);                    // Set in RAM only
gain_p.set_and_save(0.75f);          // Set and persist to EEPROM
gain_p.set_and_notify(0.75f);        // Set and notify GCS

// Conditional saving (only if value changed)
gain_p.set_and_save_ifchanged(new_value);

// Default value management
if (!gain_p.configured()) {
    gain_p.set_default(0.5f);        // Set default if unconfigured
}
```

## Core Concepts

### Parameter Lifecycle

Parameters in the AP_Param system follow a well-defined lifecycle from declaration through persistence:

```mermaid
sequenceDiagram
    participant App as Application Code
    participant Param as AP_Param System
    participant Storage as EEPROM Storage
    participant GCS as Ground Control Station
    
    Note over App,GCS: Parameter Initialization
    App->>Param: setup() - Initialize parameter system
    Param->>Storage: Load existing values from EEPROM
    Storage-->>Param: Parameter data or defaults
    Param-->>App: System ready
    
    Note over App,GCS: Runtime Parameter Access
    App->>Param: param.get() - Read current value
    Param-->>App: Current parameter value
    
    GCS->>Param: Parameter set request (MAVLink)
    Param->>Param: Validate new value
    Param->>Storage: Save to persistent storage
    Param->>GCS: Parameter set acknowledgment
    Param->>App: Notify application of change
    
    Note over App,GCS: Application Updates
    App->>Param: param.set_and_save(value)
    Param->>Storage: Persist new value
    Param->>GCS: Broadcast parameter change
```

### Type System and Template Architecture

The AP_Param type system provides compile-time type safety while maintaining runtime flexibility:

#### Scalar Parameter Types

| Parameter Type | C++ Type | AP_PARAM Enum | Value Range | Storage Size |
|---------------|----------|---------------|-------------|--------------|
| **AP_Float** | `float` | `AP_PARAM_FLOAT` | ±3.4e38 | 4 bytes |
| **AP_Int8** | `int8_t` | `AP_PARAM_INT8` | -128 to 127 | 1 byte |
| **AP_Int16** | `int16_t` | `AP_PARAM_INT16` | -32,768 to 32,767 | 2 bytes |
| **AP_Int32** | `int32_t` | `AP_PARAM_INT32` | -2.1e9 to 2.1e9 | 4 bytes |

#### Vector Parameter Types

| Parameter Type | C++ Type | Components | Use Case |
|---------------|----------|------------|----------|
| **AP_Vector3f** | `Vector3f` | X, Y, Z floats | Position offsets, PID gains |

#### Enumeration Support

```cpp
// Define enum type
enum class flight_mode_t : uint8_t {
    MANUAL = 0,
    STABILIZE = 1,
    AUTO = 2,
    RTL = 3
};

// Use AP_Enum template for type-safe enum parameters
AP_Enum<flight_mode_t> current_mode;

// Assignment and comparison are type-safe
current_mode = flight_mode_t::AUTO;
if (current_mode == flight_mode_t::MANUAL) {
    // Handle manual mode
}
```

### Parameter Groups and Hierarchical Organization

The AP_Param system supports complex hierarchical parameter organization through nested groups:

```cpp
// Example: Multi-level parameter hierarchy
class AttitudeController {
public:
    struct RatePID {
        AP_Float p, i, d, imax, filt_hz;
        static const AP_Param::GroupInfo var_info[];
    } rate_pid_roll, rate_pid_pitch, rate_pid_yaw;
    
    struct AnglePID {
        AP_Float p, i_gain_max, filt_hz;
        static const AP_Param::GroupInfo var_info[];
    } angle_pid_roll, angle_pid_pitch, angle_pid_yaw;
    
    static const AP_Param::GroupInfo var_info[];
};

// Parameter table with nested groups
const AP_Param::GroupInfo AttitudeController::var_info[] = {
    AP_SUBGROUPINFO(rate_pid_roll,  "RATE_RLL_", 0, AttitudeController, RatePID),
    AP_SUBGROUPINFO(rate_pid_pitch, "RATE_PIT_", 1, AttitudeController, RatePID),
    AP_SUBGROUPINFO(rate_pid_yaw,   "RATE_YAW_", 2, AttitudeController, RatePID),
    AP_SUBGROUPINFO(angle_pid_roll, "ANG_RLL_",  3, AttitudeController, AnglePID),
    AP_SUBGROUPINFO(angle_pid_pitch,"ANG_PIT_",  4, AttitudeController, AnglePID),
    AP_SUBGROUPINFO(angle_pid_yaw,  "ANG_YAW_",  5, AttitudeController, AnglePID),
    AP_GROUPEND
};
```

This creates parameter names like:
- `RATE_RLL_P`, `RATE_RLL_I`, `RATE_RLL_D`
- `RATE_PIT_P`, `RATE_PIT_I`, `RATE_PIT_D`
- `ANG_RLL_P`, `ANG_RLL_IMAX`, `ANG_RLL_FILT`

## Storage and Persistence Architecture

### EEPROM/Flash Storage Engine

The AP_Param system implements a sophisticated storage engine optimized for embedded systems:

#### Storage Layout and Organization

```mermaid
graph TB
    subgraph "Parameter Storage Architecture"
        A[EEPROM/Flash Memory] --> B[Storage Header]
        A --> C[Parameter Blocks]
        A --> D[Backup Region]
        A --> E[Sentinel Block]
        
        B --> F[Magic Numbers: 0x50, 0x41]
        B --> G[Format Revision: 6]
        
        C --> H[Parameter Header]
        C --> I[Parameter Data]
        
        H --> J[Parameter Key: 9 bits]
        H --> K[Type Information: 5 bits]
        H --> L[Group Element: 18 bits]
        
        D --> M[Duplicate Parameter Storage]
        D --> N[Corruption Recovery]
    end
```

#### Storage Performance Characteristics

| Operation | Typical Latency | Maximum Throughput | Reliability Features |
|-----------|----------------|-------------------|---------------------|
| **Parameter Read** | <100 microseconds | 10,000 ops/sec | CRC validation |
| **Parameter Write** | <1 millisecond | 1,000 ops/sec | Atomic updates |
| **Bulk Load** | 50-200ms | All parameters | Corruption recovery |
| **EEPROM Wear** | N/A | 100,000+ cycles | Wear leveling |

### Parameter Validation and Constraints

```cpp
// Parameter validation during storage operations
class AP_Param {
public:
    // Built-in validation during parameter setting
    bool set_by_name(const char *name, float value) {
        // 1. Find parameter by name
        // 2. Check parameter type compatibility  
        // 3. Validate value range constraints
        // 4. Apply vehicle-specific restrictions
        // 5. Store validated value
        return validation_passed;
    }
    
    // Range checking for numeric parameters
    static bool validate_float_range(float value, float min_val, float max_val) {
        return (value >= min_val) && (value <= max_val) && !isnan(value);
    }
};
```

## Ground Control Station Integration

### MAVLink Protocol Support

The AP_Param system provides comprehensive MAVLink integration for parameter management:

#### Parameter Protocol Messages

| MAVLink Message | Direction | Purpose | Frequency |
|----------------|-----------|---------|-----------|
| **PARAM_REQUEST_LIST** | GCS → Vehicle | Request all parameters | On connect |
| **PARAM_VALUE** | Vehicle → GCS | Parameter name/value/type | Response |
| **PARAM_SET** | GCS → Vehicle | Set parameter value | User action |
| **PARAM_REQUEST_READ** | GCS → Vehicle | Get specific parameter | On demand |

#### Parameter Upload/Download Workflow

```mermaid
sequenceDiagram
    participant GCS as Ground Control Station
    participant Vehicle as ArduPilot Vehicle
    participant Storage as Parameter Storage
    
    Note over GCS,Storage: Parameter Download Process
    GCS->>Vehicle: PARAM_REQUEST_LIST
    loop For each parameter
        Vehicle->>Storage: Load parameter value
        Storage-->>Vehicle: Parameter data
        Vehicle->>GCS: PARAM_VALUE message
    end
    GCS->>GCS: Build complete parameter set
    
    Note over GCS,Storage: Parameter Upload Process  
    GCS->>Vehicle: PARAM_SET (name, value, type)
    Vehicle->>Vehicle: Validate parameter
    alt Parameter Valid
        Vehicle->>Storage: Save new value
        Storage-->>Vehicle: Save confirmation
        Vehicle->>GCS: PARAM_VALUE (acknowledgment)
    else Parameter Invalid
        Vehicle->>GCS: PARAM_VALUE (current value)
    end
```

### Parameter File Format Support

```ini
# ArduPilot Parameter File Format
# Generated by Mission Planner

RATE_RLL_P,0.150000
RATE_RLL_I,0.100000
RATE_RLL_D,0.004000
RATE_RLL_IMAX,0.500000
RATE_RLL_FILT,20.000000

ANG_RLL_P,4.500000
ANG_RLL_IMAX,0.000000
ANG_RLL_FILT,0.000000

# Vehicle-specific frame type parameters
FRAME_CLASS,1
FRAME_TYPE,12

# Safety and arming parameters  
ARMING_REQUIRE,1
ARMING_CHECK,1

# Battery monitoring
BATT_MONITOR,4
BATT_VOLT_PIN,2
BATT_CURR_PIN,3
BATT_VOLT_MULT,10.100000
BATT_AMP_PERVOL,17.000000
```

## Advanced Features

### Dynamic Parameter Tables

The AP_Param system supports runtime parameter table generation for scripting applications:

```cpp
#if AP_PARAM_DYNAMIC_ENABLED
// Add dynamic parameter table for Lua scripting
bool AP_Param::add_table(uint8_t key, const char *prefix, uint8_t num_params) {
    // Allocate dynamic parameter table
    // Register with parameter system
    // Enable runtime parameter access
    return success;
}

// Add individual parameter to dynamic table
bool AP_Param::add_param(uint8_t key, uint8_t param_num, 
                        const char *pname, float default_value) {
    // Add parameter to dynamic table
    // Set default value
    // Enable GCS access
    return success;
}
#endif
```

### Frame Type Filtering

Parameters can be conditionally enabled based on vehicle frame type:

```cpp
// Frame type definitions
#define AP_PARAM_FRAME_COPTER    (1<<0)  // Multirotor vehicles
#define AP_PARAM_FRAME_PLANE     (1<<2)  // Fixed-wing vehicles  
#define AP_PARAM_FRAME_ROVER     (1<<1)  // Ground vehicles
#define AP_PARAM_FRAME_SUB       (1<<3)  // Underwater vehicles

// Frame-specific parameter declaration
AP_GROUPINFO_FRAME("SERVO_REVERSE", 10, Vehicle, servo_reverse, 0, 
                   AP_PARAM_FRAME_PLANE | AP_PARAM_FRAME_COPTER);
```

### Parameter Conversion and Migration

The system provides automatic parameter conversion during firmware updates:

```cpp
// Parameter conversion table for firmware upgrades
static const AP_Param::ConversionInfo conversions[] = {
    { Parameters::k_param_old_gain,     0,      AP_PARAM_FLOAT,  "NEW_GAIN_P" },
    { Parameters::k_param_old_limit,    0,      AP_PARAM_INT16,  "NEW_LIMIT" },
    { Parameters::k_param_old_mode,     0,      AP_PARAM_INT8,   "NEW_MODE" },
};

// Apply conversions during parameter system initialization
AP_Param::convert_old_parameters(conversions, ARRAY_SIZE(conversions));
```

## API Reference Sections

### Core Classes

- **[AP_Param](ap_param.md)** - Base parameter class with storage and management functionality
- **[AP_ParamT](ap_param_t.md)** - Template class for scalar parameter types  
- **[AP_ParamV](ap_param_v.md)** - Template class for vector parameter types
- **[AP_Enum](ap_enum.md)** - Template class for enumeration parameters

### Parameter Types

- **[AP_Float](ap_float.md)** - Single-precision floating point parameters
- **[AP_Int8](ap_int8.md)** - 8-bit signed integer parameters  
- **[AP_Int16](ap_int16.md)** - 16-bit signed integer parameters
- **[AP_Int32](ap_int32.md)** - 32-bit signed integer parameters
- **[AP_Vector3f](ap_vector3f.md)** - Three-dimensional vector parameters

### System Integration

- **[Storage Management](storage.md)** - EEPROM/Flash storage implementation
- **[MAVLink Integration](mavlink.md)** - Ground Control Station protocol support
- **[Parameter Validation](validation.md)** - Value checking and constraint enforcement
- **[Default Management](defaults.md)** - Default value handling and override system

### Advanced Topics

- **[Dynamic Parameters](dynamic.md)** - Runtime parameter table creation for scripting
- **[Parameter Groups](groups.md)** - Hierarchical parameter organization
- **[Frame Type Filtering](frame_types.md)** - Vehicle-specific parameter visibility
- **[Migration and Conversion](migration.md)** - Parameter format updates and compatibility

### Development Tools

- **[Testing Framework](testing.md)** - Unit test infrastructure and examples
- **[Debugging Tools](debugging.md)** - Parameter introspection and diagnostic utilities
- **[Performance Analysis](performance.md)** - Storage optimization and timing analysis

## Usage Examples

### Complete Parameter Integration Example

```cpp
// ExampleController.h
class ExampleController {
public:
    ExampleController();
    
    void update();
    void set_target(float target);
    
    // Parameter declarations
    AP_Float    p_gain;
    AP_Float    i_gain;  
    AP_Float    d_gain;
    AP_Float    imax;
    AP_Int16    output_limit;
    AP_Enum<control_mode_t> mode;
    AP_Vector3f offset;
    
    // Parameter metadata table
    static const AP_Param::GroupInfo var_info[];

private:
    float _integrator;
    float _last_error;
    uint32_t _last_update_ms;
};

// ExampleController.cpp
#include "ExampleController.h"

// Parameter table definition
const AP_Param::GroupInfo ExampleController::var_info[] = {
    // @Param: P
    // @DisplayName: Proportional gain
    // @Description: Proportional gain for controller
    // @Range: 0.0 10.0
    // @Units: 1/s
    // @User: Advanced
    AP_GROUPINFO("P", 0, ExampleController, p_gain, 1.0f),
    
    // @Param: I  
    // @DisplayName: Integral gain
    // @Description: Integral gain for controller
    // @Range: 0.0 5.0
    // @Units: 1/s²
    // @User: Advanced
    AP_GROUPINFO("I", 1, ExampleController, i_gain, 0.5f),
    
    // @Param: D
    // @DisplayName: Derivative gain  
    // @Description: Derivative gain for controller
    // @Range: 0.0 1.0
    // @Units: s
    // @User: Advanced
    AP_GROUPINFO("D", 2, ExampleController, d_gain, 0.1f),
    
    // @Param: IMAX
    // @DisplayName: Integrator maximum
    // @Description: Maximum integrator value
    // @Range: 0.0 100.0
    // @User: Advanced
    AP_GROUPINFO("IMAX", 3, ExampleController, imax, 10.0f),
    
    // @Param: LIM
    // @DisplayName: Output limit
    // @Description: Maximum controller output
    // @Range: 0 1000
    // @Units: PWM
    // @User: Standard
    AP_GROUPINFO("LIM", 4, ExampleController, output_limit, 500),
    
    // @Param: MODE
    // @DisplayName: Control mode
    // @Description: Controller operating mode
    // @Values: 0:Manual,1:Auto,2:Guided
    // @User: Standard
    AP_GROUPINFO("MODE", 5, ExampleController, mode, control_mode_t::AUTO),
    
    // Vector parameter with individual element access
    AP_GROUPINFO("OFFSET", 6, ExampleController, offset, 0.0f),
    
    AP_GROUPEND
};

ExampleController::ExampleController() :
    _integrator(0.0f),
    _last_error(0.0f), 
    _last_update_ms(0)
{
    // Constructor - parameters automatically initialized with defaults
}

void ExampleController::update() {
    uint32_t now = AP_HAL::millis();
    float dt = (now - _last_update_ms) / 1000.0f;
    _last_update_ms = now;
    
    // Use parameters in control algorithm
    float error = target - current;
    
    // Proportional term
    float p_term = p_gain * error;
    
    // Integral term with windup protection  
    _integrator += i_gain * error * dt;
    _integrator = constrain_float(_integrator, -imax, imax);
    
    // Derivative term
    float d_term = d_gain * (error - _last_error) / dt;
    _last_error = error;
    
    // Calculate output
    float output = p_term + _integrator + d_term;
    output = constrain_float(output, -output_limit, output_limit);
    
    // Apply mode-specific behavior
    switch (mode.get()) {
        case control_mode_t::MANUAL:
            // Manual mode - direct passthrough
            break;
        case control_mode_t::AUTO:
            // Automatic control mode
            break;
        case control_mode_t::GUIDED:
            // Guided mode with external input
            break;
    }
}
```

## Integration with ArduPilot Vehicle Classes

### Vehicle Parameter Registration

```cpp
// In vehicle main class (e.g., Copter, Plane, Rover)
class Copter : public AP_Vehicle {
public:
    // Vehicle parameters structure
    Parameters g;
    
    // Controller objects with their own parameter tables
    ExampleController example_controller;
    AttitudeController attitude_controller;
    NavigationController nav_controller;
    
    // Vehicle parameter table
    static const AP_Param::Info var_info[];
    
private:
    // Parameter system instance  
    AP_Param param_loader{var_info};
};

// Vehicle parameter table registration
const AP_Param::Info Copter::var_info[] = {
    // Vehicle-level scalar parameters
    GSCALAR(throttle_mid,        "THR_MID",     500),
    GSCALAR(throttle_deadzone,   "THR_DZ",      100),
    
    // Controller object parameter groups
    GOBJECT(example_controller,  "EXAMPLE_",    ExampleController),
    GOBJECT(attitude_controller, "ATC_",        AttitudeController), 
    GOBJECT(nav_controller,      "NAV_",        NavigationController),
    
    // Vehicle inheritance from AP_Vehicle base class
    PARAM_VEHICLE_INFO,
    AP_VAREND
};
```

This integration enables:
- Automatic parameter loading during vehicle initialization
- Ground Control Station access to all vehicle parameters
- Persistent storage across power cycles
- Parameter validation and type safety
- Hierarchical parameter organization with meaningful names

## Best Practices and Guidelines

### Parameter Naming Conventions

- Use descriptive parameter names with consistent prefixes
- Group related parameters with common prefixes (e.g., `RATE_RLL_`, `RATE_PIT_`)  
- Use standard suffixes: `_P`, `_I`, `_D` for PID gains
- Keep parameter names under 16 characters for compatibility
- Use uppercase letters and underscores only

### Performance Considerations

- Access parameters frequently used in control loops once per update cycle
- Cache parameter values in local variables for computational intensive operations  
- Use `set_and_save_ifchanged()` to minimize EEPROM writes
- Batch parameter updates when possible to reduce storage overhead

### Safety and Validation

- Always define sensible default values for safety-critical parameters
- Implement parameter range checking in application code
- Use parameter validation callbacks for complex constraints
- Test parameter boundary conditions thoroughly
- Document safety implications in parameter descriptions

## Troubleshooting

### Common Issues and Solutions

| Issue | Symptoms | Solution |
|-------|----------|----------|
| **EEPROM Full** | Parameter save failures | Use `AP_Param::get_eeprom_full()` to check capacity |
| **Parameter Not Found** | GCS cannot access parameter | Verify parameter table registration |
| **Default Values Wrong** | Parameters reset unexpectedly | Check parameter table default values |
| **Type Mismatch** | Compilation errors | Verify parameter type matches usage |
| **Storage Corruption** | Parameters lost on reboot | Check EEPROM integrity and backup |

### Debugging Tools

```cpp
// Enable parameter debugging
#define AP_PARAM_KEY_DUMP 1

// Debug parameter access
void debug_parameters() {
    // Show all parameters
    AP_Param::show_all(&hal.console, true);
    
    // Check parameter system health
    AP_Param::check_var_info();
    
    // Monitor storage usage
    uint16_t used = AP_Param::storage_used();
    uint16_t total = AP_Param::storage_size();
    printf("Storage: %u/%u bytes (%.1f%%)\n", used, total, 
           100.0f * used / total);
}
```

---

## See Also

- **[ArduPilot Parameter Documentation](https://ardupilot.org/copter/docs/parameters.html)** - Complete parameter reference
- **[MAVLink Parameter Protocol](https://mavlink.io/en/services/parameter.html)** - Communication protocol specification  
- **[Ground Control Station Integration](https://ardupilot.org/dev/docs/gcs-mavlink.html)** - GCS development guide
- **[ArduPilot Development Guide](https://ardupilot.org/dev/)** - Complete developer documentation

**Source Code**: `libraries/AP_Param/AP_Param.h`, `libraries/AP_Param/AP_Param.cpp`  
**Test Cases**: `libraries/AP_Param/tests/`  
**License**: GPL v3+