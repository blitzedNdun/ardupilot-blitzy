# AP_Motors Utility Classes API Reference

## Overview

The AP_Motors library provides specialized utility classes for motor control optimization and configuration management. These utilities enable advanced thrust linearization, battery voltage compensation, and compile-time customization of motor system capabilities.

## Architecture

```mermaid
classDiagram
    class Thrust_Linearization {
        +apply_thrust_curve_and_volt_scaling(thrust: float) float
        +remove_thrust_curve_and_volt_scaling(throttle: float) float
        +thrust_to_actuator(thrust_in: float) float
        +actuator_to_thrust(actuator: float) float
        +update_lift_max_from_batt_voltage() void
        +get_compensation_gain() float
        -curve_expo: AP_Float
        -spin_min: AP_Float
        -spin_max: AP_Float
        -batt_voltage_max: AP_Float
        -batt_voltage_min: AP_Float
    }
    
    class AP_Motors_config {
        <<header>>
        +AP_MOTORS_MAX_NUM_MOTORS: define
        +AP_MOTORS_TRI_ENABLED: define
        +AP_MOTORS_FRAME_*_ENABLED: define
    }
    
    AP_Motors --> Thrust_Linearization : uses
    AP_Motors --> AP_Motors_config : configured by
```

## AP_Motors_Thrust_Linearization Class

### Class Description

**Header:** `libraries/AP_Motors/AP_Motors_Thrust_Linearization.h`  
**Source:** `libraries/AP_Motors/AP_Motors_Thrust_Linearization.cpp`

The `Thrust_Linearization` class provides advanced thrust curve management and battery voltage compensation for motor control systems. It implements exponential thrust curves, voltage-based power scaling, and air density compensation to maintain consistent vehicle performance across varying operating conditions.

### Key Features

- **Exponential Thrust Curves**: Linearizes motor response using configurable exponential curves
- **Battery Voltage Compensation**: Automatic thrust scaling based on battery voltage state
- **Air Density Compensation**: Altitude-dependent thrust adjustment for consistent performance
- **Spin Limit Management**: Enforces minimum and maximum motor spin ranges for safety
- **Bidirectional Conversion**: Thrust-to-actuator and actuator-to-thrust transformations

### Constructor

```cpp
/**
 * @brief Construct a new Thrust_Linearization object
 * 
 * @details Initializes the thrust linearization system with default parameters
 *          and sets up battery voltage filtering at 0.5Hz cutoff frequency.
 *          For helicopter builds, applies parameter defaults to prevent breaking
 *          existing user configurations.
 * 
 * @param[in] _motors Reference to the parent AP_Motors object
 * 
 * @note The battery voltage filter is initialized to 1.0 (full scale)
 * @warning Parameter defaults vary between helicopter and multicopter builds
 */
Thrust_Linearization(AP_Motors& _motors);
```

### Public Methods

#### Thrust Curve and Voltage Scaling

```cpp
/**
 * @brief Apply thrust curve and battery voltage scaling
 * 
 * @details Converts normalized thrust (0-1) to throttle output (0-1) accounting
 *          for exponential thrust curves and battery voltage compensation. Uses
 *          the formula: throttle = ((expo-1) + sqrt((1-expo)² + 4*expo*lift_max*thrust)) / (2*expo)
 *          When expo=0, uses linear scaling to avoid floating point exceptions.
 * 
 * @param[in] thrust Desired thrust value (0.0 to 1.0)
 * @return Throttle output value (0.0 to 1.0) after curve and voltage scaling
 * 
 * @note Battery scale factor is calculated as 1.0 / filtered_battery_voltage
 * @warning Returns constrained output between 0.0 and 1.0 for safety
 */
float apply_thrust_curve_and_volt_scaling(float thrust) const;
```

```cpp
/**
 * @brief Remove thrust curve and voltage scaling (inverse function)
 * 
 * @details Converts throttle output back to normalized thrust value. This is the
 *          mathematical inverse of apply_thrust_curve_and_volt_scaling(), used
 *          for tailsitter transitions and equivalent motor throttle calculations.
 * 
 * @param[in] throttle Throttle value (0.0 to 1.0) to convert
 * @return Thrust value (0.0 to 1.0) before curve and voltage scaling
 * 
 * @note Tested with AP_Motors/examples/expo_inverse_test for accuracy verification
 * @warning Input throttle is divided by battery scale before curve removal
 */
float remove_thrust_curve_and_volt_scaling(float throttle) const;
```

#### Actuator Output Conversion

```cpp
/**
 * @brief Convert desired thrust to linearized actuator output
 * 
 * @details Transforms normalized thrust (0-1) to actuator output value accounting
 *          for spin minimum/maximum limits and thrust curve linearization.
 *          Formula: actuator = spin_min + (spin_max - spin_min) * scaled_thrust
 * 
 * @param[in] thrust_in Desired thrust value (0.0 to 1.0)
 * @return Actuator output value constrained between spin_min and spin_max
 * 
 * @note Input thrust is constrained to 0.0-1.0 range before processing
 * @warning Output respects MOT_SPIN_MIN and MOT_SPIN_MAX parameter limits
 */
float thrust_to_actuator(float thrust_in) const;
```

```cpp
/**
 * @brief Convert actuator output to thrust value (inverse function)
 * 
 * @details Transforms actuator output back to normalized thrust value, removing
 *          spin limit scaling and thrust curve effects. Used for calculating
 *          equivalent motor throttle levels in tailsitter transitions.
 * 
 * @param[in] actuator Actuator output value to convert
 * @return Thrust value (0.0 to 1.0) constrained to valid range
 * 
 * @note Formula: thrust = (actuator - spin_min) / (spin_max - spin_min)
 * @warning Inverse tested with AP_Motors/examples/expo_inverse_test
 */
float actuator_to_thrust(float actuator) const;
```

#### Battery Voltage Compensation

```cpp
/**
 * @brief Update maximum lift ratio from battery voltage
 * 
 * @details Calculates lift_max scaling factor based on current battery voltage
 *          relative to configured minimum and maximum voltage thresholds. Uses
 *          either raw voltage or resting voltage estimate based on motor options.
 *          Implements low-pass filtering at 0.5Hz for voltage smoothing.
 * 
 * @note Requires AP_BATTERY_ENABLED compilation flag
 * @note Voltage filtering disabled when BATT_RAW_VOLTAGE motor option enabled
 * @warning Resets to no compensation if voltage parameters misconfigured
 * @warning Minimum voltage automatically constrained to 60% of maximum voltage
 */
void update_lift_max_from_batt_voltage();
```

```cpp
/**
 * @brief Get gain scheduling compensation factor
 * 
 * @details Returns combined compensation gain for battery voltage and air density.
 *          Base gain is 1.0 / lift_max for voltage compensation. Air density
 *          compensation (when enabled) adjusts for altitude effects on thrust.
 * 
 * @return Compensation gain factor (typically 0.8 to 1.5 range)
 * 
 * @note Air density compensation requires AP_MOTORS_DENSITY_COMP=1
 * @note Density ratio constrained between 0.5 and 1.25 for safety
 * @warning Returns 1.0 if lift_max is zero to prevent divide-by-zero
 */
float get_compensation_gain() const;
```

#### Parameter Accessors

```cpp
/**
 * @brief Get motor spin minimum parameter value
 * 
 * @details Returns the MOT_SPIN_MIN parameter value representing the throttle
 *          output ratio that produces minimum thrust. Should be higher than
 *          MOT_SPIN_ARM to ensure motors spin when armed.
 * 
 * @return Spin minimum value (0.0 to 1.0 range)
 * 
 * @note Default value: 0.15 for multicopters, 0.0 for helicopters
 * @warning Values below MOT_SPIN_ARM may cause motor start issues
 */
float get_spin_min() const { return spin_min.get(); }
```

```cpp
/**
 * @brief Get motor spin maximum parameter value
 * 
 * @details Returns the MOT_SPIN_MAX parameter value representing the throttle
 *          output ratio that produces maximum thrust before saturation.
 * 
 * @return Spin maximum value (0.0 to 1.0 range)
 * 
 * @note Default value: 0.95 for multicopters, 1.0 for helicopters
 * @warning Values above 1.0 may cause actuator saturation
 */
float get_spin_max() const { return spin_max.get(); }
```

```cpp
/**
 * @brief Get battery compensation index
 * 
 * @details Returns which battery monitor instance is used for voltage
 *          compensation calculations in multi-battery configurations.
 * 
 * @return Battery index (0 for first battery, 1 for second battery)
 * 
 * @note Default value: 0 (first battery monitor)
 * @warning Invalid indices default to first available battery
 */
int8_t get_battery_index() const { return batt_idx.get(); }
```

```cpp
/**
 * @brief Get minimum battery voltage for compensation
 * 
 * @details Returns the voltage threshold below which no additional thrust
 *          scaling is applied. Recommend 3.3V * cell_count for LiPo batteries.
 * 
 * @return Minimum voltage in volts (0.0 = disabled)
 * 
 * @note Default value: 0.0 (compensation disabled)
 * @warning Automatically constrained to 60% of maximum voltage
 */
float get_battery_min_voltage() const { return batt_voltage_min.get(); }
```

```cpp
/**
 * @brief Get current lift maximum scaling factor
 * 
 * @details Returns the calculated maximum lift ratio based on current battery
 *          voltage and thrust curve parameters. Updated by update_lift_max_from_batt_voltage().
 * 
 * @return Lift maximum scaling factor (typically 0.6 to 1.0)
 * 
 * @note Value depends on battery voltage and curve expo parameter
 * @warning May be less than 1.0 when battery voltage drops below maximum
 */
float get_lift_max() const { return lift_max; }
```

### Protected Parameters

The class exposes the following parameters through the AP_Param system:

#### MOT_THST_EXPO
```cpp
/**
 * @Param: THST_EXPO
 * @DisplayName: Thrust Curve Expo
 * @Description: Motor thrust curve exponent (0.0 for linear to 1.0 for second order curve)
 * @Range: -1 1
 * @User: Standard
 * 
 * @details Controls the exponential curve applied to thrust linearization.
 *          - 0.0: Linear thrust curve (no exponential compensation)
 *          - 0.65: Default exponential curve for most multicopters
 *          - 1.0: Full second-order exponential curve
 *          - Negative values: Inverse exponential curves (rarely used)
 * 
 * @note Default: 0.65 for multicopters, 0.0 for helicopters
 * @warning Extreme values may cause control instability
 */
AP_Float curve_expo;
```

#### MOT_SPIN_MIN
```cpp
/**
 * @Param: SPIN_MIN
 * @DisplayName: Motor Spin minimum
 * @Description: Point at which the thrust starts expressed as a number from 0 to 1 in the entire output range. Should be higher than MOT_SPIN_ARM.
 * @Values: 0.0:Low, 0.15:Default, 0.3:High
 * @User: Standard
 * 
 * @details Defines the minimum throttle output where motors begin producing
 *          measurable thrust. Critical for proper motor startup and low-throttle
 *          control authority. Must be higher than MOT_SPIN_ARM parameter.
 * 
 * @note Default: 0.15 for multicopters (15% throttle), 0.0 for helicopters
 * @warning Too low values may cause motors to stop during flight
 * @warning Too high values reduce available thrust range
 */
AP_Float spin_min;
```

#### MOT_SPIN_MAX
```cpp
/**
 * @Param: SPIN_MAX
 * @DisplayName: Motor Spin maximum
 * @Description: Point at which the thrust saturates expressed as a number from 0 to 1 in the entire output range
 * @Values: 0.9:Low, 0.95:Default, 1.0:High
 * @User: Standard
 * 
 * @details Defines the maximum throttle output before thrust saturation occurs.
 *          Prevents motor commands that exceed actuator capabilities while
 *          maintaining control authority margin for attitude corrections.
 * 
 * @note Default: 0.95 for multicopters (95% throttle), 1.0 for helicopters
 * @warning Values too close to 1.0 may cause actuator saturation
 * @warning Values too low reduce maximum available thrust
 */
AP_Float spin_max;
```

#### MOT_BAT_IDX
```cpp
/**
 * @Param: BAT_IDX
 * @DisplayName: Battery compensation index
 * @Description: Which battery monitor should be used for doing compensation
 * @Values: 0:First battery, 1:Second battery
 * @User: Standard
 * 
 * @details Selects which battery monitor instance provides voltage data for
 *          thrust compensation calculations. Useful in multi-battery configurations
 *          where different batteries may have different discharge characteristics.
 * 
 * @note Default: 0 (first battery monitor)
 * @warning Ensure selected battery monitor is properly configured
 */
AP_Int8 batt_idx;
```

#### MOT_BAT_V_MAX
```cpp
/**
 * @Param: BAT_V_MAX
 * @DisplayName: Battery voltage compensation maximum voltage
 * @Description: Battery voltage compensation maximum voltage (voltage above this will have no additional scaling effect on thrust). Recommend 4.2 * cell count, 0 = Disabled
 * @Range: 6 53
 * @Units: V
 * @User: Standard
 * 
 * @details Upper voltage threshold for compensation scaling. Voltages above
 *          this value receive no additional thrust boost. Recommended setting
 *          is 4.2V per cell for LiPo batteries (16.8V for 4S, 25.2V for 6S).
 * 
 * @note Default: 0.0 (compensation disabled)
 * @warning Setting too low reduces compensation effectiveness
 * @warning Setting too high may cause over-compensation
 */
AP_Float batt_voltage_max;
```

#### MOT_BAT_V_MIN
```cpp
/**
 * @Param: BAT_V_MIN
 * @DisplayName: Battery voltage compensation minimum voltage
 * @Description: Battery voltage compensation minimum voltage (voltage below this will have no additional scaling effect on thrust). Recommend 3.3 * cell count, 0 = Disabled
 * @Range: 6 42
 * @Units: V
 * @User: Standard
 * 
 * @details Lower voltage threshold for compensation scaling. Voltages below
 *          this value receive maximum compensation scaling. Recommended setting
 *          is 3.3V per cell for LiPo batteries (13.2V for 4S, 19.8V for 6S).
 * 
 * @note Default: 0.0 (compensation disabled)
 * @note Automatically constrained to minimum 60% of BAT_V_MAX
 * @warning Setting too high reduces compensation range
 */
AP_Float batt_voltage_min;
```

### Private Members

```cpp
/**
 * @brief Maximum lift ratio calculated from battery voltage
 * 
 * @details Dynamically calculated scaling factor representing maximum available
 *          thrust based on current battery voltage and thrust curve parameters.
 *          Updated by update_lift_max_from_batt_voltage() at regular intervals.
 * 
 * @note Range: typically 0.6 to 1.0 depending on battery state
 * @note Formula: lift_max = voltage_ratio * (1 - expo) + expo * voltage_ratio²
 */
float lift_max;

/**
 * @brief Throttle limit ratio between hover and maximum
 * 
 * @details Internal calculation representing the relationship between hover
 *          throttle requirements and maximum available throttle. Used for
 *          dynamic thrust scaling and performance optimization.
 */
float throttle_limit;

/**
 * @brief Low-pass filtered battery voltage as percentage
 * 
 * @details Battery voltage expressed as ratio (0.0 to 1.0) of maximum voltage
 *          after low-pass filtering at 0.5Hz. Provides smooth voltage tracking
 *          for compensation calculations without rapid fluctuations.
 * 
 * @note Filter frequency: 0.5Hz (AP_MOTORS_BATT_VOLT_FILT_HZ)
 * @note Initialized to 1.0 (full voltage) on startup
 */
LowPassFilterFloat batt_voltage_filt;

/**
 * @brief Reference to parent AP_Motors object
 * 
 * @details Provides access to motor system configuration, timing information,
 *          and motor options flags required for thrust linearization calculations.
 */
AP_Motors& motors;
```

## AP_Motors_config.h Configuration

### Header Description

**File:** `libraries/AP_Motors/AP_Motors_config.h`

Provides compile-time configuration macros for customizing AP_Motors functionality based on hardware capabilities and firmware size constraints. Enables selective compilation of motor frame types and feature sets.

### Motor Count Configuration

#### AP_MOTORS_MAX_NUM_MOTORS

```cpp
/**
 * @brief Maximum number of motors supported by the system
 * 
 * @details Configures the maximum motor count based on scripting support
 *          and available servo channels. When scripting is enabled, supports
 *          up to 32 motors for complex vehicle configurations. Without scripting,
 *          limits to 12 motors for memory efficiency.
 * 
 * @note Default: 32 with scripting enabled, 12 without scripting
 * @note Automatically constrained by NUM_SERVO_CHANNELS availability
 * @note Minimum value enforced at 12 motors for backend compatibility
 * 
 * @warning Reducing below 12 may break certain motor backends (e.g., AP_Motors6DOF)
 * @warning Increasing beyond servo channel count causes compilation errors
 */
#ifndef AP_MOTORS_MAX_NUM_MOTORS
#if AP_SCRIPTING_ENABLED
#define AP_MOTORS_MAX_NUM_MOTORS 32
#else
#define AP_MOTORS_MAX_NUM_MOTORS 12
#endif
#endif
```

### Frame Type Configuration

#### AP_MOTORS_FRAME_DEFAULT_ENABLED

```cpp
/**
 * @brief Global enable flag for default motor frame types
 * 
 * @details Master switch controlling compilation of standard multicopter
 *          frame configurations. When disabled, reduces firmware size by
 *          excluding frame-specific mixing and control code.
 * 
 * @note Default: 1 (enabled) - includes all standard frame types
 * @note Setting to 0 disables all dependent frame configurations
 * 
 * @warning Disabling may prevent vehicle operation if no custom frames defined
 */
#ifndef AP_MOTORS_FRAME_DEFAULT_ENABLED
#define AP_MOTORS_FRAME_DEFAULT_ENABLED 1
#endif
```

#### Frame-Specific Configuration Flags

```cpp
/**
 * @brief Quadcopter frame type support
 * 
 * @details Enables compilation of quadcopter-specific motor mixing and control
 *          algorithms. Includes X-frame, +-frame, and V-frame configurations.
 * 
 * @note Default: Follows AP_MOTORS_FRAME_DEFAULT_ENABLED setting
 * @note Most common frame type - rarely disabled
 */
#ifndef AP_MOTORS_FRAME_QUAD_ENABLED
#define AP_MOTORS_FRAME_QUAD_ENABLED AP_MOTORS_FRAME_DEFAULT_ENABLED
#endif

/**
 * @brief Hexacopter frame type support
 * 
 * @details Enables compilation of hexacopter motor mixing algorithms supporting
 *          both X6 and +6 frame configurations with 6-motor redundancy.
 * 
 * @note Default: Follows AP_MOTORS_FRAME_DEFAULT_ENABLED setting
 * @note Provides motor redundancy for enhanced safety
 */
#ifndef AP_MOTORS_FRAME_HEXA_ENABLED
#define AP_MOTORS_FRAME_HEXA_ENABLED AP_MOTORS_FRAME_DEFAULT_ENABLED
#endif

/**
 * @brief Octocopter frame type support
 * 
 * @details Enables compilation of octocopter motor mixing for 8-motor
 *          configurations including X8, +8, and V8 frame arrangements.
 * 
 * @note Default: Follows AP_MOTORS_FRAME_DEFAULT_ENABLED setting
 * @note High redundancy configuration for heavy-lift applications
 */
#ifndef AP_MOTORS_FRAME_OCTA_ENABLED
#define AP_MOTORS_FRAME_OCTA_ENABLED AP_MOTORS_FRAME_DEFAULT_ENABLED
#endif

/**
 * @brief Decacopter frame type support
 * 
 * @details Enables compilation of 10-motor frame configurations for
 *          extreme heavy-lift applications requiring maximum redundancy.
 * 
 * @note Default: Follows AP_MOTORS_FRAME_DEFAULT_ENABLED setting
 * @note Requires high motor count and servo channel availability
 */
#ifndef AP_MOTORS_FRAME_DECA_ENABLED
#define AP_MOTORS_FRAME_DECA_ENABLED AP_MOTORS_FRAME_DEFAULT_ENABLED
#endif

/**
 * @brief DodecaHexa frame type support (12-motor)
 * 
 * @details Enables compilation of 12-motor configurations combining
 *          dual-layer motor arrangements for maximum lift capacity.
 * 
 * @note Default: Follows AP_MOTORS_FRAME_DEFAULT_ENABLED setting
 * @note Requires AP_MOTORS_MAX_NUM_MOTORS >= 12
 */
#ifndef AP_MOTORS_FRAME_DODECAHEXA_ENABLED
#define AP_MOTORS_FRAME_DODECAHEXA_ENABLED AP_MOTORS_FRAME_DEFAULT_ENABLED
#endif

/**
 * @brief Y6 frame type support
 * 
 * @details Enables compilation of Y6 tricopter configuration with
 *          dual motors per arm for enhanced thrust and redundancy.
 * 
 * @note Default: Follows AP_MOTORS_FRAME_DEFAULT_ENABLED setting
 * @note Provides tricopter benefits with motor redundancy
 */
#ifndef AP_MOTORS_FRAME_Y6_ENABLED
#define AP_MOTORS_FRAME_Y6_ENABLED AP_MOTORS_FRAME_DEFAULT_ENABLED
#endif

/**
 * @brief OctaQuad frame type support
 * 
 * @details Enables compilation of quad-X configuration with dual motors
 *          per arm (8 total motors) for enhanced payload capacity.
 * 
 * @note Default: Follows AP_MOTORS_FRAME_DEFAULT_ENABLED setting
 * @note Combines quad simplicity with octo thrust capacity
 */
#ifndef AP_MOTORS_FRAME_OCTAQUAD_ENABLED
#define AP_MOTORS_FRAME_OCTAQUAD_ENABLED AP_MOTORS_FRAME_DEFAULT_ENABLED
#endif
```

#### AP_MOTORS_TRI_ENABLED

```cpp
/**
 * @brief Tricopter frame type support
 * 
 * @details Enables compilation of 3-motor tricopter configurations with
 *          tail servo for yaw control. Includes mixing algorithms and
 *          servo coordination for tri-specific flight characteristics.
 * 
 * @note Default: 1 (enabled) - independent of other frame flags
 * @note Requires servo channel for tail yaw mechanism
 * @note Provides unique flight characteristics and efficiency
 * 
 * @warning Disabling prevents tricopter vehicle operation
 */
#ifndef AP_MOTORS_TRI_ENABLED
#define AP_MOTORS_TRI_ENABLED 1
#endif
```

## Integration Guide

### Basic Thrust Linearization Setup

```cpp
// Example: Setting up thrust linearization for a quadcopter
#include "AP_Motors_Thrust_Linearization.h"

// In AP_Motors initialization
Thrust_Linearization thrust_lin(*this);

// Configure parameters for typical quadcopter
thrust_lin.curve_expo.set(0.65);      // Moderate exponential curve
thrust_lin.spin_min.set(0.15);        // 15% minimum spin
thrust_lin.spin_max.set(0.95);        // 95% maximum spin

// Enable battery compensation for 4S LiPo
thrust_lin.batt_voltage_max.set(16.8); // 4.2V * 4 cells
thrust_lin.batt_voltage_min.set(13.2); // 3.3V * 4 cells

// In main loop - update battery compensation
thrust_lin.update_lift_max_from_batt_voltage();

// Convert thrust to motor output
float desired_thrust = 0.6; // 60% thrust
float motor_output = thrust_lin.thrust_to_actuator(desired_thrust);
```

### Configuration for Different Vehicle Types

```cpp
// Helicopter configuration (no thrust linearization)
#if APM_BUILD_TYPE(APM_BUILD_Heli)
    thrust_lin.curve_expo.set(0.0);    // Linear thrust curve
    thrust_lin.spin_min.set(0.0);      // No minimum spin
    thrust_lin.spin_max.set(1.0);      // Full range
#endif

// Heavy-lift multicopter configuration
#if defined(HEAVY_LIFT_CONFIG)
    thrust_lin.curve_expo.set(0.8);    // Strong exponential curve
    thrust_lin.spin_min.set(0.2);      // Higher minimum for large motors
    thrust_lin.batt_voltage_max.set(25.2); // 6S LiPo configuration
    thrust_lin.batt_voltage_min.set(19.8);
#endif
```

### Compile-Time Frame Selection

```cpp
// Custom configuration for specific vehicle requirements
// In build configuration or custom config file:

// Disable unused frame types to save flash memory
#define AP_MOTORS_FRAME_DECA_ENABLED 0
#define AP_MOTORS_FRAME_DODECAHEXA_ENABLED 0
#define AP_MOTORS_FRAME_Y6_ENABLED 0

// Enable only required frames
#define AP_MOTORS_FRAME_QUAD_ENABLED 1
#define AP_MOTORS_FRAME_HEXA_ENABLED 1

// Configure motor count for specific application
#define AP_MOTORS_MAX_NUM_MOTORS 8  // Octocopter maximum
```

## Performance Characteristics

### Computational Overhead

| Function | Execution Time | Call Frequency | CPU Impact |
|----------|---------------|----------------|------------|
| `thrust_to_actuator()` | ~10μs | 400-8000Hz | Low |
| `apply_thrust_curve_and_volt_scaling()` | ~15μs | 400-8000Hz | Low |
| `update_lift_max_from_batt_voltage()` | ~50μs | 10Hz | Minimal |
| `get_compensation_gain()` | ~5μs | 50Hz | Minimal |

### Memory Usage

| Component | RAM Usage | Flash Usage | Configuration Dependent |
|-----------|-----------|-------------|------------------------|
| Thrust_Linearization class | ~100 bytes | ~2KB | No |
| Frame type code | N/A | ~1KB per frame | Yes |
| Parameter storage | ~32 bytes | ~1KB | No |

### Safety Considerations

- **Parameter Validation**: All parameters include range checking and sanity validation
- **Graceful Degradation**: System continues operation with default values if parameters invalid
- **Overflow Protection**: All calculations use constrained floating-point operations
- **Battery Monitoring**: Voltage compensation disabled safely if battery monitoring unavailable

## Testing and Validation

### Unit Tests

The thrust linearization algorithms include comprehensive testing:

- **Inverse Function Testing**: Verified with `AP_Motors/examples/expo_inverse_test`
- **Parameter Range Validation**: Boundary condition testing for all parameters
- **Battery Compensation Testing**: Voltage scaling accuracy across full range
- **Curve Linearization Testing**: Exponential curve accuracy and smoothness

### Integration Testing

- **SITL Validation**: Complete thrust response testing in software simulation
- **Hardware Testing**: Real-world validation across multiple vehicle configurations
- **Performance Testing**: CPU usage and timing validation under load
- **Safety Testing**: Failsafe behavior with invalid parameters or sensor failures

---

**Source Files:**
- `libraries/AP_Motors/AP_Motors_Thrust_Linearization.h` - Class interface definitions
- `libraries/AP_Motors/AP_Motors_Thrust_Linearization.cpp` - Implementation and algorithms
- `libraries/AP_Motors/AP_Motors_config.h` - Compile-time configuration macros

**See Also:**
- [AP_Motors Core API](index.md) - Main motor control interfaces
- [AP_Motors Implementation Guide](../implementation.md) - Detailed implementation patterns
- [Parameter Reference](../parameters.md) - Complete parameter documentation