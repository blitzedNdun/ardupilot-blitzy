# AC_CommandModel API Documentation

## Overview

The AC_CommandModel library provides a parameter framework for shaping pilot input commands in ArduPilot's attitude control system. This class manages the configuration of rate limiting, exponential curves, and time constants that directly affect how pilot stick inputs are interpreted and translated into vehicle attitude commands.

## Architecture

```mermaid
classDiagram
    class AC_CommandModel {
        -AP_Float rate_tc
        -AP_Float rate
        -AP_Float expo
        -float default_rate_tc
        -float default_rate
        -float default_expo
        +AC_CommandModel(float, float, float)
        +get_rate_tc() float
        +get_rate() float
        +get_expo() float
        +set_rate(float) void
        +var_info[] AP_Param::GroupInfo
    }
    class AP_Param {
        <<interface>>
    }
    AC_CommandModel --> AP_Param : uses
```

## Key Components

### Core Parameters
- **rate**: Maximum angular rate command limit (deg/s)
- **expo**: Exponential curve shaping for stick response
- **rate_tc**: Rate control input time constant for response characteristics

### Parameter Management
- **AP_Param Integration**: Full parameter system integration with persistent storage
- **Default Value Handling**: Constructor-based default parameter initialization
- **Runtime Configuration**: Dynamic parameter updates through ground control stations

## Class Reference

### Constructor

#### AC_CommandModel::AC_CommandModel(float initial_rate, float initial_expo, float initial_tc)

**@brief** Initialize command model with default parameter values

**@details** Constructs a new AC_CommandModel instance with specified default values for rate limiting, exponential response curves, and time constants. The constructor establishes the parameter framework and sets up default values that will be used if no custom configuration is provided through the parameter system.

**@param[in]** initial_rate Maximum angular rate limit in degrees per second (typical range: 1-360 deg/s)  
**@param[in]** initial_expo Exponential curve coefficient for stick response shaping (range: -0.5 to 1.0)  
**@param[in]** initial_tc Rate control time constant in seconds affecting response characteristics (range: 0-1 s)  

**@note** Default values should be carefully chosen based on vehicle dynamics and safety requirements  
**@warning** Extreme parameter values can lead to vehicle instability or poor control response

**Source:** `/libraries/AC_AttitudeControl/AC_CommandModel.cpp:42-48`

---

### Parameter Accessors

#### float AC_CommandModel::get_rate_tc() const

**@brief** Retrieve the current rate control time constant

**@details** Returns the currently configured time constant that affects how quickly the vehicle responds to rate commands. Lower values result in sharper, more immediate response while higher values provide softer, more gradual response characteristics.

**@return** Current rate time constant in seconds

**@note** Called at high frequency (typically 400Hz) during attitude control loops  
**@warning** Critical for flight characteristics - modification affects vehicle handling

**Source:** `/libraries/AC_AttitudeControl/AC_CommandModel.h:17`

#### float AC_CommandModel::get_rate() const

**@brief** Retrieve the maximum commanded angular rate limit

**@details** Returns the maximum angular rate that can be commanded by pilot input or autonomous navigation systems. This parameter acts as a safety limit preventing excessive rotation rates that could lead to vehicle instability or loss of control.

**@return** Maximum angular rate in degrees per second

**@note** Used for input scaling and safety limiting in control algorithms  
**@warning** Must not exceed vehicle's physical limitations or stability margins

**Source:** `/libraries/AC_AttitudeControl/AC_CommandModel.h:18`

#### float AC_CommandModel::get_expo() const

**@brief** Retrieve the exponential curve shaping coefficient

**@details** Returns the exponential coefficient used to shape the relationship between stick input and commanded rate. Positive values provide more sensitive response around center stick with reduced sensitivity at stick extremes. Zero provides linear response, while negative values invert the curve characteristics.

**@return** Exponential shaping coefficient (dimensionless)

**@note** Affects pilot feel and control precision across the input range  
**@warning** Inappropriate expo settings can make vehicle difficult to control precisely

**Source:** `/libraries/AC_AttitudeControl/AC_CommandModel.h:19`

---

### Parameter Modifiers

#### void AC_CommandModel::set_rate(float input)

**@brief** Update the maximum angular rate limit

**@details** Dynamically modifies the maximum angular rate limit that can be commanded. This method provides runtime adjustment of rate limits, typically used for flight mode transitions, failsafe conditions, or automated tuning procedures.

**@param[in]** input New maximum rate limit in degrees per second (must be within valid range)

**@note** Changes take effect immediately and affect subsequent command processing  
**@warning** Rate limit changes during flight must be gradual to maintain control stability

**Source:** `/libraries/AC_AttitudeControl/AC_CommandModel.h:22`

---

## Parameter Documentation

### RATE Parameter

**@Param** RATE  
**@DisplayName** Maximum Controlled Rate  
**@Description** Sets the maximum rate commanded by pilot input or autonomous systems. This parameter acts as a safety limit and affects the overall aggressiveness of vehicle response to control inputs.

**@Units** deg/s  
**@Range** 1 360  
**@User** Standard  
**@Values**  
- 45: Conservative (trainer aircraft)
- 90: Standard (normal operations)
- 180: Aggressive (sport flying)
- 360: Extreme (aerobatic operations)

**@note** Higher rates require more precise tuning and pilot skill  
**@warning** Rates above 180 deg/s may cause control authority saturation

**Source:** `/libraries/AC_AttitudeControl/AC_CommandModel.cpp:12-18`

### EXPO Parameter

**@Param** EXPO  
**@DisplayName** Controlled Expo  
**@Description** Exponential curve applied to pilot input to allow finer control around center stick while maintaining full rate capability at stick extremes. Positive values increase sensitivity around center, negative values reduce it.

**@Range** -0.5 1.0  
**@User** Advanced  
**@Values**  
- 0: Disabled (linear response)
- 0.1: Very Low (subtle curve)
- 0.2: Low (gentle curve)
- 0.3: Medium (moderate curve)
- 0.4: High (pronounced curve)
- 0.5: Very High (aggressive curve)

**@note** Expo adjustment affects pilot feel and precision control capability  
**@warning** Extreme expo values can make vehicle response unpredictable

**Source:** `/libraries/AC_AttitudeControl/AC_CommandModel.cpp:20-26`

### RATE_TC Parameter

**@Param** RATE_TC  
**@DisplayName** Rate control input time constant  
**@Description** Time constant affecting how quickly commanded rates respond to input changes. Lower values provide sharper response while higher values provide softer, more filtered response characteristics.

**@Units** s  
**@Range** 0 1  
**@Increment** 0.01  
**@User** Standard  
**@Values**  
- 0.05: Very Crisp (immediate response)
- 0.1: Crisp (quick response)
- 0.15: Medium (balanced response)
- 0.2: Soft (gentle response)
- 0.5: Very Soft (heavily filtered)

**@note** Time constant affects overall system response and stability margins  
**@warning** Very low values may amplify noise and reduce stability

**Source:** `/libraries/AC_AttitudeControl/AC_CommandModel.cpp:28-36`

---

## Integration Guide

### Basic Usage

```cpp
// Initialize command model with default values
AC_CommandModel cmd_model(90.0f,     // 90 deg/s max rate
                         0.2f,      // 0.2 expo coefficient
                         0.15f);    // 0.15s time constant

// Retrieve current configuration
float max_rate = cmd_model.get_rate();
float expo_curve = cmd_model.get_expo();
float time_constant = cmd_model.get_rate_tc();

// Update rate limit during flight mode change
cmd_model.set_rate(45.0f);  // Reduce to conservative rate
```

### Parameter System Integration

The AC_CommandModel class integrates seamlessly with ArduPilot's parameter system:

```cpp
// Parameter access through standard AP_Param interface
// Parameters automatically saved to persistent storage
// Ground control station can modify parameters remotely
// Parameter validation ensures safe operational ranges
```

### Safety Considerations

#### Input Validation
- All rate inputs are constrained to the valid range (1-360 deg/s)
- Expo values are limited to prevent unstable response curves
- Time constants are bounded to maintain system stability

#### Failsafe Integration
- Rate limits provide automatic protection against excessive commands
- Parameter validation prevents dangerous configuration changes
- Default values ensure safe operation even with corrupted parameters

#### Real-time Performance
- All accessor methods are lightweight and suitable for high-frequency calls
- Parameter updates are atomic to prevent inconsistent states
- No dynamic memory allocation in operational methods

---

## Testing

The AC_CommandModel class supports comprehensive testing through:

### Unit Testing
- Parameter initialization verification
- Accessor method validation
- Boundary condition testing
- Default value handling

### Integration Testing  
- Parameter system integration
- Control loop integration
- Failsafe scenario validation
- Performance characteristic verification

### Flight Testing
- Pilot input response validation
- Rate limiting effectiveness
- Expo curve behavior verification
- Time constant response characteristics

**Source Citations:**
- Class definition: `/libraries/AC_AttitudeControl/AC_CommandModel.h:12-36`
- Parameter implementation: `/libraries/AC_AttitudeControl/AC_CommandModel.cpp:10-39`
- Constructor implementation: `/libraries/AC_AttitudeControl/AC_CommandModel.cpp:42-48`

---

## Related Documentation

- [AC_AttitudeControl API](./AC_AttitudeControl.md) - Main attitude control system
- [AP_Param Guide](../../AP_Param/docs/parameter_guide.md) - Parameter system documentation
- [Pilot Input Processing](../guides/pilot_input.md) - Input processing architecture
- [Safety Systems](../guides/safety_systems.md) - Safety-critical system design