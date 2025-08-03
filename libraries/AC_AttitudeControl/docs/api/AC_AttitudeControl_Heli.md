# AC_AttitudeControl_Heli API Reference

## Overview

The AC_AttitudeControl_Heli class provides helicopter-specific attitude control capabilities for ArduPilot, extending the base AC_AttitudeControl class with specialized algorithms for traditional helicopters. This implementation includes swashplate mixing, tail rotor control, collective pitch management, and helicopter-specific safety systems.

**Source Files:**
- `libraries/AC_AttitudeControl/AC_AttitudeControl_Heli.h` - Class declaration and interface
- `libraries/AC_AttitudeControl/AC_AttitudeControl_Heli.cpp` - Implementation

**Key Features:**
- Traditional helicopter swashplate control with pirouette compensation
- Flybar passthrough mode for mechanical flybar systems
- Tail rotor passthrough and anti-torque management
- Leaky integrator for helicopter-specific stability
- Inverted flight support
- Hover roll trim for tail rotor thrust compensation

## Class Declaration

```cpp
class AC_AttitudeControl_Heli : public AC_AttitudeControl
```

**Inheritance:** Inherits from `AC_AttitudeControl` base class

**Constructor:**
```cpp
AC_AttitudeControl_Heli(AP_AHRS_View &ahrs,
                       const AP_MultiCopter &aparm,
                       AP_MotorsHeli& motors);
```

## Core Methods

### Constructor and Initialization

#### `AC_AttitudeControl_Heli()`
```cpp
AC_AttitudeControl_Heli(AP_AHRS_View &ahrs, 
                       const AP_MultiCopter &aparm, 
                       AP_MotorsHeli& motors)
```

**Brief:** Constructs helicopter attitude controller with hardware abstraction and motor interfaces.

**Details:** Initializes the helicopter-specific attitude control system with AHRS sensor fusion, vehicle parameters, and helicopter motor mixing interface. Sets up default PID gains optimized for helicopter dynamics and configures helicopter-specific flags for leaky integrator, flybar passthrough, and tail passthrough modes.

**Parameters:**
- `ahrs` - AHRS view interface for attitude and angular rate data
- `aparm` - Vehicle configuration parameters including angle limits
- `motors` - Helicopter motor interface for swashplate and tail rotor control

**Note:** Called during vehicle initialization to establish helicopter control parameters
**Warning:** Requires proper AHRS calibration before use

### Rate Controller Interface

#### `get_rate_roll_pid()` / `get_rate_pitch_pid()` / `get_rate_yaw_pid()`
```cpp
AC_PID& get_rate_roll_pid() override;
AC_PID& get_rate_pitch_pid() override; 
AC_PID& get_rate_yaw_pid() override;
const AC_PID& get_rate_roll_pid() const override;
const AC_PID& get_rate_pitch_pid() const override;
const AC_PID& get_rate_yaw_pid() const override;
```

**Brief:** Provides access to helicopter-specific PID rate controllers for each axis.

**Details:** Returns references to AC_HELI_PID controllers tuned specifically for helicopter dynamics. Each controller includes helicopter-optimized default gains, leaky integrator support, and notch filter capabilities for vibration rejection.

**Returns:** Reference to the corresponding axis PID controller

**Note:** Controllers are pre-configured with helicopter-appropriate defaults
**Warning:** Modifying PID gains requires understanding of helicopter stability margins

### Passthrough Control

#### `passthrough_bf_roll_pitch_rate_yaw_rads()`
```cpp
void passthrough_bf_roll_pitch_rate_yaw_rads(float roll_passthrough_rads, 
                                           float pitch_passthrough_rads, 
                                           float yaw_rate_bf_rads) override;
```

**Brief:** Enables direct passthrough of pilot roll and pitch inputs to swashplate for flybar acro mode.

**Details:** In flybar mode, bypasses attitude stabilization for roll and pitch axes, allowing direct pilot control of swashplate servos. This mode is essential for mechanical flybar helicopters where the flybar provides primary stability. Yaw remains rate-controlled for anti-torque management. Sets internal passthrough flags and converts inputs to centidegree storage format.

**Parameters:**
- `roll_passthrough_rads` - Direct pilot roll input in radians (-π/4 to π/4 typical)
- `pitch_passthrough_rads` - Direct pilot pitch input in radians (-π/4 to π/4 typical)  
- `yaw_rate_bf_rads` - Desired yaw rate in body frame radians per second

**Note:** Used primarily in ACRO flight mode with flybar helicopters
**Warning:** Requires experienced pilot as attitude stabilization is disabled for roll/pitch

#### `input_rate_bf_roll_pitch_yaw_rads()`
```cpp
void input_rate_bf_roll_pitch_yaw_rads(float roll_rate_bf_rads, 
                                      float pitch_rate_bf_rads, 
                                      float yaw_rate_bf_rads) override;
```

**Brief:** Sets desired angular rates in body frame for fully stabilized helicopter control.

**Details:** Processes body-frame angular velocity commands through acceleration limiting and applies them to the helicopter rate controllers. Designed for external gyro systems or non-flybar helicopters requiring full 3-axis rate control. Stores yaw passthrough for tail rotor management.

**Parameters:**
- `roll_rate_bf_rads` - Desired roll rate in body frame radians per second
- `pitch_rate_bf_rads` - Desired pitch rate in body frame radians per second
- `yaw_rate_bf_rads` - Desired yaw rate in body frame radians per second

**Note:** Called at main loop rate (typically 400Hz) for stabilized flight modes

### Core Control Loop

#### `rate_controller_run()`
```cpp
virtual void rate_controller_run() override;
```

**Brief:** Executes the main helicopter rate control loop at high frequency.

**Details:** Core control function called at 100Hz or higher that manages helicopter attitude control. Processes gyroscope feedback, computes PID corrections, and dispatches commands to swashplate and tail rotor. Handles flybar passthrough mode, tail passthrough mode, and normal stabilized control based on configuration flags. Includes system identification support and actuator command integration.

**Note:** Must be called at minimum 100Hz for stable helicopter control
**Warning:** Critical for flight safety - any interruption can cause loss of control

**Control Flow:**
1. Updates angular velocity targets with system identification inputs
2. Retrieves latest gyroscope measurements with timestamp
3. Executes flybar passthrough or PID-based roll/pitch control
4. Executes tail passthrough or anti-torque yaw control  
5. Clears system identification inputs for next cycle

### Helicopter-Specific Configuration

#### `use_leaky_i()`
```cpp
void use_leaky_i(bool leaky_i) override;
```

**Brief:** Configures leaky integrator mode for helicopter-specific integral management.

**Details:** Enables or disables leaky integrator functionality in the rate controllers. Leaky integrators gradually reduce accumulated integral term over time, preventing excessive buildup that can cause instability in helicopters. Particularly important for helicopters due to their inherent instability and requirement for constant control corrections.

**Parameters:**
- `leaky_i` - True to enable leaky integrator, false for standard integrator behavior

**Note:** Default is enabled (true) for helicopters
**Warning:** Disabling may cause integral windup and control instability

#### `use_flybar_passthrough()`
```cpp
void use_flybar_passthrough(bool passthrough, bool tail_passthrough) override;
```

**Brief:** Configures passthrough modes for flybar helicopters and tail rotor control.

**Details:** Sets the helicopter control system to bypass attitude stabilization for mechanical flybar systems. When flybar passthrough is enabled, pilot roll and pitch inputs are sent directly to swashplate servos, relying on the mechanical flybar for stability. Tail passthrough allows direct pilot control of tail rotor for advanced flight modes.

**Parameters:**
- `passthrough` - True to enable flybar passthrough mode for roll/pitch
- `tail_passthrough` - True to enable direct tail rotor control

**Note:** Essential for proper control of flybar helicopters
**Warning:** Only use with properly configured mechanical flybar systems

#### `set_hover_roll_trim_scalar()`
```cpp
void set_hover_roll_trim_scalar(float scalar) override;
```

**Brief:** Sets scaling factor for hover roll trim to counter tail rotor thrust.

**Details:** Adjusts the application of hover roll trim based on flight conditions. The scalar allows dynamic adjustment of roll trim compensation, useful when rotor speed or tail rotor effectiveness changes with flight regime. Typically used to reduce trim in forward flight where tail rotor effectiveness varies.

**Parameters:**
- `scalar` - Scaling factor from 0.0 to 1.0 (1.0 = full trim, 0.0 = no trim)

**Note:** Used by vehicle code to adapt to varying flight conditions

#### `get_roll_trim_cd()`
```cpp
float get_roll_trim_cd() override;
```

**Brief:** Returns the current roll trim angle in centidegrees for hover collective learning.

**Details:** Calculates the roll trim adjustment required to counter tail rotor thrust in hover. The trim value is automatically adjusted for inverted flight conditions where tail rotor thrust direction reverses. Used primarily during hover collective learning and auto-trim functions.

**Returns:** Roll trim angle in centidegrees (-1000 to 1000 range)

**Note:** Value is automatically inverted for inverted flight modes
**Warning:** Improper trim can cause hover instability

### Throttle and Collective Control

#### `set_throttle_out()`
```cpp
void set_throttle_out(float throttle_in, bool apply_angle_boost, float filt_cutoff) override;
```

**Brief:** Sets helicopter collective/throttle output with angle compensation and filtering.

**Details:** Manages helicopter collective pitch and throttle output with optional angle boost compensation for aggressive maneuvering. Unlike multirotors, helicopters require careful collective management that considers rotor loading, autorotation capability, and power available. Includes throttle filtering and lean angle limiting specific to helicopter aerodynamics.

**Parameters:**
- `throttle_in` - Desired collective/throttle (0.0 to 1.0 nominal)
- `apply_angle_boost` - True to compensate for attitude angles increasing collective demand
- `filt_cutoff` - Low-pass filter cutoff frequency for throttle smoothing

**Note:** Angle boost is disabled during autorotation for safety
**Warning:** Collective limits are critical for autorotation entry

#### `get_throttle_boosted()`
```cpp
float get_throttle_boosted(float throttle_in);
```

**Brief:** Calculates angle-compensated throttle for helicopter collective management.

**Details:** Computes collective pitch adjustment needed to maintain thrust vector effectiveness during attitude changes. For helicopters, this compensation is applied around the zero-thrust collective position rather than full collective range. Includes inverted flight compensation where collective response reverses.

**Parameters:**
- `throttle_in` - Base throttle/collective value (0.0 to 1.0)

**Returns:** Angle-compensated throttle value

**Note:** Compensation is applied around collective mid-point for helicopters
**Warning:** Critical for maintaining altitude during aggressive maneuvering

### Altitude Hold and Angle Limiting

#### `update_althold_lean_angle_max()`
```cpp
void update_althold_lean_angle_max(float throttle_in) override;
```

**Brief:** Updates maximum lean angle limits based on available collective for altitude hold modes.

**Details:** Calculates the maximum allowable lean angle before altitude control authority is compromised. For helicopters, uses 95% of maximum collective before limiting frame angles, providing reserve collective for altitude corrections. The limit is smoothly updated with a time constant to prevent abrupt changes.

**Parameters:**
- `throttle_in` - Current collective/throttle demand

**Note:** Helicopter limit is more conservative than multirotor (95% vs higher limits)
**Warning:** Exceeding limits will compromise altitude hold performance

### Attitude Input Methods

#### `input_euler_angle_roll_pitch_euler_rate_yaw_rad()`
```cpp
void input_euler_angle_roll_pitch_euler_rate_yaw_rad(float euler_roll_angle_rad, 
                                                    float euler_pitch_angle_rad, 
                                                    float euler_yaw_rate_rads) override;
```

**Brief:** Sets desired roll and pitch angles with yaw rate for helicopter attitude control.

**Details:** Processes Euler angle commands for roll and pitch with rate-based yaw control, accounting for inverted flight mode where roll commands are reversed. Applies acceleration-limited input shaping for smooth transitions and computes body-frame angular velocity targets for the rate controllers.

**Parameters:**
- `euler_roll_angle_rad` - Desired roll angle in radians
- `euler_pitch_angle_rad` - Desired pitch angle in radians  
- `euler_yaw_rate_rads` - Desired yaw rate in radians per second

**Note:** Roll angle is automatically inverted for inverted flight mode

#### `input_euler_angle_roll_pitch_yaw_rad()`
```cpp
void input_euler_angle_roll_pitch_yaw_rad(float euler_roll_angle_rad, 
                                         float euler_pitch_angle_rad, 
                                         float euler_yaw_angle_rad, 
                                         bool slew_yaw) override;
```

**Brief:** Sets desired roll, pitch, and yaw angles for absolute attitude control.

**Details:** Accepts complete Euler angle setpoints for helicopter attitude control with optional yaw slew limiting. Automatically handles inverted flight compensation where roll reference is reversed. Input shaping and acceleration limits ensure smooth attitude transitions.

**Parameters:**
- `euler_roll_angle_rad` - Desired roll angle in radians
- `euler_pitch_angle_rad` - Desired pitch angle in radians
- `euler_yaw_angle_rad` - Desired yaw angle in radians
- `slew_yaw` - True to apply yaw slew rate limiting

**Note:** Used for waypoint navigation and guided mode attitude commands

### Thrust Vector Control

#### `input_thrust_vector_rate_heading_rads()`
```cpp
void input_thrust_vector_rate_heading_rads(const Vector3f& thrust_vector, 
                                          float heading_rate_rads, 
                                          bool slew_yaw = true) override;
```

**Brief:** Sets desired thrust vector direction with heading rate for advanced control.

**Details:** Converts thrust vector commands to appropriate attitude targets for helicopter control. In normal flight, uses standard thrust vector processing. For inverted flight, converts thrust vector to roll/pitch angles and adds π to roll angle for proper inverted orientation.

**Parameters:**
- `thrust_vector` - Desired thrust direction as 3D vector
- `heading_rate_rads` - Desired heading change rate in radians per second
- `slew_yaw` - True to apply heading slew limits (default: true)

**Note:** Thrust vector advantages are reduced in inverted flight mode

#### `input_thrust_vector_heading_rad()`
```cpp
void input_thrust_vector_heading_rad(const Vector3f& thrust_vector, 
                                    float heading_angle_rad, 
                                    float heading_rate_rads) override;
```

**Brief:** Sets desired thrust vector and absolute heading for helicopter navigation.

**Details:** Advanced control interface allowing independent specification of thrust direction and heading angle. Particularly useful for helicopters performing precision positioning where thrust direction may differ from nose orientation. Handles inverted flight by converting to Euler angles with appropriate roll correction.

**Parameters:**
- `thrust_vector` - Desired thrust direction as 3D vector
- `heading_angle_rad` - Desired heading angle in radians
- `heading_rate_rads` - Heading rate limit in radians per second

**Note:** Enables advanced helicopter flight patterns with independent thrust and heading

### Inverted Flight Support

#### `set_inverted_flight()`
```cpp
void set_inverted_flight(bool inverted) override;
```

**Brief:** Enables or disables inverted flight mode for aerobatic helicopters.

**Details:** Configures the attitude controller for inverted flight operation where the helicopter flies upside-down. When enabled, automatically adjusts roll commands, thrust vector processing, and hover trim calculations to account for reversed control and aerodynamic effects.

**Parameters:**
- `inverted` - True to enable inverted flight mode, false for normal flight

**Note:** Requires aerobatic helicopter configuration and experienced pilot
**Warning:** Inverted flight significantly changes helicopter handling characteristics

#### `get_inverted_flight()`
```cpp
bool get_inverted_flight() override;
```

**Brief:** Returns current inverted flight mode status.

**Details:** Queries whether the helicopter attitude controller is currently configured for inverted flight operation. Used by other systems to adapt behavior based on flight orientation.

**Returns:** True if inverted flight mode is active, false for normal flight

### Filter Configuration

#### `set_notch_sample_rate()`
```cpp
void set_notch_sample_rate(float sample_rate) override;
```

**Brief:** Configures notch filter sample rates for vibration rejection in helicopter PID controllers.

**Details:** Sets the sampling rate for notch filters in roll, pitch, and yaw rate controllers. Notch filters are critical for helicopters due to main rotor and tail rotor vibrations that can destabilize the control system. The sample rate must match the control loop frequency for proper filter operation.

**Parameters:**
- `sample_rate` - Filter sample rate in Hz (typically 400-8000Hz)

**Note:** Only effective when AP_FILTER_ENABLED is compiled in
**Warning:** Incorrect sample rate can make notch filters ineffective

## Configuration Parameters

### Hover Roll Trim Parameters

#### `HOVR_ROL_TRM` (AC_AttitudeControl_Heli)
- **Description:** Trim the hover roll angle to counter tail rotor thrust in a hover
- **Units:** centidegrees  
- **Range:** 0 to 1000
- **Increment:** 10
- **Default:** 300 centidegrees
- **User Level:** Advanced

**Details:** Compensates for tail rotor thrust that creates a rolling moment in hover. The value represents the roll angle offset applied during hover to maintain level flight. Proper trim reduces pilot workload and improves hover stability.

### Rate Controller PID Parameters

#### Roll Axis Rate Controller

- **`RAT_RLL_P`** - Roll axis rate controller P gain (0.0-0.35, increment 0.005)
- **`RAT_RLL_I`** - Roll axis rate controller I gain (0.0-0.6, increment 0.01)  
- **`RAT_RLL_D`** - Roll axis rate controller D gain (0.0-0.03, increment 0.001)
- **`RAT_RLL_FF`** - Roll axis rate controller feed forward (0.05-0.5, increment 0.001)
- **`RAT_RLL_IMAX`** - Roll axis rate controller I gain maximum (0-1, increment 0.01)
- **`RAT_RLL_FLTT`** - Roll axis rate controller target frequency in Hz (5-50 Hz)
- **`RAT_RLL_FLTE`** - Roll axis rate controller error frequency in Hz (5-50 Hz)
- **`RAT_RLL_FLTD`** - Roll axis rate controller derivative frequency in Hz (0-50 Hz)
- **`RAT_RLL_SMAX`** - Roll slew rate limit (0-200, increment 0.5)

#### Pitch Axis Rate Controller  

- **`RAT_PIT_P`** - Pitch axis rate controller P gain (0.0-0.35, increment 0.005)
- **`RAT_PIT_I`** - Pitch axis rate controller I gain (0.0-0.6, increment 0.01)
- **`RAT_PIT_D`** - Pitch axis rate controller D gain (0.0-0.03, increment 0.001)  
- **`RAT_PIT_FF`** - Pitch axis rate controller feed forward (0.05-0.5, increment 0.001)
- **`RAT_PIT_IMAX`** - Pitch axis rate controller I gain maximum (0-1, increment 0.01)
- **`RAT_PIT_FLTT`** - Pitch axis rate controller target frequency in Hz (5-50 Hz)
- **`RAT_PIT_FLTE`** - Pitch axis rate controller error frequency in Hz (5-50 Hz)
- **`RAT_PIT_FLTD`** - Pitch axis rate controller derivative frequency in Hz (0-50 Hz)
- **`RAT_PIT_SMAX`** - Pitch slew rate limit (0-200, increment 0.5)

#### Yaw Axis Rate Controller

- **`RAT_YAW_P`** - Yaw axis rate controller P gain (0.18-0.60, increment 0.005)
- **`RAT_YAW_I`** - Yaw axis rate controller I gain (0.01-0.2, increment 0.01)
- **`RAT_YAW_D`** - Yaw axis rate controller D gain (0.0-0.02, increment 0.001)
- **`RAT_YAW_FF`** - Yaw axis rate controller feed forward (0-0.5, increment 0.001)
- **`RAT_YAW_IMAX`** - Yaw axis rate controller I gain maximum (0-1, increment 0.01)
- **`RAT_YAW_FLTT`** - Yaw axis rate controller target frequency in Hz (5-50 Hz)
- **`RAT_YAW_FLTE`** - Yaw axis rate controller error frequency in Hz (5-50 Hz)
- **`RAT_YAW_FLTD`** - Yaw axis rate controller derivative frequency in Hz (0-50 Hz)
- **`RAT_YAW_SMAX`** - Yaw slew rate limit (0-200, increment 0.5)

### Helicopter-Specific Parameters

#### `PIRO_COMP` (Pirouette Compensation)
- **Description:** Pirouette compensation enabled
- **Values:** 0=Disabled, 1=Enabled
- **Default:** 0 (Disabled)
- **User Level:** Advanced

**Details:** Enables pirouette compensation which rotates the roll and pitch I-terms as the helicopter rotates in yaw. This prevents instability during fast yaw rotations where built-up I-terms in one axis must transfer to another as the helicopter rotates.

## Default PID Gains

### Roll and Pitch Rate Controllers
```cpp
#define AC_ATC_HELI_RATE_RP_P           0.024f
#define AC_ATC_HELI_RATE_RP_I           0.15f  
#define AC_ATC_HELI_RATE_RP_D           0.001f
#define AC_ATC_HELI_RATE_RP_IMAX        0.4f
#define AC_ATC_HELI_RATE_RP_FF          0.15f
#define AC_ATC_HELI_RATE_RP_FILT_HZ     20.0f
```

### Yaw Rate Controller
```cpp
#define AC_ATC_HELI_RATE_YAW_P          0.18f
#define AC_ATC_HELI_RATE_YAW_I          0.12f
#define AC_ATC_HELI_RATE_YAW_D          0.003f
#define AC_ATC_HELI_RATE_YAW_IMAX       0.4f
#define AC_ATC_HELI_RATE_YAW_FF         0.024f
#define AC_ATC_HELI_RATE_YAW_FILT_HZ    20.0f
```

## Helicopter-Specific Constants

### Control Limits
```cpp
#define AC_ATTITUDE_HELI_ANGLE_LIMIT_THROTTLE_MAX    0.95f    // 95% max collective before limiting
#define AC_ATTITUDE_HELI_RATE_INTEGRATOR_LEAK_RATE   0.02f    // Leaky integrator rate
#define AC_ATTITUDE_HELI_HOVER_ROLL_TRIM_DEFAULT     300      // Default hover trim (cdeg)
#define AC_ATTITUDE_HELI_ACRO_OVERSHOOT_ANGLE_RAD    radians(30.0f)  // Max acro overshoot
#define AC_ATTITUDE_HELI_INVERTED_TRANSITION_TIME    3.0f     // Inverted transition time
```

## Safety Considerations

### Critical Safety Features

1. **Leaky Integrator:** Prevents integral windup that can cause loss of control
2. **Attitude Limits:** Conservative angle limits preserve collective authority for altitude control
3. **Hover Trim:** Automatic compensation for tail rotor torque effects
4. **Flybar Support:** Safe passthrough for mechanical stability systems
5. **Inverted Flight Protection:** Proper control authority in aerobatic configurations

### Pre-flight Validation

Before flight, verify:
- Proper rotor direction and swashplate movement
- Correct tail rotor response direction  
- Hover trim is within reasonable range (-1000 to +1000 cdeg)
- PID gains are appropriate for helicopter size and dynamics
- Flybar passthrough settings match helicopter configuration

### Emergency Procedures

In case of control problems:
1. **Immediate:** Switch to manual flight mode if possible
2. **Autorotation:** Ensure collective range allows autorotation entry
3. **Hover Trim:** Disable if causing continuous rolling tendency
4. **PID Reset:** Land and reset rate controller integral terms if oscillations occur

## Integration with Helicopter Systems

### Swashplate Mixing Integration

The attitude controller interfaces with the AP_MotorsHeli class for swashplate control:
- Roll/pitch commands are converted to swashplate servo positions
- Collective commands control main rotor thrust
- Mixing algorithms account for swashplate geometry
- Servo limits and trim values are applied at the motor mixing level

### Tail Rotor Anti-Torque

Yaw control integrates with tail rotor management:
- Yaw rate commands translated to tail rotor collective
- Anti-torque compensation for main rotor torque changes
- Hover trim automatically compensates for residual torque
- Tail rotor authority limits prevent over-speeding

### Rotor Speed Management

The attitude controller coordinates with rotor speed control:
- Collective changes trigger rotor speed adjustments  
- Rate control authority scales with rotor RPM
- Governor integration for constant rotor speed
- Emergency autorotation detection and response

## Usage Examples

### Basic Helicopter Setup
```cpp
// Create helicopter attitude controller
AC_AttitudeControl_Heli attitude_control(ahrs, vehicle_params, motors_heli);

// Configure for standard helicopter
attitude_control.use_leaky_i(true);                    // Enable leaky integrator
attitude_control.use_flybar_passthrough(false, false); // Disable passthrough modes
attitude_control.set_inverted_flight(false);           // Normal flight orientation

// Set up PID gains (example values)
attitude_control.get_rate_roll_pid().set_gains(0.024f, 0.15f, 0.001f, 0.15f);
attitude_control.get_rate_pitch_pid().set_gains(0.024f, 0.15f, 0.001f, 0.15f);
attitude_control.get_rate_yaw_pid().set_gains(0.18f, 0.12f, 0.003f, 0.024f);
```

### Flybar Helicopter Configuration
```cpp
// Configure for flybar helicopter in ACRO mode
attitude_control.use_flybar_passthrough(true, false);  // Enable flybar passthrough

// In main control loop for ACRO mode:
float pilot_roll = channel_roll->get_control_in_rad();
float pilot_pitch = channel_pitch->get_control_in_rad();  
float pilot_yaw_rate = channel_yaw->get_control_in_rad();

attitude_control.passthrough_bf_roll_pitch_rate_yaw_rads(
    pilot_roll, pilot_pitch, pilot_yaw_rate);
```

### Stabilized Flight Mode
```cpp
// In main control loop for stabilized modes:
float target_roll = desired_roll_angle_rad;
float target_pitch = desired_pitch_angle_rad;
float target_yaw_rate = pilot_yaw_rate_rads;

attitude_control.input_euler_angle_roll_pitch_euler_rate_yaw_rad(
    target_roll, target_pitch, target_yaw_rate);

// Execute rate controller at high frequency (≥100Hz)
attitude_control.rate_controller_run();
```

### Hover Trim Adjustment
```cpp
// During hover collective learning
float current_roll_trim = attitude_control.get_roll_trim_cd();

// Adjust trim scalar based on flight condition
float trim_scalar = calculate_trim_scalar_for_conditions();
attitude_control.set_hover_roll_trim_scalar(trim_scalar);

// Trim will automatically apply with next control cycle
```

## Performance Characteristics

### Control Loop Timing
- **Minimum Rate:** 100Hz for stable helicopter control
- **Recommended Rate:** 400Hz for optimal performance  
- **Maximum Rate:** 8kHz (limited by sensor update rates)

### Computational Requirements
- **CPU Usage:** ~2-3% of control loop time on typical flight controllers
- **Memory Usage:** ~2KB RAM for PID controllers and state variables
- **Flash Usage:** ~8KB program memory for helicopter-specific code

### Latency Requirements
- **Sensor to Output:** <2.5ms total latency for stability
- **Command Response:** <10ms for pilot input recognition
- **Mode Transitions:** <50ms for safe mode switching

## Troubleshooting

### Common Issues

1. **Oscillations in Hover**
   - Check PID gains, particularly P and D terms
   - Verify notch filter configuration for main rotor frequency
   - Ensure mechanical setup is rigid and properly balanced

2. **Drift in Hover**
   - Adjust hover roll trim (HOVR_ROL_TRM parameter)
   - Check for CG offset or rotor track issues
   - Verify tail rotor effectiveness and trim

3. **Poor Response to Controls**
   - Increase P gains cautiously
   - Check for servo linkage slop or binding
   - Verify swashplate geometry in motor mixing

4. **Unstable in Forward Flight**
   - Reduce I gains to prevent speed-sensitive oscillation
   - Check for servo authority limits at high speeds
   - Verify cyclic-to-collective mixing (if applicable)

### Parameter Tuning Guidelines

1. **Start with Default Values:** Use helicopter-specific defaults as baseline
2. **P Gain Tuning:** Increase until oscillation appears, then reduce by 25%
3. **I Gain Tuning:** Add gradually until steady-state error is eliminated
4. **D Gain Tuning:** Use minimal D gain, increase only if needed for stability
5. **Filter Tuning:** Set notch filters to main rotor frequency harmonics

### Diagnostic Tools

- **Rate Controller Logs:** Monitor PID inputs/outputs for tuning
- **Hover Trim Logs:** Track trim application and effectiveness  
- **Vibration Analysis:** Use FFT analysis to identify problematic frequencies
- **Servo Position Logs:** Verify swashplate and tail rotor commands

## References

### Related Documentation
- [AC_AttitudeControl Base Class](AC_AttitudeControl.md) - Base attitude control interface
- [AP_MotorsHeli](../../AP_Motors/docs/AP_MotorsHeli.md) - Helicopter motor mixing
- [Helicopter Setup Guide](../guides/helicopter_setup.md) - Complete setup procedures

### Source Code References
- `libraries/AC_AttitudeControl/AC_AttitudeControl_Heli.h` - Class interface definition
- `libraries/AC_AttitudeControl/AC_AttitudeControl_Heli.cpp` - Implementation details
- `libraries/AP_Motors/AP_MotorsHeli.h` - Motor mixing interface
- `libraries/AC_PID/AC_HELI_PID.h` - Helicopter-specific PID controller

### Technical Specifications
- ArduPilot Helicopter Documentation: https://ardupilot.org/copter/docs/traditional-helicopters.html
- MAVLink Protocol: https://mavlink.io/en/ - For parameter access and tuning
- Traditional Helicopter Aerodynamics References for control theory background

---

**Note:** This documentation covers ArduPilot firmware version 4.5 and later. Earlier versions may have different parameter names or default values. Always verify parameter availability and ranges in your specific firmware build.

**Warning:** Helicopter flight is inherently dangerous. This documentation is for reference only and does not replace proper training, aircraft-specific setup procedures, or adherence to local aviation regulations. Always follow manufacturer guidelines and safety procedures.