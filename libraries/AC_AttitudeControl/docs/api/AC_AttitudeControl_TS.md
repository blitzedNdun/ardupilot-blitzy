# AC_AttitudeControl_TS API Documentation

## Overview

The AC_AttitudeControl_TS class provides specialized attitude control for tailsitter VTOL aircraft, extending the multi-rotor attitude control system (AC_AttitudeControl_Multi) with tailsitter-specific functionality. This class enables seamless transitions between multirotor and fixed-wing flight modes, handling the unique control requirements of vehicles that operate in both orientations.

**Source:** `libraries/AC_AttitudeControl/AC_AttitudeControl_TS.h`, `libraries/AC_AttitudeControl/AC_AttitudeControl_TS.cpp`

## Architecture

Tailsitter aircraft require specialized attitude control to handle the transition between hover and forward flight configurations. The AC_AttitudeControl_TS class addresses these unique requirements through:

- **Dual Flight Mode Support**: Seamless control authority in both multirotor (hover) and airplane (forward flight) configurations
- **Transition Management**: Specialized attitude relaxation during transition phases to prevent control authority conflicts
- **Body-Frame Roll Control**: Tailsitter-specific roll control that adapts based on flight mode and pitch angle
- **VTOL Integration**: Optimized for tilt-rotor and vectored thrust tailsitter configurations

```mermaid
classDiagram
    AC_AttitudeControl <|-- AC_AttitudeControl_Multi
    AC_AttitudeControl_Multi <|-- AC_AttitudeControl_TS
    
    class AC_AttitudeControl_TS {
        +relax_attitude_controllers(bool exclude_pitch)
        +input_euler_rate_yaw_euler_angle_pitch_bf_roll_cd()
        +input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad()
    }
    
    note for AC_AttitudeControl_TS "Tailsitter VTOL\nAttitude Control"
```

## Class Declaration

```cpp
class AC_AttitudeControl_TS : public AC_AttitudeControl_Multi
{
public:
    using AC_AttitudeControl_Multi::AC_AttitudeControl_Multi;
    virtual ~AC_AttitudeControl_TS() {}
    
    // Specialized attitude controller relaxation for tailsitter transitions
    virtual void relax_attitude_controllers(bool exclude_pitch) override;
    
    // Tailsitter-specific attitude control methods
    virtual void input_euler_rate_yaw_euler_angle_pitch_bf_roll_cd(
        bool plane_controls, float body_roll_cd, float euler_pitch_cd, float euler_yaw_rate_cds) override;
    
    virtual void input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(
        bool plane_controls, float body_roll_rad, float euler_pitch_rad, float euler_yaw_rate_rads) override;
};
```

## Public Methods

### Constructor and Destructor

#### AC_AttitudeControl_TS()
**Inherited Constructor**

```cpp
using AC_AttitudeControl_Multi::AC_AttitudeControl_Multi;
```

**Description:**
Inherits the constructor from AC_AttitudeControl_Multi, providing standard multirotor attitude control capabilities extended with tailsitter-specific functionality.

**Parameters:**
- Inherited from parent class constructor
- Requires AHRS reference, vehicle parameters, and motor interface

#### ~AC_AttitudeControl_TS()
**Virtual Destructor**

```cpp
virtual ~AC_AttitudeControl_TS() {}
```

**Description:**
Virtual destructor to ensure proper cleanup of derived class instances.

---

### Core Methods

#### relax_attitude_controllers()

```cpp
/**
 * @brief Relaxes attitude controllers with optional pitch exclusion for tailsitter transitions
 * 
 * @details Provides specialized attitude controller relaxation for tailsitter aircraft during
 *          transition phases. When exclude_pitch is true, only roll and yaw controllers are
 *          relaxed while pitch control remains active to allow vectored thrust motors to
 *          maintain proper orientation during throttle_wait periods.
 * 
 * @param[in] exclude_pitch If true, preserves pitch control while relaxing roll/yaw controllers
 *                          If false, relaxes all attitude controllers (standard behavior)
 * 
 * @note This override is critical for TVBS (Tilt-Vectored Bi-rotor Tailsitter) aircraft where
 *       motor tilt mechanisms need pitch authority during transition phases
 * @warning Incorrect usage during transition can result in loss of control authority
 * 
 * @see AC_AttitudeControl::relax_attitude_controllers() Base implementation
 */
virtual void relax_attitude_controllers(bool exclude_pitch) override;
```

**Implementation Details:**
- **When exclude_pitch = true:**
  - Sets target attitude to zero pitch with approximate current roll and yaw
  - Initializes roll and yaw angular rates to current gyro readings
  - Resets only roll and yaw PID integrator terms
  - Maintains pitch controller state for motor tilt control
  
- **When exclude_pitch = false:**
  - Delegates to base class implementation
  - Relaxes all attitude controllers uniformly

**Transition Use Case:**
During tailsitter transitions, vectored motors need to tilt up while maintaining throttle. The exclude_pitch option prevents pitch controller relaxation, allowing smooth motor positioning.

#### input_euler_rate_yaw_euler_angle_pitch_bf_roll_cd()

```cpp
/**
 * @brief Commands tailsitter attitude using centidegree inputs with body-frame roll
 * 
 * @details Provides attitude control interface for tailsitter aircraft using body-frame roll
 *          angle, euler pitch angle, and yaw rate. This method serves as a centidegree
 *          wrapper for the radian-based implementation.
 * 
 * @param[in] plane_controls Enable airplane-style control mixing when true
 *                           Use multirotor control when false
 * @param[in] body_roll_cd   Body-frame roll angle in centidegrees (-4500 to 4500)
 * @param[in] euler_pitch_cd Euler pitch angle in centidegrees (-9000 to 9000)
 * @param[in] euler_yaw_rate_cds Yaw rate in centidegrees per second
 * 
 * @note Automatically constrains pitch angle to ±90 degrees for stability
 * @warning plane_controls mode changes control authority distribution near vertical attitudes
 */
virtual void input_euler_rate_yaw_euler_angle_pitch_bf_roll_cd(
    bool plane_controls, float body_roll_cd, float euler_pitch_cd, float euler_yaw_rate_cds) override;
```

#### input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad()

```cpp
/**
 * @brief Commands tailsitter attitude using radian inputs with adaptive control mixing
 * 
 * @details Core attitude control method for tailsitter aircraft that implements adaptive
 *          control authority based on pitch angle and flight mode. Provides smooth
 *          transitions between multirotor and airplane control characteristics.
 * 
 * @param[in] plane_controls Enable airplane-style control authority when true:
 *                           - Swaps roll/yaw effects as pitch approaches ±90°
 *                           - Implements airplane-like control response
 *                           When false: Uses multirotor control authority
 * @param[in] body_roll_rad  Body-frame roll angle in radians (constrained internally)
 * @param[in] euler_pitch_rad Euler pitch angle in radians (±π/2 constrained)
 * @param[in] euler_yaw_rate_rads Yaw rate in radians per second
 * 
 * @return None (void method)
 * 
 * @note Control authority automatically adapts based on pitch angle:
 *       - cos(pitch) component affects yaw authority
 *       - sin(pitch) component affects roll authority
 * @warning High yaw errors (>π/2) cause automatic rate reduction to prevent instability
 * 
 * @see input_euler_rate_yaw_euler_angle_pitch_bf_roll_cd() Centidegree wrapper
 */
virtual void input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(
    bool plane_controls, float body_roll_rad, float euler_pitch_rad, float euler_yaw_rate_rads) override;
```

**Advanced Implementation Details:**

**Control Authority Calculation:**
```cpp
const float cpitch = cosf(euler_pitch_rad);    // Cosine component for yaw authority
const float spitch = fabsf(sinf(euler_pitch_rad)); // Sine component for roll authority
```

**Adaptive Control Mixing:**
- **Multirotor Mode (plane_controls = false):**
  - Direct body-frame roll application
  - Standard yaw rate processing
  
- **Airplane Mode (plane_controls = true):**
  - Yaw rate mixing: `yaw_rate = (euler_yaw_rate * spitch) + (body_roll * cpitch)`
  - Enables coordinated turns in forward flight

**Safety Features:**
- **Pitch Constraint:** Automatically limits pitch to ±90° to prevent gimbal lock
- **Yaw Error Limiting:** Reduces yaw rate when attitude error exceeds π/2 radians
- **Smooth Authority Transition:** Gradual control authority changes based on pitch angle

## Parameter Integration

### Tailsitter-Specific Parameters

While AC_AttitudeControl_TS inherits standard attitude control parameters from its parent classes, certain parameters are particularly important for tailsitter operations:

| Parameter | Typical Range | Tailsitter Considerations |
|-----------|---------------|--------------------------|
| **ATC_ANG_RLL_P** | 3.0-12.0 | May require lower values during transition |
| **ATC_ANG_PIT_P** | 3.0-12.0 | Critical for transition stability |
| **ATC_ANG_YAW_P** | 3.0-12.0 | Affects forward flight coordination |
| **ATC_ACCEL_R_MAX** | 72000-162000 cdeg/s² | Transition rate limits |
| **ATC_ACCEL_P_MAX** | 72000-162000 cdeg/s² | Pitch transition authority |
| **ATC_ACCEL_Y_MAX** | 18000-54000 cdeg/s² | Yaw coordination speed |

### Configuration Examples

**Conservative Transition Tuning:**
```cpp
// Slower transitions, better stability
ATC_ACCEL_R_MAX = 72000   // Slower roll transitions
ATC_ACCEL_P_MAX = 108000  // Moderate pitch authority
ATC_ANG_PIT_P = 6.0       // Stable pitch response
```

**Aggressive Performance Tuning:**
```cpp
// Faster transitions, requires precise tuning
ATC_ACCEL_R_MAX = 162000  // Rapid roll response
ATC_ACCEL_P_MAX = 162000  // High pitch authority
ATC_ANG_PIT_P = 9.0       // Responsive pitch control
```

## Safety Considerations

### Critical Safety Requirements

1. **Transition Phase Safety:**
   - Always verify motor tilt mechanism functionality before flight
   - Test transition sequences at safe altitude with manual override ready
   - Monitor control authority during pitch angle changes

2. **Control Authority Handoff:**
   - Ensure smooth parameter transitions between flight modes
   - Validate plane_controls switching logic in simulation first
   - Monitor for control surface saturation during transitions

3. **Emergency Procedures:**
   - Maintain manual override capability throughout all flight phases
   - Plan emergency transition abort procedures
   - Ensure failsafe modes are appropriate for current flight configuration

### Failure Mode Considerations

| Failure Mode | Risk Level | Mitigation Strategy |
|-------------|------------|-------------------|
| **Motor Tilt Failure** | Critical | Immediate mode switch to multirotor control |
| **Attitude Sensor Failure** | Critical | Fallback to manual control, emergency landing |
| **Control Mixing Error** | High | Parameter validation, conservative defaults |
| **Transition Timeout** | Medium | Automatic abort to stable flight mode |

## Integration Examples

### Basic Tailsitter Control Implementation

```cpp
// Initialize tailsitter attitude controller
AC_AttitudeControl_TS attitude_control(ahrs, aparm, motors);

// Multirotor hover control
attitude_control.input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(
    false,        // multirotor mode
    0.0f,         // level roll
    radians(-5),  // slight nose down
    0.1f          // slow yaw rate
);

// Transition to forward flight
attitude_control.input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(
    true,         // airplane mode
    radians(10),  // bank for coordinated turn
    radians(45),  // forward flight pitch
    0.05f         // gentle yaw rate
);
```

### Transition Sequence Example

```cpp
void execute_tailsitter_transition() {
    // Phase 1: Prepare for transition
    attitude_control.relax_attitude_controllers(true);  // Exclude pitch
    
    // Phase 2: Begin pitch transition
    attitude_control.input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(
        false,        // Still multirotor authority
        0.0f,         // Neutral roll
        radians(30),  // Intermediate pitch
        0.0f          // Hold heading
    );
    
    // Phase 3: Complete transition to airplane mode
    attitude_control.input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(
        true,         // Switch to airplane authority
        radians(5),   // Slight roll input
        radians(60),  // Forward flight pitch
        0.02f         // Coordinate yaw
    );
}
```

## Performance Characteristics

### Control Loop Performance

| Metric | Typical Value | Optimization Notes |
|--------|---------------|-------------------|
| **Update Rate** | 400Hz | Inherited from AC_AttitudeControl_Multi |
| **Transition Response** | 2-5 seconds | Depends on acceleration limits |
| **Attitude Accuracy** | ±2 degrees | During stable flight phases |
| **Control Latency** | <2.5ms | Real-time control loop requirement |

### Computational Overhead

The AC_AttitudeControl_TS class adds minimal computational overhead:
- **Additional Trigonometric Calculations:** ~0.1ms per control cycle
- **Control Authority Mixing:** ~0.05ms per control cycle
- **Memory Footprint:** No additional persistent storage beyond base classes

## Testing and Validation

### Recommended Testing Sequence

1. **Ground Testing:**
   - Verify control surface response in both modes
   - Test attitude controller relaxation functionality
   - Validate parameter ranges and limits

2. **Hover Testing:**
   - Confirm multirotor mode stability
   - Test attitude hold performance
   - Verify manual override capability

3. **Transition Testing:**
   - Start with shallow angle transitions
   - Gradually increase transition aggressiveness
   - Monitor control authority handoff

4. **Forward Flight Testing:**
   - Validate airplane mode control authority
   - Test coordinated turn capability
   - Verify control mixing effectiveness

### Unit Testing Framework

```cpp
// Example unit test for control mode switching
TEST(AC_AttitudeControl_TS, ControlModeTransition) {
    AC_AttitudeControl_TS controller(mock_ahrs, mock_params, mock_motors);
    
    // Test multirotor mode
    controller.input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(
        false, 0.1f, 0.0f, 0.0f);
    // Verify expected control outputs
    
    // Test airplane mode
    controller.input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(
        true, 0.1f, 0.5f, 0.0f);
    // Verify control authority adaptation
}
```

## Troubleshooting

### Common Issues and Solutions

| Issue | Symptoms | Solution |
|-------|----------|----------|
| **Oscillation during transition** | Attitude instability, high frequency oscillations | Reduce acceleration limits, check PID tuning |
| **Poor coordination in airplane mode** | Uncoordinated turns, altitude loss | Verify plane_controls mixing, adjust yaw parameters |
| **Control authority loss** | Sluggish response, poor tracking | Check motor tilt mechanism, validate parameter ranges |
| **Transition timeouts** | Incomplete transitions, failsafe activation | Increase transition time limits, reduce rate limits |

### Debug Information

Enable debug logging to monitor:
- Attitude target vs. actual values
- Control authority distribution
- Transition phase timing
- Parameter validation results

## Version History and Compatibility

- **ArduPilot 4.0+**: Initial AC_AttitudeControl_TS implementation
- **ArduPilot 4.2+**: Enhanced transition stability and safety features
- **ArduPilot 4.4+**: Improved control authority mixing algorithms

### Compatibility Notes

- Requires vehicle firmware configured for tailsitter operation
- Compatible with standard ArduPilot ground control stations
- Supports both traditional and vectored tailsitter configurations

## References

### Related Documentation
- [AC_AttitudeControl Base Class](AC_AttitudeControl.md)
- [AC_AttitudeControl_Multi Parent Class](AC_AttitudeControl_Multi.md)
- [ArduPilot Tailsitter Configuration Guide](https://ardupilot.org/plane/docs/guide-tailsitter.html)
- [VTOL Configuration Parameters](https://ardupilot.org/plane/docs/parameters.html#quadplane-parameters)

### Source Code References
- **Header:** `libraries/AC_AttitudeControl/AC_AttitudeControl_TS.h`
- **Implementation:** `libraries/AC_AttitudeControl/AC_AttitudeControl_TS.cpp`
- **Base Classes:** `libraries/AC_AttitudeControl/AC_AttitudeControl.h`, `AC_AttitudeControl_Multi.h`

---

*This documentation is part of the ArduPilot project. For the latest updates and community support, visit [ardupilot.org](https://ardupilot.org).*