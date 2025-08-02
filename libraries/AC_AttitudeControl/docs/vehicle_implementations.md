# Vehicle-Specific Attitude Control Implementations

## Overview

The AC_AttitudeControl library provides a modular attitude control framework supporting diverse vehicle types through specialized implementations. Each vehicle type extends the base `AC_AttitudeControl` class with vehicle-specific control algorithms, parameter defaults, and mechanical constraints optimized for their unique flight characteristics.

This document details the implementation differences, control approaches, tuning considerations, and integration patterns for each supported vehicle type in the ArduPilot autopilot system.

## Architecture

```mermaid
classDiagram
    AC_AttitudeControl <|-- AC_AttitudeControl_Heli
    AC_AttitudeControl <|-- AC_AttitudeControl_Multi
    AC_AttitudeControl <|-- AC_AttitudeControl_Sub
    AC_AttitudeControl_Multi <|-- AC_AttitudeControl_Multi_6DoF
    AC_AttitudeControl_Multi <|-- AC_AttitudeControl_TS
    
    class AC_AttitudeControl {
        +Virtual Methods+
        +rate_controller_run()
        +input_euler_angle_roll_pitch_yaw_rad()
        +set_throttle_out()
        +update_althold_lean_angle_max()
    }
    
    class AC_AttitudeControl_Heli {
        +AC_HELI_PID rate controllers
        +Flybar passthrough support
        +Inverted flight capability
        +Hover roll trim compensation
    }
    
    class AC_AttitudeControl_Multi {
        +Standard AC_PID controllers
        +Throttle/attitude mixing
        +Gain boost algorithms
        +Motor output optimization
    }
    
    class AC_AttitudeControl_Sub {
        +Underwater-optimized PIDs
        +Yaw slewing control
        +Buoyancy considerations
        +Reduced oscillation tuning
    }
    
    class AC_AttitudeControl_Multi_6DoF {
        +6 degrees of freedom control
        +Thrust vectoring support
        +Independent attitude/translation
        +Scripting integration
    }
    
    class AC_AttitudeControl_TS {
        +Tailsitter specialization
        +Transition flight modes
        +Plane control integration
        +Minimal implementation
    }
```

## Vehicle Implementation Details

### Traditional Helicopter (AC_AttitudeControl_Heli)

**Source Files**: `AC_AttitudeControl_Heli.h`, `AC_AttitudeControl_Heli.cpp`

#### Specialized Features

**Flybar Passthrough System**
- Direct pilot input routing to swashplate for traditional helicopters with flybar stabilization
- Bypasses attitude control for cyclic inputs while maintaining yaw rate control
- Supports independent tail rotor passthrough control
- Enables ACRO flight mode compatibility with flybar helicopters

**Inverted Flight Capability**
- Complete inverted flight support with attitude reference inversion
- Automatic control law adaptation for upside-down operation
- Configurable transition timing for aerobatic maneuvers
- Maintains control authority throughout inverted transitions

**Hover Roll Trim Compensation**
- Automatic roll trim adjustment to counter tail rotor torque in hover
- Scalar-based trim suppression for different flight phases
- User-configurable trim angles in centidegrees
- Dynamic adaptation based on collective pitch settings

#### Control Algorithm Differences

**AC_HELI_PID Controllers**
```cpp
// Helicopter-specific PID controller with enhanced features
AC_HELI_PID _pid_rate_roll;   // Specialized helicopter rate controller
AC_HELI_PID _pid_rate_pitch;  // Enhanced vibration rejection
AC_HELI_PID _pid_rate_yaw;    // Tail rotor optimization
```

**Leaky Integrator Support**
- Optional integrator leak to prevent wind-up in mechanical systems
- Reduces steady-state oscillations common in helicopter control
- Configurable leak rate: `AC_ATTITUDE_HELI_RATE_INTEGRATOR_LEAK_RATE` (0.02f default)

**Rate Controller Specialization**
- Direct motor mixing bypass for collective pitch control
- Enhanced feedforward filtering for helicopter dynamics
- Separate roll/pitch and yaw control path optimization

#### Parameter Tuning Guidelines

| Parameter | Helicopter Default | Standard Range | Tuning Considerations |
|-----------|-------------------|----------------|---------------------|
| **ATC_RAT_RLL_P** | 0.024 | 0.015-0.035 | Lower than multirotor due to mechanical coupling |
| **ATC_RAT_RLL_I** | 0.15 | 0.1-0.25 | Higher for steady-state precision |
| **ATC_RAT_RLL_D** | 0.001 | 0.0005-0.002 | Minimal to avoid servo chatter |
| **ATC_RAT_YAW_P** | 0.18 | 0.1-0.3 | Tail rotor authority dependent |
| **ATC_HOVR_ROL_TRM** | 300 | 0-1000 | Vehicle-specific tail rotor compensation |

#### Integration Example

```cpp
// Traditional helicopter with AP_MotorsHeli motor library
AC_AttitudeControl_Heli attitude_control(ahrs, aparm, motors_heli);

// Configure for flybar helicopter
attitude_control.use_flybar_passthrough(true, true);  // Both cyclic and tail
attitude_control.use_leaky_i(true);                   // Enable integrator leak

// Set inverted flight capability
attitude_control.set_inverted_flight(false);          // Disable for safety

// Configure hover roll trim
attitude_control.set_hover_roll_trim_scalar(1.0f);    // Full trim authority
```

### Multirotor (AC_AttitudeControl_Multi)

**Source Files**: `AC_AttitudeControl_Multi.h`, `AC_AttitudeControl_Multi.cpp`

#### Specialized Features

**Throttle/Attitude Mixing System**
- Dynamic prioritization between throttle response and attitude control
- Three-stage mixing: minimum (landing), manual (pilot control), maximum (autonomous)
- Smooth transitions prevent control authority conflicts
- Optimized for various flight phases from landing to aggressive maneuvering

**Throttle Gain Boost Algorithm**
- Automatically increases attitude controller gains during rapid throttle changes
- Improves responsiveness during aggressive maneuvers
- Configurable boost multiplier with automatic decay
- Prevents attitude lag during rapid altitude changes

**Motor Output Optimization**
- Integrated motor mixing with control output limiting
- Accounts for motor saturation in control calculations
- Maintains controllability near motor limits
- Supports variable motor configurations (quad, hexa, octo)

#### Control Algorithm Implementation

**Standard PID Controllers**
```cpp
// Standard multirotor PID configuration
AC_PID _pid_rate_roll;    // Roll rate controller
AC_PID _pid_rate_pitch;   // Pitch rate controller  
AC_PID _pid_rate_yaw;     // Yaw rate controller with lower bandwidth
```

**Throttle Mix Calculation**
```cpp
// Dynamic throttle vs attitude control mixing
void update_throttle_rpy_mix() {
    float mix_desired = _throttle_rpy_mix_desired;
    // Slew rate limiting for smooth transitions
    _throttle_rpy_mix += constrain_float(mix_desired - _throttle_rpy_mix, 
                                        -_dt * 2.0f, _dt * 5.0f);
}
```

**Angle Boost Implementation**
- Automatic throttle compensation for attitude changes
- Maintains altitude during aggressive maneuvering
- Accounts for cosine losses in tilted attitudes
- Configurable boost sensitivity and limits

#### Parameter Tuning Guidelines

| Parameter | Multirotor Default | Standard Range | Tuning Considerations |
|-----------|-------------------|----------------|---------------------|
| **ATC_RAT_RLL_P** | 0.135 | 0.08-0.25 | Higher for responsive control |
| **ATC_RAT_RLL_I** | 0.135 | 0.05-0.25 | Matches P gain for stability |
| **ATC_RAT_RLL_D** | 0.0036 | 0.001-0.01 | Vibration-limited tuning |
| **ATC_RAT_YAW_P** | 0.180 | 0.1-0.4 | Independent of roll/pitch |
| **ATC_RAT_YAW_I** | 0.018 | 0.01-0.05 | Lower to prevent oscillation |
| **ATC_THR_MIX_MAN** | 0.5 | 0.1-0.9 | Balance between throttle/attitude |

#### Integration Example

```cpp
// Standard multirotor with AP_MotorsMulticopter
AC_AttitudeControl_Multi attitude_control(ahrs, aparm, motors_multi);

// Configure throttle mixing for different flight phases
attitude_control.set_throttle_mix_min();    // Landing phase
attitude_control.set_throttle_mix_man();    // Manual control
attitude_control.set_throttle_mix_max(0.8f); // Autonomous flight

// Enable gain boost for aggressive flying
attitude_control.set_throttle_gain_boost(1.5f);

// Rate controller execution at 400Hz
attitude_control.rate_controller_run();
```

### Six Degrees of Freedom Multirotor (AC_AttitudeControl_Multi_6DoF)

**Source Files**: `AC_AttitudeControl_Multi_6DoF.h`, `AC_AttitudeControl_Multi_6DoF.cpp`

**Requirements**: `AP_SCRIPTING_ENABLED` - Available only when scripting is compiled in

#### Specialized Features

**Independent Thrust Vectoring**
- Separates vehicle attitude from thrust direction control
- Enables translation without attitude changes (6DoF flight)
- Supports forward/lateral thrust components independent of tilt
- Maintains level attitude while moving in any horizontal direction

**Configurable Degrees of Freedom**
- Selective enabling of forward and lateral thrust vectoring
- Can operate as standard multirotor with both disabled
- Partial 6DoF with only forward or lateral enabled
- Runtime configuration via scripting interface

**Advanced Flight Modes**
- Thrust vector control with independent heading
- Quaternion-based attitude commands
- Multiple input methods for different control paradigms
- Seamless transition between 6DoF and standard multirotor modes

#### Control Algorithm Implementation

**Thrust Vector Separation**
```cpp
void set_forward_lateral_rad(float &euler_pitch_angle_rad, float &euler_roll_angle_rad) {
    // Forward thrust vectoring
    if (forward_enable) {
        _motors.set_forward(-sinf(euler_pitch_angle_rad));
        euler_pitch_angle_rad = radians(pitch_offset_deg);
    }
    
    // Lateral thrust vectoring  
    if (lateral_enable) {
        _motors.set_lateral(sinf(euler_roll_angle_rad));
        euler_roll_angle_rad = radians(roll_offset_deg);
    }
}
```

**Motor Offset Compensation**
```cpp
void rate_controller_run() {
    // Dynamic attitude compensation for 6DoF flight
    float roll_deg = lateral_enable ? degrees(AP::ahrs().get_roll_rad()) : roll_offset_deg;
    float pitch_deg = forward_enable ? degrees(AP::ahrs().get_pitch_rad()) : pitch_offset_deg;
    
    _motors.set_roll_pitch(roll_deg, pitch_deg);
    AC_AttitudeControl_Multi::rate_controller_run();
}
```

**Input Method Overrides**
- All standard attitude input methods intercepted and converted
- Thrust vector commands separated from attitude control
- Maintains compatibility with existing autopilot modes
- Rate commands default to standard multirotor behavior

#### Configuration Guidelines

**6DoF Setup Parameters**
```cpp
// Enable/disable degrees of freedom
set_forward_enable(true);   // Forward/back translation
set_lateral_enable(true);   // Left/right translation

// Set baseline attitude offsets
set_offset_roll_pitch(0.0f, 0.0f);  // Level flight default

// No lean angle limits in 6DoF mode
get_althold_lean_angle_max_rad();   // Always returns 90 degrees
```

**Vehicle Configuration Requirements**
- Motor layout supporting forward/lateral thrust
- Typically requires 6+ motors in specific configurations
- Thrust vectoring capability (tilted motors or additional motors)
- Adequate control authority in all degrees of freedom

#### Integration Example

```cpp
// 6DoF multirotor requires scripting support
#if AP_SCRIPTING_ENABLED
AC_AttitudeControl_Multi_6DoF attitude_control(ahrs, aparm, motors_multi);

// Configure 6DoF capabilities
attitude_control.set_forward_enable(true);
attitude_control.set_lateral_enable(true);
attitude_control.set_offset_roll_pitch(0.0f, 0.0f);

// Thrust vector control example
Vector3f thrust_vector(0.2f, -0.1f, -0.8f);  // Forward, left, down
attitude_control.input_thrust_vector_rate_heading_rads(thrust_vector, 0.1f);

// Access singleton for scripting integration
AC_AttitudeControl_Multi_6DoF* controller = AC_AttitudeControl_Multi_6DoF::get_singleton();
#endif
```

### Submarine (AC_AttitudeControl_Sub)

**Source Files**: `AC_AttitudeControl_Sub.h`, `AC_AttitudeControl_Sub.cpp`

#### Specialized Features

**Underwater Environment Optimization**
- Control algorithms adapted for underwater dynamics
- Higher fluid resistance and different inertial characteristics
- Reduced oscillation tuning to account for water damping
- Buoyancy-aware throttle control algorithms

**Yaw Slewing Control**
- Gradual yaw rate transitions to prevent large heading errors
- Configurable slew rate limiting for smooth underwater navigation
- Maximum yaw error limiting to prevent spinning behavior
- Optimized for precision underwater navigation

**Depth Control Integration**
- Throttle control adapted for neutral buoyancy vehicles
- Vertical thrust management for depth holding
- Specialized throttle mixing for underwater maneuvering
- Altitude control optimization for underwater environments

#### Control Algorithm Differences

**Underwater-Tuned PID Controllers**
```cpp
// Submarine-specific default parameters
#define AC_ATC_SUB_RATE_RP_P           0.135f  // Similar to multirotor
#define AC_ATC_SUB_RATE_RP_I           0.090f  // Reduced for stability
#define AC_ATC_SUB_RATE_RP_FILT_HZ     30.0f   // Higher filtering

#define AC_ATC_SUB_RATE_YAW_P          0.180f  // Standard yaw gain
#define AC_ATC_SUB_RATE_YAW_I          0.018f  // Low to prevent oscillation
#define AC_ATC_SUB_RATE_YAW_FILT_HZ    5.0f    // Heavy yaw filtering
```

**Yaw Slew Implementation**
```cpp
void input_euler_angle_roll_pitch_slew_yaw_cd(float euler_roll_angle_cd, 
                                              float euler_pitch_angle_cd, 
                                              float euler_yaw_angle_cd, 
                                              float slew_yaw_rate_cds) {
    // Gradual yaw transitions with configurable rate limiting
    float yaw_error_cd = wrap_180_cd(euler_yaw_angle_cd - _euler_angle_target_cd.z);
    if (fabsf(yaw_error_cd) > degrees(MAX_YAW_ERROR) * 100.0f) {
        // Apply slew rate limiting for large yaw errors
        // Implementation details in source code
    }
}
```

#### Parameter Tuning Guidelines

| Parameter | Submarine Default | Standard Range | Underwater Considerations |
|-----------|-------------------|----------------|--------------------------|
| **ATC_RAT_RLL_P** | 0.135 | 0.1-0.2 | Water damping allows higher gains |
| **ATC_RAT_RLL_I** | 0.090 | 0.05-0.15 | Lower to prevent oscillation |
| **ATC_RAT_YAW_FILT_HZ** | 5.0 | 2.0-10.0 | Heavy filtering for stability |
| **ATC_THR_MIX_MIN** | 0.128 | 0.1-0.25 | Buoyancy control priority |
| **MAX_YAW_ERROR** | 5° | 2°-10° | Prevents spinning in current |

#### Integration Example

```cpp
// Submarine with specialized underwater control
AC_AttitudeControl_Sub attitude_control(ahrs, aparm, motors_multi);

// Configure for underwater operation
attitude_control.set_throttle_mix_min();   // Buoyancy priority
attitude_control.parameter_sanity_check(); // Underwater-specific checks

// Yaw slewing for smooth heading changes
attitude_control.input_euler_angle_roll_pitch_slew_yaw_cd(
    roll_cd, pitch_cd, heading_cd, 1800.0f);  // 18 deg/s slew rate

// Throttle control for depth management
attitude_control.set_throttle_out(depth_throttle, false, 10.0f);
```

### Tailsitter (AC_AttitudeControl_TS)

**Source Files**: `AC_AttitudeControl_TS.h`, `AC_AttitudeControl_TS.cpp`

#### Specialized Features

**Minimal Specialization Design**
- Extends multirotor implementation with minimal changes
- Focuses on transition flight control requirements
- Maintains compatibility with existing multirotor tuning
- Lightweight implementation for VTOL aircraft

**Plane Control Integration**
- Supports plane-style control inputs during transition
- Body-frame roll control with euler pitch/yaw
- Automatic control authority swapping based on flight phase
- Seamless integration with plane control systems

**Transition Flight Optimization**
- Specialized attitude controller relaxation for mode transitions
- Selective pitch exclusion during critical flight phases
- Optimized for tailsitter VTOL aircraft configurations
- Coordinated control handoff between copter and plane modes

#### Control Algorithm Implementation

**Selective Controller Relaxation**
```cpp
void relax_attitude_controllers(bool exclude_pitch) {
    // Relax attitude controllers during transitions
    // Exclude pitch controller during critical transition phases
    _pid_rate_roll.relax_integrator(0.0f, _dt_s);
    _pid_rate_yaw.relax_integrator(0.0f, _dt_s);
    
    if (!exclude_pitch) {
        _pid_rate_pitch.relax_integrator(0.0f, _dt_s);
    }
}
```

**Body-Frame Roll Control**
```cpp
void input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(bool plane_controls,
                                                        float body_roll_rad,
                                                        float euler_pitch_rad,
                                                        float euler_yaw_rate_rads) {
    // Specialized control for tailsitter transition
    // Body-frame roll with euler pitch and yaw rate
    // Plane controls flag enables transition behavior
}
```

#### Parameter Considerations

**Inherited Multirotor Parameters**
- Uses standard multirotor PID defaults
- No vehicle-specific parameter overrides
- Relies on multirotor tuning guidelines
- Transition behavior controlled by vehicle code

**Integration Guidelines**
- Tune as standard multirotor for hover performance
- Transition control handled by vehicle-specific code
- Minimal attitude controller customization required
- Focus tuning effort on motor mixing and vehicle dynamics

#### Integration Example

```cpp
// Tailsitter extending multirotor functionality
AC_AttitudeControl_TS attitude_control(ahrs, aparm, motors_multi);

// Transition flight support
attitude_control.relax_attitude_controllers(true);  // Exclude pitch

// Plane-style control during transition
attitude_control.input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(
    true,           // plane_controls enabled
    roll_rad,       // body-frame roll
    pitch_rad,      // euler pitch
    yaw_rate_rad    // yaw rate
);

// Standard multirotor operation in hover
attitude_control.input_euler_angle_roll_pitch_yaw_rad(roll, pitch, yaw, true);
```

## Vehicle Selection Guidelines

### Implementation Selection Criteria

**Traditional Helicopter Selection**
- Vehicle has main rotor and tail rotor configuration
- Requires flybar passthrough support
- Needs inverted flight capability
- Benefits from hover roll trim compensation

**Multirotor Selection**
- Standard multirotor configuration (quad, hexa, octo)
- Requires throttle/attitude mixing
- Benefits from gain boost algorithms
- Standard copter flight modes

**6DoF Multirotor Selection**
- Advanced multirotor with thrust vectoring capability
- Requires independent translation and attitude control
- Scripting support available for configuration
- Specialized vehicle frames with additional control authority

**Submarine Selection**
- Underwater vehicle operation
- Requires buoyancy-aware control algorithms
- Benefits from yaw slewing for smooth navigation
- Specialized for underwater environment dynamics

**Tailsitter Selection**
- VTOL aircraft with tailsitter configuration
- Requires transition flight support
- Minimal specialization over multirotor
- Plane/copter mode coordination

### Vehicle Integration Patterns

```cpp
// Vehicle-specific attitude controller selection pattern
class Copter {
public:
    void init_attitude_control() {
        #if FRAME_CONFIG == HELI_FRAME
            attitude_control = new AC_AttitudeControl_Heli(ahrs, aparm, motors_heli);
        #elif defined(AC_ATTITUDE_CONTROL_MULTI_6DOF_ENABLED)
            attitude_control = new AC_AttitudeControl_Multi_6DoF(ahrs, aparm, motors);
        #else
            attitude_control = new AC_AttitudeControl_Multi(ahrs, aparm, motors);
        #endif
    }
};

class Sub {
public:
    void init_attitude_control() {
        attitude_control = new AC_AttitudeControl_Sub(ahrs, aparm, motors);
    }
};

class QuadPlane {
public:
    void init_attitude_control() {
        if (is_tailsitter()) {
            attitude_control = new AC_AttitudeControl_TS(ahrs, aparm, motors);
        } else {
            attitude_control = new AC_AttitudeControl_Multi(ahrs, aparm, motors);
        }
    }
};
```

## Performance Characteristics

### Control Loop Timing Requirements

| Vehicle Type | Recommended Rate | Maximum Rate | Critical Timing |
|-------------|------------------|--------------|-----------------|
| **Helicopter** | 400Hz | 1000Hz | Servo update rate limited |
| **Multirotor** | 400Hz | 8000Hz | ESC protocol dependent |
| **6DoF** | 400Hz | 2000Hz | Complex mixing calculations |
| **Submarine** | 100Hz | 400Hz | Underwater dynamics slower |
| **Tailsitter** | 400Hz | 8000Hz | Inherits multirotor timing |

### Memory Usage Comparison

| Implementation | Flash Usage | RAM Usage | Additional Libraries |
|---------------|------------|-----------|---------------------|
| **Base Class** | ~8KB | ~200B | AC_PID, filters |
| **Helicopter** | +4KB | +150B | AC_HELI_PID, hover trim |
| **Multirotor** | +3KB | +100B | Throttle mixing |
| **6DoF** | +2KB | +50B | Scripting requirement |
| **Submarine** | +1KB | +25B | Minimal additions |
| **Tailsitter** | +0.5KB | +10B | Minimal specialization |

### Computational Overhead

**Rate Controller Complexity**
- Helicopter: Highest (flybar passthrough, inverted flight)
- 6DoF: High (thrust vector calculations, motor offsets)
- Multirotor: Medium (standard implementation)
- Submarine: Medium (yaw slewing calculations)
- Tailsitter: Low (minimal specialization)

## Cross-References

### Related Documentation
- **AC_AttitudeControl Base Class**: Core attitude control algorithms and interfaces
- **AP_Motors Library**: Motor mixing and output generation for each vehicle type
- **Vehicle-Specific Implementations**: ArduCopter, ArduSub, and Plane integration guides
- **Parameter Documentation**: Complete parameter reference for all vehicle types
- **Tuning Guides**: Vehicle-specific tuning procedures and recommendations

### Integration Points
- **AC_PosControl**: Position control library utilizing attitude control interface
- **AP_AHRS**: Attitude and heading reference system providing vehicle state
- **AP_Motors**: Motor output libraries for each vehicle configuration
- **Mode Classes**: Flight mode implementations using attitude control services
- **AP_Scripting**: Lua scripting interface for 6DoF and advanced control

### Source Code References
- `libraries/AC_AttitudeControl/AC_AttitudeControl.h` - Base class interface
- `libraries/AC_AttitudeControl/AC_AttitudeControl_Heli.*` - Helicopter implementation
- `libraries/AC_AttitudeControl/AC_AttitudeControl_Multi.*` - Multirotor implementation  
- `libraries/AC_AttitudeControl/AC_AttitudeControl_Multi_6DoF.*` - 6DoF implementation
- `libraries/AC_AttitudeControl/AC_AttitudeControl_Sub.*` - Submarine implementation
- `libraries/AC_AttitudeControl/AC_AttitudeControl_TS.*` - Tailsitter implementation

This comprehensive guide provides the foundation for understanding, configuring, and integrating the vehicle-specific attitude control implementations within the ArduPilot ecosystem. Each implementation is optimized for its target vehicle dynamics while maintaining a consistent interface for vehicle integration and parameter management.