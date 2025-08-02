# ArduPilot Attitude Control Theory Documentation

## Overview

This document provides comprehensive mathematical documentation covering the control theory foundations used in ArduPilot's attitude control systems. The AC_AttitudeControl library implements a sophisticated cascade control architecture that transforms pilot input commands through multiple control loops to generate motor output commands, ensuring stable and responsive flight characteristics across diverse vehicle platforms.

## Table of Contents

1. [Control System Architecture](#control-system-architecture)
2. [Mathematical Foundations](#mathematical-foundations)
3. [Cascade Control Architecture](#cascade-control-architecture)
4. [Quaternion-Based Attitude Representation](#quaternion-based-attitude-representation)
5. [PID Controller Theory](#pid-controller-theory)
6. [Input Shaping and Square Root Controller](#input-shaping-and-square-root-controller)
7. [Feed-Forward Compensation](#feed-forward-compensation)
8. [Angular Velocity Transformations](#angular-velocity-transformations)
9. [Thrust Vector Control](#thrust-vector-control)
10. [Safety and Limiting Mechanisms](#safety-and-limiting-mechanisms)
11. [Performance Analysis](#performance-analysis)

## Control System Architecture

The ArduPilot attitude control system implements a hierarchical control architecture with multiple cascaded control loops, each operating at different frequencies and serving specific functions in the overall control strategy.

### High-Level Control Flow

```
Pilot Input / Autonomous Command
           ↓
    Attitude Target Generation
           ↓
    Input Shaping & Acceleration Limiting
           ↓
    Attitude Controller (Angle P)
           ↓
    Angular Velocity Target
           ↓
    Rate Controller (PID)
           ↓
    Motor Mixing & Output
```

### Control Loop Frequencies

- **Attitude Control Loop**: 50-400 Hz (configurable based on vehicle dynamics)
- **Rate Control Loop**: 400-8000 Hz (highest priority for stability)
- **Input Filtering**: Same frequency as attitude loop with configurable time constants

## Mathematical Foundations

### Coordinate Frame Definitions

The attitude control system operates with multiple coordinate frames:

- **Earth Frame (NED)**: North-East-Down inertial reference frame
- **Body Frame**: Vehicle-fixed frame (Forward-Right-Down)  
- **Target Frame**: Desired orientation frame

### Euler Angle Conventions

ArduPilot uses 3-2-1 intrinsic Euler angle rotations (yaw-pitch-roll sequence):

```
R = R_z(ψ) * R_y(θ) * R_x(φ)
```

Where:
- φ = Roll angle (rotation about x-axis)
- θ = Pitch angle (rotation about y-axis)  
- ψ = Yaw angle (rotation about z-axis)

### Angular Velocity Transformation Matrix

The relationship between Euler angle rates and body-frame angular velocities is given by:

```
[p]   [1    0      -sin(θ)    ] [φ̇]
[q] = [0  cos(φ)  sin(φ)cos(θ)] [θ̇]
[r]   [0 -sin(φ)  cos(φ)cos(θ)] [ψ̇]
```

And the inverse transformation (when cos(θ) ≠ 0):

```
[φ̇]   [1  sin(φ)tan(θ)  cos(φ)tan(θ)] [p]
[θ̇] = [0     cos(φ)        -sin(φ)   ] [q]
[ψ̇]   [0  sin(φ)/cos(θ)  cos(φ)/cos(θ)] [r]
```

**Implementation Reference**: `euler_rate_to_ang_vel()` and `ang_vel_to_euler_rate()` in AC_AttitudeControl.cpp

## Cascade Control Architecture

### Control Loop Hierarchy

The attitude control system implements a two-layer cascade structure:

#### Outer Loop: Attitude Controller
- **Input**: Attitude error (quaternion or Euler angles)
- **Output**: Angular velocity target
- **Controller Type**: Proportional (P) with square root acceleration limiting
- **Update Rate**: Configurable (50-400 Hz typical)

#### Inner Loop: Rate Controller  
- **Input**: Angular velocity error  
- **Output**: Actuator commands
- **Controller Type**: PID with feed-forward
- **Update Rate**: High frequency (400-8000 Hz)

### Transfer Function Analysis

For the attitude control system, the plant can be modeled as a double integrator for each axis:

```
G_plant(s) = 1/(J*s²)
```

Where J is the moment of inertia about the respective axis.

#### Attitude Loop Transfer Function

The attitude controller implements a proportional controller with gain K_p:

```
G_attitude(s) = K_p
```

#### Rate Loop Transfer Function

The rate controller implements a PID controller:

```
G_rate(s) = K_p + K_i/s + K_d*s/(τ*s + 1)
```

Where τ is the derivative filter time constant.

#### Closed-Loop System

The overall closed-loop transfer function from attitude command to attitude response is:

```
T(s) = (K_p * G_rate(s))/(J*s² + K_d*s + K_p*K_p + K_i/s)
```

**Implementation Reference**: `update_ang_vel_target_from_att_error()` in AC_AttitudeControl.cpp

## Quaternion-Based Attitude Representation

### Quaternion Mathematics

ArduPilot uses quaternions to represent attitudes, avoiding gimbal lock and providing smooth interpolation. A quaternion is defined as:

```
q = q₀ + q₁i + q₂j + q₃k = [w, x, y, z]
```

Where w is the scalar part and [x, y, z] is the vector part.

### Rotation Operations

#### Quaternion Multiplication
For composing rotations: `q_total = q₂ * q₁`

#### Vector Rotation
To rotate a vector v by quaternion q:
```
v_rotated = q * v * q*
```
Where q* is the quaternion conjugate.

### Attitude Error Calculation

The attitude error between current attitude q_body and target attitude q_target is:

```
q_error = q_target * q_body⁻¹
```

This error quaternion is converted to an axis-angle representation for control calculations:

```
error_angle = 2 * acos(|q_error.w|)
error_axis = q_error.xyz / sin(error_angle/2)
```

**Implementation Reference**: `thrust_vector_rotation_angles()` in AC_AttitudeControl.cpp

### Quaternion Integration

Target attitude is updated each timestep using:

```
q_target(t+dt) = q_target(t) * exp(0.5 * ω * dt)
```

Where ω is the target angular velocity vector and exp() represents the matrix exponential.

**Implementation Reference**: `update_attitude_target()` and quaternion integration in input functions

## PID Controller Theory

### Standard PID Form

The rate controllers implement a PID controller with the following structure:

```
u(t) = K_p*e(t) + K_i*∫e(τ)dτ + K_d*de(t)/dt + FF
```

Where:
- e(t) = error signal (target rate - actual rate)
- K_p = Proportional gain
- K_i = Integral gain  
- K_d = Derivative gain
- FF = Feed-forward term

### Discrete-Time Implementation

In discrete form with sampling period T:

```
u[n] = K_p*e[n] + K_i*T*∑e[k] + K_d*(e[n]-e[n-1])/T + FF[n]
```

### Derivative Filtering

To reduce noise amplification, the derivative term includes a low-pass filter:

```
G_d(s) = K_d*s/(τ_d*s + 1)
```

Where τ_d is the derivative filter time constant.

### Integral Windup Protection

The PID controllers implement several anti-windup mechanisms:

1. **Integral Clamping**: Limits integral term to prevent saturation
2. **Conditional Integration**: Stops integration when output saturates
3. **Integral Decay**: Gradually reduces integral term during certain conditions

**Implementation Reference**: AC_PID class in libraries/AC_PID/

### Feed-Forward Terms

The rate controllers support feed-forward compensation to improve tracking performance:

```
FF = K_ff * rate_target
```

This reduces the burden on the feedback controller and improves transient response.

## Input Shaping and Square Root Controller

### Square Root Controller Theory

The square root controller provides smooth, acceleration-limited responses to step inputs. For a target position x_target and current position x:

```
v_target = sign(error) * sqrt(2 * a_max * |error|)
```

Where:
- error = x_target - x
- a_max = maximum allowed acceleration
- v_target = target velocity

### Input Shaping Algorithm

The input shaping function implements a sophisticated algorithm that combines acceleration limiting with exponential decay:

```cpp
float input_shaping_angle(float error_angle, float input_tc, float accel_max, 
                         float target_ang_vel, float desired_ang_vel, 
                         float max_ang_vel, float dt)
{
    // Calculate velocity using sqrt controller
    desired_ang_vel += sqrt_controller(error_angle, 1.0/input_tc, accel_max, dt);
    
    // Apply velocity limits
    if (is_positive(max_ang_vel)) {
        desired_ang_vel = constrain_float(desired_ang_vel, -max_ang_vel, max_ang_vel);
    }
    
    // Apply acceleration limiting
    return input_shaping_ang_vel(target_ang_vel, desired_ang_vel, accel_max, dt, 0.0f);
}
```

### Mathematical Derivation

The sqrt controller ensures that the system will decelerate to zero velocity exactly when reaching the target position. The required deceleration distance is:

```
d_decel = v²/(2*a_max)
```

When the error distance equals the deceleration distance, the controller begins reducing velocity.

**Implementation Reference**: `input_shaping_angle()` and `input_shaping_ang_vel()` in AC_AttitudeControl.cpp

### Time Constant Effects

The input_tc parameter introduces exponential smoothing:

```
a_desired = (v_desired - v_current) / input_tc
```

This creates a critically damped response that approaches the sqrt controller solution.

## Feed-Forward Compensation

### Feed-Forward Architecture

The attitude control system implements comprehensive feed-forward compensation at multiple levels:

1. **Attitude Feed-Forward**: Target angular velocities passed directly to rate controllers
2. **Rate Feed-Forward**: Target angular accelerations improve tracking
3. **Motor Feed-Forward**: Direct motor commands based on expected loading

### Body-Frame Feed-Forward

When enabled, the system transforms target angular velocities from the attitude frame to the body frame:

```cpp
Vector3f ang_vel_body_feedforward = rotation_target_to_body * _ang_vel_target_rads;
```

This compensation accounts for the coupling between attitude changes and required body rates.

### Adaptive Feed-Forward Scaling

During aggressive maneuvers, feed-forward is scaled based on thrust error:

```cpp
if (_thrust_error_angle_rad > AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD) {
    _feedforward_scalar = (1.0f - (_thrust_error_angle_rad - AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD) 
                          / AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD);
}
```

This prevents feed-forward from overwhelming the system during recovery from large attitude errors.

**Implementation Reference**: `attitude_controller_run_quat()` in AC_AttitudeControl.cpp

## Angular Velocity Transformations

### Euler Rate to Angular Velocity Conversion

The transformation from Euler angle rates to body-frame angular velocities:

```cpp
ang_vel_rads.x = euler_rate_rads.x - sin_theta * euler_rate_rads.z;
ang_vel_rads.y = cos_phi * euler_rate_rads.y + sin_phi * cos_theta * euler_rate_rads.z;
ang_vel_rads.z = -sin_phi * euler_rate_rads.y + cos_theta * cos_phi * euler_rate_rads.z;
```

### Angular Velocity to Euler Rate Conversion

The inverse transformation (valid when cos(θ) ≠ 0):

```cpp
euler_rate_rads.x = ang_vel_rads.x + sin_phi * (sin_theta / cos_theta) * ang_vel_rads.y 
                   + cos_phi * (sin_theta / cos_theta) * ang_vel_rads.z;
euler_rate_rads.y = cos_phi * ang_vel_rads.y - sin_phi * ang_vel_rads.z;
euler_rate_rads.z = (sin_phi / cos_theta) * ang_vel_rads.y 
                   + (cos_phi / cos_theta) * ang_vel_rads.z;
```

### Acceleration Limit Transformation

When angular acceleration limits are defined in body axes, they must be transformed to Euler axes:

```cpp
Vector3f euler_accel_limit(const Quaternion &att, const Vector3f &euler_accel)
{
    const float phi = att.get_euler_roll();
    const float theta = att.get_euler_pitch();
    
    return Vector3f {
        euler_accel.x,
        MIN(euler_accel.y / cos_phi, euler_accel.z / sin_phi),
        MIN(MIN(euler_accel.x / sin_theta, euler_accel.y / (sin_phi * cos_theta)), 
            euler_accel.z / (cos_phi * cos_theta))
    };
}
```

**Implementation Reference**: `euler_accel_limit()` in AC_AttitudeControl.cpp

## Thrust Vector Control

### Thrust Vector Decomposition

The attitude control system separates attitude corrections into two sequential rotations:

1. **Thrust Vector Correction**: Aligns the thrust direction
2. **Heading Correction**: Adjusts yaw orientation

### Thrust Vector Error Calculation

Given target and body attitudes as quaternions:

```cpp
// Transform thrust vectors to inertial frame  
const Vector3f thrust_vector_up{0.0f, 0.0f, -1.0f};
const Vector3f att_target_thrust_vec = attitude_target * thrust_vector_up;
const Vector3f att_body_thrust_vec = attitude_body * thrust_vector_up;

// Calculate error angle and rotation axis
thrust_error_angle_rad = acos(constrain_float(att_body_thrust_vec * att_target_thrust_vec, -1.0f, 1.0f));
Vector3f thrust_vec_cross = att_body_thrust_vec % att_target_thrust_vec;
```

### Prioritized Correction Strategy

The control system prioritizes thrust vector correction over heading correction:

```cpp
if (_thrust_error_angle_rad > AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD * 2.0f) {
    // Disable yaw control completely
    ang_vel_body_rads.z = gyro.z;
} else if (_thrust_error_angle_rad > AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD) {
    // Scale down yaw feed-forward
    _feedforward_scalar = (1.0f - (_thrust_error_angle_rad - AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD) 
                          / AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD);
}
```

This strategy ensures attitude recovery takes priority over heading tracking during aggressive maneuvers.

**Implementation Reference**: `thrust_vector_rotation_angles()` in AC_AttitudeControl.cpp

## Safety and Limiting Mechanisms

### Angular Velocity Limiting

Angular velocity commands are constrained using a priority-based limiting scheme:

```cpp
void ang_vel_limit(Vector3f& euler_rad, float ang_vel_roll_max_rads, 
                  float ang_vel_pitch_max_rads, float ang_vel_yaw_max_rads)
{
    // For roll and pitch, maintain thrust vector direction priority
    const Vector2f thrust_vector_ang_vel(euler_rad.x / ang_vel_roll_max_rads, 
                                        euler_rad.y / ang_vel_pitch_max_rads);
    float thrust_vector_length = thrust_vector_ang_vel.length();
    if (thrust_vector_length > 1.0f) {
        euler_rad.x = thrust_vector_ang_vel.x * ang_vel_roll_max_rads / thrust_vector_length;
        euler_rad.y = thrust_vector_ang_vel.y * ang_vel_pitch_max_rads / thrust_vector_length;
    }
    
    // Yaw is limited independently
    euler_rad.z = constrain_float(euler_rad.z, -ang_vel_yaw_max_rads, ang_vel_yaw_max_rads);
}
```

### Acceleration Limiting

Angular acceleration is limited to prevent mechanical stress and maintain stability:

- **Roll/Pitch**: 30,000-180,000 centidegrees/s² (configurable)
- **Yaw**: 9,000-72,000 centidegrees/s² (configurable)

### Yaw Error Limiting

Yaw errors are limited based on rate controller saturation analysis:

```cpp
float heading_error_max = MIN(inv_sqrt_controller(1.0 / get_rate_yaw_pid().kP(), 
                                                _p_angle_yaw.kP(), heading_accel_max), 
                             AC_ATTITUDE_YAW_MAX_ERROR_ANGLE_RAD);
```

This ensures that yaw corrections don't saturate the rate controller, maintaining stability.

## Performance Analysis

### Control Loop Timing Analysis

The attitude control system must meet strict timing requirements:

- **Maximum Loop Time**: 2.5 ms for rate control
- **Jitter Tolerance**: < 0.1 ms for stable performance  
- **Attitude Update Rate**: 50-400 Hz depending on vehicle dynamics

### Step Response Characteristics

The maximum achievable step response for each axis can be calculated:

```cpp
float max_rate_step_bf_roll()
{
    float dt_average = AP::scheduler().get_filtered_loop_time();
    float alpha = MIN(get_rate_roll_pid().get_filt_E_alpha(dt_average), 
                     get_rate_roll_pid().get_filt_D_alpha(dt_average));
    float alpha_remaining = 1 - alpha;
    float throttle_hover = constrain_float(_motors.get_throttle_hover(), 0.1f, 0.5f);
    
    return 2.0f * throttle_hover * AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX / 
           ((alpha_remaining³ * alpha * get_rate_roll_pid().kD()) / _dt_s + get_rate_roll_pid().kP());
}
```

### Frequency Response

The control system frequency response can be analyzed through the closed-loop transfer functions. Key characteristics:

- **Bandwidth**: Typically 5-15 Hz for attitude loop
- **Phase Margin**: > 45° for stability
- **Gain Margin**: > 6 dB for robustness

### Parameter Tuning Guidelines

Optimal parameter tuning follows these relationships:

1. **Attitude P Gains**: Start with 4.5 and adjust based on desired stiffness
2. **Rate P Gains**: Balance between response speed and stability
3. **Rate I Gains**: Set to eliminate steady-state errors
4. **Rate D Gains**: Add for damping, but limit to prevent noise amplification

**Implementation Reference**: Pre-arm parameter validation in `pre_arm_checks()`

## Conclusion

The ArduPilot attitude control system represents a sophisticated implementation of modern control theory, combining multiple mathematical techniques to achieve robust and responsive flight control. The cascade architecture, quaternion-based attitude representation, input shaping algorithms, and comprehensive safety mechanisms work together to provide reliable autonomous flight capabilities across diverse vehicle platforms.

The mathematical foundations presented in this document provide the theoretical basis for understanding, tuning, and extending the attitude control system. The extensive use of feed-forward compensation, acceleration limiting, and prioritized control strategies demonstrates the advanced nature of the implementation and its suitability for safety-critical applications.

## References

### Source Code Files
- `libraries/AC_AttitudeControl/AC_AttitudeControl.h` - Class interface definitions
- `libraries/AC_AttitudeControl/AC_AttitudeControl.cpp` - Core control algorithms
- `libraries/AC_PID/` - PID controller implementations
- `libraries/AP_Math/` - Mathematical utility functions

### External References
- Stevens, B. L., & Lewis, F. L. (2003). *Aircraft Control and Simulation*. John Wiley & Sons.
- Beard, R. W., & McLain, T. W. (2012). *Small Unmanned Aircraft: Theory and Practice*. Princeton University Press.
- Astrom, K. J., & Murray, R. M. (2010). *Feedback Systems: An Introduction for Scientists and Engineers*. Princeton University Press.

---

*This documentation was generated from ArduPilot source code analysis and represents the mathematical foundations of the AC_AttitudeControl library as implemented in the codebase.*