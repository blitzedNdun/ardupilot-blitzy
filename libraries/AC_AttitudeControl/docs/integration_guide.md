# AC_AttitudeControl Integration Guide

## Overview

The AC_AttitudeControl library serves as the core real-time attitude control subsystem in ArduPilot, providing deterministic control loops running at frequencies up to 8kHz for precise vehicle stabilization. This guide documents how the attitude control system integrates with other ArduPilot subsystems and external systems to enable safe, stable autonomous vehicle operation.

**Integration Philosophy**: The AC_AttitudeControl system follows a hierarchical control architecture where higher-level navigation systems generate attitude targets, the attitude controller converts these to angular rate commands, and rate controllers produce motor outputs. This separation enables modularity while maintaining real-time performance requirements essential for flight safety.

## Table of Contents

1. [System Architecture and Integration Points](#system-architecture-and-integration-points)
2. [Core Integration Patterns](#core-integration-patterns)
3. [Extended Kalman Filter (EKF) Integration](#extended-kalman-filter-ekf-integration)
4. [Motor Mixing and Output Integration](#motor-mixing-and-output-integration)
5. [Position Control Integration](#position-control-integration)
6. [Vehicle-Specific Integration Patterns](#vehicle-specific-integration-patterns)
7. [External System Integration](#external-system-integration)
8. [API Usage Patterns and Examples](#api-usage-patterns-and-examples)
9. [Initialization and Configuration Sequences](#initialization-and-configuration-sequences)
10. [Safety-Critical Integration Requirements](#safety-critical-integration-requirements)
11. [Performance and Real-Time Considerations](#performance-and-real-time-considerations)
12. [Troubleshooting Integration Issues](#troubleshooting-integration-issues)

## System Architecture and Integration Points

### Hierarchical Control Architecture

```mermaid
graph TB
    subgraph "Mission Planning Layer"
        A[Flight Mode Controller]
        B[Navigation Controller]
        C[Position Controller]
    end
    
    subgraph "AC_AttitudeControl Core"
        D[Attitude Controller]
        E[Rate Controller]
        F[Command Shaping]
    end
    
    subgraph "Hardware Interface Layer"
        G[Motor Mixing]
        H[Actuator Outputs]
        I[ESC/Servo Interface]
    end
    
    subgraph "State Estimation"
        J[EKF2/EKF3]
        K[AHRS]
        L[Sensor Fusion]
    end
    
    A --> C
    B --> C
    C --> D
    D --> E
    E --> G
    F --> E
    G --> H
    H --> I
    
    J --> D
    K --> D
    L --> J
    
    style D fill:#e1f5fe
    style E fill:#f3e5f5
    style C fill:#e8f5e8
```

### Primary Integration Interfaces

| Interface | Purpose | Update Rate | Data Flow Direction |
|-----------|---------|-------------|-------------------|
| **AP_AHRS Integration** | Attitude state feedback | 400-8000Hz | AHRS → AttitudeControl |
| **EKF Integration** | Navigation state estimation | 50-400Hz | EKF → Position/Attitude Control |
| **AP_Motors Integration** | Motor command output | 400-8000Hz | AttitudeControl → Motors |
| **Position Control Integration** | Position-to-attitude translation | 50-400Hz | PosControl ↔ AttitudeControl |
| **Flight Mode Integration** | High-level command input | Variable | FlightModes → AttitudeControl |
| **Parameter System Integration** | Configuration management | On-demand | AP_Param ↔ AttitudeControl |

## Core Integration Patterns

### 1. Data Flow Integration Pattern

The attitude control system operates through a standardized data flow pattern that ensures consistent integration across all ArduPilot subsystems:

#### Input Processing Chain
```cpp
/**
 * @brief Standard attitude control input processing pattern
 * 
 * This pattern is used consistently across all flight modes to ensure
 * safe and predictable attitude control behavior.
 */
void example_attitude_input_processing() {
    // Step 1: Obtain current vehicle state from AHRS
    const Matrix3f &ahrs_dcm = _ahrs.get_rotation_body_to_ned();
    Vector3f current_rates = _ahrs.get_gyro();
    
    // Step 2: Apply command shaping and limits
    float limited_roll = constrain_float(desired_roll, -angle_max, angle_max);
    float limited_pitch = constrain_float(desired_pitch, -angle_max, angle_max);
    
    // Step 3: Input attitude targets with proper sequencing
    attitude_control->input_euler_angle_roll_pitch_yaw(
        limited_roll,
        limited_pitch, 
        desired_yaw,
        true  // use_feed_forward
    );
    
    // Step 4: Execute control loops in proper sequence
    attitude_control->rate_controller_run();
}
```

#### Output Integration Pattern
```cpp
/**
 * @brief Motor output integration following attitude control
 * 
 * Demonstrates proper integration sequence for motor command generation
 * while maintaining safety constraints and performance requirements.
 */
void example_motor_output_integration() {
    // Attitude control generates motor commands
    attitude_control->rate_controller_run();
    
    // Motors library applies mixing and outputs to hardware
    motors->output();
    
    // Log attitude control performance for analysis
    if (should_log(MASK_LOG_ATTITUDE_MED)) {
        attitude_control->Write_ANG();
        attitude_control->Write_Rate();
    }
}
```

### 2. State Synchronization Pattern

Critical for real-time performance, all integrating systems must maintain proper state synchronization:

```cpp
/**
 * @brief Proper state synchronization in main control loop
 * 
 * Ensures all subsystems operate with consistent timing and state information
 * for deterministic control behavior at high frequencies.
 */
void main_control_loop_integration() {
    // Update timestamp for all control systems
    float dt = scheduler.get_loop_period_s();
    attitude_control->set_dt_s(dt);
    pos_control->set_dt_s(dt);
    
    // Update AHRS state before control computations
    ahrs.update();
    
    // Position control updates before attitude control
    if (flight_mode_requires_position_control()) {
        pos_control->update_NE_controller();
        pos_control->update_U_controller();
    }
    
    // Attitude control processes position control outputs
    attitude_control->update_attitude_target();
    attitude_control->rate_controller_run();
    
    // Motor outputs must follow attitude control
    motors->output();
}
```

## Extended Kalman Filter (EKF) Integration

### State Estimation Data Flow

The AC_AttitudeControl system integrates tightly with the Extended Kalman Filter for accurate state estimation and navigation control:

```mermaid
graph LR
    subgraph "Sensor Inputs"
        A[IMU - 8kHz]
        B[GPS - 10Hz]
        C[Barometer - 50Hz]
        D[Magnetometer - 75Hz]
    end
    
    subgraph "EKF Processing"
        E[EKF2/EKF3<br/>State Estimation]
        F[Attitude Quaternion]
        G[Angular Velocity]
        H[Position/Velocity]
    end
    
    subgraph "Attitude Control Integration"
        I[Attitude Error<br/>Calculation]
        J[Rate Command<br/>Generation]
        K[Motor Command<br/>Output]
    end
    
    A --> E
    B --> E
    C --> E
    D --> E
    
    E --> F
    E --> G
    E --> H
    
    F --> I
    G --> I
    H --> I
    
    I --> J
    J --> K
```

### EKF Integration Implementation

#### Attitude State Integration
```cpp
/**
 * @brief EKF attitude state integration for attitude control
 * 
 * @details Demonstrates proper integration with EKF state estimates
 *          for accurate attitude control with uncertainty handling
 * 
 * @note EKF health monitoring is critical for safe attitude control
 * @warning Always verify EKF status before using attitude estimates
 */
void integrate_ekf_attitude_state() {
    // Verify EKF health before using estimates
    nav_filter_status filter_status;
    if (!ahrs.get_filter_status(filter_status)) {
        // EKF unhealthy - implement failsafe behavior
        attitude_control->relax_attitude_controllers();
        return;
    }
    
    // Get high-quality attitude estimate from EKF
    Quaternion attitude_quat;
    if (ahrs.get_quaternion(attitude_quat)) {
        // Use quaternion-based attitude control for precision
        Vector3f euler_angles;
        attitude_quat.to_euler(euler_angles.x, euler_angles.y, euler_angles.z);
        
        // Integrate attitude state with current control targets
        attitude_control->update_attitude_target();
    }
    
    // Monitor EKF variance for attitude control quality
    float pos_var, vel_var, hgt_var, tas_var;
    Vector3f mag_var;
    if (ahrs.get_variances(vel_var, pos_var, hgt_var, mag_var, tas_var)) {
        // Adjust control gains based on state estimation quality
        if (vel_var > ATTITUDE_CONTROL_EKF_VARIANCE_THRESHOLD) {
            // Reduce aggressive control when state uncertainty is high
            attitude_control->set_throttle_mix_min();
        }
    }
}
```

#### Navigation Integration with Position Control
```cpp
/**
 * @brief EKF navigation state integration for position-to-attitude control
 * 
 * @details Shows integration pattern for converting navigation targets
 *          to attitude commands through the position control interface
 */
void integrate_ekf_navigation_state() {
    // Get EKF position and velocity estimates
    Vector3f position_ned, velocity_ned;
    if (ahrs.get_relative_position_NED_home(position_ned) &&
        ahrs.get_velocity_NED(velocity_ned)) {
        
        // Update position controller with EKF estimates
        pos_control->set_pos_target_NE_cm(
            target_position.x * 100.0f,  // Convert m to cm
            target_position.y * 100.0f
        );
        
        // Position control generates attitude targets
        pos_control->update_NE_controller();
        
        // Attitude control executes position controller outputs
        Vector3f attitude_target = pos_control->get_lean_angle_target();
        attitude_control->input_euler_angle_roll_pitch_yaw(
            attitude_target.x,
            attitude_target.y, 
            wrap_PI(target_yaw),
            true  // use_feed_forward
        );
    }
}
```

### EKF Reset Handling

Critical for maintaining control stability during EKF resets:

```cpp
/**
 * @brief EKF reset event handling for attitude control stability
 * 
 * @details Proper handling of EKF resets prevents control instability
 *          and maintains safe flight during navigation system transitions
 * 
 * @warning EKF resets can cause large transient errors if not handled properly
 */
void handle_ekf_reset_events() {
    // Check for attitude reset
    uint32_t reset_ms = 0;
    if (ahrs.get_attitude_reset_and_clear(reset_ms)) {
        gcs().send_text(MAV_SEVERITY_INFO, "EKF attitude reset");
        
        // Reset attitude controller state to prevent large transients
        attitude_control->relax_attitude_controllers();
        
        // Re-initialize attitude targets from current state
        attitude_control->reset_attitude_target_and_rate();
    }
    
    // Check for position reset  
    Vector2f pos_reset;
    if (ahrs.get_position_reset_and_clear(pos_reset)) {
        gcs().send_text(MAV_SEVERITY_INFO, "EKF position reset: %4.1fm", 
                       pos_reset.length());
        
        // Reset position controller targets
        pos_control->init_pos_target_z_cm(current_altitude_cm);
        pos_control->relax_pos_targets();
        
        // Update attitude control with reset position state
        attitude_control->reset_rate_controller_I_terms();
    }
    
    // Check for velocity reset
    Vector3f vel_reset;  
    if (ahrs.get_velocity_reset_and_clear(vel_reset)) {
        // Reset velocity-dependent control states
        pos_control->init_velocity_and_acceleration_targets();
        attitude_control->reset_rate_controller_I_terms_smoothly();
    }
}
```

## Motor Mixing and Output Integration

### Motor Command Generation Flow

The integration between attitude control and motor mixing is critical for vehicle stability and performance:

```mermaid
graph TD
    subgraph "Attitude Control Output"
        A[Roll Rate Command<br/>-1.0 to +1.0]
        B[Pitch Rate Command<br/>-1.0 to +1.0] 
        C[Yaw Rate Command<br/>-1.0 to +1.0]
        D[Throttle Command<br/>0.0 to 1.0]
    end
    
    subgraph "Motor Mixing Matrix"
        E[Vehicle-Specific<br/>Mixing Algorithms]
        F[Motor Limits<br/>& Scaling]
        G[Motor Spin<br/>Management]
    end
    
    subgraph "Hardware Outputs"
        H[Motor 1 PWM]
        I[Motor 2 PWM]
        J[Motor N PWM]
        K[Servo Outputs]
    end
    
    A --> E
    B --> E
    C --> E
    D --> E
    
    E --> F
    F --> G
    
    G --> H
    G --> I
    G --> J
    G --> K
```

### Motor Integration Implementation

#### Multicopter Motor Integration
```cpp
/**
 * @brief Multicopter motor mixing integration pattern
 * 
 * @details Demonstrates proper integration between attitude control
 *          and multicopter motor mixing for stable flight control
 * 
 * @note Motor mixing must respect physical constraints and limits
 * @warning Improper motor integration can cause loss of control
 */
void integrate_multicopter_motors() {
    // Get attitude control outputs
    AC_AttitudeControl_Multi* att_control_multi = 
        dynamic_cast<AC_AttitudeControl_Multi*>(attitude_control);
    
    if (att_control_multi != nullptr) {
        // Set throttle with angle compensation
        float throttle_out = pilot_throttle;
        if (att_control_multi->get_angle_boost()) {
            throttle_out = att_control_multi->get_throttle_boosted(throttle_out);
        }
        
        // Apply throttle to motors with attitude mixing
        att_control_multi->set_throttle_out(throttle_out, 
                                          true,  // apply_angle_boost
                                          THROTTLE_LAND_MAX);
        
        // Execute rate control loop for motor commands
        att_control_multi->rate_controller_run();
        
        // Motor library applies mixing and outputs to ESCs
        motors->output();
        
        // Monitor motor saturation for performance tuning
        if (motors->get_thrust_saturation_status() & 
            AP_Motors::THRUST_SATURATION_WARNING) {
            // Log saturation events for tuning analysis
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Motor thrust saturation detected");
        }
    }
}
```

#### Helicopter Motor Integration  
```cpp
/**
 * @brief Helicopter motor integration with swashplate mixing
 * 
 * @details Shows integration pattern for helicopter-specific control
 *          including collective pitch and tail rotor control
 */
void integrate_helicopter_motors() {
    AC_AttitudeControl_Heli* att_control_heli = 
        dynamic_cast<AC_AttitudeControl_Heli*>(attitude_control);
    
    if (att_control_heli != nullptr) {
        // Set collective pitch for altitude control
        float collective_out = pos_control->get_throttle_demand();
        att_control_heli->set_throttle_out(collective_out, 
                                         true,   // apply_angle_boost
                                         COLLECTIVE_LAND_MIN);
        
        // Execute helicopter-specific rate control
        att_control_heli->rate_controller_run();
        
        // Apply pirouette compensation if enabled
        if (att_control_heli->get_piro_comp_enabled()) {
            // Helicopter library handles pirouette compensation
            motors_heli->set_desired_rotor_speed(ROTOR_SPEED_SETPOINT);
        }
        
        // Output to swashplate servos and tail rotor
        motors->output();
    }
}
```

### Motor Limit Integration

```cpp
/**
 * @brief Motor limit integration for attitude control constraints
 * 
 * @details Demonstrates integration of motor physical limits
 *          with attitude control to maintain stability
 * 
 * @warning Motor limits must be respected to prevent loss of control
 */
void integrate_motor_limits() {
    // Check motor thrust limits
    float thrust_max = motors->get_throttle_thrust_max();
    float thrust_min = motors->get_throttle_thrust_min();
    
    // Adjust attitude control authority based on available thrust
    if (thrust_max < ATTITUDE_CONTROL_MIN_THRUST_AUTHORITY) {
        // Reduce attitude control aggressiveness when thrust limited
        attitude_control->set_throttle_mix_min();
        
        // Consider emergency descent if thrust critically low
        if (thrust_max < EMERGENCY_DESCENT_THRUST_THRESHOLD) {
            // Switch to emergency descent mode
            set_mode(LAND, ModeReason::BATTERY_FAILSAFE);
        }
    }
    
    // Monitor individual motor limits
    for (uint8_t i = 0; i < motors->get_num_motors(); i++) {
        if (motors->get_motor_output(i) >= MOTOR_SATURATION_THRESHOLD) {
            // Log motor saturation for performance analysis
            Log_Write_Motor_Saturation(i, motors->get_motor_output(i));
        }
    }
    
    // Apply dynamic motor limits to attitude control
    float available_roll_authority = motors->get_roll_authority();
    float available_pitch_authority = motors->get_pitch_authority();
    
    attitude_control->set_angle_max_cd(
        min(attitude_control->get_angle_max_cd(),
            rad_to_cd(atan(available_roll_authority))));
}
```

## Position Control Integration

### Position-to-Attitude Control Architecture

The AC_PosControl system integrates directly with AC_AttitudeControl to convert position targets into attitude commands:

```mermaid
graph TB
    subgraph "Position Control Layer"
        A[Position Target<br/>GPS Coordinates]
        B[Velocity Target<br/>m/s NED Frame]
        C[Acceleration Target<br/>m/s² NED Frame]
    end
    
    subgraph "AC_PosControl Processing"
        D[Position Error<br/>Calculation]
        E[PID Controllers<br/>P, PI, PID Loops]
        F[Lean Angle<br/>Calculation]
    end
    
    subgraph "AC_AttitudeControl Integration"
        G[Attitude Target<br/>Roll/Pitch Angles]
        H[Throttle Command<br/>Collective/Thrust]
        I[Yaw Integration<br/>Heading Control]
    end
    
    A --> D
    B --> D
    C --> D
    
    D --> E
    E --> F
    
    F --> G
    F --> H
    F --> I
    
    style E fill:#e1f5fe
    style F fill:#f3e5f5
```

### Position Control Integration Implementation

#### Basic Position Hold Integration
```cpp
/**
 * @brief Position hold integration with attitude control
 * 
 * @details Demonstrates standard integration pattern for position-controlled
 *          flight modes including Loiter, PosHold, and Auto missions
 * 
 * @note Position control must run before attitude control in each loop
 * @warning Improper sequencing can cause control instability
 */
void integrate_position_hold() {
    // Update position controller with current targets
    pos_control->update_NE_controller();
    pos_control->update_U_controller();
    
    // Get lean angle targets from position controller
    Vector3f lean_angles = pos_control->get_lean_angle_target();
    
    // Convert lean angles to attitude targets
    attitude_control->input_euler_angle_roll_pitch_yaw(
        lean_angles.x,      // Roll lean angle (radians)
        lean_angles.y,      // Pitch lean angle (radians) 
        target_yaw_rad,     // Desired yaw (radians)
        true                // Use feedforward
    );
    
    // Get throttle from position controller
    float throttle_demand = pos_control->get_throttle_demand();
    
    // Apply throttle through attitude control for proper mixing
    attitude_control->set_throttle_out(throttle_demand,
                                     true,  // apply_angle_boost
                                     THROTTLE_LAND_MAX);
    
    // Execute attitude control with position controller outputs
    attitude_control->rate_controller_run();
}
```

#### Advanced 3D Position Control
```cpp
/**
 * @brief Advanced 3D position control integration
 * 
 * @details Shows integration for complex 3D navigation including
 *          velocity feedforward and acceleration limiting
 */
void integrate_3d_position_control() {
    // Set 3D position target with velocity feedforward
    Vector3f target_pos_ned = mission_target_position;
    Vector3f target_vel_ned = mission_target_velocity;
    Vector3f target_accel_ned = mission_target_acceleration;
    
    // Update position controller with feedforward terms
    pos_control->input_pos_vel_accel_NED(target_pos_ned,
                                        target_vel_ned,
                                        target_accel_ned);
    
    // Enable terrain following if required
    if (terrain_following_enabled) {
        float terrain_offset = terrain_database.get_terrain_offset();
        pos_control->update_terrain_offset(terrain_offset);
    }
    
    // Execute position control updates
    pos_control->update_NE_controller();
    pos_control->update_U_controller();
    
    // Apply position control outputs to attitude system
    Vector3f attitude_targets = pos_control->get_attitude_targets();
    float throttle_out = pos_control->get_throttle_demand();
    
    // Integrate with attitude control
    attitude_control->input_euler_angle_roll_pitch_yaw(
        attitude_targets.x,
        attitude_targets.y,
        attitude_targets.z,
        true  // use_feedforward
    );
    
    attitude_control->set_throttle_out(throttle_out,
                                     true,   // apply_angle_boost  
                                     THROTTLE_AUTO_LAND_MAX);
    
    // Execute combined position/attitude control
    attitude_control->rate_controller_run();
}
```

#### Position Control Limit Integration
```cpp
/**
 * @brief Position control limit integration for safety
 * 
 * @details Demonstrates proper integration of position control limits
 *          with attitude control for safe operation
 * 
 * @warning Position control limits are critical for flight safety
 */
void integrate_position_control_limits() {
    // Check position control health and limits
    if (!pos_control->is_healthy()) {
        // Position control unhealthy - switch to stabilize mode
        attitude_control->relax_attitude_controllers();
        set_mode(STABILIZE, ModeReason::POSITION_CONTROL_FAILURE);
        return;
    }
    
    // Apply position control acceleration limits
    Vector3f accel_limits = pos_control->get_acceleration_limits();
    attitude_control->set_accel_roll_max_cdss(rad_to_cd(accel_limits.x) * 100);
    attitude_control->set_accel_pitch_max_cdss(rad_to_cd(accel_limits.y) * 100);
    
    // Monitor lean angle limits from position control
    float max_lean_angle = pos_control->get_lean_angle_max_cd();
    if (max_lean_angle < attitude_control->get_angle_max_cd()) {
        // Position control is more restrictive
        attitude_control->set_angle_max_cd(max_lean_angle);
    }
    
    // Check for position control saturation
    if (pos_control->is_thrust_saturated()) {
        // Reduce position control aggressiveness
        pos_control->relax_alt_hold_controllers();
        
        // Log saturation event
        Log_Write_PosControl_Saturation();
    }
    
    // Integrate position control status with attitude control
    if (pos_control->get_alt_hold_state() == AltHold::Flying) {
        attitude_control->enable_angle_boost();
    } else {
        attitude_control->disable_angle_boost();
    }
}
```

## Vehicle-Specific Integration Patterns

### Multicopter Integration (AC_AttitudeControl_Multi)

```cpp
/**
 * @brief Multicopter-specific integration patterns
 * 
 * @details Demonstrates integration specific to multicopter vehicles
 *          including throttle mixing and motor saturation handling
 */
void integrate_multicopter_specific() {
    AC_AttitudeControl_Multi* att_control = 
        static_cast<AC_AttitudeControl_Multi*>(attitude_control);
    
    // Configure multicopter-specific parameters
    att_control->set_throttle_mix_man(THROTTLE_MIX_MANUAL);
    att_control->set_throttle_mix_max(THROTTLE_MIX_MAX);
    att_control->set_throttle_mix_min(THROTTLE_MIX_MIN);
    
    // Update altitude hold lean angle limits
    att_control->update_althold_lean_angle_max();
    
    // Set throttle with angle compensation
    float pilot_throttle_scaled = get_pilot_desired_throttle();
    att_control->set_throttle_out(pilot_throttle_scaled,
                                true,   // apply_angle_boost
                                THROTTLE_LAND_MAX);
    
    // Execute rate control with throttle mixing
    att_control->rate_controller_run();
    
    // Check parameter limits for safety
    if (!att_control->parameter_sanity_check()) {
        // Parameters unsafe - trigger failsafe
        failsafe_radio_on_event();
    }
}
```

### Helicopter Integration (AC_AttitudeControl_Heli)

```cpp
/**
 * @brief Helicopter-specific integration patterns
 * 
 * @details Shows integration for helicopter-specific control features
 *          including flybar mode and pirouette compensation
 */
void integrate_helicopter_specific() {
    AC_AttitudeControl_Heli* att_control_heli = 
        static_cast<AC_AttitudeControl_Heli*>(attitude_control);
    
    // Configure helicopter-specific behavior
    if (flight_mode == ACRO) {
        // Use flybar passthrough for acro mode
        att_control_heli->use_flybar_passthrough(
            channel_roll->get_control_in(),
            channel_pitch->get_control_in(),
            channel_yaw->get_control_in()
        );
    } else {
        // Standard helicopter attitude control
        att_control_heli->input_euler_angle_roll_pitch_yaw(
            target_roll, target_pitch, target_yaw, true);
    }
    
    // Apply pirouette compensation if enabled
    if (att_control_heli->get_piro_comp_enabled()) {
        float piro_comp = att_control_heli->get_piro_comp();
        motors_heli->set_collective_yaw_mix(piro_comp);
    }
    
    // Set collective pitch for altitude control
    float collective_out = pos_control->get_throttle_demand();
    att_control_heli->set_throttle_out(collective_out,
                                     true,   // apply_angle_boost
                                     COLLECTIVE_LAND_MIN);
    
    // Execute helicopter-specific rate control
    att_control_heli->rate_controller_run();
}
```

### Tailsitter Integration (AC_AttitudeControl_TS)

```cpp
/**
 * @brief Tailsitter VTOL integration patterns
 * 
 * @details Demonstrates integration for tailsitter quadplane vehicles
 *          with transition between hover and forward flight modes
 */
void integrate_tailsitter_vtol() {
    AC_AttitudeControl_TS* att_control_ts = 
        static_cast<AC_AttitudeControl_TS*>(attitude_control);
    
    // Determine if in plane or multicopter control mode
    bool plane_controls = (quadplane.in_vtol_mode() == false);
    
    // Use tailsitter-specific input method
    att_control_ts->input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(
        plane_controls,     // Control mixing mode
        target_roll_rad,    // Body frame roll
        target_pitch_rad,   // Euler pitch
        target_yaw_rate_rads // Yaw rate
    );
    
    // Handle transition phases
    if (quadplane.in_transition()) {
        // Relax attitude controllers during transition
        att_control_ts->relax_attitude_controllers(
            false  // Don't exclude pitch during transition
        );
    }
    
    // Execute tailsitter attitude control
    att_control_ts->rate_controller_run();
    
    // Monitor control authority during transition
    if (quadplane.get_transition_state() == QuadPlane::TRANSITION_VTOL) {
        // Ensure adequate control authority for VTOL mode
        float control_authority = motors->get_thrust_authority();
        if (control_authority < TAILSITTER_MIN_CONTROL_AUTHORITY) {
            quadplane.abort_transition();
        }
    }
}
```

## External System Integration

### Companion Computer Integration

```cpp
/**
 * @brief Companion computer integration for external navigation
 * 
 * @details Demonstrates integration patterns for external systems
 *          providing high-level navigation commands via MAVLink
 * 
 * @note External systems must respect ArduPilot safety constraints
 * @warning Validate all external commands for safety compliance
 */
void integrate_companion_computer() {
    // Process MAVLink attitude target commands from companion
    if (mavlink_attitude_target_received) {
        mavlink_set_attitude_target_t packet;
        
        // Validate attitude targets for safety
        if (validate_attitude_targets(packet)) {
            // Convert MAVLink quaternion to Euler angles
            Quaternion target_quat(packet.q);
            Vector3f euler_targets;
            target_quat.to_euler(euler_targets.x, euler_targets.y, euler_targets.z);
            
            // Apply external attitude targets
            attitude_control->input_euler_angle_roll_pitch_yaw(
                euler_targets.x,
                euler_targets.y,
                euler_targets.z,
                true  // use_feedforward
            );
            
            // Apply external thrust command
            float normalized_thrust = packet.thrust;
            attitude_control->set_throttle_out(normalized_thrust,
                                             false,  // Don't apply angle boost for external control
                                             THROTTLE_MAX);
        } else {
            // Invalid targets - reject and maintain current targets
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "Rejected invalid attitude targets from companion");
        }
    }
    
    // Process position setpoint commands
    if (mavlink_position_target_received) {
        mavlink_set_position_target_local_ned_t packet;
        
        if (validate_position_targets(packet)) {
            // Convert to position control targets
            Vector3f target_pos_ned(packet.x, packet.y, packet.z);
            Vector3f target_vel_ned(packet.vx, packet.vy, packet.vz);
            
            // Apply to position controller
            pos_control->input_pos_vel_NED(target_pos_ned, target_vel_ned);
            
            // Position control integrates with attitude control
            pos_control->update_NE_controller();
            pos_control->update_U_controller();
        }
    }
    
    // Send attitude control status back to companion
    send_attitude_control_status_to_companion();
}

/**
 * @brief Validate external attitude targets for safety
 * 
 * @param packet MAVLink attitude target packet
 * @return true if targets are safe to execute
 * 
 * @warning This validation is critical for flight safety
 */
bool validate_attitude_targets(const mavlink_set_attitude_target_t& packet) {
    // Check for reasonable attitude limits
    Quaternion target_quat(packet.q);
    Vector3f euler_angles;
    target_quat.to_euler(euler_angles.x, euler_angles.y, euler_angles.z);
    
    // Validate roll and pitch limits
    if (fabs(euler_angles.x) > radians(COMPANION_MAX_ROLL_ANGLE) ||
        fabs(euler_angles.y) > radians(COMPANION_MAX_PITCH_ANGLE)) {
        return false;
    }
    
    // Validate thrust limits
    if (packet.thrust < 0.0f || packet.thrust > 1.0f) {
        return false;
    }
    
    // Check rate limits if commanded
    if (packet.body_roll_rate > radians(COMPANION_MAX_ROLL_RATE) ||
        packet.body_pitch_rate > radians(COMPANION_MAX_PITCH_RATE) ||
        packet.body_yaw_rate > radians(COMPANION_MAX_YAW_RATE)) {
        return false;
    }
    
    return true;
}
```

### ROS2/DDS Integration

```cpp
/**
 * @brief ROS2 integration via DDS for robotics applications
 * 
 * @details Shows integration with ROS2 navigation stack through
 *          the DDS bridge for advanced autonomous behaviors
 */
#if AP_DDS_ENABLED
void integrate_ros2_navigation() {
    // Subscribe to ROS2 navigation commands
    if (ros2_nav_command_received) {
        geometry_msgs::Twist cmd_vel = get_ros2_cmd_vel();
        
        // Convert ROS2 velocity commands to ArduPilot targets
        Vector3f velocity_targets_ned;
        velocity_targets_ned.x = cmd_vel.linear.x;   // Forward (North)
        velocity_targets_ned.y = -cmd_vel.linear.y;  // Right (East) 
        velocity_targets_ned.z = -cmd_vel.linear.z;  // Down
        
        float yaw_rate = cmd_vel.angular.z;
        
        // Apply velocity targets to position controller
        pos_control->input_vel_accel_NED(velocity_targets_ned,
                                        Vector3f(0,0,0));  // Zero acceleration
        
        // Apply yaw rate directly to attitude controller
        attitude_control->input_rate_bf_yaw_rads(yaw_rate);
        
        // Execute integrated position/attitude control
        pos_control->update_NE_controller();
        pos_control->update_U_controller();
        attitude_control->rate_controller_run();
    }
    
    // Publish attitude control status to ROS2
    publish_attitude_status_to_ros2();
}

/**
 * @brief Publish ArduPilot attitude status to ROS2
 * 
 * @details Provides feedback to ROS2 navigation stack
 */
void publish_attitude_status_to_ros2() {
    // Create ROS2 attitude status message
    sensor_msgs::Imu imu_msg;
    
    // Get current attitude from AHRS
    Quaternion current_attitude;
    if (ahrs.get_quaternion(current_attitude)) {
        imu_msg.orientation.w = current_attitude.q1;
        imu_msg.orientation.x = current_attitude.q2;
        imu_msg.orientation.y = current_attitude.q3;
        imu_msg.orientation.z = current_attitude.q4;
    }
    
    // Get angular velocity from attitude controller
    Vector3f angular_velocity = attitude_control->get_ang_vel_target_rads();
    imu_msg.angular_velocity.x = angular_velocity.x;
    imu_msg.angular_velocity.y = angular_velocity.y;
    imu_msg.angular_velocity.z = angular_velocity.z;
    
    // Publish to ROS2
    dds_client.publish_imu_status(imu_msg);
}
#endif // AP_DDS_ENABLED
```

## API Usage Patterns and Examples

### Basic Attitude Control API Usage

#### Euler Angle Input Pattern
```cpp
/**
 * @brief Basic Euler angle attitude control pattern
 * 
 * @details Standard pattern for flight modes using Euler angle targets
 *          such as Stabilize, AltHold, and Loiter modes
 */
void example_euler_angle_control() {
    // Get pilot input (typically from RC transmitter)
    float target_roll = channel_roll->get_control_in_deg() * PILOT_SCALE_FACTOR;
    float target_pitch = channel_pitch->get_control_in_deg() * PILOT_SCALE_FACTOR;
    float target_yaw_rate = channel_yaw->get_control_in_deg() * YAW_RATE_SCALE;
    
    // Apply input shaping and limits
    target_roll = constrain_float(target_roll, -angle_max, angle_max);
    target_pitch = constrain_float(target_pitch, -angle_max, angle_max);
    target_yaw_rate = constrain_float(target_yaw_rate, -yaw_rate_max, yaw_rate_max);
    
    // Input attitude targets to controller
    attitude_control->input_euler_angle_roll_pitch_yaw(
        radians(target_roll),       // Convert degrees to radians
        radians(target_pitch),      // Convert degrees to radians  
        wrap_PI(target_yaw_rad),    // Wrap yaw to ±π
        true                        // Enable feedforward
    );
    
    // Execute attitude control loop
    attitude_control->rate_controller_run();
}
```

#### Rate Control Input Pattern
```cpp
/**
 * @brief Body-frame rate control pattern
 * 
 * @details Used for Acro mode and other rate-controlled flight modes
 *          where direct angular rate commands are desired
 */
void example_rate_control() {
    // Get pilot rate inputs
    float roll_rate = channel_roll->get_control_in_deg_per_sec();
    float pitch_rate = channel_pitch->get_control_in_deg_per_sec();
    float yaw_rate = channel_yaw->get_control_in_deg_per_sec();
    
    // Apply command model shaping
    AC_CommandModel cmd_model;
    roll_rate = cmd_model.get_rate_shaped_input(roll_rate);
    pitch_rate = cmd_model.get_rate_shaped_input(pitch_rate);
    yaw_rate = cmd_model.get_rate_shaped_input(yaw_rate);
    
    // Input body-frame rates directly
    attitude_control->input_rate_bf_roll_pitch_yaw_rads(
        radians(roll_rate),
        radians(pitch_rate), 
        radians(yaw_rate)
    );
    
    // Execute rate control (skips attitude loop)
    attitude_control->rate_controller_run();
}
```

#### Quaternion Control Pattern
```cpp
/**
 * @brief Quaternion-based attitude control pattern
 * 
 * @details Advanced pattern for precise attitude control using quaternions,
 *          typically used by external navigation systems
 */
void example_quaternion_control() {
    // Target attitude as quaternion (from navigation system)
    Quaternion target_attitude;
    target_attitude.from_euler(target_roll, target_pitch, target_yaw);
    
    // Optional angular velocity feedforward
    Vector3f angular_velocity_ff(0, 0, 0);  // Zero for position hold
    
    // Input quaternion attitude target
    attitude_control->input_quaternion(target_attitude, angular_velocity_ff);
    
    // Execute attitude control with quaternion precision
    attitude_control->rate_controller_run();
}
```

### Advanced API Usage Patterns

#### Thrust Vector Control
```cpp
/**
 * @brief Thrust vector control for 6DoF vehicles
 * 
 * @details Advanced pattern for vehicles with independent thrust vectoring
 *          capability, such as 6DoF multicopters under scripting control
 */
#if AP_SCRIPTING_ENABLED
void example_thrust_vector_control() {
    AC_AttitudeControl_Multi_6DoF* att_6dof = 
        dynamic_cast<AC_AttitudeControl_Multi_6DoF*>(attitude_control);
    
    if (att_6dof != nullptr) {
        // Define thrust vector in body frame
        Vector3f thrust_vector_bf;
        thrust_vector_bf.x = desired_forward_thrust;   // Forward thrust
        thrust_vector_bf.y = desired_lateral_thrust;   // Lateral thrust  
        thrust_vector_bf.z = desired_vertical_thrust;  // Vertical thrust
        
        // Apply thrust vector with attitude
        att_6dof->input_thrust_vector_and_angle_bf(
            thrust_vector_bf,
            target_roll_rad,
            target_pitch_rad,
            target_yaw_rad
        );
        
        // Execute 6DoF control
        att_6dof->rate_controller_run();
    }
}
#endif
```

#### Weather Vane Integration
```cpp
/**
 * @brief Weather vane integration for wind alignment
 * 
 * @details Shows integration of automatic weathervane yaw control
 *          with manual or autonomous attitude control
 */
void example_weathervane_integration() {
    // Update weather vane controller
    float weathervane_yaw_rate = 0.0f;
    bool pilot_override = (fabs(channel_yaw->get_control_in()) > YAW_DEADBAND);
    
    if (!pilot_override && weather_vane.is_enabled()) {
        // Get weathervane yaw rate output
        float pilot_yaw = channel_yaw->get_control_in_deg_per_sec();
        float current_height = current_loc.alt * 0.01f;  // Convert cm to m
        float roll_cd = degrees(ahrs.roll) * 100;
        float pitch_cd = degrees(ahrs.pitch) * 100;
        
        weather_vane.get_yaw_out(weathervane_yaw_rate,
                                pilot_yaw,
                                current_height,
                                roll_cd,
                                pitch_cd,
                                false,  // not_takeoff
                                false); // not_landing
    }
    
    // Combine manual yaw with weathervane
    float total_yaw_rate = pilot_yaw_rate + weathervane_yaw_rate;
    
    // Apply combined yaw control
    attitude_control->input_euler_angle_roll_pitch_rate_yaw(
        target_roll_rad,
        target_pitch_rad,
        radians(total_yaw_rate)
    );
    
    attitude_control->rate_controller_run();
}
```

## Initialization and Configuration Sequences

### System Initialization Sequence

```cpp
/**
 * @brief Complete attitude control system initialization
 * 
 * @details Demonstrates proper initialization sequence for attitude
 *          control integration with all dependent subsystems
 * 
 * @note Initialization order is critical for proper system operation
 * @warning Improper initialization can cause flight control failures
 */
void initialize_attitude_control_system() {
    // Step 1: Initialize AHRS and sensor systems first
    ahrs.init();
    ins.init(scheduler.get_loop_rate_hz());
    
    // Step 2: Initialize motors and actuator systems
    motors->init(MAIN_LOOP_RATE);
    motors->set_throttle_hover(THROTTLE_HOVER_DEFAULT);
    
    // Step 3: Create attitude control instance based on vehicle type
#if APM_BUILD_TYPE(APM_BUILD_ArduCopter)
    attitude_control = new AC_AttitudeControl_Multi(ahrs_view, aparm, *motors);
#elif FRAME_CONFIG == HELI_FRAME
    attitude_control = new AC_AttitudeControl_Heli(ahrs_view, aparm, *motors_heli);
#elif defined(HAL_BUILD_AP_TAILSITTER)
    attitude_control = new AC_AttitudeControl_TS(ahrs_view, aparm, *motors);
#endif
    
    // Step 4: Initialize position control if required
    if (flight_mode_requires_position_control()) {
        pos_control = new AC_PosControl(ahrs_view, ins, *motors, *attitude_control);
        pos_control->init();
    }
    
    // Step 5: Initialize weather vane if enabled
    weather_vane.init();
    
    // Step 6: Configure attitude control parameters
    configure_attitude_control_parameters();
    
    // Step 7: Perform pre-arm checks
    if (!attitude_control->pre_arm_checks()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Attitude control pre-arm failed");
        return;
    }
    
    // Step 8: Initialize attitude targets to current state
    attitude_control->relax_attitude_controllers();
    
    gcs().send_text(MAV_SEVERITY_INFO, "Attitude control initialized successfully");
}

/**
 * @brief Configure attitude control parameters
 * 
 * @details Sets up attitude control parameters based on vehicle
 *          configuration and flight requirements
 */
void configure_attitude_control_parameters() {
    // Set vehicle-specific angle limits
    attitude_control->set_angle_max_cd(ANGLE_MAX_CENTIDEGREES);
    
    // Configure acceleration limits
    attitude_control->set_accel_roll_max_cdss(ACCEL_ROLL_MAX_CDSS);
    attitude_control->set_accel_pitch_max_cdss(ACCEL_PITCH_MAX_CDSS);
    attitude_control->set_accel_yaw_max_cdss(ACCEL_YAW_MAX_CDSS);
    
    // Set rate controller gains
    attitude_control->get_rate_roll_pid().kP(RATE_ROLL_P);
    attitude_control->get_rate_roll_pid().kI(RATE_ROLL_I);
    attitude_control->get_rate_roll_pid().kD(RATE_ROLL_D);
    attitude_control->get_rate_roll_pid().imax(RATE_ROLL_IMAX);
    
    // Repeat for pitch and yaw axes...
    
    // Configure angle controller gains
    attitude_control->get_angle_roll_p().kP(ANGLE_ROLL_P);
    attitude_control->get_angle_pitch_p().kP(ANGLE_PITCH_P);
    attitude_control->get_angle_yaw_p().kP(ANGLE_YAW_P);
    
    // Set control loop timing
    attitude_control->set_dt_s(1.0f / ATTITUDE_CONTROL_RATE_HZ);
    
    // Configure notch filters if enabled
#if AP_FILTER_ENABLED
    attitude_control->set_notch_sample_rate(ATTITUDE_CONTROL_RATE_HZ);
#endif
}
```

### Mode Transition Initialization

```cpp
/**
 * @brief Flight mode transition initialization
 * 
 * @details Proper initialization when switching between flight modes
 *          to ensure smooth transitions and maintain stability
 */
void initialize_mode_transition(FlightMode new_mode, FlightMode old_mode) {
    // Log mode transition
    Log_Write_Mode_Transition(old_mode, new_mode);
    
    // Handle attitude control initialization based on mode type
    switch (new_mode) {
        case STABILIZE:
            // Initialize stabilize mode - direct pilot attitude control
            attitude_control->relax_attitude_controllers();
            attitude_control->set_throttle_mix_man();
            break;
            
        case ALT_HOLD:
            // Initialize altitude hold - maintain current altitude
            pos_control->init_U_controller();
            pos_control->set_pos_target_U_cm(current_loc.alt);
            attitude_control->enable_angle_boost();
            break;
            
        case LOITER: 
            // Initialize position hold mode
            pos_control->init_NEU_controller();
            pos_control->set_pos_target_NE_cm(current_loc.lat, current_loc.lng);
            pos_control->set_pos_target_U_cm(current_loc.alt);
            attitude_control->enable_angle_boost();
            break;
            
        case AUTO:
            // Initialize autonomous mode
            if (mission.num_commands() > 1) {
                pos_control->init_NEU_controller();
                attitude_control->enable_angle_boost();
                mission.start();
            } else {
                // No mission - switch to loiter
                set_mode(LOITER, ModeReason::NO_MISSION);
                return;
            }
            break;
            
        case RTL:
            // Initialize return to launch
            Vector3f home_pos = ahrs.get_home();
            pos_control->init_NEU_controller();
            pos_control->set_pos_target_NE_cm(home_pos.x, home_pos.y);
            pos_control->set_pos_target_U_cm(RTL_ALT_FINAL_CM);
            attitude_control->enable_angle_boost();
            break;
            
        default:
            // Unknown mode - default to stabilize
            gcs().send_text(MAV_SEVERITY_WARNING, "Unknown mode - defaulting to stabilize");
            set_mode(STABILIZE, ModeReason::UNKNOWN);
            break;
    }
    
    // Reset integrator terms for clean transition
    attitude_control->reset_rate_controller_I_terms_smoothly();
    
    // Initialize mode-specific timers and state
    mode_start_time_ms = AP_HAL::millis();
    mode_transition_complete = false;
    
    gcs().send_text(MAV_SEVERITY_INFO, "Mode transition to %s complete", 
                   mode_name(new_mode));
}
```

## Safety-Critical Integration Requirements

### Pre-Arm Safety Integration

```cpp
/**
 * @brief Comprehensive pre-arm safety checks for attitude control
 * 
 * @details Critical safety validation before allowing vehicle arming
 *          to ensure all attitude control integrations are safe
 * 
 * @return true if all safety checks pass
 * @warning Vehicle must not be armed if any check fails
 */
bool perform_attitude_control_safety_checks() {
    // Check attitude control system initialization
    if (attitude_control == nullptr) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Attitude control not initialized");
        return false;
    }
    
    // Verify AHRS health and convergence
    if (!ahrs.healthy()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "AHRS unhealthy");
        return false;
    }
    
    if (!ahrs.attitude_ok()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "AHRS attitude not converged");
        return false;  
    }
    
    // Check EKF health if using position control
    if (flight_mode_requires_position_control()) {
        nav_filter_status filter_status;
        if (!ahrs.get_filter_status(filter_status)) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF not available");
            return false;
        }
        
        if (!filter_status.flags.attitude ||
            !filter_status.flags.horiz_vel ||
            !filter_status.flags.vert_vel) {
            gcs().send_text(MAV_SEVERITY_CRITICAL, "EKF not healthy for position control");
            return false;
        }
    }
    
    // Verify attitude control parameter sanity
    if (!attitude_control->parameter_sanity_check()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Attitude control parameters invalid");
        return false;
    }
    
    // Check motor and actuator systems
    if (!motors->arming_checks(AP_HAL::millis())) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Motor arming checks failed");
        return false;
    }
    
    // Verify control authority limits
    if (attitude_control->get_angle_max_cd() < MIN_SAFE_ANGLE_LIMIT_CD) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Angle limits too restrictive");
        return false;
    }
    
    // Check rate controller health
    if (!check_rate_controller_health()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Rate controller unhealthy");
        return false;
    }
    
    // Verify sensor consistency for attitude control
    if (!check_attitude_sensor_consistency()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Attitude sensor inconsistency");
        return false;
    }
    
    // All checks passed
    gcs().send_text(MAV_SEVERITY_INFO, "Attitude control pre-arm checks passed");
    return true;
}

/**
 * @brief Check rate controller health and configuration
 * 
 * @return true if rate controllers are properly configured
 */
bool check_rate_controller_health() {
    // Check PID gain sanity
    if (attitude_control->get_rate_roll_pid().kP() <= 0.0f ||
        attitude_control->get_rate_pitch_pid().kP() <= 0.0f ||
        attitude_control->get_rate_yaw_pid().kP() <= 0.0f) {
        return false;
    }
    
    // Check for reasonable I-term limits
    if (attitude_control->get_rate_roll_pid().imax() <= 0.0f ||
        attitude_control->get_rate_pitch_pid().imax() <= 0.0f ||
        attitude_control->get_rate_yaw_pid().imax() <= 0.0f) {
        return false;
    }
    
    // Verify acceleration limits are reasonable
    if (attitude_control->get_accel_roll_max_radss() < MIN_SAFE_ACCEL_LIMIT ||
        attitude_control->get_accel_pitch_max_radss() < MIN_SAFE_ACCEL_LIMIT) {
        return false;
    }
    
    return true;
}
```

### Runtime Safety Monitoring

```cpp
/**
 * @brief Runtime safety monitoring for attitude control
 * 
 * @details Continuous monitoring during flight to detect and respond
 *          to attitude control system failures or unsafe conditions
 */
void monitor_attitude_control_safety() {
    // Monitor attitude control execution timing
    uint32_t attitude_loop_time_us = attitude_control->get_last_loop_time_us();
    if (attitude_loop_time_us > ATTITUDE_CONTROL_MAX_LOOP_TIME_US) {
        // Attitude control loop running too slow
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Attitude control loop slow: %dus", attitude_loop_time_us);
        
        // Consider reducing update rates to maintain real-time performance
        if (attitude_loop_time_us > ATTITUDE_CONTROL_CRITICAL_LOOP_TIME_US) {
            // Critical timing violation - trigger failsafe
            failsafe_attitude_control_timing();
        }
    }
    
    // Monitor attitude tracking performance
    Vector3f attitude_error = attitude_control->get_attitude_error_rad();
    float max_attitude_error = MAX(MAX(fabs(attitude_error.x), fabs(attitude_error.y)), 
                                  fabs(attitude_error.z));
    
    if (max_attitude_error > ATTITUDE_ERROR_FAILSAFE_THRESHOLD) {
        attitude_error_failsafe_count++;
        
        if (attitude_error_failsafe_count > ATTITUDE_ERROR_FAILSAFE_COUNT_LIMIT) {
            // Sustained attitude control failure
            gcs().send_text(MAV_SEVERITY_CRITICAL, 
                           "Attitude control failure - large tracking error");
            failsafe_attitude_control_failure();
        }
    } else {
        // Reset failsafe counter on good performance
        attitude_error_failsafe_count = 0;
    }
    
    // Monitor motor saturation
    if (motors->get_thrust_saturation_status() & AP_Motors::THRUST_SATURATION_ERROR) {
        // Motor saturation affecting control authority
        if (motor_saturation_count++ > MOTOR_SATURATION_FAILSAFE_COUNT) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Motor saturation detected");
            // Reduce attitude aggressiveness
            attitude_control->set_throttle_mix_min();
        }
    } else {
        motor_saturation_count = 0;
    }
    
    // Monitor EKF health for position-controlled modes
    if (flight_mode_requires_position_control()) {
        if (!ahrs.healthy()) {
            // EKF unhealthy - switch to attitude-only mode
            set_mode(STABILIZE, ModeReason::EKF_FAILSAFE);
        }
    }
}

/**
 * @brief Handle attitude control timing failsafe
 * 
 * @details Response to critical timing violations in attitude control
 */
void failsafe_attitude_control_timing() {
    // Log the critical event
    Log_Write_Error(ERROR_SUBSYSTEM_ATTITUDE_CONTROL, 
                    ERROR_CODE_TIMING_VIOLATION);
    
    // Reduce system load by switching to simpler flight mode
    if (flight_mode != STABILIZE && flight_mode != ALT_HOLD) {
        set_mode(ALT_HOLD, ModeReason::ATTITUDE_CONTROL_FAILSAFE);
    }
    
    // Reduce control loop rates if possible
    reduce_control_rates_for_safety();
    
    // Reset attitude controller state
    attitude_control->relax_attitude_controllers();
}
```

## Performance and Real-Time Considerations

### Control Loop Timing Integration

```cpp
/**
 * @brief Real-time control loop timing for attitude control integration
 * 
 * @details Demonstrates proper timing integration for deterministic
 *          attitude control performance at high frequencies
 * 
 * @note Timing consistency is critical for stable control
 * @warning Timing violations can cause control instability
 */
void manage_attitude_control_timing() {
    // Get loop timing from scheduler
    uint32_t loop_start_us = AP_HAL::micros();
    float dt_s = scheduler.get_loop_period_s();
    
    // Verify timing consistency
    if (dt_s > ATTITUDE_CONTROL_MAX_DT_S) {
        // Loop rate too slow - adjust control gains
        attitude_control->reduce_control_gains_for_slow_loop();
        
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Attitude control loop slow: %.3fms", dt_s * 1000.0f);
    }
    
    // Set timing for all control systems
    attitude_control->set_dt_s(dt_s);
    if (pos_control != nullptr) {
        pos_control->set_dt_s(dt_s);
    }
    
    // Execute attitude control with timing monitoring
    uint32_t att_start_us = AP_HAL::micros();
    
    attitude_control->rate_controller_run();
    
    uint32_t att_end_us = AP_HAL::micros();
    uint32_t att_duration_us = att_end_us - att_start_us;
    
    // Monitor attitude control execution time
    if (att_duration_us > ATTITUDE_CONTROL_MAX_EXECUTION_TIME_US) {
        attitude_control_slow_count++;
        
        if (attitude_control_slow_count > ATTITUDE_CONTROL_SLOW_COUNT_LIMIT) {
            // Consistently slow execution - take corrective action
            optimize_attitude_control_performance();
        }
    } else {
        attitude_control_slow_count = 0;
    }
    
    // Log timing performance
    if (should_log(MASK_LOG_ATTITUDE_FAST)) {
        Log_Write_Attitude_Timing(dt_s, att_duration_us, loop_start_us);
    }
}

/**
 * @brief Optimize attitude control performance for timing constraints
 * 
 * @details Adjust control system configuration to maintain real-time performance
 */
void optimize_attitude_control_performance() {
    gcs().send_text(MAV_SEVERITY_INFO, "Optimizing attitude control performance");
    
    // Reduce update rates for non-critical systems
    reduce_telemetry_rates();
    reduce_logging_rates();
    
    // Optimize filter configurations
#if AP_FILTER_ENABLED
    attitude_control->set_notch_filter_bandwidth(NOTCH_BANDWIDTH_REDUCED);
#endif
    
    // Reduce position control update rate if enabled
    if (pos_control != nullptr) {
        pos_control->set_update_rate_hz(POSITION_CONTROL_RATE_REDUCED);
    }
    
    // Optimize motor output frequency
    motors->set_update_rate(MOTOR_OUTPUT_RATE_OPTIMIZED);
}
```

### Memory and Resource Management

```cpp
/**
 * @brief Memory and resource management for attitude control integration
 * 
 * @details Efficient resource usage patterns for embedded systems
 *          with limited memory and processing power
 */
void manage_attitude_control_resources() {
    // Monitor stack usage
    uint32_t stack_free = hal.util->available_memory();
    if (stack_free < ATTITUDE_CONTROL_MIN_STACK_BYTES) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Low memory: %u bytes free", stack_free);
        
        // Reduce memory usage
        reduce_attitude_control_memory_usage();
    }
    
    // Manage filter buffer sizes
    attitude_control->optimize_filter_memory_usage();
    
    // Optimize logging buffer allocation
    if (should_log(MASK_LOG_ATTITUDE_MED)) {
        // Use efficient logging patterns
        attitude_control->write_log_efficient();
    }
    
    // Monitor CPU usage
    float cpu_load = scheduler.get_filtered_loop_time_s() / 
                    scheduler.get_loop_period_s();
    
    if (cpu_load > ATTITUDE_CONTROL_MAX_CPU_LOAD) {
        // CPU overloaded - reduce processing
        reduce_attitude_control_cpu_usage();
    }
}

/**
 * @brief Reduce attitude control memory usage
 * 
 * @details Optimize memory allocation for resource-constrained systems
 */
void reduce_attitude_control_memory_usage() {
    // Reduce filter history buffers
    attitude_control->reduce_filter_buffer_sizes();
    
    // Optimize parameter storage
    attitude_control->compress_parameter_storage();
    
    // Reduce logging buffer sizes
    if (logger != nullptr) {
        logger->reduce_attitude_log_buffer_size();
    }
    
    // Free unused vehicle-specific resources
#if APM_BUILD_TYPE(APM_BUILD_ArduCopter)
    // Free helicopter-specific resources if not needed
    free_helicopter_resources();
#endif
}
```

## Troubleshooting Integration Issues

### Common Integration Problems and Solutions

#### Problem: Attitude Control Oscillations
```cpp
/**
 * @brief Diagnose and fix attitude control oscillations
 * 
 * @details Common causes and systematic troubleshooting approach
 *          for attitude control stability issues
 */
void troubleshoot_attitude_oscillations() {
    gcs().send_text(MAV_SEVERITY_INFO, "Diagnosing attitude oscillations");
    
    // Check 1: Verify sensor health and vibration
    Vector3f accel_vector = ins.get_accel();
    float vibration_level = ins.get_vibration_level();
    
    if (vibration_level > VIBRATION_THRESHOLD_HIGH) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "High vibration detected: %.2f", vibration_level);
        
        // Enable vibration compensation
        if (pos_control != nullptr) {
            pos_control->set_vibe_comp_enabled(true);
        }
        
        // Reduce control gains temporarily
        attitude_control->reduce_gains_for_vibration();
    }
    
    // Check 2: Verify PID gain settings
    if (attitude_control->get_rate_roll_pid().kP() > ROLL_RATE_P_MAX_SAFE ||
        attitude_control->get_rate_pitch_pid().kP() > PITCH_RATE_P_MAX_SAFE) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Rate P gains too high - reducing");
        
        // Automatically reduce gains
        attitude_control->auto_tune_gains_for_stability();
    }
    
    // Check 3: Verify loop timing
    float loop_time = scheduler.get_filtered_loop_time_s();
    if (loop_time > ATTITUDE_CONTROL_STABLE_LOOP_TIME_S) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Loop timing unstable: %.3fms", loop_time * 1000);
        
        // Optimize for stable timing
        optimize_loop_timing_for_stability();
    }
    
    // Check 4: Verify motor/ESC health
    if (!motors->check_motor_health()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Motor health issues detected");
        
        // Run motor diagnostic
        run_motor_diagnostic_sequence();
    }
}
```

#### Problem: Position Control Integration Failures
```cpp
/**
 * @brief Troubleshoot position control integration issues
 * 
 * @details Systematic approach to diagnose position control problems
 */
void troubleshoot_position_control_integration() {
    if (pos_control == nullptr) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Position control not initialized");
        return;
    }
    
    // Check EKF health and GPS quality
    nav_filter_status filter_status;
    if (ahrs.get_filter_status(filter_status)) {
        if (!filter_status.flags.horiz_pos_abs) {
            gcs().send_text(MAV_SEVERITY_WARNING, "GPS position not available");
            
            // Switch to attitude-only mode
            set_mode(ALT_HOLD, ModeReason::GPS_FAILSAFE);
            return;
        }
        
        if (!filter_status.flags.pred_horiz_pos_abs) {
            gcs().send_text(MAV_SEVERITY_WARNING, "EKF position prediction poor");
            
            // Reduce position control aggressiveness
            pos_control->reduce_position_gains();
        }
    }
    
    // Check position control loop timing
    if (!pos_control->is_update_rate_healthy()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Position control update rate unhealthy");
        
        // Adjust update rates
        pos_control->set_update_rate_hz(POSITION_CONTROL_RATE_FALLBACK);
    }
    
    // Verify attitude control integration
    Vector3f attitude_targets = pos_control->get_lean_angle_target();
    if (attitude_targets.length() > POSITION_CONTROL_MAX_LEAN_ANGLE) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Position control commanding excessive lean angles");
        
        // Limit position control authority
        pos_control->set_lean_angle_max_cd(POSITION_CONTROL_SAFE_LEAN_ANGLE_CD);
    }
}
```

#### Problem: External System Integration Issues
```cpp
/**
 * @brief Troubleshoot external system integration problems
 * 
 * @details Diagnose issues with companion computer or ROS integration
 */
void troubleshoot_external_integration() {
    // Check MAVLink communication health
    if (gcs().chan(MAVLINK_COMM_0).last_heartbeat_time_ms != 0) {
        uint32_t last_heartbeat_age = AP_HAL::millis() - 
                                     gcs().chan(MAVLINK_COMM_0).last_heartbeat_time_ms;
        
        if (last_heartbeat_age > MAVLINK_HEARTBEAT_TIMEOUT_MS) {
            gcs().send_text(MAV_SEVERITY_WARNING, 
                           "External system heartbeat timeout: %ums", last_heartbeat_age);
            
            // Reset to internal control mode
            reset_to_internal_control_mode();
        }
    }
    
    // Check external command validation
    if (external_attitude_commands_rejected > EXTERNAL_COMMAND_REJECT_THRESHOLD) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "High external command rejection rate: %u", 
                       external_attitude_commands_rejected);
        
        // Send diagnostic information to external system
        send_integration_diagnostic_to_external_system();
    }
    
#if AP_DDS_ENABLED
    // Check DDS/ROS2 integration health
    if (dds_client.is_connected()) {
        if (!dds_client.is_communication_healthy()) {
            gcs().send_text(MAV_SEVERITY_WARNING, "DDS communication unhealthy");
            
            // Attempt DDS reconnection
            dds_client.reconnect();
        }
    }
#endif
}
```

### Integration Diagnostic Tools

```cpp
/**
 * @brief Comprehensive attitude control integration diagnostics
 * 
 * @details Complete diagnostic suite for troubleshooting integration issues
 */
void run_attitude_control_integration_diagnostics() {
    gcs().send_text(MAV_SEVERITY_INFO, "Running attitude control diagnostics");
    
    // Test 1: Basic system health
    bool ahrs_healthy = ahrs.healthy();
    bool motors_healthy = motors->check_motor_health();
    bool attitude_healthy = attitude_control->is_healthy();
    
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "System health - AHRS: %s, Motors: %s, Attitude: %s",
                   ahrs_healthy ? "OK" : "FAIL",
                   motors_healthy ? "OK" : "FAIL", 
                   attitude_healthy ? "OK" : "FAIL");
    
    // Test 2: Control loop timing analysis
    measure_control_loop_timing();
    
    // Test 3: Parameter validation
    validate_all_attitude_control_parameters();
    
    // Test 4: Integration interface testing
    test_position_control_integration();
    test_motor_integration();
    test_external_system_integration();
    
    // Test 5: Performance benchmarking
    benchmark_attitude_control_performance();
    
    gcs().send_text(MAV_SEVERITY_INFO, "Attitude control diagnostics complete");
}
```

## Cross-References and Related Documentation

### Related ArduPilot Documentation
- [AC_AttitudeControl Library README](../README.md) - Main library documentation
- [AP_Motors Integration Guide](../../AP_Motors/docs/integration_guide.md) - Motor mixing integration
- [AP_AHRS Integration Guide](../../AP_AHRS/docs/integration_guide.md) - State estimation integration
- [EKF Integration Documentation](../../AP_NavEKF2/README.md) - Extended Kalman Filter integration
- [Flight Mode Implementation Guide](../../ArduCopter/docs/flight_modes.md) - Flight mode integration patterns

### External References
- [ArduPilot Developer Wiki](https://ardupilot.org/dev/) - Complete development documentation
- [Attitude Control Architecture](https://ardupilot.org/dev/docs/attitude-control.html) - Detailed architecture overview
- [Real-Time Control Systems](https://ardupilot.org/dev/docs/real-time-requirements.html) - Real-time system requirements
- [Safety-Critical Systems](https://ardupilot.org/dev/docs/safety-systems.html) - Safety system design guidelines

### Integration Best Practices
- Always verify system health before attitude control operations
- Maintain proper control loop sequencing for deterministic behavior
- Implement comprehensive error handling and recovery mechanisms
- Monitor performance continuously and adapt to system constraints
- Test integration thoroughly in simulation before flight testing
- Document all integration-specific configuration requirements

---

*This integration guide provides comprehensive documentation for integrating the AC_AttitudeControl library with other ArduPilot subsystems and external systems. For additional support, consult the ArduPilot developer community and documentation resources.*