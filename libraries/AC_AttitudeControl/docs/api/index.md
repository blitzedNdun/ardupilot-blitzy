# AC_AttitudeControl Library API Reference

## Overview

The AC_AttitudeControl library provides the core real-time attitude and position control subsystem for ArduPilot autonomous vehicles. This library implements sophisticated control algorithms running at frequencies up to 8kHz, enabling precise vehicle stabilization and navigation across multiple platform types including multirotors, helicopters, fixed-wing aircraft, submarines, and hybrid VTOL configurations.

## Architecture Overview

The AC_AttitudeControl library employs a hierarchical class architecture built around a common base interface with vehicle-specific specializations:

```mermaid
classDiagram
    class AC_AttitudeControl {
        <<abstract>>
        +set_dt_s(dt_s)
        +input_quaternion(quat, ang_vel)
        +input_euler_angle_roll_pitch_yaw_rad(roll, pitch, yaw, slew_yaw)
        +input_rate_bf_roll_pitch_yaw_rads(roll_rate, pitch_rate, yaw_rate)
        +attitude_controller_run_quat()
        +rate_controller_run()*
        +reset_target_and_rate(reset_rate)
        +get_att_target_euler_rad()
        +get_attitude_target_quat()
        +rate_bf_targets()
    }
    
    class AC_AttitudeControl_Multi {
        +rate_controller_run()
        +set_throttle_out(throttle, apply_boost, filt_cutoff)
        +update_althold_lean_angle_max(throttle)
        +get_throttle_boosted(throttle)
        +parameter_sanity_check()
    }
    
    class AC_AttitudeControl_Heli {
        +rate_controller_run()
        +passthrough_bf_roll_pitch_rate_yaw_rads(roll, pitch, yaw)
        +use_flybar_passthrough(passthrough, tail_passthrough)
        +get_roll_trim_cd()
        +set_inverted_flight(inverted)
    }
    
    class AC_AttitudeControl_Sub {
        +rate_controller_run()
        +input_euler_angle_roll_pitch_slew_yaw_cd(roll, pitch, yaw)
        +set_throttle_out(throttle, apply_boost, filt_cutoff)
        +update_althold_lean_angle_max(throttle)
    }
    
    class AC_AttitudeControl_TS {
        +relax_attitude_controllers(exclude_pitch)
        +input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(plane_controls, roll, pitch, yaw_rate)
    }
    
    class AC_AttitudeControl_Multi_6DoF {
        +rate_controller_run()
        +set_forward_enable(enable)
        +set_lateral_enable(enable)
        +set_offset_roll_pitch(roll_deg, pitch_deg)
    }
    
    class AC_PosControl {
        +set_dt_s(dt)
        +input_pos_NEU_m(pos, terrain_alt, buffer)
        +input_vel_accel_NE_m(vel, accel, limit_output)
        +input_accel_U_m(accel)
        +update_NE_controller()
        +update_U_controller()
        +get_pos_target_NEU_m()
        +get_vel_target_NE_ms()
    }
    
    class AC_CommandModel {
        +get_rate()
        +get_expo()
        +get_rate_tc()
        +set_rate(input)
    }
    
    class AC_WeatherVane {
        +get_yaw_out(yaw_output, pilot_yaw, height, roll, pitch, takeoff, landing)
        +reset()
        +allow_weathervaning(allow)
    }
    
    AC_AttitudeControl <|-- AC_AttitudeControl_Multi
    AC_AttitudeControl <|-- AC_AttitudeControl_Heli
    AC_AttitudeControl <|-- AC_AttitudeControl_Sub
    AC_AttitudeControl_Multi <|-- AC_AttitudeControl_TS
    AC_AttitudeControl_Multi <|-- AC_AttitudeControl_Multi_6DoF
    AC_AttitudeControl --> AC_PosControl : uses
    AC_AttitudeControl --> AC_CommandModel : uses
    AC_PosControl --> AC_WeatherVane : uses
```

## Core Components

### Base Attitude Control (AC_AttitudeControl)
The foundational abstract base class that defines the common attitude control interface used across all vehicle types.

**Key Features:**
- High-frequency control loops (400-8000Hz)
- Quaternion-based attitude representation
- Acceleration-limited input shaping
- Multiple input interfaces (angles, rates, thrust vectors)
- PID controller integration
- Safety parameter validation

### Vehicle-Specific Controllers

#### AC_AttitudeControl_Multi
Specialized implementation for multirotor vehicles including quadcopters, hexacopters, and octocopters.

**Specialized Features:**
- Throttle vs attitude mixing
- Angle boost compensation for tilt
- Altitude hold lean angle limiting
- Dynamic gain scaling
- Notch filter integration

#### AC_AttitudeControl_Heli
Helicopter-specific attitude control with support for traditional helicopters and flybar systems.

**Specialized Features:**
- Flybar passthrough modes
- Tail rotor compensation
- Pirouette (piro) compensation
- Hover roll trim adjustment
- Inverted flight support
- Leaky integrator options

#### AC_AttitudeControl_Sub
Submarine and underwater vehicle attitude control with adaptations for fluid environments.

**Specialized Features:**
- Underwater buoyancy considerations
- Modified PID tuning for fluid dynamics
- Submarine-specific parameter ranges
- Depth-aware control adjustments

#### AC_AttitudeControl_TS
Tailsitter quadplane controller for VTOL aircraft that transition between vertical and horizontal flight.

**Specialized Features:**
- Roll-yaw mixing based on pitch angle
- Transition phase attitude management
- Selective controller relaxation
- Coordinate frame adaptation

#### AC_AttitudeControl_Multi_6DoF
Six-degree-of-freedom controller for advanced multirotor configurations with independent thrust vector control.

**Specialized Features:**
- Independent forward/lateral thrust
- Thrust vector decomposition
- Scripting engine integration
- Advanced motor mixing

### Position Control (AC_PosControl)
Three-dimensional position controller that integrates with attitude control to provide precise navigation capabilities.

**Key Features:**
- NEU (North-East-Up) coordinate system
- Jerk-limited trajectory generation
- S-curve path planning
- Terrain following support
- Vibration compensation
- Multi-axis PID control

### Support Components

#### AC_CommandModel
Pilot command shaping and input processing for smooth control response.

#### AC_WeatherVane
Automatic wind alignment system for position-controlled flight modes.

## API Documentation Structure

### Core Interface Documentation
- **[AC_AttitudeControl Base Class](AC_AttitudeControl.md)** - Complete base class API reference
- **[AC_PosControl](AC_PosControl.md)** - 3D position control API reference
- **[AC_CommandModel](AC_CommandModel.md)** - Command shaping API reference

### Vehicle-Specific APIs
- **[AC_AttitudeControl_Multi](AC_AttitudeControl_Multi.md)** - Multirotor attitude control API
- **[AC_AttitudeControl_Heli](AC_AttitudeControl_Heli.md)** - Helicopter attitude control API
- **[AC_AttitudeControl_Sub](AC_AttitudeControl_Sub.md)** - Submarine attitude control API
- **[AC_AttitudeControl_TS](AC_AttitudeControl_TS.md)** - Tailsitter attitude control API
- **[AC_AttitudeControl_Multi_6DoF](AC_AttitudeControl_Multi_6DoF.md)** - 6DoF attitude control API

### Utility Components
- **[AC_WeatherVane](AC_WeatherVane.md)** - Automatic weathervane API reference

## Quick Reference

### Most Common APIs

#### Basic Attitude Control
```cpp
// Set timestep for control loop
attitude_control.set_dt_s(0.0025f);  // 400Hz control loop

// Input desired roll, pitch, yaw angles (radians)
attitude_control.input_euler_angle_roll_pitch_yaw_rad(
    roll_rad, pitch_rad, yaw_rad, true);

// Run attitude controller 
attitude_control.attitude_controller_run_quat();

// Run rate controller (vehicle-specific implementation)
attitude_control.rate_controller_run();
```

#### Position Control Integration
```cpp
// Set position control timestep
pos_control.set_dt_s(0.004f);  // 250Hz position loop

// Input desired position target
Vector3p target_pos_neu_m{north_m, east_m, up_m};
pos_control.input_pos_NEU_m(target_pos_neu_m, terrain_alt_m, buffer_m);

// Update position controllers
pos_control.update_NE_controller();
pos_control.update_U_controller();
```

#### Common Getters
```cpp
// Get current attitude targets
Vector3f euler_targets = attitude_control.get_att_target_euler_rad();
Quaternion quat_target = attitude_control.get_attitude_target_quat();

// Get rate targets
Vector3f rate_targets_bf = attitude_control.rate_bf_targets();

// Get position targets
Vector3p pos_target = pos_control.get_pos_target_NEU_m();
Vector2f vel_target_ne = pos_control.get_vel_target_NE_ms();
```

### Parameter Access
```cpp
// Access PID controllers
AC_PID& roll_rate_pid = attitude_control.get_rate_roll_pid();
AC_P& roll_angle_p = attitude_control.get_angle_roll_p();

// Set acceleration limits
attitude_control.set_accel_roll_max_cdss(110000.0f);  // centidegrees/sec/sec
attitude_control.set_accel_pitch_max_cdss(110000.0f);
attitude_control.set_accel_yaw_max_cdss(27000.0f);
```

### Safety and Initialization
```cpp
// Reset controllers to current state
attitude_control.reset_target_and_rate(true);

// Perform pre-arm safety checks
char failure_msg[50];
bool safe = attitude_control.pre_arm_checks("ATC", failure_msg, sizeof(failure_msg));

// Relax controllers for smooth transitions
attitude_control.relax_attitude_controllers();
```

## Integration Patterns

### Vehicle Initialization Pattern
```cpp
// 1. Create attitude control instance (vehicle-specific)
AC_AttitudeControl_Multi attitude_control(ahrs_view, aparm, motors);

// 2. Create position control instance
AC_PosControl pos_control(ahrs_view, motors, attitude_control);

// 3. Set control loop rates
attitude_control.set_dt_s(AP_SCHEDULER_DT_S);
pos_control.set_dt_s(AP_SCHEDULER_DT_S);

// 4. Initialize controllers
attitude_control.reset_target_and_rate();
pos_control.init_NE_controller();
pos_control.init_U_controller();
```

### Control Loop Integration Pattern
```cpp
void vehicle_attitude_control_loop() {
    // Update timestep
    float dt = scheduler.get_loop_period_s();
    attitude_control.set_dt_s(dt);
    
    // Get pilot/autopilot commands
    process_pilot_input();
    
    // Update attitude controller
    attitude_control.attitude_controller_run_quat();
    
    // Update rate controller and send to motors
    attitude_control.rate_controller_run();
}

void vehicle_position_control_loop() {
    // Update timestep  
    float dt = scheduler.get_loop_period_s();
    pos_control.set_dt_s(dt);
    
    // Process navigation commands
    process_navigation_input();
    
    // Update position controllers
    pos_control.update_NE_controller();
    pos_control.update_U_controller();
}
```

### Failsafe Integration Pattern
```cpp
void handle_attitude_failsafe() {
    // Check for control failures
    if (attitude_control.pre_arm_checks("FAILSAFE", msg, sizeof(msg))) {
        // System healthy - continue normal operation
        return;
    }
    
    // Failsafe triggered - enter safe mode
    attitude_control.reset_target_and_rate();
    attitude_control.relax_attitude_controllers();
    
    // Switch to simplified stabilize mode
    attitude_control.input_euler_angle_roll_pitch_yaw_rad(0.0f, 0.0f, 0.0f, false);
}
```

## Performance Considerations

### Control Loop Frequencies
- **Attitude Control**: 400-8000Hz (typically 400Hz for multirotor, 500Hz for helicopter)
- **Position Control**: 50-400Hz (typically 250Hz)
- **Navigation Update**: 10-50Hz (typically 25Hz)

### Memory Management
- Static allocation - no dynamic memory allocation in control loops
- Minimal stack usage in high-frequency functions
- Efficient parameter caching to avoid repeated EEPROM access

### Real-Time Constraints
- All control loops must complete within their allocated time slice
- No blocking operations in control loops
- Interrupt-safe parameter access

## Safety Considerations

### Critical Safety Features
- **Pre-arm Checks**: Comprehensive validation before vehicle arming
- **Parameter Limits**: Automatic clamping of unsafe parameter values
- **Integral Windup Protection**: Prevents integrator saturation
- **Rate Limiting**: Prevents excessive angular accelerations
- **Attitude Limits**: Configurable maximum lean angles

### Emergency Procedures
- **Controller Reset**: `reset_target_and_rate()` for emergency stabilization
- **Integral Reset**: `reset_rate_controller_I_terms()` to clear accumulated errors
- **Relaxation**: `relax_attitude_controllers()` for smooth mode transitions

## Common Usage Examples

### Basic Stabilize Mode
```cpp
// Process pilot stick inputs (typically ±4500 centidegrees)
float pilot_roll_cd = get_pilot_roll_input();
float pilot_pitch_cd = get_pilot_pitch_input();
float pilot_yaw_rate_cds = get_pilot_yaw_rate_input();

// Convert to radians and command attitude controller
attitude_control.input_euler_angle_roll_pitch_euler_rate_yaw_rad(
    cd_to_rad(pilot_roll_cd),
    cd_to_rad(pilot_pitch_cd), 
    cd_to_rad(pilot_yaw_rate_cds));
```

### Autonomous Navigation
```cpp
// Calculate navigation targets from mission
Vector3p target_pos = calculate_next_waypoint();
float target_yaw_rad = calculate_target_heading();

// Command position controller
pos_control.input_pos_NEU_m(target_pos, terrain_alt, terrain_buffer);

// Command yaw separately
attitude_control.input_thrust_vector_heading_rad(
    pos_control.get_thrust_vector(), target_yaw_rad);
```

### Manual Rate Control (Acro Mode)
```cpp
// Direct rate control with pilot inputs
float roll_rate_rads = scale_pilot_input(pilot_roll);
float pitch_rate_rads = scale_pilot_input(pilot_pitch);
float yaw_rate_rads = scale_pilot_input(pilot_yaw);

attitude_control.input_rate_bf_roll_pitch_yaw_rads(
    roll_rate_rads, pitch_rate_rads, yaw_rate_rads);
```

## Error Handling

### Common Error Conditions
- **Invalid parameters**: Automatically clamped to safe ranges
- **Sensor failures**: Graceful degradation with backup systems
- **Timing violations**: Automatic rate reduction to maintain stability
- **Hardware limits**: Respect motor and actuator constraints

### Diagnostic Tools
- **Parameter validation**: `parameter_sanity_check()` methods
- **System health**: Pre-arm check results
- **Performance monitoring**: Loop timing statistics
- **Logging integration**: Comprehensive flight data recording

## Advanced Features

### Custom Mixing (6DoF Controller)
```cpp
// Configure 6DoF controller for custom vehicle
auto* attitude_6dof = new AC_AttitudeControl_Multi_6DoF(ahrs, aparm, motors);
attitude_6dof->set_forward_enable(true);
attitude_6dof->set_lateral_enable(true);
attitude_6dof->set_offset_roll_pitch(5.0f, -2.0f);  // degrees
```

### Weathervane Integration
```cpp
// Enable automatic weathervane
weathervane.allow_weathervaning(true);

// Get weathervane yaw correction
float yaw_output;
bool active = weathervane.get_yaw_out(yaw_output, pilot_yaw_input, 
                                     current_height, roll_angle, pitch_angle,
                                     is_takeoff, is_landing);
if (active) {
    // Apply weathervane correction to yaw control
    attitude_control.input_euler_rate_yaw_rads(yaw_output);
}
```

### Helicopter-Specific Features
```cpp
// Configure helicopter controller
AC_AttitudeControl_Heli* heli_attitude = 
    static_cast<AC_AttitudeControl_Heli*>(&attitude_control);

// Enable flybar passthrough
heli_attitude->use_flybar_passthrough(true, true);

// Set hover roll trim
float roll_trim_cd = heli_attitude->get_roll_trim_cd();

// Handle inverted flight
heli_attitude->set_inverted_flight(is_inverted);
```

## Migration Guide

### Upgrading from Legacy Controllers
When migrating from older attitude control implementations:

1. **Replace direct motor commands** with attitude controller calls
2. **Update timing loops** to use consistent timestep setting
3. **Implement pre-arm checks** for enhanced safety
4. **Add parameter validation** using provided sanity check methods
5. **Update logging calls** to use new structured logging format

### Best Practices
- Always set timestep before each control loop iteration
- Use appropriate vehicle-specific controller implementation
- Implement comprehensive pre-arm validation
- Monitor control loop timing for performance
- Validate all parameter changes before applying
- Use position control for high-level navigation commands
- Implement proper failsafe handling for safety-critical applications

---

**Note**: This API reference covers the complete AC_AttitudeControl library interface. For implementation details and advanced usage patterns, refer to the individual component documentation linked above. Always consult the latest source code and parameter documentation for the most current information.