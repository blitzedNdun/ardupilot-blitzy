# AP_Motors Library API Reference

The AP_Motors library provides a unified motor control interface for all ArduPilot vehicle types, implementing sophisticated motor mixing algorithms, thrust vectoring, and safety systems for autonomous vehicle control.

## Overview

AP_Motors is ArduPilot's comprehensive motor control abstraction layer, supporting diverse vehicle configurations from traditional multicopters to complex tiltrotor aircraft. The library implements real-time motor mixing at rates up to 8kHz, providing precise thrust control for stable autonomous flight.

### Key Features

- **Universal Vehicle Support**: Single API supporting planes, multirotors, helicopters, rovers, boats, and hybrid configurations
- **Advanced Motor Mixing**: Sophisticated algorithms for thrust vectoring, differential thrust, and motor failure compensation
- **Safety-First Design**: Comprehensive pre-arm checks, spool management, and failsafe systems
- **High-Performance Control**: Real-time motor output at configurable rates from 50Hz to 8kHz
- **Hardware Abstraction**: Platform-independent motor control across diverse ESC and servo protocols

### Architecture Overview

```mermaid
classDiagram
    AP_Motors <|-- AP_MotorsMulticopter
    AP_Motors <|-- AP_MotorsHeli_Single
    AP_Motors <|-- AP_MotorsHeli_Dual
    AP_Motors <|-- AP_MotorsHeli_Quad
    AP_Motors <|-- AP_MotorsSingle
    AP_Motors <|-- AP_MotorsCoax
    AP_Motors <|-- AP_MotorsTailsitter
    AP_Motors <|-- AP_Motors6DOF
    
    AP_MotorsMulticopter <|-- AP_MotorsMatrix
    AP_MotorsMulticopter <|-- AP_MotorsTri
    AP_MotorsMatrix <|-- AP_MotorsMatrix_6DoF_Scripting
    AP_MotorsMatrix <|-- AP_MotorsMatrix_Scripting_Dynamic
    
    class AP_Motors {
        +enum motor_frame_class
        +enum motor_frame_type
        +enum DesiredSpoolState
        +enum SpoolState
        +armed() bool
        +set_roll(float)
        +set_pitch(float)
        +set_yaw(float)
        +set_throttle(float)
        +output()
        +get_motor_mask() uint32_t
    }
    
    class AP_MotorsMulticopter {
        +update_throttle_hover(float)
        +get_throttle_hover() float
        +spool_up_complete() bool
        +output_motor_mask(float, uint32_t, float)
        +thrust_compensation()
    }
    
    class AP_MotorsMatrix {
        +add_motor_raw(uint8_t, float, float, float, float)
        +setup_motors()
        +calculate_motor_outputs()
    }

    style AP_Motors fill:#e1f5fe
    style AP_MotorsMulticopter fill:#f3e5f5
    style AP_MotorsMatrix fill:#e8f5e8
```

### Motor Control Data Flow

```mermaid
flowchart TD
    A[Flight Controller Input<br/>Roll, Pitch, Yaw, Throttle] --> B[AP_Motors Base Class<br/>Input Processing]
    B --> C[Vehicle-Specific Implementation<br/>Motor Mixing Algorithm]
    
    subgraph "Motor Mixing Engine"
        C --> D[Thrust Distribution<br/>Calculate Individual Motors]
        D --> E[Limit Checking<br/>Saturation & Safety]
        E --> F[Spool State Management<br/>Startup/Shutdown Logic]
    end
    
    F --> G[PWM/DShot Output<br/>Hardware Interface]
    G --> H[ESCs/Servos<br/>Physical Actuators]
    
    subgraph "Safety Systems"
        I[Pre-arm Checks<br/>Hardware Validation]
        J[Motor Interlock<br/>Emergency Stop]
        K[Thrust Boost<br/>Motor Failure Compensation]
    end
    
    I --> B
    J --> F
    K --> D
    
    subgraph "Monitoring & Logging"
        L[Motor Mask<br/>Output Mapping]
        M[Thrust Telemetry<br/>Performance Data]
        N[Limit Flags<br/>Saturation Status]
    end
    
    C --> L
    E --> M
    E --> N
    
    style A fill:#e1f5fe
    style B fill:#f3e5f5
    style G fill:#e8f5e8
    style H fill:#fff3e0
```

## Supported Vehicle Configurations

### Frame Classes

| Frame Class | Description | Typical Use Cases |
|-------------|-------------|-------------------|
| **MOTOR_FRAME_QUAD** | 4-motor quadcopter | General purpose, aerial photography, racing |
| **MOTOR_FRAME_HEXA** | 6-motor hexacopter | Heavy lift, redundancy, commercial applications |
| **MOTOR_FRAME_OCTA** | 8-motor octacopter | Maximum redundancy, heavy payload missions |
| **MOTOR_FRAME_Y6** | 6-motor Y configuration | Compact design, efficient power distribution |
| **MOTOR_FRAME_HELI** | Traditional helicopter | Single main rotor with tail rotor control |
| **MOTOR_FRAME_TRI** | 3-motor tricopter | Agile flight, servo-controlled yaw |
| **MOTOR_FRAME_SINGLE** | Single motor + control surfaces | Coaxial helicopters, hybrid VTOL |
| **MOTOR_FRAME_COAX** | Coaxial counter-rotating | Compact design, reduced torque |
| **MOTOR_FRAME_TAILSITTER** | VTOL transition aircraft | Vertical takeoff, horizontal forward flight |
| **MOTOR_FRAME_6DOF_SCRIPTING** | 6 degree-of-freedom control | Advanced research, underwater vehicles |

### Frame Types

| Frame Type | Motor Layout | Vehicle Examples |
|------------|--------------|------------------|
| **MOTOR_FRAME_TYPE_PLUS** | + configuration | Traditional quadcopter layout |
| **MOTOR_FRAME_TYPE_X** | X configuration | Most common multicopter setup |
| **MOTOR_FRAME_TYPE_V** | V-tail configuration | Forward-swept motor arrangement |
| **MOTOR_FRAME_TYPE_H** | H configuration | Side-by-side motor pairs |
| **MOTOR_FRAME_TYPE_BF_X** | Betaflight X ordering | Racing drone compatibility |
| **MOTOR_FRAME_TYPE_DJI_X** | DJI motor ordering | Commercial drone compatibility |
| **MOTOR_FRAME_TYPE_Y4** | Y4 quadrotor | Forward motor, rear motor pair |

## Quick Start Guide

### Basic Motor Control Setup

```cpp
#include <AP_Motors/AP_Motors.h>

// Create motor controller instance
AP_MotorsMatrix motors(400); // 400Hz update rate

// Initialize for quadcopter X frame
motors.init(AP_Motors::MOTOR_FRAME_QUAD, AP_Motors::MOTOR_FRAME_TYPE_X);

// Set control inputs (range -1.0 to +1.0 for attitude, 0.0 to 1.0 for throttle)
motors.set_roll(0.1f);    // 10% right roll
motors.set_pitch(-0.05f); // 5% forward pitch
motors.set_yaw(0.02f);    // 2% right yaw
motors.set_throttle(0.5f); // 50% throttle

// Arm motors and output commands
motors.armed(true);
motors.output();
```

### Pre-arm Validation

```cpp
// Check if motors pass pre-arm checks
char failure_msg[255];
if (motors.arming_checks(sizeof(failure_msg), failure_msg)) {
    // Motors ready for arming
    motors.armed(true);
} else {
    // Display failure message to pilot
    printf("Arming failed: %s\n", failure_msg);
}
```

### Spool State Management

```cpp
// Set desired spool state based on flight mode
if (landing_mode) {
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
} else {
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
}

// Check current spool state
if (motors.get_spool_state() == AP_Motors::SpoolState::THROTTLE_UNLIMITED) {
    // Motors fully spooled up, ready for flight
}
```

## API Navigation

### Core Classes Documentation

#### Base Motor Classes
- **[AP_Motors](ap_motors_class.md)** - Base motor controller interface and common functionality
- **[AP_MotorsMulticopter](ap_motors_multicopter.md)** - Multicopter motor control with thrust management

#### Multicopter Implementations
- **[AP_MotorsMatrix](ap_motors_matrix.md)** - Generic motor matrix for flexible configurations
- **[AP_MotorsTri](ap_motors_tri.md)** - Tricopter with servo-controlled yaw
- **[AP_MotorsMatrix_6DoF_Scripting](ap_motors_6dof.md)** - 6 degree-of-freedom scripting interface
- **[AP_MotorsMatrix_Scripting_Dynamic](ap_motors_dynamic.md)** - Dynamic motor configuration via scripting

#### Helicopter Implementations
- **[AP_MotorsHeli_Single](ap_motors_heli_single.md)** - Traditional single-rotor helicopter
- **[AP_MotorsHeli_Dual](ap_motors_heli_dual.md)** - Dual-rotor helicopter (tandem, coaxial)
- **[AP_MotorsHeli_Quad](ap_motors_heli_quad.md)** - Quadcopter helicopter (collective pitch)

#### Specialized Configurations
- **[AP_MotorsSingle](ap_motors_single.md)** - Single motor with control surfaces
- **[AP_MotorsCoax](ap_motors_coax.md)** - Coaxial counter-rotating motors
- **[AP_MotorsTailsitter](ap_motors_tailsitter.md)** - VTOL tailsitter aircraft
- **[AP_Motors6DOF](ap_motors_6dof.md)** - Full 6 degree-of-freedom control

### Feature Documentation

#### Motor Control Features
- **[Thrust Linearization](thrust_linearization.md)** - ESC thrust curve compensation
- **[Motor Mixing Algorithms](motor_mixing.md)** - Mathematical foundation of motor control
- **[Failsafe Systems](motor_failsafe.md)** - Motor failure detection and compensation
- **[Spool Management](spool_management.md)** - Motor startup and shutdown sequences

#### Integration Guides
- **[ESC Protocol Support](esc_protocols.md)** - PWM, DShot, and CAN ESC integration
- **[Parameter Configuration](parameter_guide.md)** - Complete parameter reference
- **[Performance Tuning](performance_tuning.md)** - Optimization for different applications
- **[Scripting Integration](scripting_guide.md)** - Custom motor control via Lua scripting

## Common Motor Control Operations

### Essential Control Functions

| Function | Purpose | Range | Units |
|----------|---------|-------|-------|
| `set_roll(float)` | Bank vehicle left/right | -1.0 to +1.0 | Normalized |
| `set_pitch(float)` | Tilt vehicle forward/back | -1.0 to +1.0 | Normalized |
| `set_yaw(float)` | Rotate vehicle left/right | -1.0 to +1.0 | Normalized |
| `set_throttle(float)` | Vertical thrust control | 0.0 to 1.0 | Normalized |
| `set_forward(float)` | Forward/backward translation | -1.0 to +1.0 | Normalized |
| `set_lateral(float)` | Left/right translation | -1.0 to +1.0 | Normalized |

### Safety and Status Functions

| Function | Return Type | Purpose |
|----------|-------------|---------|
| `armed()` | `bool` | Check if motors are armed |
| `get_spool_state()` | `SpoolState` | Current motor spool state |
| `spool_up_complete()` | `bool` | Check if fully spooled up |
| `get_motor_mask()` | `uint32_t` | Active motor output bitmask |
| `is_motor_enabled(uint8_t)` | `bool` | Check individual motor status |
| `arming_checks(char*)` | `bool` | Validate pre-arm conditions |

### Advanced Control Features

| Function | Purpose | Use Cases |
|----------|---------|-----------|
| `output_motor_mask()` | Control subset of motors | Tiltrotor transition, vectored thrust |
| `set_thrust_boost()` | Enable motor failure compensation | Redundancy, emergency flight |
| `set_throttle_hover()` | Configure hover throttle estimate | Auto-tuning, efficiency optimization |
| `update_throttle_range()` | Recalibrate throttle endpoints | ESC setup, performance optimization |

## Integration Patterns

### Vehicle Integration Example

```cpp
class Copter {
private:
    AP_MotorsMatrix motors;
    
public:
    void init() {
        // Initialize motors for quadcopter X configuration
        motors.init(AP_Motors::MOTOR_FRAME_QUAD, 
                   AP_Motors::MOTOR_FRAME_TYPE_X);
        
        // Set update rate based on main loop frequency
        motors.set_update_rate(400); // 400Hz for precise control
    }
    
    void fast_loop() {
        // Called at main loop rate (typically 400Hz)
        
        // Set control outputs from attitude controller
        motors.set_roll(attitude_control.get_roll_output());
        motors.set_pitch(attitude_control.get_pitch_output());
        motors.set_yaw(attitude_control.get_yaw_output());
        motors.set_throttle(position_control.get_throttle_output());
        
        // Update motors
        motors.output();
    }
    
    void medium_loop() {
        // Called at 50Hz
        
        // Update hover throttle learning
        motors.update_throttle_hover(0.02f); // 50Hz = 0.02s period
    }
};
```

### Custom Frame Configuration

```cpp
// Example: Custom hexacopter motor layout
void setup_custom_hexa() {
    AP_MotorsMatrix motors;
    
    // Initialize as custom matrix
    motors.init(AP_Motors::MOTOR_FRAME_SCRIPTING_MATRIX, 
               AP_Motors::MOTOR_FRAME_TYPE_X);
    
    // Define motor positions (motor_num, angle_deg, x_factor, y_factor, testing_order)
    motors.add_motor_raw(0, 0.0f,   0.0f,  1.0f, 1); // Front
    motors.add_motor_raw(1, 60.0f,  0.866f, 0.5f, 2); // Front right
    motors.add_motor_raw(2, 120.0f, 0.866f, -0.5f, 3); // Back right
    motors.add_motor_raw(3, 180.0f, 0.0f,  -1.0f, 4); // Back
    motors.add_motor_raw(4, 240.0f, -0.866f, -0.5f, 5); // Back left
    motors.add_motor_raw(5, 300.0f, -0.866f, 0.5f, 6); // Front left
    
    // Complete motor setup
    motors.setup_motors();
}
```

## Performance Considerations

### Real-Time Requirements

The AP_Motors library is designed for hard real-time operation with the following performance characteristics:

- **Deterministic Execution**: All motor mixing calculations complete within predictable time bounds
- **High-Frequency Operation**: Supports update rates from 50Hz to 8kHz depending on hardware capabilities  
- **Memory Efficiency**: Static allocation with minimal RAM usage for embedded systems
- **CPU Optimization**: Efficient algorithms optimized for ARM Cortex processors

### Optimization Guidelines

1. **Update Rate Selection**: Choose appropriate update rates based on vehicle dynamics and hardware capabilities
2. **Frame Type Efficiency**: Simpler frame types (QUAD, HEXA) have lower computational overhead than complex matrices
3. **Feature Configuration**: Disable unused features to reduce memory footprint and CPU usage
4. **Parameter Tuning**: Properly configured parameters reduce unnecessary safety checks and limit conditions

## Safety and Compliance

The AP_Motors library implements comprehensive safety systems designed for commercial autonomous vehicle operations:

- **Pre-arm Validation**: Extensive hardware and configuration checks before motor arming
- **Spool Management**: Controlled motor startup and shutdown sequences preventing damage
- **Limit Detection**: Real-time monitoring of thrust saturation and motor output limits
- **Failsafe Integration**: Automatic response to motor failures and emergency conditions
- **Parameter Protection**: Validated parameter ranges preventing unsafe configurations

### Regulatory Compliance

The motor control system supports compliance with aviation regulations through:

- **Deterministic Behavior**: Predictable responses essential for certification processes
- **Comprehensive Logging**: Detailed motor performance data for incident analysis
- **Safety Margins**: Built-in protection against hardware failures and edge cases
- **Testing Framework**: Extensive test coverage enabling validation and verification

## Next Steps

- **[Getting Started Tutorial](../tutorials/getting_started.md)** - Step-by-step motor setup guide
- **[Advanced Configuration](../tutorials/advanced_config.md)** - Custom frame and parameter tuning
- **[Troubleshooting Guide](../troubleshooting/common_issues.md)** - Solutions to common motor problems
- **[Development Guide](../development/contributing.md)** - Contributing to AP_Motors development

---

*This documentation is generated for ArduPilot's AP_Motors library. For the latest updates and comprehensive information, visit the [ArduPilot documentation website](https://ardupilot.org).*