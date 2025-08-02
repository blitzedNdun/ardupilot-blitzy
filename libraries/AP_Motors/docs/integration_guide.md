# AP_Motors Library Integration Guide

This guide provides comprehensive documentation for vehicle developers and system integrators working with the ArduPilot AP_Motors library. The AP_Motors library serves as the central motor control abstraction layer, providing unified interfaces for managing diverse motor configurations across multicopters, helicopters, fixed-wing aircraft, rovers, and hybrid vehicles.

## Table of Contents

- [Overview](#overview)
- [Architecture](#architecture)
- [Class Hierarchy](#class-hierarchy)
- [Initialization and Setup](#initialization-and-setup)
- [Subsystem Integration](#subsystem-integration)
- [Common Integration Patterns](#common-integration-patterns)
- [Code Examples](#code-examples)
- [Parameter Configuration](#parameter-configuration)
- [Safety Features](#safety-features)
- [Testing and Validation](#testing-and-validation)
- [Troubleshooting](#troubleshooting)

## Overview

### Purpose and Scope

The AP_Motors library provides a hardware-abstracted motor control interface that enables ArduPilot to operate across diverse vehicle configurations. It handles motor mixing algorithms, PWM output generation, safety interlocks, and real-time control for multiple vehicle types including:

- **Multicopters**: Quad, hex, octo, and custom matrix configurations
- **Helicopters**: Single-rotor, dual-rotor, and quad-rotor collective pitch helicopters
- **Fixed-wing VTOL**: Tailsitters, tiltrotors, and quadplanes
- **Specialized Vehicles**: Rovers, submarines, and 6-DOF thrust vectoring vehicles

### Key Features

- **Unified API**: Single interface for diverse motor configurations
- **Real-time Performance**: Control loop execution up to 8kHz
- **Safety Systems**: Comprehensive pre-arm checks and failsafe mechanisms
- **Hardware Abstraction**: Platform-independent motor control via AP_HAL
- **Dynamic Configuration**: Runtime parameter adjustment and frame switching
- **Scripting Support**: Dynamic motor configuration through Lua scripting

## Architecture

### System Integration Overview

```mermaid
graph TB
    subgraph "Vehicle Control Layer"
        AC[Attitude Controller]
        PC[Position Controller]
        MC[Mode Controller]
    end
    
    subgraph "AP_Motors Library"
        AM[AP_Motors Base Class]
        AMM[AP_MotorsMulticopter]
        AMH[AP_MotorsHeli]
        AMMx[AP_MotorsMatrix]
        AM6[AP_Motors6DOF]
    end
    
    subgraph "Hardware Abstraction"
        HAL[AP_HAL]
        SRV[SRV_Channel]
        PWM[PWM/DShot Output]
    end
    
    subgraph "Supporting Systems"
        PARAM[AP_Param]
        BATT[AP_BattMonitor]
        LOG[AP_Logger]
    end
    
    AC --> AM
    PC --> AM
    MC --> AM
    
    AM --> AMM
    AM --> AMH
    AM --> AMMx
    AM --> AM6
    
    AMM --> HAL
    AMH --> HAL
    AMMx --> HAL
    AM6 --> HAL
    
    HAL --> SRV
    SRV --> PWM
    
    AM --> PARAM
    AM --> BATT
    AM --> LOG
```

### Data Flow Architecture

```mermaid
sequenceDiagram
    participant Pilot as Pilot Input
    participant Ctrl as Control System
    participant Motors as AP_Motors
    participant Mix as Motor Mixer
    participant HAL as Hardware Layer
    participant ESC as Motors/ESCs
    
    Pilot->>Ctrl: Throttle/Attitude Commands
    Ctrl->>Motors: set_roll/pitch/yaw/throttle()
    Motors->>Mix: Control Input Processing
    Mix->>Mix: Motor Mixing Algorithm
    Mix->>Motors: Individual Motor Commands
    Motors->>HAL: PWM/DShot Output
    HAL->>ESC: Hardware Signals
    ESC->>ESC: Motor Control
```

## Class Hierarchy

### Base Classes and Inheritance

The AP_Motors library follows a hierarchical design with specialized implementations for different vehicle types:

```mermaid
classDiagram
    class AP_Motors {
        <<abstract>>
        +init(frame_class, frame_type)
        +output()
        +output_min()
        +set_throttle(float)
        +set_roll(float)
        +set_pitch(float)
        +set_yaw(float)
        +armed(bool)
        +arming_checks()
    }
    
    class AP_MotorsMulticopter {
        +update_throttle_filter()
        +output_to_motors()
        +output_armed_stabilizing()
        +get_throttle_hover()
    }
    
    class AP_MotorsMatrix {
        +add_motor_raw()
        +add_motor_azimuth()
        +setup_motors()
        +normalize()
    }
    
    class AP_MotorsHeli {
        +update_rotor_speed_target()
        +rotor_runup_complete()
        +calculate_scalars()
    }
    
    class AP_Motors6DOF {
        +add_motor_raw_6dof()
        +set_roll_pitch()
        +output_armed_stabilizing_vectored()
    }
    
    AP_Motors <|-- AP_MotorsMulticopter
    AP_Motors <|-- AP_MotorsHeli
    AP_MotorsMulticopter <|-- AP_MotorsMatrix
    AP_MotorsMatrix <|-- AP_Motors6DOF
```

### Key Class Responsibilities

| Class | Primary Responsibility | Target Vehicles |
|-------|----------------------|-----------------|
| **AP_Motors** | Base interface and common functionality | All vehicle types |
| **AP_MotorsMulticopter** | Multicopter control logic and spool management | Quad, hex, octo, custom |
| **AP_MotorsMatrix** | Matrix-based motor mixing algorithms | Standard multicopter frames |
| **AP_MotorsHeli** | Helicopter-specific control and swashplate mixing | Single/dual/quad helicopters |
| **AP_Motors6DOF** | Six-degree-of-freedom thrust vectoring | ROVs, vectored thrust vehicles |
| **AP_MotorsTri** | Tricopter with tail servo control | Tricopter configurations |

## Initialization and Setup

### Basic Initialization Sequence

The AP_Motors initialization follows a standardized sequence that must be implemented by vehicle developers:

```cpp
// 1. Factory instantiation based on frame configuration
AP_Motors* motors = AP_Motors::create_motors(frame_class, frame_type);

// 2. Initialize motor configuration
if (!motors->init(frame_class, frame_type)) {
    // Handle initialization failure
    return false;
}

// 3. Set update rate (typically 400-8000 Hz)
motors->set_update_rate(490);  // 490 Hz default

// 4. Register with scheduler for regular updates
// This is typically done in the vehicle's setup() function
```

### Frame Class and Type Configuration

The AP_Motors system supports multiple frame classes and types:

```cpp
// Frame class examples
enum motor_frame_class {
    MOTOR_FRAME_QUAD = 1,        // Quadcopter
    MOTOR_FRAME_HEXA = 2,        // Hexacopter  
    MOTOR_FRAME_OCTA = 3,        // Octocopter
    MOTOR_FRAME_HELI = 6,        // Helicopter
    MOTOR_FRAME_TRI = 7,         // Tricopter
    MOTOR_FRAME_6DOF_SCRIPTING = 16  // 6DOF scripting
};

// Frame type examples for multicopters
enum motor_frame_type {
    MOTOR_FRAME_TYPE_PLUS = 0,   // + configuration
    MOTOR_FRAME_TYPE_X = 1,      // X configuration
    MOTOR_FRAME_TYPE_V = 2,      // V configuration
    MOTOR_FRAME_TYPE_H = 3       // H configuration
};
```

### Initialization Code Example

```cpp
void Vehicle::init_motors() {
    // Get frame configuration from parameters
    AP_Int8 frame_class_param("FRAME_CLASS", MOTOR_FRAME_QUAD);
    AP_Int8 frame_type_param("FRAME_TYPE", MOTOR_FRAME_TYPE_X);
    
    // Initialize motors based on configuration
    if (!motors.init(
        (AP_Motors::motor_frame_class)frame_class_param.get(),
        (AP_Motors::motor_frame_type)frame_type_param.get())) {
        
        // Log initialization failure
        gcs().send_text(MAV_SEVERITY_ERROR, "Motor init failed");
        return;
    }
    
    // Configure update rate based on vehicle needs
    motors.set_update_rate(g.rc_speed);
    
    // Mark initialization successful
    motors.set_initialised_ok(true);
    
    gcs().send_text(MAV_SEVERITY_INFO, "Motors initialized: %s", 
                   motors.get_frame_string());
}
```

## Subsystem Integration

### AP_HAL Integration

The AP_Motors library integrates with the Hardware Abstraction Layer (AP_HAL) for platform-independent motor control:

```cpp
// Motor output through HAL
void AP_Motors::rc_write(uint8_t chan, uint16_t pwm) {
    SRV_Channel::Function function = SRV_Channels::get_motor_function(chan);
    if ((1U<<chan) & _motor_pwm_scaled.mask) {
        SRV_Channels::set_output_scaled(function, float(pwm) - _motor_pwm_scaled.offset);
    } else {
        SRV_Channels::set_output_pwm(function, pwm);
    }
}

// Frequency configuration
void AP_Motors::rc_set_freq(uint32_t motor_mask, uint16_t freq_hz) {
    const uint32_t mask = motor_mask_to_srv_channel_mask(motor_mask);
    hal.rcout->set_freq(mask, freq_hz);
    hal.rcout->set_dshot_esc_type(SRV_Channels::get_dshot_esc_type());
}
```

### SRV_Channel Integration

Motor outputs are routed through the SRV_Channel system for flexible channel assignment:

```cpp
// Configure motor channel assignments
void setup_motor_channels() {
    // Motors are typically assigned to SERVO functions
    SRV_Channels::set_aux_channel_default(SRV_Channel::k_motor1, 1);
    SRV_Channels::set_aux_channel_default(SRV_Channel::k_motor2, 2);
    SRV_Channels::set_aux_channel_default(SRV_Channel::k_motor3, 3);
    SRV_Channels::set_aux_channel_default(SRV_Channel::k_motor4, 4);
    
    // Set default ranges for motor outputs
    SRV_Channels::set_range(SRV_Channel::k_motor1, 1000);
    SRV_Channels::set_range(SRV_Channel::k_motor2, 1000);
    // ... continue for all motors
}
```

### AP_Param Integration

The motors library integrates with the parameter system for persistent configuration:

```cpp
// Parameter declaration in vehicle class
class Parameters {
public:
    // Motor frame configuration
    AP_Int8 frame_class;
    AP_Int8 frame_type;
    
    // Motor-specific parameters
    AP_Int16 rc_speed;      // PWM update rate
    AP_Float mot_spin_min;  // Minimum motor spin
    AP_Float mot_spin_max;  // Maximum motor spin
    
    // Parameter metadata
    static const struct AP_Param::GroupInfo var_info[];
};

// Parameter table entry
const AP_Param::GroupInfo Parameters::var_info[] = {
    AP_GROUPINFO("FRAME_CLASS", 1, Parameters, frame_class, MOTOR_FRAME_QUAD),
    AP_GROUPINFO("FRAME_TYPE",  2, Parameters, frame_type, MOTOR_FRAME_TYPE_X),
    AP_GROUPINFO("RC_SPEED",    3, Parameters, rc_speed, 490),
    AP_GROUPEND
};
```

### Battery Monitor Integration

Motor control integrates with battery monitoring for voltage compensation:

```cpp
void AP_MotorsMulticopter::update_lift_max_from_batt_voltage() {
    // Get battery voltage for compensation
    float batt_voltage = AP::battery().voltage();
    
    // Apply voltage-based thrust limiting
    if (batt_voltage > 0.0f) {
        float thrust_scale = constrain_float(
            batt_voltage / nominal_voltage, 0.5f, 1.2f);
        set_throttle_limit(thrust_scale);
    }
}
```

## Common Integration Patterns

### Control Loop Integration

The most common integration pattern involves regular updates from the vehicle's main control loop:

```cpp
void Vehicle::motors_output() {
    // Update motor library timing
    motors.set_dt_s(scheduler.get_loop_period_s());
    
    // Set control inputs from attitude controller
    motors.set_roll(attitude_control.get_rate_roll_pid().get_pid());
    motors.set_pitch(attitude_control.get_rate_pitch_pid().get_pid());
    motors.set_yaw(attitude_control.get_rate_yaw_pid().get_pid());
    motors.set_throttle(attitude_control.get_throttle_in());
    
    // Output to motors
    if (motors.armed()) {
        motors.output();
    } else {
        motors.output_min();
    }
}
```

### Arming Integration

Motor arming requires integration with the vehicle's arming system:

```cpp
bool Vehicle::arm_motors(bool force_arm) {
    // Run pre-arm checks
    char failure_msg[50];
    if (!motors.arming_checks(sizeof(failure_msg), failure_msg)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Arm: %s", failure_msg);
        return false;
    }
    
    // Additional vehicle-specific checks
    if (!pre_arm_checks()) {
        return false;
    }
    
    // Arm the motors
    motors.armed(true);
    motors.set_interlock(true);
    
    // Set initial spool state
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    
    return true;
}
```

### Mode-Specific Integration

Different flight modes require different motor behaviors:

```cpp
void Mode::update_motors() {
    switch (mode_number) {
        case Mode::Number::STABILIZE:
            // Direct pilot input to motors
            motors.set_throttle(channel_throttle->get_control_in() / 1000.0f);
            break;
            
        case Mode::Number::ALT_HOLD:
            // Altitude controller output
            motors.set_throttle(pos_control.get_throttle());
            break;
            
        case Mode::Number::AUTO:
            // Navigation controller output
            motors.set_throttle(pos_control.get_throttle());
            // Enable full autonomous control
            motors.set_desired_spool_state(
                AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
            break;
    }
}
```

## Code Examples

### Basic Multicopter Integration

```cpp
#include "AP_Motors/AP_Motors.h"

class Copter {
private:
    AP_MotorsMatrix motors;
    
public:
    bool init_motors();
    void motors_output();
    void update_throttle_hover();
};

bool Copter::init_motors() {
    // Initialize for X-quad configuration
    if (!motors.init(AP_Motors::MOTOR_FRAME_QUAD, 
                    AP_Motors::MOTOR_FRAME_TYPE_X)) {
        return false;
    }
    
    // Set default parameters
    motors.set_update_rate(490);
    motors.set_throttle_hover(0.5f);
    
    return true;
}

void Copter::motors_output() {
    // Update timing
    motors.set_dt_s(scheduler.get_loop_period_s());
    
    // Set control inputs
    motors.set_roll(attitude_control.get_rate_roll_pid().get_pid());
    motors.set_pitch(attitude_control.get_rate_pitch_pid().get_pid());  
    motors.set_yaw(attitude_control.get_rate_yaw_pid().get_pid());
    motors.set_throttle(attitude_control.get_throttle_in());
    
    // Apply thrust boost if motor failure detected
    if (motor_failure_detected) {
        motors.set_thrust_boost(true);
    }
    
    // Output to hardware
    if (motors.armed() && !motor_test.running()) {
        motors.output();
    } else {
        motors.output_min();
    }
}
```

### Helicopter Integration Example

```cpp
#include "AP_Motors/AP_MotorsHeli.h"

class Heli {
private:
    AP_MotorsHeli_Single motors;
    
public:
    bool init_motors();
    void motors_output();
    void update_rotor_speed();
};

bool Heli::init_motors() {
    // Initialize for single-rotor helicopter
    if (!motors.init(AP_Motors::MOTOR_FRAME_HELI, 
                    AP_Motors::MOTOR_FRAME_TYPE_PLUS)) {
        return false;
    }
    
    // Configure swashplate and tail rotor
    motors.set_update_rate(125);  // Servo rate for helicopters
    motors.set_desired_rotor_speed(1000);  // Main rotor RPM target
    
    return true;
}

void Heli::motors_output() {
    // Update rotor speed controller
    motors.set_desired_rotor_speed(rotor_speed_target);
    
    // Set swashplate controls
    motors.set_roll(attitude_control.get_rate_roll_pid().get_pid());
    motors.set_pitch(attitude_control.get_rate_pitch_pid().get_pid());
    motors.set_collective(attitude_control.get_throttle_in());
    
    // Set tail rotor (anti-torque)
    motors.set_yaw(attitude_control.get_rate_yaw_pid().get_pid());
    
    // Output to servos and ESCs
    if (motors.armed() && motors.rotor_runup_complete()) {
        motors.output();
    } else {
        motors.output_min();
    }
}
```

### Custom Motor Configuration

```cpp
// Custom motor mixer for non-standard frame
void setup_custom_frame() {
    AP_MotorsMatrix& matrix_motors = static_cast<AP_MotorsMatrix&>(motors);
    
    // Clear existing motor configuration
    matrix_motors.init(AP_Motors::MOTOR_FRAME_SCRIPTING_MATRIX, 
                      AP_Motors::MOTOR_FRAME_TYPE_X);
    
    // Add motors with custom mixing factors
    // Motor 1: Front-right (roll=+0.5, pitch=+0.5, yaw=-1.0, throttle=1.0)
    matrix_motors.add_motor_raw(AP_MOTORS_MOT_1, 0.5f, 0.5f, -1.0f, 1.0f, 1);
    
    // Motor 2: Front-left (roll=-0.5, pitch=+0.5, yaw=+1.0, throttle=1.0)  
    matrix_motors.add_motor_raw(AP_MOTORS_MOT_2, -0.5f, 0.5f, 1.0f, 1.0f, 2);
    
    // Motor 3: Rear-left (roll=-0.5, pitch=-0.5, yaw=-1.0, throttle=1.0)
    matrix_motors.add_motor_raw(AP_MOTORS_MOT_3, -0.5f, -0.5f, -1.0f, 1.0f, 3);
    
    // Motor 4: Rear-right (roll=+0.5, pitch=-0.5, yaw=+1.0, throttle=1.0)
    matrix_motors.add_motor_raw(AP_MOTORS_MOT_4, 0.5f, -0.5f, 1.0f, 1.0f, 4);
    
    // Normalize mixing factors
    matrix_motors.normalise_rpy_factors();
}
```

### 6DOF Vehicle Integration

```cpp
#include "AP_Motors/AP_Motors6DOF.h"

class Sub {
private:
    AP_Motors6DOF motors;
    
public:
    bool init_motors();
    void motors_output();
    void set_thrust_vector(Vector3f thrust);
};

bool Sub::init_motors() {
    // Initialize for 6DOF submarine configuration
    if (!motors.init(AP_Motors::MOTOR_FRAME_6DOF_SCRIPTING,
                    AP_Motors::MOTOR_FRAME_TYPE_PLUS)) {
        return false;
    }
    
    // Setup thruster configuration for BlueROV2
    motors.setup_motors(AP_Motors6DOF::SUB_FRAME_BLUEROV1, 
                       AP_Motors::MOTOR_FRAME_TYPE_PLUS);
    
    return true;
}

void Sub::motors_output() {
    // Set 6DOF control inputs
    motors.set_roll(attitude_control.get_rate_roll_pid().get_pid());
    motors.set_pitch(attitude_control.get_rate_pitch_pid().get_pid());
    motors.set_yaw(attitude_control.get_rate_yaw_pid().get_pid());
    motors.set_throttle(pos_control.get_throttle());
    motors.set_forward(pos_control.get_forward());
    motors.set_lateral(pos_control.get_lateral());
    
    // Apply thrust vector rotation for body-frame control
    Vector3f thrust_vector = attitude_control.get_thrust_vector();
    motors.set_roll_pitch(degrees(thrust_vector.x), degrees(thrust_vector.y));
    
    // Output to thrusters
    if (motors.armed()) {
        motors.output();
    } else {
        motors.output_min();
    }
}
```

## Parameter Configuration

### Core Motor Parameters

The AP_Motors library exposes numerous parameters for tuning motor behavior:

| Parameter | Description | Default | Range |
|-----------|-------------|---------|-------|
| **MOT_PWM_TYPE** | PWM output type (Normal, OneShot, DShot) | 0 (Normal) | 0-9 |
| **MOT_PWM_MIN** | Minimum PWM output when armed | 1000 | 800-2000 |
| **MOT_PWM_MAX** | Maximum PWM output | 2000 | 800-2200 |
| **MOT_SPIN_MIN** | Minimum motor spin when armed | 0.15 | 0.0-0.3 |
| **MOT_SPIN_MAX** | Maximum motor spin | 0.95 | 0.9-1.0 |
| **MOT_SPIN_ARM** | Motor spin when armed but not flying | 0.10 | 0.0-0.2 |
| **MOT_THST_EXPO** | Thrust curve expo (-0.5 to 1.0) | 0.65 | -0.5-1.0 |
| **MOT_THST_HOVER** | Estimated hover throttle | 0.35 | 0.2-0.8 |

### Frame-Specific Parameters

Different vehicle types expose specific parameter sets:

#### Multicopter Parameters
```cpp
// Yaw control parameters
MOT_YAW_HEADROOM = 200;    // Yaw headroom (0-500)

// Battery compensation
MOT_BAT_VOLT_MAX = 12.6f;  // Maximum battery voltage
MOT_BAT_VOLT_MIN = 10.5f;  // Minimum battery voltage  
MOT_BAT_CURR_MAX = 80.0f;  // Maximum current draw

// Spool parameters
MOT_SPOOL_TIME = 0.5f;     // Spool up time (seconds)
MOT_BOOST_SCALE = 0.0f;    // Motor boost scaling
```

#### Helicopter Parameters
```cpp
// Swashplate configuration
H_SW_TYPE = 0;             // Swashplate type (H3, H4, etc.)
H_SW_COL_DIR = 1;          // Collective direction
H_SW_LIN_SVO = 0;          // Linear servo response

// Rotor speed control
H_RSC_MODE = 1;            // Rotor speed control mode
H_RSC_SETPOINT = 1000;     // Target rotor speed (RPM)
H_RSC_RAMP_TIME = 5;       // Ramp up time (seconds)
```

### Parameter Configuration Example

```cpp
void configure_motor_parameters() {
    // Set PWM type to DShot600 for high-performance ESCs
    motors.set_pwm_type(AP_Motors::PWMType::DSHOT600);
    
    // Configure thrust curve for aggressive flying
    motors.set_thrust_expo(0.5f);    // Linear thrust curve
    motors.set_spin_min(0.12f);      // Slightly higher idle
    motors.set_spin_max(0.98f);      // Maximum performance
    
    // Battery voltage compensation  
    motors.set_batt_voltage_max(16.8f);  // 4S LiPo max voltage
    motors.set_batt_voltage_min(14.0f);  // 4S LiPo min voltage
    
    // Current limiting for battery protection
    motors.set_batt_current_max(120.0f); // 120A maximum current
    
    // Save parameters to EEPROM
    AP_Param::save_all();
}
```

## Safety Features

### Pre-arm Safety Checks

The motors library implements comprehensive pre-arm safety checks:

```cpp
bool motors_pre_arm_checks() {
    char failure_msg[50];
    
    // Run comprehensive arming checks
    if (!motors.arming_checks(sizeof(failure_msg), failure_msg)) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Motors: %s", failure_msg);
        return false;
    }
    
    // Additional custom checks
    if (!check_motor_channels()) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Motor channel conflict");
        return false;
    }
    
    return true;
}

bool check_motor_channels() {
    // Verify no motor channel conflicts
    uint32_t motor_mask = motors.get_motor_mask();
    uint32_t servo_mask = SRV_Channels::get_aux_channel_mask();
    
    if (motor_mask & servo_mask) {
        // Channel conflict detected
        return false;
    }
    
    return true;
}
```

### Motor Test Safety

Motor testing includes built-in safety features:

```cpp
bool motor_test_start(uint8_t motor_sequence, uint8_t throttle_type, 
                     uint16_t throttle_value, float timeout_sec) {
    // Safety checks before motor test
    char failure_msg[50];
    if (!motors.motor_test_checks(sizeof(failure_msg), failure_msg)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Motor test: %s", failure_msg);
        return false;
    }
    
    // Ensure vehicle is disarmed
    if (motors.armed()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Motor test: vehicle armed");
        return false;
    }
    
    // Start motor test with timeout
    return motors.output_test_seq(motor_sequence, throttle_value);
}
```

### Emergency Stop Implementation

```cpp
void emergency_motor_stop() {
    // Immediate motor cutoff
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);
    motors.set_interlock(false);
    motors.armed(false);
    
    // Force minimum output
    motors.output_min();
    
    // Log emergency stop event
    AP::logger().Write_Event(LogEvent::MOTORS_EMERGENCY_STOPPED);
    
    // Notify ground control
    gcs().send_text(MAV_SEVERITY_EMERGENCY, "EMERGENCY MOTOR STOP");
}
```

### Failsafe Integration

```cpp
void motor_failsafe_response() {
    switch (failsafe.state) {
        case Failsafe::STATE_RADIO_LOSS:
            // Maintain current throttle, return to launch
            motors.set_desired_spool_state(
                AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
            break;
            
        case Failsafe::STATE_BATTERY_CRITICAL:
            // Emergency landing sequence
            motors.set_desired_spool_state(
                AP_Motors::DesiredSpoolState::GROUND_IDLE);
            break;
            
        case Failsafe::STATE_GPS_LOSS:
            // Hold position mode
            motors.set_desired_spool_state(
                AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
            break;
            
        default:
            // Normal operation
            break;
    }
}
```

## Testing and Validation

### Motor Test Procedures

```cpp
class MotorTest {
private:
    uint32_t test_start_ms;
    uint8_t current_motor;
    bool test_running;
    
public:
    bool start_sequence_test();
    void update();
    bool complete();
};

bool MotorTest::start_sequence_test() {
    // Safety checks
    if (motors.armed() || !motors.initialised_ok()) {
        return false;
    }
    
    // Start test sequence
    test_start_ms = AP_HAL::millis();
    current_motor = 1;
    test_running = true;
    
    return true;
}

void MotorTest::update() {
    if (!test_running) return;
    
    uint32_t now = AP_HAL::millis();
    
    // Test each motor for 3 seconds
    if (now - test_start_ms > 3000) {
        current_motor++;
        test_start_ms = now;
        
        if (current_motor > motors.get_motor_count()) {
            test_running = false;
            return;
        }
    }
    
    // Output test throttle to current motor
    motors.output_test_seq(current_motor, 1200);  // 20% throttle
}
```

### Performance Validation

```cpp
void validate_motor_performance() {
    // Check loop timing
    uint32_t loop_time = scheduler.get_loop_time_us();
    if (loop_time > 2500) {  // 400Hz = 2500us
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Motor loop slow: %u us", loop_time);
    }
    
    // Validate motor outputs
    for (uint8_t i = 0; i < motors.get_motor_count(); i++) {
        float motor_output;
        if (motors.get_raw_motor_throttle(i, motor_output)) {
            if (motor_output < 0.0f || motor_output > 1.0f) {
                gcs().send_text(MAV_SEVERITY_ERROR,
                               "Motor %u output invalid: %.3f", i, motor_output);
            }
        }
    }
    
    // Check for motor saturation
    if (motors.limit.throttle_upper) {
        gcs().send_text(MAV_SEVERITY_INFO, "Motors at upper limit");
    }
    if (motors.limit.throttle_lower) {
        gcs().send_text(MAV_SEVERITY_INFO, "Motors at lower limit");
    }
}
```

### Integration Testing

```cpp
bool test_motor_integration() {
    bool success = true;
    
    // Test 1: Initialization
    if (!motors.initialised_ok()) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Motor init test failed");
        success = false;
    }
    
    // Test 2: Parameter access
    float hover_throttle = motors.get_throttle_hover();
    if (hover_throttle < 0.2f || hover_throttle > 0.8f) {
        gcs().send_text(MAV_SEVERITY_WARNING, 
                       "Hover throttle unusual: %.3f", hover_throttle);
    }
    
    // Test 3: Control authority
    motors.set_roll(0.5f);
    motors.set_pitch(0.5f);
    motors.set_yaw(0.5f);
    motors.set_throttle(0.5f);
    
    // Check if mixer responds appropriately
    // (This would require motor-specific validation)
    
    // Test 4: Safety systems
    char failure_msg[50];
    if (!motors.arming_checks(sizeof(failure_msg), failure_msg)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Safety check: %s", failure_msg);
    }
    
    return success;
}
```

## Troubleshooting

### Common Integration Issues

#### Issue: Motors Not Spinning
```cpp
void debug_motors_not_spinning() {
    // Check arming state
    if (!motors.armed()) {
        gcs().send_text(MAV_SEVERITY_INFO, "Motors not armed");
        return;
    }
    
    // Check interlock
    if (!motors.get_interlock()) {
        gcs().send_text(MAV_SEVERITY_INFO, "Motor interlock disabled");
        return;
    }
    
    // Check spool state
    AP_Motors::SpoolState spool = motors.get_spool_state();
    gcs().send_text(MAV_SEVERITY_INFO, "Spool state: %d", (int)spool);
    
    // Check throttle input
    float throttle = motors.get_throttle();
    gcs().send_text(MAV_SEVERITY_INFO, "Throttle: %.3f", throttle);
    
    // Check individual motor outputs
    for (uint8_t i = 0; i < 4; i++) {
        float motor_out;
        if (motors.get_raw_motor_throttle(i, motor_out)) {
            gcs().send_text(MAV_SEVERITY_INFO, "Motor %u: %.3f", i, motor_out);
        }
    }
}
```

#### Issue: Incorrect Motor Mixing
```cpp
void debug_motor_mixing() {
    // Check frame configuration
    gcs().send_text(MAV_SEVERITY_INFO, "Frame: %s", motors.get_frame_string());
    
    // Verify motor order and mixing factors
    if (motors.get_frame_class() == AP_Motors::MOTOR_FRAME_QUAD) {
        // Check motor rotation directions
        for (uint8_t i = 0; i < 4; i++) {
            float roll_factor = motors.get_roll_factor(i);
            float pitch_factor = motors.get_pitch_factor(i);
            gcs().send_text(MAV_SEVERITY_INFO, 
                           "Motor %u: R=%.2f P=%.2f", i, roll_factor, pitch_factor);
        }
    }
}
```

#### Issue: Performance Problems
```cpp
void debug_motor_performance() {
    // Check timing
    float dt = motors.get_dt_s();
    if (dt > 0.004f) {  // >4ms indicates <250Hz
        gcs().send_text(MAV_SEVERITY_WARNING, "Motor update slow: %.1f Hz", 1.0f/dt);
    }
    
    // Check limits
    if (motors.limit.roll || motors.limit.pitch) {
        gcs().send_text(MAV_SEVERITY_INFO, "Attitude limits active");
    }
    if (motors.limit.yaw) {
        gcs().send_text(MAV_SEVERITY_INFO, "Yaw limit active");
    }
    
    // Check battery compensation
    float batt_voltage = AP::battery().voltage();
    float compensation = motors.get_throttle_limit();
    gcs().send_text(MAV_SEVERITY_INFO, 
                   "Battery: %.1fV, Limit: %.3f", batt_voltage, compensation);
}
```

### Diagnostic Commands

```cpp
void motor_diagnostic_commands() {
    // Command: Test all motors individually  
    void test_all_motors() {
        for (uint8_t i = 1; i <= motors.get_motor_count(); i++) {
            gcs().send_text(MAV_SEVERITY_INFO, "Testing motor %u", i);
            motors.output_test_seq(i, 1200);  // 20% throttle
            hal.scheduler->delay(2000);       // 2 second test
            motors.output_test_seq(i, 1000);  // Stop
            hal.scheduler->delay(500);        // 0.5 second pause
        }
    }
    
    // Command: Display motor configuration
    void show_motor_config() {
        gcs().send_text(MAV_SEVERITY_INFO, "Frame: %s", motors.get_frame_string());
        gcs().send_text(MAV_SEVERITY_INFO, "Motor count: %u", motors.get_motor_count());
        gcs().send_text(MAV_SEVERITY_INFO, "Update rate: %u Hz", motors.get_update_rate());
        gcs().send_text(MAV_SEVERITY_INFO, "PWM type: %u", (uint8_t)motors.get_pwm_type());
    }
    
    // Command: Reset motor parameters to defaults
    void reset_motor_params() {
        // Reset to safe defaults
        motors.set_spin_min(0.15f);
        motors.set_spin_max(0.95f);
        motors.set_thrust_expo(0.65f);
        motors.set_throttle_hover(0.35f);
        
        // Save to EEPROM
        AP_Param::save_all();
        gcs().send_text(MAV_SEVERITY_INFO, "Motor parameters reset");
    }
}
```

### Performance Optimization Tips

1. **Update Rate Tuning**: Set motor update rate to match ESC capabilities
   ```cpp
   // High-performance ESCs (DShot)
   motors.set_update_rate(400);  // 400Hz for DShot
   
   // Standard ESCs  
   motors.set_update_rate(490);  // 490Hz for PWM
   
   // Helicopter servos
   motors.set_update_rate(160);  // 160Hz for servos
   ```

2. **PWM Type Selection**: Choose appropriate PWM protocol
   ```cpp
   // For high-performance applications
   motors.set_pwm_type(AP_Motors::PWMType::DSHOT600);
   
   // For compatibility
   motors.set_pwm_type(AP_Motors::PWMType::NORMAL);
   
   // For analog servos
   motors.set_pwm_type(AP_Motors::PWMType::PWM_ANGLE);
   ```

3. **Loop Time Optimization**: Minimize processing in motor output path
   ```cpp
   void fast_motor_output() {
       // Keep motor output path as simple as possible
       motors.set_dt_s(dt);                    // Single call
       motors.set_throttle(throttle_output);   // Direct assignment
       motors.output();                        // Fast path to hardware
   }
   ```

This integration guide provides a comprehensive foundation for implementing AP_Motors in vehicle control systems. For additional details, refer to the individual class documentation and the ArduPilot development wiki.