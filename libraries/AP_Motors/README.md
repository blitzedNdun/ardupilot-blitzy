# AP_Motors Library

## Overview

The AP_Motors library provides a unified interface for motor control across different vehicle types in ArduPilot, handling motor mixing, throttle curves, output limiting, and safety systems. This comprehensive library supports multicopters, helicopters, rovers, submarines, and hybrid configurations through a modular architecture that abstracts motor control while preserving vehicle-specific optimizations.

The library implements sophisticated motor mixing algorithms that convert pilot inputs and autonomous control demands into individual motor outputs, managing complex tasks such as thrust vectoring, differential torque control, battery compensation, and failsafe responses. With support for over 30 different frame configurations and multiple ESC protocols (PWM, OneShot, DShot, UART), AP_Motors serves as the critical interface between ArduPilot's control algorithms and the physical actuators that control vehicle movement.

## Architecture

### Class Hierarchy

The AP_Motors library follows a polymorphic design with a common base class and specialized implementations for different vehicle types:

```mermaid
classDiagram
    AP_Motors <|-- AP_MotorsMulticopter
    AP_Motors <|-- AP_MotorsHeli
    AP_MotorsMulticopter <|-- AP_MotorsMatrix
    AP_MotorsMulticopter <|-- AP_MotorsTri
    AP_MotorsMulticopter <|-- AP_MotorsSingle
    AP_MotorsMatrix <|-- AP_Motors6DOF
    AP_MotorsHeli <|-- AP_MotorsHeli_Single
    AP_MotorsHeli <|-- AP_MotorsHeli_Dual
    AP_MotorsHeli <|-- AP_MotorsHeli_Quad
    
    class AP_Motors {
        +output()
        +output_min()
        +armed(bool)
        +set_desired_spool_state()
        +get_motor_mask()
        +arming_checks()
        +motor_test_checks()
        -_spool_state
        -_spool_desired
        -_throttle_filter
    }
    
    class AP_MotorsMulticopter {
        +update_throttle_range()
        +update_throttle_hover()
        +get_throttle_hover()
        +output_motor_mask()
        +check_mot_pwm_params()
        -_yaw_headroom
        -_throttle_hover
        -thr_lin
    }
    
    class AP_MotorsMatrix {
        +add_motor_raw()
        +setup_motors()
        +output_to_motors()
        +get_roll_factor()
        +get_pitch_factor()
        -_roll_factor[]
        -_pitch_factor[]
        -_yaw_factor[]
    }
    
    class AP_Motors6DOF {
        +calc_thrust_to_pwm()
        +get_motor_angular_factors()
        +set_reversed()
        +output_armed_stabilizing_vectored_6dof()
        -_forward_factor[]
        -_lateral_factor[]
    }
```

### Core Components

| Component | Purpose | Key Features |
|-----------|---------|--------------|
| **AP_Motors_Class** | Base class providing common interface | Spool state management, PWM output, safety checks |
| **AP_MotorsMulticopter** | Multirotor-specific functionality | Throttle linearization, battery compensation, yaw headroom |
| **AP_MotorsMatrix** | Matrix-based motor mixing | Support for 3-32 motors, configurable mixing factors |
| **AP_MotorsHeli** | Helicopter swashplate control | Collective/cyclic mixing, rotor speed control, autorotation |
| **AP_Motors6DOF** | Six degree-of-freedom control | Submarine/ROV support, vectored thrust, omnidirectional movement |

### System Integration

```mermaid
graph TB
    subgraph "Control Layer"
        AC[AttitudeControl] --> MC[MotorControl]
        PC[PositionControl] --> MC
        MC --> Motors[AP_Motors]
    end
    
    subgraph "AP_Motors Library"
        Motors --> MM[Motor Mixing]
        Motors --> TL[Throttle Linearization]
        Motors --> BC[Battery Compensation]
        Motors --> SF[Safety & Failsafes]
    end
    
    subgraph "Hardware Abstraction"
        MM --> SRV[SRV_Channel]
        TL --> SRV
        BC --> SRV
        SF --> SRV
        SRV --> HAL[AP_HAL]
    end
    
    subgraph "Physical Hardware"
        HAL --> ESC[Electronic Speed Controllers]
        HAL --> Servo[Servo Actuators]
        ESC --> Prop[Propellers/Rotors]
        Servo --> Swash[Swashplate/Control Surfaces]
    end
    
    subgraph "External Systems"
        BM[Battery Monitor] --> BC
        Tel[Telemetry] --> Motors
        Param[Parameters] --> Motors
    end
```

## Supported Vehicle Types

### Multicopters (AP_MotorsMatrix)

The matrix implementation supports a wide variety of multirotor configurations through mathematical motor mixing:

#### Standard Configurations

| Frame Type | Motor Count | Characteristics |
|------------|-------------|----------------|
| **Quadcopter (+)** | 4 | Simple, efficient, most common configuration |
| **Quadcopter (X)** | 4 | Better yaw authority, diagonal motor layout |
| **Hexacopter** | 6 | Redundancy for motor failure, higher payload |
| **Octacopter** | 8 | Maximum redundancy and payload capacity |
| **Y6** | 6 | Coaxial design, compact footprint |
| **Tricopter** | 3 | Yaw servo, unique flight characteristics |

#### Specialized Configurations

```mermaid
graph LR
    subgraph "Multirotor Variants"
        Q[Quadcopter] --> QX[X Configuration]
        Q --> QP[Plus Configuration]
        H[Hexacopter] --> HX[X Configuration]
        H --> HP[Plus Configuration]
        O[Octacopter] --> OX[X Configuration]
        O --> OQ[Quad Configuration]
        Y[Y6] --> YB[Bottom Motors CW]
        Y --> YF[Front Motors CCW]
    end
```

#### Motor Mixing Mathematics

For multicopters, motor outputs are calculated using the mixing matrix:

```
Motor_Output[i] = Throttle + (Roll_Factor[i] * Roll_Input) + 
                           (Pitch_Factor[i] * Pitch_Input) + 
                           (Yaw_Factor[i] * Yaw_Input)
```

Where factors are normalized values typically ranging from -1.0 to +1.0.

**Example Quadcopter X Configuration:**
```cpp
// Motor layout for X-frame quadcopter
//     1   2
//      \ /
//       X
//      / \
//     4   3

Motor 1: Roll= -0.5, Pitch=+0.5, Yaw=+1.0  // Front-left, CCW
Motor 2: Roll=+0.5, Pitch=+0.5, Yaw=-1.0   // Front-right, CW  
Motor 3: Roll=+0.5, Pitch=-0.5, Yaw=+1.0   // Back-right, CCW
Motor 4: Roll=-0.5, Pitch=-0.5, Yaw=-1.0   // Back-left, CW
```

### Helicopters (AP_MotorsHeli)

Traditional helicopters use cyclic and collective pitch control with tail rotor anti-torque:

#### Swashplate Mixing

```mermaid
graph TB
    subgraph "Helicopter Control"
        CI[Collective Input] --> CP[Collective Pitch]
        RI[Roll Input] --> LA[Lateral Cyclic]
        PI[Pitch Input] --> LC[Longitudinal Cyclic]
        YI[Yaw Input] --> TR[Tail Rotor]
        
        CP --> S1[Servo 1]
        LA --> S1
        LC --> S1
        
        CP --> S2[Servo 2]
        LA --> S2
        LC --> S2
        
        CP --> S3[Servo 3]
        LA --> S3
        LC --> S3
        
        TR --> S4[Servo 4 - Tail]
    end
```

#### Configuration Types

| Type | Description | Servos | Features |
|------|-------------|--------|----------|
| **Single Heli** | Traditional single main rotor | 4 | Swashplate + tail rotor |
| **Dual Heli** | Tandem rotor configuration | 6 | Two main rotors, no tail rotor |
| **Heli Quad** | Quadrotor with collective pitch | 8+ | Variable pitch quadrotor |

### Submarines/ROVs (AP_Motors6DOF)

Six degree-of-freedom control enables omnidirectional movement in 3D space:

#### 6DOF Control Axes

```mermaid
graph TB
    subgraph "6DOF Movement"
        X[Surge - Forward/Backward]
        Y[Sway - Left/Right]  
        Z[Heave - Up/Down]
        RX[Roll - Bank]
        RY[Pitch - Tilt]
        RZ[Yaw - Turn]
    end
    
    subgraph "Thruster Allocation"
        X --> T1[Horizontal Thrusters]
        Y --> T1
        RZ --> T1
        Z --> T2[Vertical Thrusters]
        RX --> T2
        RY --> T2
    end
```

#### Supported ROV Configurations

| Frame Type | Thrusters | Capabilities | Use Case |
|------------|-----------|--------------|----------|
| **BlueROV1** | 6 | 5DOF (no lateral) | Simple inspection |
| **Vectored** | 6 | Full 6DOF | Advanced maneuvering |
| **Vectored 6DOF** | 8 | Full 6DOF with redundancy | Professional operations |
| **SimpleROV** | 3-5 | Basic movement | Entry-level systems |

## Motor Configuration Examples

### Quadcopter X Frame Setup

```cpp
// Parameter configuration for standard X-frame quadcopter
MOT_PWM_TYPE = 0        // Normal PWM (can use DShot for better performance)
MOT_PWM_MIN = 1000      // Minimum PWM value
MOT_PWM_MAX = 2000      // Maximum PWM value
MOT_SPIN_MIN = 0.15     // Motors start spinning at 15% throttle
MOT_SPIN_MAX = 0.95     // Motors saturate at 95% throttle
MOT_SPIN_ARM = 0.10     // Armed idle speed at 10%
MOT_BAT_VOLT_MAX = 16.8 // 4S battery maximum voltage (4.2V * 4)
MOT_BAT_VOLT_MIN = 14.0 // 4S battery minimum voltage (3.5V * 4)
MOT_THST_HOVER = 0.35   // Estimated hover throttle
MOT_THST_EXPO = 0.65    // Thrust curve exponential factor
```

### Helicopter Setup

```cpp
// Traditional helicopter with 120° swashplate
H_SW_TYPE = 0           // Standard swashplate
H_SW_COL_DIR = 1        // Collective direction (1=normal, -1=reversed)
H_SW_COL_MAX = 1750     // Maximum collective pitch PWM
H_SW_COL_MIN = 1250     // Minimum collective pitch PWM
H_SW_CYC_MAX = 2500     // Maximum cyclic travel
H_RSC_MODE = 3          // Governor mode for rotor speed control
H_RSC_SETPOINT = 750    // Target rotor speed (750 RPM)
```

### ROV 6DOF Configuration

```cpp
// Vectored 6DOF submarine configuration
MOT_PWM_TYPE = 8        // PWM Range mode for bidirectional thrusters
FRAME_CONFIG = 1        // SUB_FRAME_VECTORED_6DOF
MOT1_DIRECTION = 1      // Thruster 1 normal direction
MOT2_DIRECTION = -1     // Thruster 2 reversed
// Configure all 8 thrusters for omnidirectional movement
```

## Safety Features

### Pre-arm Safety Checks

The motor library implements comprehensive safety validation before allowing motor arming:

```mermaid
flowchart TD
    A[Arming Request] --> B[Frame Configuration Check]
    B --> C{Valid Frame Type?}
    C -->|No| D[Reject: Check frame class and type]
    C -->|Yes| E[Motor Output Check]
    E --> F{All Motors Assigned?}
    F -->|No| G[Reject: Motor assignment incomplete]
    F -->|Yes| H[PWM Range Validation]
    H --> I{PWM Min < PWM Max?}
    I -->|No| J[Reject: Invalid PWM range]
    I -->|Yes| K[ESC Calibration Check]
    K --> L{Throttle Range Valid?}
    L -->|No| M[Reject: ESC calibration required]
    L -->|Yes| N[Battery Monitoring]
    N --> O{Battery Voltage OK?}
    O -->|No| P[Reject: Battery voltage low]
    O -->|Yes| Q[Motors Armed Successfully]
```

### Motor Test Safety

```cpp
bool AP_Motors::output_test_seq(uint8_t motor_seq, int16_t pwm)
{
    // Motor test only allowed when armed and interlock enabled
    if (armed() && _interlock) {
        _output_test_seq(motor_seq, pwm);
        return true;
    }
    // Safety: output minimum if not armed
    output_min();
    return false;
}
```

### Failsafe Mechanisms

| Failsafe Type | Trigger Condition | Motor Response | Recovery Action |
|---------------|------------------|----------------|-----------------|
| **Radio Loss** | RC signal timeout | Controlled descent or RTL | Resume when signal returns |
| **Battery Critical** | Voltage < threshold | Emergency landing | Immediate action required |
| **Motor Failure** | ESC/motor malfunction | Thrust boost compensation | Continue with reduced performance |
| **Interlock** | External safety switch | Immediate motor stop | Manual reset required |

### Emergency Stop Procedures

```cpp
// Emergency motor shutdown
void AP_Motors::output_min()
{
    switch (_spool_state) {
        case SpoolState::SHUT_DOWN:
            // All motors to minimum PWM
            for (uint8_t i = 0; i < AP_MOTORS_MAX_NUM_MOTORS; i++) {
                rc_write(i, get_pwm_output_min());
            }
            break;
        // ... other states handled appropriately
    }
}
```

## Parameter Reference

### Critical Safety Parameters

| Parameter | Description | Range | Safety Impact |
|-----------|-------------|-------|---------------|
| **MOT_SPIN_ARM** | Armed idle speed | 0.0-0.2 | Too high: dangerous spinning when armed<br>Too low: motors may not start |
| **MOT_SPIN_MIN** | Minimum thrust point | 0.1-0.25 | Too low: loss of control at low throttle<br>Too high: reduced throttle range |
| **MOT_SPIN_MAX** | Maximum thrust point | 0.9-1.0 | Too low: reduced performance<br>Too high: potential ESC damage |
| **MOT_PWM_MIN** | Minimum PWM output | 900-1100 | Must match ESC calibration |
| **MOT_PWM_MAX** | Maximum PWM output | 1900-2100 | Must match ESC calibration |

### Performance Tuning Parameters

| Parameter | Description | Default | Tuning Notes |
|-----------|-------------|---------|--------------|
| **MOT_THST_EXPO** | Thrust curve exponential | 0.65 | 0=linear, 1=quadratic, adjust for ESC response |
| **MOT_THST_HOVER** | Hover throttle estimate | 0.35 | Auto-learned during flight |
| **MOT_YAW_HEADROOM** | Reserved PWM for yaw | 200 | Higher values improve yaw authority |
| **MOT_BAT_VOLT_MAX** | Battery compensation ceiling | 0 (disabled) | Set to 4.2V × cell count |
| **MOT_BAT_VOLT_MIN** | Battery compensation floor | 0 (disabled) | Set to 3.3V × cell count |

### Battery Compensation

Battery voltage compensation maintains consistent motor performance as battery voltage drops:

```cpp
// Voltage compensation calculation
float voltage_compensation = 1.0f;
if (_batt_voltage_max > _batt_voltage_min) {
    float batt_voltage = battery.voltage();
    voltage_compensation = constrain_float(
        (_batt_voltage_max + _batt_voltage_min) / (2.0f * batt_voltage), 
        _batt_voltage_min / _batt_voltage_max, 
        _batt_voltage_max / _batt_voltage_min
    );
}
```

## Integration Guide

### Hardware Abstraction Layer Integration

AP_Motors integrates with the Hardware Abstraction Layer (HAL) through the SRV_Channel system:

```mermaid
sequenceDiagram
    participant Motors as AP_Motors
    participant SRV as SRV_Channel
    participant HAL as AP_HAL
    participant ESC as ESC Hardware
    
    Motors->>SRV: rc_write(channel, pwm)
    SRV->>SRV: Function mapping lookup
    SRV->>HAL: set_output_pwm(pin, pwm)
    HAL->>ESC: PWM signal generation
    
    Note over Motors,ESC: DShot Protocol Alternative
    Motors->>SRV: rc_write(channel, dshot_value)
    SRV->>HAL: set_output_mode(DSHOT)
    HAL->>ESC: Digital DShot packet
```

### Control System Integration

```cpp
// Typical usage in vehicle code
void Copter::motors_output()
{
    // Set motor throttle from attitude controller
    motors->set_throttle(attitude_control->get_throttle_in());
    
    // Apply control inputs
    motors->set_roll(attitude_control->get_roll_out());
    motors->set_pitch(attitude_control->get_pitch_out());
    motors->set_yaw(attitude_control->get_yaw_out());
    
    // Calculate and output motor commands
    motors->output();
}
```

### Parameter System Integration

```cpp
// Parameter table definition (excerpt)
const AP_Param::GroupInfo AP_MotorsMulticopter::var_info[] = {
    AP_GROUPINFO("SPIN_MIN", 18, AP_MotorsMulticopter, thr_lin.spin_min, 
                 AP_MOTORS_SPIN_MIN_DEFAULT),
    AP_GROUPINFO("SPIN_MAX", 9, AP_MotorsMulticopter, thr_lin.spin_max, 
                 AP_MOTORS_SPIN_MAX_DEFAULT),
    AP_GROUPEND
};
```

### Telemetry Integration

```cpp
#if HAL_LOGGING_ENABLED
void AP_MotorsMulticopter::Log_Write()
{
    // Log motor outputs and battery compensation
    struct log_Motors pkt = {
        LOG_PACKET_HEADER_INIT(LOG_MOTORS_MSG),
        time_us         : AP_HAL::micros64(),
        throttle_out    : get_throttle(),
        throttle_hover  : get_throttle_hover(),
        desired_spool   : (uint8_t)get_desired_spool_state(),
        spool_state     : (uint8_t)get_spool_state(),
        batt_voltage    : _batt_voltage,
        voltage_comp    : voltage_comp,
        throttle_limit  : limit.throttle_lower || limit.throttle_upper
    };
    AP::logger().WriteBlock(&pkt, sizeof(pkt));
}
#endif
```

## Advanced Features

### Thrust Linearization

The thrust linearization system compensates for non-linear ESC and motor response:

```cpp
class AP_Motors_Thrust_Linearization {
public:
    // Apply thrust linearization curve
    float apply_thrust_curve_and_volt_scaling(float thrust) const;
    
    // Parameters
    AP_Float curve_expo;    // Exponential curve factor
    AP_Float batt_voltage_max;  // Maximum voltage for compensation
    AP_Float batt_voltage_min;  // Minimum voltage for compensation
    // ...
};
```

### Motor Loss Compensation

Automatic compensation for motor failures in multicopters:

```cpp
// Detect motor loss and boost remaining motors
if (motors->get_thrust_boost()) {
    uint8_t lost_motor = motors->get_lost_motor();
    float boost_ratio = motors->get_boost_ratio();
    // Attitude controller adjusts for asymmetric thrust
}
```

### Scripting Integration

Advanced users can create custom motor configurations via scripting:

```lua
-- Custom motor configuration example
function setup_custom_motors()
    if not motors:init(8) then  -- Initialize for 8 motors
        return
    end
    
    -- Add motors with custom mixing factors
    motors:set_throttle_factor(1, 1.0)  -- Motor 1: full throttle
    motors:set_throttle_factor(2, 0.8)  -- Motor 2: reduced throttle
    -- ... configure all motors
end
```

## Troubleshooting Guide

### Common Configuration Issues

#### Motor Not Spinning

**Symptoms:** Motor doesn't spin during test or flight
```
1. Check SERVOx_FUNCTION parameter assignment
2. Verify MOT_PWM_MIN/MAX match ESC calibration
3. Ensure motor test safety requirements met (armed + interlock)
4. Check wiring and ESC power supply
```

#### Inconsistent Motor Response

**Symptoms:** Some motors respond differently to throttle input
```
1. Re-calibrate all ESCs with same throttle range
2. Check for damaged or worn motors/propellers
3. Verify MOT_SPIN_MIN allows all motors to start reliably
4. Review individual ESC firmware versions for consistency
```

#### Poor Yaw Authority

**Symptoms:** Vehicle cannot yaw effectively or oscillates in yaw
```
1. Increase MOT_YAW_HEADROOM for more yaw control margin
2. Check motor rotation directions match frame configuration
3. Verify propeller installation (pusher vs puller configuration)
4. Consider frame geometry limitations for chosen motor/prop combination
```

### Diagnostic Procedures

#### Motor Test Sequence

```cpp
// Safe motor testing procedure
1. Disarm vehicle and remove propellers
2. Enable motor test: MOTOR_TEST_THROTTLE_TYPE = 1
3. Use GCS motor test function to spin each motor individually
4. Verify correct motor order and rotation direction
5. Check PWM output ranges match ESC expectations
```

#### Parameter Validation

```bash
# Check critical parameters
MOT_PWM_MIN < MOT_PWM_MAX  ✓
MOT_SPIN_ARM < MOT_SPIN_MIN < MOT_SPIN_MAX  ✓  
All SERVOx_FUNCTION assignments unique  ✓
Frame type matches physical configuration  ✓
```

#### Performance Monitoring

```cpp
// Monitor motor performance in flight logs
- Motor output balance (should be similar in hover)
- Battery compensation effectiveness
- Thrust saturation frequency
- Spool state transitions
```

### Error Messages and Solutions

| Error Message | Cause | Solution |
|---------------|--------|----------|
| "Check frame class and type" | Invalid motor configuration | Set correct FRAME_CLASS and FRAME_TYPE |
| "Motor assignment incomplete" | Missing SERVO function assignments | Assign SERVOx_FUNCTION for all motors |
| "Invalid PWM range" | MOT_PWM_MIN ≥ MOT_PWM_MAX | Set MOT_PWM_MIN < MOT_PWM_MAX |
| "ESC calibration required" | Throttle range mismatch | Calibrate ESCs with GCS throttle range |

### Performance Optimization

#### Motor Selection Guidelines

| Vehicle Type | Motor KV | Propeller | Battery | Performance Notes |
|--------------|----------|-----------|---------|-------------------|
| **Racing Quad** | 2000-2600 | 5" aggressive | 4S | High speed, short flight time |
| **Photography** | 400-800 | Large slow-fly | 6S | Smooth, long flight time |
| **Acrobatic** | 1500-2000 | 5-6" balanced | 4-6S | Balanced performance |
| **Cargo** | 300-600 | Large efficient | 6S+ | Maximum payload capacity |

#### Thrust Curve Tuning

```cpp
// Optimize thrust curve for different ESC types
Standard ESC:    MOT_THST_EXPO = 0.65  // Typical non-linear response
BLHeli_32:       MOT_THST_EXPO = 0.55  // More linear than standard
DShot ESC:       MOT_THST_EXPO = 0.0   // Often very linear
Vintage ESC:     MOT_THST_EXPO = 0.8   // Highly non-linear
```

## Development and Extension

### Adding New Frame Types

To add support for a new multicopter configuration:

```cpp
// 1. Define motor layout in setup_motors()
void AP_MotorsMatrix::setup_motors(motor_frame_class frame_class, 
                                   motor_frame_type frame_type)
{
    switch (frame_class) {
        case MOTOR_FRAME_CUSTOM_NEW:
            // Define motor positions and mixing factors
            add_motor_raw(0, roll_factor, pitch_factor, yaw_factor, test_order);
            // ... add all motors
            break;
    }
}
```

### Custom Motor Mixing

Advanced users can implement custom mixing algorithms:

```cpp
// Custom mixing implementation
class AP_MotorsCustom : public AP_MotorsMatrix {
public:
    void output_to_motors() override {
        // Custom mixing algorithm
        float roll_thrust = get_roll() * custom_roll_factor();
        float pitch_thrust = get_pitch() * custom_pitch_factor();
        float yaw_thrust = get_yaw() * custom_yaw_factor();
        
        // Apply custom motor mapping
        for (uint8_t i = 0; i < _num_motors; i++) {
            float motor_out = calculate_motor_output(i, roll_thrust, 
                                                   pitch_thrust, yaw_thrust);
            rc_write(i, output_to_pwm(motor_out));
        }
    }
};
```

### Testing Framework Integration

```cpp
// Unit testing motor calculations
class TestMotorMixing : public ::testing::Test {
protected:
    void SetUp() override {
        motors = new AP_MotorsMatrix();
        motors->init(MOTOR_FRAME_QUAD, MOTOR_FRAME_TYPE_X);
    }
    
    void TearDown() override {
        delete motors;
    }
    
    AP_MotorsMatrix* motors;
};

TEST_F(TestMotorMixing, QuadXMixingFactors) {
    // Test motor mixing mathematics
    EXPECT_NEAR(motors->get_roll_factor(0), -0.5, 0.01);  // Front-left
    EXPECT_NEAR(motors->get_pitch_factor(0), 0.5, 0.01);   // Front-left
    // ... test all motors
}
```

---

## References

**Source Files:**
- `AP_Motors_Class.cpp` - Base motor class implementation with PWM output and safety systems
- `AP_MotorsMulticopter.cpp` - Multirotor-specific motor control with battery compensation
- `AP_MotorsMatrix.cpp` - Matrix-based motor mixing for standard multicopter configurations  
- `AP_MotorsHeli.cpp` - Helicopter swashplate control and rotor speed management
- `AP_Motors6DOF.cpp` - Six degree-of-freedom control for submarines and ROVs

**Header Files:**
- `AP_Motors_Class.h` - Motor base class interface definitions and frame type enumerations
- `AP_MotorsMulticopter.h` - Multirotor class interface with throttle linearization support
- `AP_MotorsMatrix.h` - Matrix motor mixing interface and motor definition structures
- `AP_MotorsHeli.h` - Helicopter control interface with swashplate and rotor speed control
- `AP_Motors6DOF.h` - Six DOF interface for omnidirectional underwater vehicle control

**Integration Documentation:**
- ArduPilot Documentation Wiki - Motor configuration guides and parameter references
- SRV_Channel Library - Servo and motor output channel mapping and configuration
- AP_HAL Documentation - Hardware abstraction layer interfaces and implementation details
- Battery Monitor Integration - Voltage compensation and current limiting implementation
- Parameter System Documentation - AP_Param integration and parameter validation procedures

This comprehensive documentation serves as the authoritative guide for understanding, configuring, and extending the AP_Motors library across all supported ArduPilot vehicle types.