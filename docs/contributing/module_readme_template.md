# ArduPilot Module README Template

This template provides a standardized format for creating comprehensive module-level documentation across all ArduPilot libraries and vehicle implementations. Following this template ensures consistent documentation quality and improves developer onboarding and system maintainability.

## Template Structure

Each module README should include the following sections with appropriate content adapted to the specific module being documented.

---

## [Module Name] Library

### Overview

The [Module Name] library provides [primary functionality description] across different vehicle types, handling [key responsibilities]. This module is part of ArduPilot's [architectural layer - e.g., control, navigation, hardware abstraction] and integrates with [related systems].

**Source Citations:**
- Primary Interface: `libraries/[ModuleName]/[ModuleName].h`
- Implementation: `libraries/[ModuleName]/[ModuleName].cpp`
- Base Classes: `libraries/[ModuleName]/[ModuleName]_Class.h`

**Architectural Context:**
The module operates at [frequency/timing] and maintains [key relationships with other systems]. It implements [design patterns used] and supports [platform compatibility].

### Architecture

```mermaid
classDiagram
    class AP_Motors_Class {
        <<abstract>>
        +motor_frame_class frame_class
        +motor_frame_type frame_type
        +init(frame_class, frame_type)
        +output()
        +set_roll_pitch_yaw(roll, pitch, yaw)
        +set_throttle(throttle)
        +armed(bool)
        +get_spool_state()
    }
    
    class AP_MotorsMulticopter {
        <<abstract>>
        +_yaw_headroom
        +thr_lin.curve_expo
        +thr_lin.spin_max
        +update_throttle_filter()
        +output_min()
    }
    
    class AP_MotorsMatrix {
        +setup_motors(frame_class, frame_type)
        +add_motor_raw(motor_num, roll, pitch, yaw, testing_order)
        +remove_motor(motor_num)
        +output_armed_stabilizing()
    }
    
    class AP_MotorsTri {
        +setup_motors(frame_class, frame_type)
        +yaw_servo_output()
        +output_test_seq(motor_seq, pwm)
    }
    
    class AP_MotorsHeli_Single {
        +collective_control
        +cyclic_control
        +tail_rotor_control
        +rotor_speed_control()
    }
    
    AP_Motors_Class <|-- AP_MotorsMulticopter
    AP_MotorsMulticopter <|-- AP_MotorsMatrix
    AP_MotorsMulticopter <|-- AP_MotorsTri
    AP_Motors_Class <|-- AP_MotorsHeli_Single
    
    note for AP_Motors_Class "Base class defining unified interface\nfor all motor control implementations"
    note for AP_MotorsMatrix "Multirotor implementation supporting\nquad, hexa, octa, and custom frames"
    note for AP_MotorsTri "Tricopter-specific implementation\nwith servo-controlled yaw"
```

**System Integration Flow:**

```mermaid
flowchart TD
    A[Vehicle Control Layer] --> B[AP_Motors Interface]
    B --> C{Frame Type Detection}
    
    C -->|Multirotor| D[AP_MotorsMatrix]
    C -->|Tricopter| E[AP_MotorsTri]
    C -->|Helicopter| F[AP_MotorsHeli_Single]
    C -->|Single/Coax| G[AP_MotorsSingle/Coax]
    
    D --> H[Motor Mixing Algorithm]
    E --> I[Tri-specific Mixing + Yaw Servo]
    F --> J[Collective/Cyclic Control]
    G --> K[Single Motor + Servo Control]
    
    H --> L[PWM/DShot Output]
    I --> L
    J --> L
    K --> L
    
    L --> M[SRV_Channel/RCOutput]
    M --> N[Hardware Abstraction Layer]
    N --> O[Physical Motors/Servos]
    
    style B fill:#e1f5fe
    style H fill:#f3e5f5
    style L fill:#e8f5e8
```

### Key Components

#### Core Classes

- **`AP_Motors_Class`**: Abstract base class defining the unified interface for all motor control implementations
  - **Purpose**: Provides common interface and shared functionality across all vehicle types
  - **Key Methods**: `init()`, `output()`, `set_roll_pitch_yaw()`, `set_throttle()`, `armed()`
  - **Source**: `libraries/AP_Motors/AP_Motors_Class.h`

- **`AP_MotorsMulticopter`**: Abstract intermediate class for multirotor vehicles
  - **Purpose**: Implements common multirotor functionality including thrust linearization and battery compensation
  - **Key Features**: Throttle curve management, battery voltage compensation, spool state management
  - **Source**: `libraries/AP_Motors/AP_MotorsMulticopter.h`

- **`AP_MotorsMatrix`**: Concrete implementation for matrix-based multirotor configurations
  - **Purpose**: Handles motor mixing for standard multirotor frames (quad, hexa, octa, custom)
  - **Key Features**: Dynamic motor matrix calculation, individual motor control, thrust balancing
  - **Source**: `libraries/AP_Motors/AP_MotorsMatrix.h`

- **`AP_MotorsTri`**: Specialized implementation for tricopter configurations
  - **Purpose**: Combines multirotor motor control with servo-controlled yaw mechanism
  - **Key Features**: Yaw servo integration, specialized mixing algorithms, testing procedures
  - **Source**: `libraries/AP_Motors/AP_MotorsTri.h`

#### Frame Type Support Matrix

| Frame Class | Supported Types | Implementation Class | Motor Count Range |
|-------------|----------------|---------------------|-------------------|
| **QUAD** | X, +, V, H, BetaFlight, DJI | AP_MotorsMatrix | 4 |
| **HEXA** | X, +, Y6B, Y6F | AP_MotorsMatrix | 6 |
| **OCTA** | X, +, V, H, I-frame | AP_MotorsMatrix | 8 |
| **TRI** | Standard, Y4 | AP_MotorsTri | 3 |
| **SINGLE** | Standard, Coaxial | AP_MotorsSingle | 1-2 |
| **HELI** | Single, Dual, Quad | AP_MotorsHeli_* | Variable |

### Integration Guide

#### Adding a New Frame Type

1. **Define Frame Enumeration**
   ```cpp
   // Add to motor_frame_class enum in AP_Motors_Class.h
   MOTOR_FRAME_NEW_TYPE = [next_available_number],
   ```

2. **Implement Motor Mixing**
   ```cpp
   // In setup_motors() method of appropriate class
   case MOTOR_FRAME_NEW_TYPE:
       add_motor_raw(AP_MOTORS_MOT_1, roll_factor, pitch_factor, yaw_factor, 1);
       add_motor_raw(AP_MOTORS_MOT_2, roll_factor, pitch_factor, yaw_factor, 2);
       // ... continue for all motors
       break;
   ```

3. **Add Frame Initialization**
   ```cpp
   // Update init() switch statement
   switch (frame_class) {
       case MOTOR_FRAME_NEW_TYPE:
           setup_motors(frame_class, frame_type);
           _mav_type = MAV_TYPE_[APPROPRIATE_TYPE];
           break;
   }
   ```

4. **Update String Representations**
   ```cpp
   // Add case to get_frame_string() method
   case MOTOR_FRAME_NEW_TYPE:
       return "NEW_TYPE";
   ```

#### Vehicle Integration Example

```cpp
// In vehicle initialization code (e.g., ArduCopter)
#include <AP_Motors/AP_Motors.h>

// Declare motor object
AP_MotorsMatrix motors;

void setup() {
    // Initialize motors with frame configuration
    motors.init(MOTOR_FRAME_QUAD, MOTOR_FRAME_TYPE_X);
    
    // Set update rate (typically 400-8000Hz)
    motors.set_update_rate(400);
    
    // Configure for vehicle-specific parameters
    motors.set_radio_passthrough(roll_in, pitch_in, throttle_in, yaw_in);
}

void main_loop() {
    // Set desired control inputs (range: -1 to +1 for roll/pitch/yaw, 0 to 1 for throttle)
    motors.set_roll_pitch_yaw(roll_control, pitch_control, yaw_control);
    motors.set_throttle(throttle_control);
    
    // Output motor commands (called at main loop rate)
    motors.output();
}
```

### Configuration Parameters

The module uses the ArduPilot @Param documentation system with the following standardized format:

#### Parameter Documentation Template

```cpp
// @Param: PARAMETER_NAME
// @DisplayName: Human-readable parameter name
// @Description: Detailed description of parameter function and impact
// @Range: min_value max_value
// @Units: unit_abbreviation
// @Values: value1:Description1, value2:Description2
// @User: Standard/Advanced/Expert
// @RebootRequired: True/False (if system restart needed)
AP_GROUPINFO("PARAMETER_NAME", param_index, ClassName, variable_name, default_value),
```

#### Core Motor Parameters

| Parameter | Range | Default | Description | Safety Impact |
|-----------|-------|---------|-------------|---------------|
| **MOT_SPIN_MIN** | 0.0-1.0 | 0.15 | Minimum motor spin point for thrust generation | Critical - Below this, motors may not respond |
| **MOT_SPIN_MAX** | 0.0-1.0 | 0.95 | Maximum motor spin point before saturation | High - Affects maximum available thrust |
| **MOT_SPIN_ARM** | 0.0-1.0 | 0.10 | Motor spin level when armed but disarmed | Medium - Affects ground idle behavior |
| **MOT_THST_EXPO** | -1.0-1.0 | 0.65 | Thrust curve linearity (0=linear, 1=exponential) | Medium - Affects throttle response feel |
| **MOT_PWM_TYPE** | 0-9 | 0 | Output protocol (Normal, OneShot, DShot, etc.) | High - Must match ESC capabilities |
| **MOT_PWM_MIN** | 1000-2000 | 1000 | Minimum PWM value sent to motors | Critical - Must match ESC configuration |
| **MOT_PWM_MAX** | 1000-2000 | 2000 | Maximum PWM value sent to motors | Critical - Must match ESC configuration |

#### Battery Compensation Parameters

| Parameter | Purpose | Recommended Setting | Integration |
|-----------|---------|-------------------|-------------|
| **MOT_BAT_VOLT_MAX** | Upper voltage for thrust scaling | 4.2V × cell_count | Links with AP_BattMonitor |
| **MOT_BAT_VOLT_MIN** | Lower voltage for thrust scaling | 3.3V × cell_count | Links with AP_BattMonitor |
| **MOT_BAT_CURR_MAX** | Maximum current limit | 80% of ESC rating | Links with current sensor |
| **MOT_THST_HOVER** | Hover throttle estimation | 0.35 (learned) | Links with altitude controller |

#### Parameter Validation Rules

- **Range Enforcement**: All parameters include mandatory min/max range validation
- **Cross-Parameter Validation**: MOT_SPIN_ARM < MOT_SPIN_MIN < MOT_SPIN_MAX
- **Hardware Compatibility**: PWM parameters validated against selected MOT_PWM_TYPE
- **Safety Interlocks**: Critical parameters require disarmed state for modification

### Testing

#### Motor Test Procedures

**1. Individual Motor Testing**
```cpp
// Use motor test feature in ground station to verify motor order and direction
// Command: MAV_CMD_DO_MOTOR_TEST
// Parameters: motor_sequence (1-N), throttle_type, throttle_value, timeout_s
bool success = motors.output_test_seq(motor_sequence, pwm_value);
```

**2. Motor Order Verification**
```bash
# Using MAVProxy command line
motor test 1 pwm 1100 5    # Test motor 1 at 1100 PWM for 5 seconds
motor test 2 pwm 1100 5    # Test motor 2 at 1100 PWM for 5 seconds
# Continue for all motors, verify correct motor spins
```

**3. Direction Validation**
- Each motor should spin in the correct direction for the frame type
- Use low throttle values (1100-1200 PWM) for safety
- Verify using motor test feature before first flight

#### Automated Testing Framework

**Unit Tests** (located in `libraries/AP_Motors/tests/`):
```cpp
#include <AP_gtest.h>
#include <AP_Motors/AP_Motors.h>

class TestMotors : public ::testing::Test {
protected:
    void SetUp() override {
        motors.init(MOTOR_FRAME_QUAD, MOTOR_FRAME_TYPE_X);
    }
    
    AP_MotorsMatrix motors;
};

TEST_F(TestMotors, MotorMixingQuadX) {
    // Verify correct motor mixing for quad-X configuration
    motors.set_roll_pitch_yaw(1.0f, 0.0f, 0.0f);  // Full roll right
    motors.output();
    
    // Verify motors 1,4 increase and motors 2,3 decrease for roll right
    // Implementation would check individual motor outputs
}
```

**SITL Integration Tests**:
```python
# In Tools/autotest/vehicle_test_suite.py
def test_motor_configuration(self):
    """Test motor configuration and basic functionality"""
    
    # Verify motor count matches frame type
    self.assert_motor_count_correct()
    
    # Test individual motor control
    self.test_individual_motors()
    
    # Verify motor mixing produces expected outputs
    self.test_motor_mixing()
    
    # Test emergency motor cutoff
    self.test_motor_safety_cutoff()
```

#### Performance Benchmarks

| Test Category | Success Criteria | Measurement Method |
|---------------|------------------|-------------------|
| **Output Latency** | <2.5ms sensor-to-motor | Oscilloscope measurement |
| **Update Rate** | 400Hz minimum sustained | Loop timing analysis |
| **CPU Usage** | <5% on STM32H7 | Performance counters |
| **Memory Usage** | <2KB static allocation | Memory profiling |

#### Safety Test Procedures

**1. Failsafe Integration Testing**
- Verify motor stop on disarm command
- Test emergency motor cutoff functionality
- Validate proper motor stop during failsafe activation

**2. Parameter Validation Testing**
- Attempt invalid parameter values and verify rejection
- Test parameter boundary conditions
- Verify parameter persistence across power cycles

**3. Hardware Compatibility Testing**
- Test with different ESC protocols (PWM, OneShot, DShot)
- Verify operation across supported motor counts
- Test motor direction reversal functionality

#### Test Data Validation

**Log Analysis Requirements**:
- Monitor RCOU (servo output) messages for motor commands
- Verify RATE (attitude rate) message correlation with motor outputs  
- Check for motor saturation events in CTUN (control tuning) messages
- Validate motor mixing through MOTB (motor mixer) messages

---

## Template Usage Instructions

### Adapting This Template

1. **Replace [Module Name]** with the actual module name throughout the document
2. **Update class diagrams** to reflect the actual module architecture using Mermaid syntax
3. **Customize parameter tables** with module-specific parameters and their @Param documentation
4. **Adapt integration examples** to show realistic usage patterns for the module
5. **Include module-specific testing procedures** relevant to the functionality being documented

### Documentation Standards

- **Source Citations**: Always reference specific source files with line numbers when possible
- **Mermaid Diagrams**: Use consistent styling and include explanatory notes
- **Parameter Documentation**: Follow exact @Param tag format for consistency with auto-generated documentation
- **Code Examples**: Provide working, compilable code snippets with proper error handling
- **Safety Considerations**: Highlight any safety-critical aspects of the module functionality

### Cross-References

Link to related modules and documentation:
- Parent system documentation (e.g., vehicle-specific READMEs)
- Hardware abstraction layer documentation
- Parameter reference documentation
- Testing framework documentation
- Architecture overview documentation

This template ensures comprehensive, consistent, and maintainable documentation across all ArduPilot modules while preserving the detailed technical information needed for system integration and debugging.