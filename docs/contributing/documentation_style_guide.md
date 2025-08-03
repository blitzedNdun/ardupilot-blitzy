# ArduPilot Documentation Style Guide

## Overview

This guide establishes comprehensive documentation standards for the ArduPilot autonomous vehicle control system. Given ArduPilot's safety-critical nature with over 1 million active installations worldwide, consistent and thorough documentation is essential for system reliability, developer onboarding, and maintainability.

The documentation standards ensure that every public API is comprehensively documented, complex algorithms are clearly explained, and safety-critical code paths receive special attention with detailed warnings and failure mode analysis.

## Purpose and Scope

### Documentation Objectives

- **Safety Assurance**: Provide clear documentation of all safety-critical code paths and failsafe mechanisms
- **Developer Onboarding**: Enable new contributors to quickly understand system architecture and implementation details
- **System Maintainability**: Ensure code modifications preserve intended behavior through comprehensive documentation
- **API Clarity**: Document all public interfaces with complete parameter and return value specifications
- **Architecture Understanding**: Provide module-level guides that explain system design and integration patterns

### Documentation Coverage Requirements

| Documentation Type | Coverage Target | Priority Level |
|-------------------|----------------|----------------|
| Public API Methods | 100% | Critical |
| Safety-Critical Code Paths | 100% | Critical |
| Failsafe Mechanisms | 100% | Critical |
| Module README Files | 100% | High |
| Parameter Documentation | 100% | High |
| Complex Algorithms | 90% | High |
| Integration Interfaces | 85% | Medium |

## Doxygen API Documentation Standards

### Doxygen Comment Format

All public APIs must use Doxygen-style comments with complete tag specifications. The standard format includes:

```cpp
/**
 * @brief Calculate desired attitude from pilot input and current state
 * 
 * @details This function implements rate-controlled stabilize mode,
 *          converting pilot stick inputs to desired attitude quaternions
 *          while respecting configured limits and expo curves.
 * 
 * @param[in]  pilot_roll_cd   Pilot roll input in centidegrees (-4500 to 4500)
 * @param[in]  pilot_pitch_cd  Pilot pitch input in centidegrees (-4500 to 4500)
 * @param[in]  pilot_yaw_rate  Pilot yaw rate in deg/s
 * @param[out] target_attitude Desired vehicle attitude quaternion
 * 
 * @return true if calculation successful, false if limits exceeded
 * 
 * @note This is called at main loop rate (typically 400Hz)
 * @warning Modifying rate limits can affect vehicle stability
 */
bool calculate_attitude_target(int16_t pilot_roll_cd, int16_t pilot_pitch_cd, 
                              float pilot_yaw_rate, Quaternion &target_attitude);
```

### Required Doxygen Tags

#### Essential Tags (Required for All Public APIs)

- **@brief**: One-line summary of function purpose (max 80 characters)
- **@details**: Comprehensive description of implementation, algorithms, and behavior
- **@param**: Complete parameter documentation with direction, name, and description
- **@return**: Return value specification with success/failure conditions

#### Contextual Tags (Use When Applicable)

- **@note**: Implementation notes, performance characteristics, usage patterns
- **@warning**: Safety implications, parameter restrictions, stability concerns
- **@see**: Cross-references to related functions, classes, or documentation
- **@since**: Version information for new features
- **@deprecated**: Deprecation notices with migration guidance
- **@todo**: Future improvements or known limitations

### Parameter Documentation Standards

#### Parameter Direction Specification

```cpp
@param[in]     input_param    Description of input parameter
@param[out]    output_param   Description of output parameter  
@param[in,out] inout_param    Description of input/output parameter
```

#### Parameter Description Requirements

- **Units**: Always specify measurement units (degrees, meters, milliseconds, etc.)
- **Range**: Document valid value ranges and boundary conditions
- **Special Values**: Note special meanings for specific values (e.g., -1 for unlimited)
- **Constraints**: Document parameter relationships and validation requirements

```cpp
/**
 * @param[in] altitude_cm Target altitude in centimeters above home (0-120000)
 * @param[in] climb_rate  Maximum climb rate in cm/s (50-2000, -1 for unlimited)
 * @param[in] relative    true for relative altitude, false for absolute MSL
 */
```

### Class and Structure Documentation

#### Class Documentation Template

```cpp
/**
 * @brief Attitude control system for multirotor vehicles
 * 
 * @details Implements cascaded PID control loops for attitude stabilization
 *          with rate feedforward and angle limiting. Supports multiple frame
 *          types including quadcopter, hexacopter, and octocopter configurations.
 * 
 * Key Features:
 * - Quaternion-based attitude representation preventing gimbal lock
 * - Configurable control loop rates from 50Hz to 8kHz
 * - Automatic gain scheduling based on vehicle dynamics
 * - Integrated motor failure compensation
 * 
 * @note Control loop execution frequency affects system performance
 * @warning Incorrect PID tuning can cause vehicle instability or crashes
 * 
 * @see AC_PosControl for position control integration
 * @see AP_Motors for motor output mixing
 */
class AC_AttitudeControl {
    // Class implementation
};
```

#### Member Variable Documentation

```cpp
class NavigationEKF {
private:
    /**
     * @brief Extended Kalman Filter state vector
     * @details 24-element state vector containing position, velocity, attitude,
     *          gyro bias, accel bias, and wind estimates
     * @note Updated at 50Hz rate for optimal performance/accuracy balance
     */
    Vector24f _state_vector;
    
    /**
     * @brief GPS position measurement noise variance
     * @warning Values below 0.1 may cause filter instability
     * @units meters²
     */
    float _gps_pos_noise_var;
};
```

## Inline Code Documentation Standards

### Complex Algorithm Documentation

#### Algorithm Overview Comments

Place comprehensive comments before complex algorithm implementations:

```cpp
/*
 * ALGORITHM: Extended Kalman Filter Position Update
 * 
 * PURPOSE: Fuse GPS position measurements with inertial navigation estimates
 *          using optimal Kalman gain calculation to minimize estimation error.
 * 
 * IMPLEMENTATION: 
 * 1. Calculate innovation (measurement - prediction)
 * 2. Compute innovation covariance with measurement noise
 * 3. Calculate optimal Kalman gain matrix
 * 4. Update state estimate and covariance matrix
 * 5. Perform Joseph covariance update for numerical stability
 * 
 * PERFORMANCE: O(n²) complexity where n is state vector size
 * FREQUENCY: Called at GPS measurement rate (5-25Hz)
 * 
 * REFERENCES:
 * - Brown & Hwang, "Introduction to Random Signals", Chapter 4
 * - Gelb, "Applied Optimal Estimation", Section 4.3
 */
void EKF_GPS_position_update(const Vector3f& gps_pos, const Vector3f& gps_vel) {
    // Implementation follows...
}
```

#### Step-by-Step Algorithm Comments

```cpp
void attitude_controller_update() {
    // STEP 1: Convert pilot input to target rates with exponential scaling
    // Exponential scaling provides fine control near center stick
    float target_roll_rate = apply_expo_curve(pilot_roll_input, ROLL_EXPO);
    
    // STEP 2: Calculate rate error with wrap-around handling
    // Handle ±180° wrap-around for yaw rate calculations
    float roll_rate_error = wrap_180_cd(target_roll_rate - current_roll_rate);
    
    // STEP 3: Apply PID control with feed-forward compensation
    // Feed-forward improves response to rapid attitude changes
    float roll_output = roll_pid.update_ff(roll_rate_error, target_roll_rate, dt);
    
    // STEP 4: Apply output limits to prevent actuator saturation
    // Motor saturation can cause loss of attitude control authority
    roll_output = constrain_float(roll_output, -1.0f, 1.0f);
}
```

### Safety-Critical Code Documentation

#### Failsafe Mechanism Documentation

All failsafe code requires comprehensive documentation with mandatory @warning tags:

```cpp
/**
 * @brief Execute battery failsafe based on voltage and capacity thresholds
 * 
 * @details Implements two-stage battery protection:
 *          Stage 1: Low battery warning with RTL initiation
 *          Stage 2: Critical battery with immediate landing
 * 
 * Failsafe Stages:
 * - Warning: Battery voltage < FS_BATT_VOLTAGE or capacity < FS_BATT_MAH
 * - Critical: Battery voltage < FS_BATT_VOLTAGE*0.9 or capacity < FS_BATT_MAH*0.5
 * 
 * @param battery_voltage Current battery voltage in volts
 * @param remaining_mah   Remaining battery capacity in mAh
 * 
 * @warning Incorrect voltage thresholds can cause unexpected emergency landings
 * @warning Critical battery failsafe cannot be overridden by pilot input
 * @warning Failsafe activation disables all autonomous modes except LAND
 * 
 * @note Failsafe state persists until battery parameters are reset or power cycle
 * @see set_failsafe_battery_low() for warning stage implementation
 * @see set_failsafe_battery_critical() for critical stage implementation
 */
void check_battery_failsafe(float battery_voltage, float remaining_mah);
```

#### Error Handling Documentation

```cpp
/**
 * CRITICAL ERROR HANDLER: GPS Loss of Lock Recovery
 * 
 * FAILURE MODES ADDRESSED:
 * 1. GPS signal interference or jamming
 * 2. GPS receiver hardware failure  
 * 3. Satellite constellation outage
 * 4. GPS antenna damage or obstruction
 * 
 * RECOVERY SEQUENCE:
 * 1. Switch to inertial navigation (dead reckoning)
 * 2. Reduce maximum velocity to improve safety margin
 * 3. Initiate return-to-launch using last known GPS position
 * 4. Activate emergency landing if home position unavailable
 * 
 * TIMING CONSTRAINTS:
 * - Detection latency: <200ms (5Hz GPS update rate)
 * - Recovery initiation: <500ms from detection
 * - Mode transition: <1000ms total response time
 * 
 * SAFETY IMPLICATIONS:
 * - Position accuracy degrades over time without GPS
 * - Wind estimation becomes less accurate
 * - Obstacle avoidance capability reduced
 */
if (gps_status != GPS_OK_FIX_3D) {
    // Detailed recovery implementation...
}
```

### Timing-Critical Code Documentation

```cpp
/**
 * REAL-TIME CONSTRAINT: Main Control Loop
 * 
 * EXECUTION REQUIREMENTS:
 * - Maximum execution time: 2.5ms (400Hz rate)
 * - Timing jitter tolerance: <100μs
 * - Memory allocation: PROHIBITED (pre-allocated only)
 * - Blocking operations: PROHIBITED
 * 
 * PERFORMANCE MONITORING:
 * - Loop overrun detection and logging
 * - Execution time histogram collection
 * - Real-time scheduler integration
 * 
 * DEGRADATION BEHAVIOR:
 * - Overrun handling: Skip non-critical tasks
 * - Frequency reduction: Drop to 200Hz under load
 * - Emergency mode: Attitude control only
 */
void fast_loop() {
    uint32_t loop_start_us = hal.scheduler->micros();
    
    // Critical control path implementation...
    
    // Performance monitoring
    uint32_t loop_time_us = hal.scheduler->micros() - loop_start_us;
    if (loop_time_us > MAX_LOOP_TIME_US) {
        log_loop_overrun(loop_time_us);
    }
}
```

## Module-Level README Documentation

### README.md Structure Template

Every major module and library must include a comprehensive README.md file following this structure:

```markdown
# AP_Motors Library

## Overview

The AP_Motors library provides a unified interface for motor control across different 
vehicle types, handling motor mixing, throttle curves, and output limiting. This library
abstracts the complexity of diverse motor configurations while maintaining precise 
control authority and safety mechanisms.

### Key Capabilities

- Multi-rotor motor mixing for 3-8+ motor configurations
- Helicopter collective/cyclic control with swashplate mixing
- Fixed-wing throttle and control surface management
- Motor failure compensation and emergency procedures
- Dynamic motor output limiting and thrust vectoring

## Architecture

```mermaid
classDiagram
    AP_Motors <|-- AP_MotorsMatrix
    AP_Motors <|-- AP_MotorsHeli
    AP_Motors <|-- AP_MotorsSingle
    AP_Motors <|-- AP_MotorsTri
    
    AP_MotorsMatrix --> AP_MotorsMulticopter
    AP_MotorsHeli --> AP_MotorsHeli_Single
    AP_MotorsHeli --> AP_MotorsHeli_Dual
    
    class AP_Motors {
        +armed() bool
        +output()
        +set_desired_spool_state()
        +get_motor_mask() uint16_t
    }
    
    class AP_MotorsMatrix {
        +setup_motors()
        +motor_test_order() uint8_t*
        +thrust_to_pwm() uint16_t
    }
    
    class AP_MotorsHeli {
        +set_collective()
        +set_lateral()
        +set_longitudinal()
        +rotor_speed_above_critical() bool
    }
```

## Key Components

### Motor Mixing Engine

**Purpose**: Converts vehicle control demands into individual motor outputs
**Implementation**: `AP_MotorsMatrix::output_to_motors()`
**Algorithm**: Linear mixing matrix with configurable motor positions

```cpp
// Example motor mixing for quadcopter X configuration
// Roll right increases motors 1,4 and decreases motors 2,3
motor_out[0] = throttle + roll_out + pitch_out - yaw_out;  // Front Right
motor_out[1] = throttle - roll_out + pitch_out + yaw_out;  // Front Left  
motor_out[2] = throttle - roll_out - pitch_out - yaw_out;  // Back Left
motor_out[3] = throttle + roll_out - pitch_out + yaw_out;  // Back Right
```

### Thrust Linearization

**Purpose**: Converts thrust demands to PWM values accounting for propeller/motor characteristics
**Implementation**: `thrust_to_pwm()` with configurable thrust curves
**Configuration**: MOT_THST_EXPO parameter adjusts thrust curve exponential factor

### Motor Safety Systems

**Spool State Management**: Gradual motor spin-up/down for mechanical protection
**Motor Test Procedures**: Individual motor testing with safety interlocks
**Failure Detection**: Motor output monitoring and compensation algorithms

## Integration Guide

### Adding a New Frame Type

1. **Define Frame Configuration**
   ```cpp
   // In AP_Motors_Class.h
   FRAME_TYPE_NEW_VEHICLE = 15,
   ```

2. **Implement Motor Mixing**
   ```cpp
   void AP_MotorsMatrix::setup_motors() {
       switch(_frame_type) {
       case FRAME_TYPE_NEW_VEHICLE:
           add_motor(AP_MOTORS_MOT_1, 45, 0, AP_MOTORS_MATRIX_YAW_FACTOR_CW, 1);
           // Add remaining motors with position and rotation direction
           break;
       }
   }
   ```

3. **Update Parameter Metadata**
   ```cpp
   // @Param: FRAME_TYPE  
   // @DisplayName: Motor frame type
   // @Values: 0:Plus, 1:X, 2:V, 15:NewVehicle
   AP_GROUPINFO("FRAME_TYPE", 1, AP_MotorsMatrix, _frame_type, 0),
   ```

### Vehicle Integration

```cpp
// In vehicle setup() function
motors = new AP_MotorsMatrix(main_loop_rate);
motors->init((AP_Motors::motor_frame_type)g.frame_type.get(), 
             (AP_Motors::motor_frame_class)g.frame_class.get());
motors->set_throttle_range(g.throttle_min, g.throttle_max);
motors->set_hover_throttle(g.throttle_mid);
```

## Configuration Parameters

### Critical Parameters

| Parameter | Description | Range | Default | Safety Notes |
|-----------|-------------|-------|---------|--------------|
| MOT_SPIN_MIN | Minimum throttle when armed | 0.0-0.3 | 0.15 | Below 0.05 may cause motor stall |
| MOT_SPIN_MAX | Maximum throttle output | 0.9-1.0 | 0.95 | Above 0.98 may cause ESC issues |
| MOT_BAT_VOLT_MAX | Battery voltage compensation | 6.0-35.0 | 0 (disabled) | Match battery nominal voltage |
| MOT_BAT_VOLT_MIN | Minimum battery voltage | 6.0-35.0 | 0 (disabled) | Set above ESC cutoff voltage |

### Motor Testing Parameters

| Parameter | Description | Safety Requirement |
|-----------|-------------|-------------------|
| MOT_TEST_ORDER | Motor test sequence | Must match actual motor positions |
| MOT_TEST_TIMEOUT | Maximum test duration | Should not exceed 30 seconds |

## Testing Procedures

### Motor Test Verification

**Required Equipment**: Ground control station with motor test capability

**Safety Checklist**:
- [ ] Propellers removed or secured
- [ ] Vehicle securely mounted or held
- [ ] Battery voltage adequate (>11V for 3S systems)
- [ ] ESCs calibrated and responsive

**Test Procedure**:
1. Enable motor test mode in ground control station
2. Test each motor individually at 10% throttle
3. Verify motor rotation direction matches frame configuration
4. Check motor numbering corresponds to frame layout
5. Test motor response linearity from 10% to 50% throttle

### Performance Validation

```cpp
// Example performance test logging
void test_motor_linearity() {
    for (float throttle = 0.1f; throttle <= 0.5f; throttle += 0.1f) {
        motors.set_throttle(throttle);
        motors.output();
        
        // Log actual PWM outputs vs expected values
        for (uint8_t i = 0; i < motors.get_motor_count(); i++) {
            uint16_t pwm_out = hal.rcout->read(i);
            logger.Write_Motor_Test(i, throttle, pwm_out);
        }
        
        hal.scheduler->delay(1000); // 1 second per test point
    }
}
```

## Troubleshooting Guide

### Common Issues

**Motor Not Spinning**
- Check MOT_SPIN_MIN parameter (typical range: 0.10-0.20)
- Verify ESC calibration and PWM signal range
- Confirm motor wiring and ESC power connections

**Incorrect Motor Direction**
- Hardware: Swap any two of the three motor wires
- Software: Modify frame configuration or use MOT_1_DIRECTION parameter

**Motor Performance Degradation**
- Monitor motor temperature and current draw
- Check propeller balance and damage
- Verify ESC firmware compatibility and settings

### Debug Information Access

```cpp
// Enable detailed motor debug logging
#define AP_MOTORS_DEBUG 1

// Access runtime motor diagnostics
uint16_t motor_failures = motors.get_motor_failure_mask();
float thrust_compensation = motors.get_thrust_boost_ratio();
bool spool_complete = motors.get_spool_state() == AP_Motors::SpoolState::THROTTLE_UNLIMITED;
```

## Safety Considerations

### Critical Safety Requirements

⚠️ **WARNING**: Incorrect motor configuration can cause vehicle instability or loss of control

- **Motor Direction**: Incorrect rotation direction will cause uncontrollable yaw oscillation
- **Motor Position**: Wrong motor position mapping can cause pitch/roll reversal
- **Thrust Limits**: Excessive thrust compensation can mask mechanical problems
- **Spool Management**: Bypassing spool state machine can cause mechanical damage

### Emergency Procedures

**Motor Failure Detection**: System automatically compensates for single motor failures
**Thrust Saturation**: Attitude control authority reduced gracefully under high thrust demands
**ESC Failure Handling**: Failed ESCs detected through lack of telemetry or unexpected behavior

## Advanced Features

### Helicopter-Specific Implementation

The AP_MotorsHeli classes provide specialized control for traditional helicopters:

```cpp
// Swashplate mixing example
void AP_MotorsHeli::output_to_motors() {
    // Calculate swashplate servo positions
    float collective_out = get_collective();
    float lateral_out = get_lateral();
    float longitudinal_out = get_longitudinal();
    
    // Apply mechanical mixing for swashplate geometry
    servo_1_out = collective_out + lateral_out * 0.5f + longitudinal_out * 0.866f;
    servo_2_out = collective_out + lateral_out * 0.5f - longitudinal_out * 0.866f;
    servo_3_out = collective_out - lateral_out;
}
```

### Dynamic Thrust Vectoring

For advanced multi-rotor configurations with vectored thrust:

```cpp
// Tilt-rotor thrust vectoring
void AP_MotorsMatrix::tilt_rotor_update() {
    for (uint8_t i = 0; i < AP_MOTORS_MAX_NUM_MOTORS; i++) {
        if (motor_enabled[i] && tilt_enabled[i]) {
            float tilt_angle = calculate_tilt_angle(i);
            SRV_Channels::set_output_pwm(tilt_servo[i], 
                                       angle_to_pwm(tilt_angle));
        }
    }
}
```

## References and Resources

### Source Code Organization
- `libraries/AP_Motors/AP_Motors_Class.h` - Base class definitions
- `libraries/AP_Motors/AP_MotorsMatrix.cpp` - Multi-rotor implementations  
- `libraries/AP_Motors/AP_MotorsHeli.cpp` - Helicopter control systems
- `Tools/Frame_params/` - Frame-specific parameter files

### External Resources
- [Motor Test Procedures](https://ardupilot.org/copter/docs/connect-escs-and-motors.html)
- [ESC Calibration Guide](https://ardupilot.org/copter/docs/esc-calibration.html)
- [Frame Configuration Reference](https://ardupilot.org/copter/docs/connect-escs-and-motors.html#motor-order-diagrams)

### Community Support
- ArduPilot Discord: #copter-support channel
- Community Forum: https://discuss.ardupilot.org/c/copter
- Issue Tracker: https://github.com/ArduPilot/ardupilot/issues
```

## Parameter Documentation Standards

### Enhanced @Param Tag Requirements

Building on ArduPilot's existing @Param system, all parameters require enhanced documentation:

```cpp
// @Param: BATT_LOW_VOLT
// @DisplayName: Low battery voltage
// @Description: Battery voltage that triggers low battery failsafe
// @Range: 6.0 18.0
// @Units: V
// @Increment: 0.1
// @User: Standard
// @Safety: Critical - Incorrect values can cause unexpected emergency landings
// @Default: 10.5
// @Calibration: Set 0.5V above ESC low voltage cutoff to ensure controlled landing
// @Failsafe: When triggered, initiates return-to-launch or emergency landing
// @Testing: Verify failsafe activation by gradually reducing parameter value in simulation
// @Dependencies: Must be higher than BATT_CRT_VOLT and ESC cutoff voltage
AP_GROUPINFO("LOW_VOLT", 1, AP_BattMonitor_Params, _low_voltage, 10.5f);
```

### Parameter Documentation Elements

#### Required Elements for All Parameters

- **@Description**: Complete functional description of parameter purpose and behavior
- **@Range**: Valid parameter value range with safety margins
- **@Units**: Physical units (V, A, m, deg, Hz, etc.)  
- **@User**: Access level (Standard, Advanced, Developer)
- **@Default**: Factory default value with justification

#### Safety-Critical Parameter Elements

- **@Safety**: Safety classification and risk description
- **@Failsafe**: Failsafe behavior when parameter causes system failure
- **@Dependencies**: Related parameters and system requirements
- **@Testing**: Verification procedures for parameter changes
- **@Calibration**: Calibration procedures and recommended values

#### Advanced Parameter Elements

```cpp
// @Param: EK3_DRAG_NOISE  
// @DisplayName: Baro height noise
// @Description: Noise associated with drag force observations used by EKF3
// @Range: 0.1 1.0
// @Units: (m/s^2)^2
// @User: Advanced
// @Default: 0.25
// @Algorithm: Used in Extended Kalman Filter drag force measurement update
// @Performance: Lower values increase GPS dependence, higher values reduce wind estimation accuracy
// @Tuning: Decrease if vehicle has very predictable drag characteristics, increase for irregular vehicles
// @Environment: May need adjustment for high altitude (low air density) operations
AP_GROUPINFO("DRAG_NOISE", 22, NavEKF3_Params, _dragObsNoise, 0.25f);
```

## Mermaid Diagram Standards

### Diagram Types and Usage Guidelines

#### Class Relationship Diagrams

Use class diagrams to illustrate inheritance hierarchies and component relationships:

```mermaid
classDiagram
    AP_Vehicle <|-- Copter
    AP_Vehicle <|-- Plane  
    AP_Vehicle <|-- Rover
    
    Copter --> AP_Motors : uses
    Copter --> AC_AttitudeControl : uses
    Copter --> AC_PosControl : uses
    
    AP_Motors <|-- AP_MotorsMatrix
    AP_Motors <|-- AP_MotorsHeli
    AP_Motors <|-- AP_MotorsSingle
    
    class AP_Vehicle {
        +setup()
        +loop()  
        +set_mode(mode) bool
        +get_mode() Mode
        #update_ahrs()
        #read_radio()
    }
    
    class Copter {
        +Mode* flightmode
        +setup()
        +loop()
        +crash_check()
        +motors_output()
    }
    
    class AP_Motors {
        <<abstract>>
        +init()
        +output()
        +armed() bool
        +set_desired_spool_state()
    }
```

#### State Machine Diagrams

Document flight mode transitions and system states:

```mermaid
stateDiagram-v2
    [*] --> Stabilize : System Boot
    
    Stabilize --> AltHold : Altitude Control Enabled
    Stabilize --> Loiter : Position Control Enabled  
    Stabilize --> Auto : Mission Mode Selected
    Stabilize --> RTL : Return to Launch
    Stabilize --> Land : Landing Mode
    
    AltHold --> Stabilize : Manual Override
    AltHold --> Loiter : Position Control Added
    AltHold --> Auto : Mission Start
    AltHold --> RTL : Failsafe Trigger
    AltHold --> Land : Landing Required
    
    Loiter --> Stabilize : Manual Override
    Loiter --> AltHold : Position Control Removed
    Loiter --> Auto : Mission Resume
    Loiter --> RTL : Low Battery
    Loiter --> Land : Emergency Landing
    
    Auto --> RTL : Mission Complete
    Auto --> Land : Mission Landing
    Auto --> Loiter : Mission Pause
    Auto --> Stabilize : Manual Takeover
    
    RTL --> Land : Home Reached
    RTL --> Stabilize : Manual Override
    RTL --> Loiter : RTL Interrupted
    
    Land --> [*] : Landing Complete
    
    note right of Auto : Autonomous mission execution with waypoint navigation
    note right of RTL : Automatic return with configurable RTL_ALT altitude
    note left of Land : Controlled descent with landing detection
```

#### Data Flow Diagrams

Show information flow between system components:

```mermaid
flowchart TD
    subgraph "Sensor Layer"
        IMU[IMU Sensors<br/>8kHz Gyro/Accel] 
        GPS[GPS Receiver<br/>5Hz Position]
        BARO[Barometer<br/>50Hz Altitude]
        MAG[Magnetometer<br/>75Hz Heading]
    end
    
    subgraph "Estimation Layer"  
        EKF[Extended Kalman Filter<br/>State Estimation]
        AHRS[AHRS<br/>Attitude Reference]
    end
    
    subgraph "Control Layer"
        ATTCON[Attitude Controller<br/>400Hz Rate Control]
        POSCON[Position Controller<br/>50Hz Position Loop]
        NAVCON[Navigation Controller<br/>Waypoint Following]
    end
    
    subgraph "Output Layer"
        MOTORS[Motor Mixing<br/>PWM/DShot Output]
        SERVOS[Servo Control<br/>Camera/Gimbal]
    end
    
    IMU --> AHRS
    IMU --> EKF
    GPS --> EKF
    BARO --> EKF  
    MAG --> AHRS
    
    EKF --> POSCON
    AHRS --> ATTCON
    
    NAVCON --> POSCON
    POSCON --> ATTCON
    ATTCON --> MOTORS
    
    POSCON --> SERVOS
    
    style EKF fill:#e1f5fe
    style ATTCON fill:#fff3e0  
    style MOTORS fill:#e8f5e8
```

### Diagram Styling Guidelines

#### Color Coding Standards

- **Data Sources**: Light blue (`#e1f5fe`)
- **Processing/Control**: Light orange (`#fff3e0`)  
- **Outputs/Actions**: Light green (`#e8f5e8`)
- **Safety/Critical**: Light red (`#ffebee`)
- **Configuration**: Light purple (`#f3e5f5`)

#### Node Naming Conventions

- **Classes**: PascalCase (`AP_Motors`, `AC_AttitudeControl`)
- **Functions**: snake_case (`update_attitude`, `calculate_motor_output`)
- **States**: UPPER_CASE (`STABILIZE`, `AUTO_TAKEOFF`)
- **Data**: Descriptive labels with units (`Position (m)`, `Attitude (deg)`)

## Safety-Critical Documentation Requirements

### Mandatory Safety Documentation

All safety-critical code must include comprehensive failure mode analysis and recovery procedures:

#### Failure Mode Documentation Template

```cpp
/**
 * SAFETY-CRITICAL FUNCTION: Battery Monitoring and Protection
 * 
 * FAILURE MODES ANALYSIS:
 * 
 * 1. VOLTAGE SENSOR FAILURE
 *    - Symptoms: Erratic voltage readings, sudden voltage drops
 *    - Detection: Compare with secondary voltage source if available
 *    - Recovery: Switch to current-based capacity estimation
 *    - Failsafe: Conservative low voltage threshold activation
 * 
 * 2. CURRENT SENSOR FAILURE  
 *    - Symptoms: Zero current reading during motor operation
 *    - Detection: Compare current vs throttle correlation
 *    - Recovery: Disable current-based failsafe, rely on voltage only
 *    - Failsafe: Reduce flight time estimates, earlier RTL trigger
 * 
 * 3. BATTERY CAPACITY MISCONFIGURATION
 *    - Symptoms: Premature or delayed low battery warnings
 *    - Detection: Historical flight time vs capacity consumption
 *    - Recovery: Dynamic capacity learning algorithm
 *    - Failsafe: Conservative time-based flight limits
 * 
 * RECOVERY PROCEDURES:
 * 1. Sensor validation against physical limits and historical data
 * 2. Graceful degradation with reduced performance margins
 * 3. Multi-stage warnings before critical failsafe activation
 * 4. Emergency landing procedures with minimum safe descent rate
 * 
 * TESTING REQUIREMENTS:
 * - Simulate sensor failures in SITL environment
 * - Verify failsafe activation at configured thresholds
 * - Test recovery behavior after sensor restoration
 * - Validate emergency landing procedures under various conditions
 * 
 * @warning Battery failsafe cannot be disabled during flight
 * @warning Incorrect capacity settings may cause unexpected emergency landings
 * @warning Multiple battery failures may result in immediate forced landing
 */
void battery_failsafe_check();
```

#### Safety Code Annotation Requirements

```cpp
// SAFETY-CRITICAL: Attitude control authority check
if (motors.get_thrust_boost_ratio() > 1.5f) {
    // FAILURE CONDITION: Insufficient control authority
    // RISK: Vehicle may not respond to pilot input
    // RECOVERY: Reduce aggressive maneuvering, initiate controlled descent
    
    gcs().send_text(MAV_SEVERITY_WARNING, "Insufficient control authority");
    
    // MANDATORY: Log safety event for post-flight analysis
    logger.Write_Event(LogEvent::CONTROL_AUTHORITY_INSUFFICIENT);
    
    // SAFETY ACTION: Limit attitude targets to reduce control demand
    attitude_control.limit_angle_to_lean_angle();
}
```

### Safety Review Checklist

Before committing safety-critical code changes:

- [ ] **Failure Mode Analysis**: All failure modes documented with detection and recovery
- [ ] **Safety Warnings**: All @warning tags include specific safety implications  
- [ ] **Testing Verification**: SITL test cases cover failure scenarios
- [ ] **Performance Impact**: Real-time constraints verified under failure conditions
- [ ] **Rollback Procedures**: Safe fallback behavior documented and tested
- [ ] **Logging Requirements**: Critical events logged for analysis
- [ ] **Documentation Review**: Technical accuracy verified by subject matter expert

## Documentation Quality Standards

### Review Process Requirements

#### Peer Review Checklist

- [ ] **Accuracy**: Technical content verified against implementation
- [ ] **Completeness**: All public APIs documented according to standards
- [ ] **Clarity**: Documentation understandable by intended audience
- [ ] **Safety Focus**: Safety implications clearly communicated
- [ ] **Format Compliance**: Doxygen tags and Markdown syntax correct
- [ ] **Diagram Accuracy**: Mermaid diagrams reflect actual system architecture
- [ ] **Parameter Validation**: Parameter documentation matches code constraints

#### Documentation Testing

```bash
# Verify Doxygen generation without errors
doxygen docs/config/libraries 2>&1 | grep -i "warning\|error"

# Check Markdown syntax and link validity  
markdownlint docs/**/*.md

# Verify Mermaid diagram syntax
mmdc --input docs/diagrams/ --theme neutral --backgroundColor white
```

### Maintenance and Updates

#### Documentation Lifecycle Management

- **Code Changes**: Documentation updates required for all API modifications
- **Parameter Changes**: Parameter documentation must be updated simultaneously with code
- **Architecture Changes**: Module README files updated to reflect structural changes
- **Safety Updates**: Safety-critical documentation requires expert review before merge

#### Version Control Integration

```bash
# Pre-commit hook for documentation validation
#!/bin/bash
# Check for undocumented public functions
undocumented=$(grep -r "^[[:space:]]*\(public\|virtual\).*(" libraries/ | 
               grep -v "//\|/\*\*" | wc -l)
if [ $undocumented -gt 0 ]; then
    echo "Error: $undocumented undocumented public functions found"
    exit 1
fi

# Validate parameter documentation completeness
python Tools/scripts/check_param_docs.py
```

## Tools and Automation

### Documentation Generation Pipeline

#### Automated Documentation Build

```yaml
# GitHub Actions workflow for documentation generation
name: Documentation Build
on: [push, pull_request]

jobs:
  docs:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v3
        with:
          submodules: recursive
          
      - name: Install Dependencies
        run: |
          sudo apt-get update
          sudo apt-get install -y doxygen graphviz
          
      - name: Generate API Documentation  
        run: |
          cd docs
          doxygen config/libraries
          
      - name: Validate Documentation
        run: |
          python Tools/scripts/validate_docs.py
          
      - name: Deploy Documentation
        if: github.ref == 'refs/heads/master'
        run: |
          rsync -av docs/html/ docs-server:/var/www/api/
```

#### Documentation Quality Metrics

```python
#!/usr/bin/env python3
"""
Documentation quality analysis tool
Generates metrics for documentation coverage and quality
"""

import re
import os
from pathlib import Path

class DocAnalyzer:
    def __init__(self, source_dir):
        self.source_dir = Path(source_dir)
        self.metrics = {
            'total_functions': 0,
            'documented_functions': 0, 
            'safety_critical': 0,
            'safety_documented': 0,
            'param_total': 0,
            'param_documented': 0
        }
    
    def analyze_file(self, filepath):
        """Analyze single C++ file for documentation coverage"""
        with open(filepath, 'r') as f:
            content = f.read()
            
        # Count public functions
        public_funcs = re.findall(r'^\s*(?:virtual\s+)?(?:static\s+)?(?:\w+\s+)*\w+\s*\([^)]*\)\s*(?:const\s*)?(?:override\s*)?;', 
                                content, re.MULTILINE)
        self.metrics['total_functions'] += len(public_funcs)
        
        # Count documented functions (preceding /** comment)
        doc_funcs = re.findall(r'/\*\*.*?\*/\s*(?:virtual\s+)?(?:static\s+)?(?:\w+\s+)*\w+\s*\([^)]*\)\s*(?:const\s*)?(?:override\s*)?;', 
                             content, re.DOTALL)
        self.metrics['documented_functions'] += len(doc_funcs)
        
        # Analyze safety-critical annotations
        safety_funcs = re.findall(r'(?:SAFETY|@warning|CRITICAL|FAILSAFE)', content, re.IGNORECASE)
        self.metrics['safety_critical'] += len(safety_funcs)
        
    def generate_report(self):
        """Generate documentation quality report"""
        coverage = (self.metrics['documented_functions'] / 
                   max(self.metrics['total_functions'], 1)) * 100
        
        print(f"Documentation Coverage Report")
        print(f"============================")
        print(f"Function Coverage: {coverage:.1f}% ({self.metrics['documented_functions']}/{self.metrics['total_functions']})")
        print(f"Safety Annotations: {self.metrics['safety_critical']}")
        
        if coverage < 85:
            print("WARNING: Documentation coverage below target (85%)")
            return False
        return True

if __name__ == "__main__":
    analyzer = DocAnalyzer("libraries/")
    
    # Analyze all C++ headers
    for header_file in analyzer.source_dir.rglob("*.h"):
        analyzer.analyze_file(header_file)
        
    success = analyzer.generate_report()
    exit(0 if success else 1)
```

## Conclusion

This documentation style guide establishes comprehensive standards for the ArduPilot project that prioritize safety, clarity, and maintainability. By following these guidelines, contributors ensure that ArduPilot's complex autonomous vehicle control systems remain accessible to developers while maintaining the rigorous documentation standards required for safety-critical applications.

The documentation standards support ArduPilot's mission to provide reliable, well-understood autonomous vehicle control software that serves over 1 million installations worldwide. Consistent application of these standards enables efficient collaboration, reduces onboarding time for new contributors, and supports the continued evolution of the world's most capable open-source autopilot system.

Key principles emphasized throughout this guide:

- **Safety First**: Comprehensive documentation of all safety-critical code paths
- **Completeness**: 100% coverage of public APIs and safety systems
- **Clarity**: Clear, unambiguous documentation accessible to the intended audience  
- **Consistency**: Standardized formats and conventions across all modules
- **Maintainability**: Documentation that evolves with the codebase

Regular adherence to these standards ensures that ArduPilot continues to set the benchmark for open-source autonomous vehicle software documentation and developer experience.