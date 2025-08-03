# ArduSub Control Systems API Reference

## Overview

The ArduSub control systems provide comprehensive underwater vehicle control capabilities including actuator management, 6DOF motor control, attitude stabilization, and position control. This API documentation covers the complete control interface for submarine operations with safety-critical underwater-specific constraints.

## Architecture

```mermaid
graph TB
    subgraph "Control System Architecture"
        A[Pilot Input] --> B[Attitude Control]
        A --> C[Position Control]
        B --> D[Motor Mixing]
        C --> D
        D --> E[6DOF Motors]
        
        F[Mission Commands] --> C
        G[Failsafe Systems] --> H[Emergency Control]
        H --> D
        
        I[Actuators] --> J[Servo/PWM Outputs]
        K[Manual Control] --> I
    end
```

The ArduSub control architecture implements a hierarchical control system optimized for underwater vehicle dynamics, providing precise 6-degree-of-freedom control with submarine-specific safety mechanisms.

---

## Actuators Class

### Overview

The `Actuators` class manages external servo-controlled actuators for ArduSub operations, providing manual control and automated positioning capabilities for auxiliary equipment such as manipulator arms, cameras, and sampling devices.

**Source: ArduSub/actuators.h, ArduSub/actuators.cpp**

### Class Definition

```cpp
class Actuators {
public:
    /**
     * @brief Initialize the actuator system
     * 
     * @details Sets up actuator parameters and establishes initial positions
     *          for all configured actuator channels. Called during system
     *          initialization to prepare actuators for operation.
     * 
     * @note This function must be called before any actuator control operations
     * @warning Actuators will not respond to commands until initialization is complete
     */
    void initialize_actuators();

    /**
     * @brief Increase selected actuator position by configured increment
     * 
     * @details Increments the specified actuator position by its configured
     *          step size. Position changes are subject to safety limits and
     *          rate limiting to prevent mechanical damage.
     * 
     * @param[in] actuator_id Actuator channel ID (0-5 for channels 1-6)
     * 
     * @return true if actuator command was accepted and executed
     * @return false if actuator_id is invalid or safety limits prevent operation
     * 
     * @note Position increments are configurable via ACTUATOR_INCREMENT parameters
     * @warning Exceeding maximum position limits will be automatically constrained
     * 
     * @see decrease_actuator()
     * @see set_actuator_position()
     */
    bool increase_actuator(uint8_t actuator_id);

    /**
     * @brief Decrease selected actuator position by configured increment
     * 
     * @details Decrements the specified actuator position by its configured
     *          step size. Position changes are subject to safety limits and
     *          rate limiting to prevent mechanical damage.
     * 
     * @param[in] actuator_id Actuator channel ID (0-5 for channels 1-6)
     * 
     * @return true if actuator command was accepted and executed
     * @return false if actuator_id is invalid or safety limits prevent operation
     * 
     * @note Position decrements are configurable via ACTUATOR_INCREMENT parameters
     * @warning Falling below minimum position limits will be automatically constrained
     * 
     * @see increase_actuator()
     * @see set_actuator_position()
     */
    bool decrease_actuator(uint8_t actuator_id);

    /**
     * @brief Set actuator to specific position
     * 
     * @details Commands the specified actuator to move to an absolute position
     *          within its configured range. Position is specified in PWM
     *          microseconds and is validated against safety limits.
     * 
     * @param[in] actuator_id Actuator channel ID (0-5 for channels 1-6)
     * @param[in] position_pwm Desired position in PWM microseconds (1000-2000)
     * 
     * @return true if position command was accepted and executed
     * @return false if parameters are invalid or safety limits prevent operation
     * 
     * @note Position values are typically 1000-2000 microseconds for servo compatibility
     * @warning Invalid position values are automatically constrained to safe limits
     * 
     * @see get_actuator_position()
     * @see is_actuator_position_valid()
     */
    bool set_actuator_position(uint8_t actuator_id, uint16_t position_pwm);

    /**
     * @brief Get current actuator position
     * 
     * @details Returns the current commanded position for the specified actuator
     *          in PWM microseconds. This represents the last commanded position,
     *          not necessarily the actual physical position.
     * 
     * @param[in] actuator_id Actuator channel ID (0-5 for channels 1-6)
     * 
     * @return Current actuator position in PWM microseconds
     * @return 0 if actuator_id is invalid
     * 
     * @note Returned value represents commanded position, actual position may differ
     * @see set_actuator_position()
     */
    uint16_t get_actuator_position(uint8_t actuator_id) const;

    /**
     * @brief Validate actuator position within safe limits
     * 
     * @details Checks if the specified position is within the configured
     *          minimum and maximum limits for the actuator. Used for
     *          safety validation before commanding position changes.
     * 
     * @param[in] actuator_id Actuator channel ID (0-5 for channels 1-6)
     * @param[in] position_pwm Position to validate in PWM microseconds
     * 
     * @return true if position is within safe operating limits
     * @return false if position exceeds limits or actuator_id is invalid
     * 
     * @note Validation includes both mechanical limits and software constraints
     * @warning Positions outside limits may cause mechanical damage
     */
    bool is_actuator_position_valid(uint8_t actuator_id, uint16_t position_pwm) const;

private:
    /// Actuator position increment values for each channel
    AP_Int16 actuator_increment[6];
    
    /// Current commanded positions for all actuator channels
    uint16_t actuator_positions[6];
    
    /// Minimum safe position limits for each actuator
    static constexpr uint16_t ACTUATOR_MIN_PWM = 1000;
    
    /// Maximum safe position limits for each actuator
    static constexpr uint16_t ACTUATOR_MAX_PWM = 2000;
    
    /// Default position increment step size
    static constexpr int16_t DEFAULT_INCREMENT = 50;
};
```

### Parameters

| Parameter | Type | Range | Default | Description |
|-----------|------|-------|---------|-------------|
| `ACTUATOR1_INCREMENT` | AP_Int16 | 1-500 | 50 | Position increment for actuator channel 1 (PWM μs) |
| `ACTUATOR2_INCREMENT` | AP_Int16 | 1-500 | 50 | Position increment for actuator channel 2 (PWM μs) |
| `ACTUATOR3_INCREMENT` | AP_Int16 | 1-500 | 50 | Position increment for actuator channel 3 (PWM μs) |
| `ACTUATOR4_INCREMENT` | AP_Int16 | 1-500 | 50 | Position increment for actuator channel 4 (PWM μs) |
| `ACTUATOR5_INCREMENT` | AP_Int16 | 1-500 | 50 | Position increment for actuator channel 5 (PWM μs) |
| `ACTUATOR6_INCREMENT` | AP_Int16 | 1-500 | 50 | Position increment for actuator channel 6 (PWM μs) |

### Usage Examples

#### Basic Actuator Control

```cpp
// Initialize actuator system
sub.actuators.initialize_actuators();

// Increase actuator 1 position by configured increment
if (sub.actuators.increase_actuator(0)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Actuator 1 increased");
} else {
    gcs().send_text(MAV_SEVERITY_WARNING, "Actuator 1 at limit");
}

// Set actuator 2 to specific position
uint16_t target_position = 1500; // Center position
if (sub.actuators.set_actuator_position(1, target_position)) {
    gcs().send_text(MAV_SEVERITY_INFO, "Actuator 2 positioned");
}
```

#### Position Validation and Safety

```cpp
// Validate position before commanding
uint8_t actuator_id = 2;
uint16_t desired_position = 1800;

if (sub.actuators.is_actuator_position_valid(actuator_id, desired_position)) {
    sub.actuators.set_actuator_position(actuator_id, desired_position);
    gcs().send_text(MAV_SEVERITY_INFO, "Safe position commanded");
} else {
    gcs().send_text(MAV_SEVERITY_WARNING, "Position exceeds safe limits");
}

// Get current position for monitoring
uint16_t current_pos = sub.actuators.get_actuator_position(actuator_id);
gcs().send_text(MAV_SEVERITY_INFO, "Current position: %u", current_pos);
```

### Safety Considerations

**⚠️ Critical Safety Warnings:**

- **Mechanical Limits**: Actuator positions are constrained to 1000-2000μs PWM range to prevent servo damage
- **Rate Limiting**: Rapid position changes may be rate-limited to prevent mechanical stress
- **Emergency Stop**: All actuator movement ceases during critical failsafe conditions
- **Power Management**: High-torque actuators may be disabled during low battery conditions

---

## 6DOF Motor Control System

### Overview

The ArduSub motor control system implements 6-degree-of-freedom (6DOF) thrust vectoring for underwater vehicles using the `AP_Motors6DOF` framework. This system provides precise control over translation (surge, sway, heave) and rotation (roll, pitch, yaw) motions.

**Source: ArduSub/motors.cpp, AP_Motors library integration**

### Core Motor Functions

```cpp
/**
 * @brief Initialize 6DOF motor system for underwater operation
 * 
 * @details Configures motor mixing matrices, ESC protocols, and safety
 *          parameters for 6DOF underwater vehicle control. Establishes
 *          communication with electronic speed controllers and validates
 *          motor configuration.
 * 
 * @note Called during system initialization to prepare motors for operation
 * @warning Motors will not respond until initialization is complete and armed
 * 
 * @see motors_output()
 * @see enable_motor_output()
 */
void init_motors();

/**
 * @brief Output motor commands to ESCs
 * 
 * @details Sends computed motor commands to electronic speed controllers
 *          based on attitude and position control demands. Includes safety
 *          interlocks, arming checks, and emergency stop capabilities.
 * 
 * @note Called at main loop rate (400Hz) for precise motor control
 * @warning Motor output is disabled when vehicle is disarmed or in failsafe
 * 
 * @see set_desired_spool_state()
 * @see get_motor_test_output()
 */
void motors_output();

/**
 * @brief Enable motor output after safety checks
 * 
 * @details Enables motor output to ESCs after verifying all safety
 *          conditions are met. Includes arming state validation,
 *          failsafe status checks, and motor test completion.
 * 
 * @return true if motor output was successfully enabled
 * @return false if safety conditions prevent motor operation
 * 
 * @note Motor output remains disabled until explicitly enabled
 * @warning Enabling motors bypasses some safety interlocks - use with caution
 * 
 * @see motors_output()
 */
bool enable_motor_output();

/**
 * @brief Set motor spool state for controlled startup/shutdown
 * 
 * @details Controls motor spool-up behavior to prevent sudden thrust
 *          changes that could destabilize the vehicle. Implements
 *          gradual motor acceleration and deceleration.
 * 
 * @param[in] spool_state Desired motor spool state from AP_Motors enum
 * 
 * Valid spool states:
 * - SHUT_DOWN: Motors stopped and ESCs disarmed
 * - GROUND_IDLE: Motors at minimum thrust, ESCs armed
 * - SPOOLING_UP: Gradual thrust increase to operational level
 * - THROTTLE_UNLIMITED: Full thrust authority available
 * - SPOOLING_DOWN: Gradual thrust decrease for safe shutdown
 * 
 * @note Spool state transitions are managed automatically during arming/disarming
 * @warning Incorrect spool state may cause unexpected vehicle behavior
 * 
 * @see get_spool_state()
 */
void set_desired_spool_state(AP_Motors::spool_state spool_state);

/**
 * @brief Perform motor test sequence
 * 
 * @details Executes individual motor testing for diagnostic purposes.
 *          Motors are tested sequentially at specified thrust levels
 *          to verify proper operation and thrust direction.
 * 
 * @param[in] motor_num Motor number to test (1-8 depending on configuration)
 * @param[in] thrust_pct Thrust percentage for test (0-100%)
 * @param[in] timeout_ms Test duration in milliseconds
 * 
 * @return true if motor test was successfully initiated
 * @return false if test parameters are invalid or system not ready
 * 
 * @note Vehicle must be disarmed and in stable condition for motor testing
 * @warning Motor testing produces actual thrust - secure vehicle before testing
 * 
 * @see init_motor_test()
 * @see verify_motor_test()
 */
bool motor_test_output(uint8_t motor_num, uint8_t thrust_pct, uint32_t timeout_ms);
```

### Motor Mixing and Translation

```cpp
/**
 * @brief Translate navigation outputs to motor commands
 * 
 * @details Converts navigation controller outputs (forward/back, left/right)
 *          to individual motor thrust commands using the configured motor
 *          mixing matrix. Accounts for vehicle frame configuration and
 *          motor arrangement.
 * 
 * @param[out] lateral_out Lateral (left/right) thrust component (-1.0 to 1.0)
 * @param[out] forward_out Forward (front/back) thrust component (-1.0 to 1.0)
 * 
 * @note Output values are normalized thrust demands for motor mixing
 * @see translate_pos_control_rp()
 * @see translate_circle_nav_rp()
 */
void translate_wpnav_rp(float &lateral_out, float &forward_out);

/**
 * @brief Translate position controller outputs to thrust demands
 * 
 * @details Converts AC_PosControl position controller outputs to motor
 *          thrust commands. Integrates with attitude controller to
 *          maintain stable position and orientation simultaneously.
 * 
 * @param[out] lateral_out Lateral thrust demand (-1.0 to 1.0)
 * @param[out] forward_out Forward thrust demand (-1.0 to 1.0)
 * 
 * @note Called by position control modes (PosHold, Auto, Guided)
 * @warning Thrust demands may be limited by battery or thermal constraints
 * 
 * @see AC_PosControl integration
 */
void translate_pos_control_rp(float &lateral_out, float &forward_out);

/**
 * @brief Translate circle navigation outputs to thrust commands
 * 
 * @details Converts AC_Circle navigation controller outputs to motor
 *          thrust commands for circular flight patterns. Provides
 *          smooth coordinated turns with configurable radius and speed.
 * 
 * @param[out] lateral_out Lateral thrust for circle navigation (-1.0 to 1.0)
 * @param[out] forward_out Forward thrust for circle navigation (-1.0 to 1.0)
 * 
 * @note Used specifically for Circle flight mode operations
 * @see ModeCircle implementation
 */
void translate_circle_nav_rp(float &lateral_out, float &forward_out);
```

### Motor Safety and Diagnostics

```cpp
/**
 * @brief Initialize motor test sequence
 * 
 * @details Prepares the motor test system by validating vehicle state,
 *          checking safety conditions, and configuring test parameters.
 *          Must be called before individual motor testing.
 * 
 * @return true if motor test initialization successful
 * @return false if safety conditions prevent motor testing
 * 
 * @note Vehicle must be disarmed and on surface for motor testing
 * @warning Motor testing bypasses some safety systems - use with extreme caution
 * 
 * @see motor_test_output()
 * @see verify_motor_test()
 */
bool init_motor_test();

/**
 * @brief Verify motor test completion and safety
 * 
 * @details Monitors motor test progress and validates that test parameters
 *          remain within safe limits. Automatically terminates tests that
 *          exceed time limits or violate safety constraints.
 * 
 * @return true if motor test completed successfully
 * @return false if test failed or was terminated for safety reasons
 * 
 * @note Continuously monitors test progress until completion or timeout
 * @warning Test termination may indicate motor or ESC malfunction
 * 
 * @see init_motor_test()
 * @see motor_test_output()
 */
bool verify_motor_test();

/**
 * @brief Handle MAVLink motor test commands
 * 
 * @details Processes MAVLink DO_MOTOR_TEST commands from ground control
 *          stations. Validates command parameters and initiates motor
 *          testing with appropriate safety checks.
 * 
 * @param[in] command MAVLink command structure with motor test parameters
 * 
 * @return true if motor test command was accepted and executed
 * @return false if command parameters are invalid or safety conditions not met
 * 
 * @note Command parameters include motor number, thrust level, and duration
 * @warning Invalid commands are rejected and logged for safety analysis
 * 
 * @see MAVLink DO_MOTOR_TEST command specification
 */
bool handle_do_motor_test(mavlink_command_int_t command);
```

### Usage Examples

#### Basic Motor Control

```cpp
// Initialize motor system during startup
sub.init_motors();

// Enable motor output after arming
if (sub.arming.is_armed()) {
    sub.enable_motor_output();
    sub.set_desired_spool_state(AP_Motors::THROTTLE_UNLIMITED);
}

// Output motor commands (called at 400Hz in main loop)
sub.motors_output();
```

#### Motor Testing Sequence

```cpp
// Initialize motor test system
if (sub.init_motor_test()) {
    // Test motor 1 at 25% thrust for 3 seconds
    if (sub.motor_test_output(1, 25, 3000)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Motor 1 test started");
        
        // Monitor test progress
        while (!sub.verify_motor_test()) {
            // Test running, continue monitoring
            hal.scheduler->delay(100);
        }
        
        gcs().send_text(MAV_SEVERITY_INFO, "Motor 1 test completed");
    }
}
```

### Motor Configuration Parameters

| Parameter | Range | Default | Description |
|-----------|-------|---------|-------------|
| `MOT_1_DIRECTION` | -1,1 | 1 | Motor 1 rotation direction |
| `MOT_PWM_MIN` | 1000-1300 | 1100 | Minimum PWM output (μs) |
| `MOT_PWM_MAX` | 1700-2000 | 1900 | Maximum PWM output (μs) |
| `MOT_SPIN_ARMED` | 0-500 | 100 | Motor spin rate when armed but not flying |
| `MOT_THST_EXPO` | -0.8-0.8 | 0.0 | Motor thrust curve exponential factor |
| `MOT_THST_HOVER` | 0.2-0.8 | 0.5 | Hover throttle percentage |

---

## Attitude Control Integration

### Overview

The ArduSub attitude control integrates with the AC_AttitudeControl_Sub library to provide precise underwater vehicle stabilization. The system processes pilot inputs and converts them to desired lean angles and rotation rates suitable for underwater dynamics.

**Source: ArduSub/Attitude.cpp, AC_AttitudeControl_Sub integration**

### Pilot Input Processing

```cpp
/**
 * @brief Convert pilot stick inputs to desired lean angles
 * 
 * @details Processes pilot roll and pitch inputs to generate desired lean
 *          angles for the attitude controller. Applies input scaling,
 *          exponential curves, and angle limits appropriate for underwater
 *          vehicle dynamics.
 * 
 * @param[in]  roll_in     Raw pilot roll input (-4500 to 4500 centidegrees)
 * @param[in]  pitch_in    Raw pilot pitch input (-4500 to 4500 centidegrees)
 * @param[out] roll_out    Desired roll angle in centidegrees
 * @param[out] pitch_out   Desired pitch angle in centidegrees
 * @param[in]  angle_max   Maximum lean angle limit in centidegrees
 * 
 * @note Input scaling accounts for underwater vehicle response characteristics
 * @warning Angle limits prevent excessive lean angles that could cause instability
 * 
 * @see get_pilot_desired_yaw_rate()
 * @see AC_AttitudeControl_Sub::input_to_angle()
 */
void get_pilot_desired_lean_angles(float roll_in, float pitch_in, 
                                  float &roll_out, float &pitch_out, 
                                  float angle_max);

/**
 * @brief Convert pilot yaw input to desired yaw rate
 * 
 * @details Processes pilot yaw stick input to generate desired yaw rate
 *          for the attitude controller. Applies rate scaling and
 *          smoothing appropriate for underwater maneuvering.
 * 
 * @param[in] stick_angle Raw pilot yaw input (-4500 to 4500 centidegrees)
 * 
 * @return Desired yaw rate in degrees per second
 * 
 * @note Yaw rate scaling optimized for underwater vehicle response
 * @see get_pilot_desired_lean_angles()
 */
float get_pilot_desired_yaw_rate(int16_t stick_angle) const;

/**
 * @brief Convert pilot throttle input to desired climb rate
 * 
 * @details Processes pilot throttle/depth input to generate desired
 *          vertical velocity for depth control. Includes deadband
 *          processing and rate limiting for smooth depth changes.
 * 
 * @param[in] throttle_control Normalized pilot throttle input (-1.0 to 1.0)
 * 
 * @return Desired climb rate in cm/s (positive = up, negative = down)
 * 
 * @note Climb rate limits prevent rapid depth changes in underwater environment
 * @warning Excessive climb rates may cause surface breach or bottom impact
 * 
 * @see get_pilot_speed_dn()
 */
float get_pilot_desired_climb_rate(float throttle_control);

/**
 * @brief Convert pilot lateral input to desired horizontal rate
 * 
 * @details Processes pilot lateral control inputs (forward/back, left/right)
 *          to generate desired horizontal velocity for position control.
 *          Includes input smoothing and rate limiting.
 * 
 * @param[in] channel RC channel containing pilot input
 * 
 * @return Desired horizontal rate in cm/s
 * 
 * @note Horizontal rate limits account for underwater drag characteristics
 * @see translate_pos_control_rp()
 */
float get_pilot_desired_horizontal_rate(RC_Channel *channel) const;
```

### Frame Coordinate Transformations

```cpp
/**
 * @brief Rotate body-frame vectors to North-East frame
 * 
 * @details Transforms body-frame control inputs to earth-frame coordinates
 *          for navigation and position control. Accounts for current
 *          vehicle heading and attitude.
 * 
 * @param[in,out] x Forward/back component (body frame input, NE frame output)
 * @param[in,out] y Left/right component (body frame input, NE frame output)
 * 
 * @note Transformation uses current AHRS heading estimate
 * @warning Compass errors will affect coordinate transformation accuracy
 * 
 * @see AP_AHRS integration
 */
void rotate_body_frame_to_NE(float &x, float &y);

/**
 * @brief Calculate smoothing gain for control inputs
 * 
 * @details Computes adaptive smoothing gain based on vehicle dynamics
 *          and current operational conditions. Used to smooth pilot
 *          inputs and reduce oscillations in attitude control.
 * 
 * @return Smoothing gain factor (0.0 to 1.0)
 * 
 * @note Higher gains provide more smoothing but reduce responsiveness
 * @see Input filtering and smoothing algorithms
 */
float get_smoothing_gain();
```

### Attitude Control Integration

```cpp
/**
 * @brief Run attitude control rate loops
 * 
 * @details Executes the attitude controller rate loops at high frequency
 *          (400Hz) to maintain stable vehicle attitude. Integrates with
 *          AC_AttitudeControl_Sub for underwater-specific control laws.
 * 
 * @note Called from main control loop at 400Hz for precise attitude control
 * @warning Rate loop timing is critical for stability - avoid blocking operations
 * 
 * @see AC_AttitudeControl_Sub::rate_controller_run()
 */
void run_rate_controller();

/**
 * @brief Process attitude control at 50Hz rate
 * 
 * @details Updates attitude controller setpoints and monitors attitude
 *          control performance. Handles attitude mode transitions and
 *          integrates pilot inputs with autonomous attitude commands.
 * 
 * @note Called at 50Hz for attitude control coordination
 * @see fifty_hz_loop()
 */
void attitude_control_50hz();
```

### Usage Examples

#### Pilot Input Processing

```cpp
// Process pilot inputs for attitude control
float roll_input = channel_roll->get_control_in();    // -4500 to 4500
float pitch_input = channel_pitch->get_control_in();  // -4500 to 4500
float yaw_input = channel_yaw->get_control_in();      // -4500 to 4500

float desired_roll, desired_pitch;
float max_angle = 4500.0f; // 45 degrees max lean

// Convert stick inputs to desired lean angles
sub.get_pilot_desired_lean_angles(roll_input, pitch_input, 
                                 desired_roll, desired_pitch, 
                                 max_angle);

// Get desired yaw rate
float desired_yaw_rate = sub.get_pilot_desired_yaw_rate(yaw_input);

// Send to attitude controller
attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw(
    desired_roll, desired_pitch, desired_yaw_rate);
```

#### Depth Control Integration

```cpp
// Process pilot throttle for depth control
float throttle_control = channel_throttle->get_control_in_zero_dz() / 1000.0f;
float desired_climb_rate = sub.get_pilot_desired_climb_rate(throttle_control);

// Apply to position controller
pos_control->set_desired_velocity_z(desired_climb_rate);

// Monitor depth limits
if (desired_climb_rate > 0 && sub.ap.at_surface) {
    gcs().send_text(MAV_SEVERITY_WARNING, "Surface detected - limiting ascent");
    desired_climb_rate = 0;
}
```

### Attitude Control Parameters

| Parameter | Range | Default | Description |
|-----------|-------|---------|-------------|
| `ANGLE_MAX` | 1000-8000 | 4500 | Maximum lean angle in centidegrees |
| `ACRO_YAW_P` | 0.5-10.0 | 4.5 | Acro mode yaw rate P gain |
| `PILOT_Y_RATE` | 10-360 | 90 | Maximum pilot yaw rate (deg/s) |
| `PILOT_SPEED_UP` | 50-500 | 150 | Maximum pilot ascent rate (cm/s) |
| `PILOT_SPEED_DN` | 50-500 | 150 | Maximum pilot descent rate (cm/s) |

---

## Position Control Integration

### Overview

ArduSub integrates with the AC_PosControl library to provide precise underwater position holding and navigation capabilities. The position control system manages 3D position and velocity control with underwater-specific adaptations for buoyancy and current compensation.

### Position Control Interface

```cpp
/**
 * @brief Initialize position control system
 * 
 * @details Sets up 3D position controller with underwater-specific parameters
 *          including depth control, horizontal position holding, and velocity
 *          control for navigation modes.
 * 
 * @note Called during system initialization after EKF initialization
 * @see AC_PosControl integration
 */
void init_pos_control();

/**
 * @brief Update position control at 400Hz
 * 
 * @details Runs position control loops at high frequency for precise
 *          3D position and velocity control. Integrates with attitude
 *          controller to maintain stable position and orientation.
 * 
 * @note Critical timing loop - must maintain 400Hz execution rate
 * @warning Position control performance degrades with timing variations
 * 
 * @see run_rate_controller()
 */
void update_pos_control();

/**
 * @brief Set position control target
 * 
 * @details Commands position controller to navigate to specified 3D
 *          position with optional velocity and acceleration limits.
 *          Used by autonomous navigation modes.
 * 
 * @param[in] target_pos Target position in NED frame (cm)
 * @param[in] use_yaw True to control yaw during navigation
 * @param[in] yaw_cd Target yaw in centidegrees (if use_yaw is true)
 * 
 * @note Position targets are specified in North-East-Down coordinate frame
 * @warning Large position changes may be rate-limited for safety
 * 
 * @see AC_PosControl::set_pos_target()
 */
void set_pos_target(const Vector3f &target_pos, bool use_yaw = false, float yaw_cd = 0);
```

### Depth Control Specialization

```cpp
/**
 * @brief Control vehicle depth with surface/bottom detection
 * 
 * @details Manages vertical position control with special handling for
 *          surface and bottom boundaries. Includes leak detection
 *          integration and emergency surface procedures.
 * 
 * @param[in] target_depth_cm Target depth below surface in centimeters
 * @param[in] surface_tracking True to enable automatic surface following
 * 
 * @return true if depth target was accepted and is being controlled
 * @return false if depth target is unsafe or outside operating limits
 * 
 * @note Depth is measured positive downward from surface
 * @warning Exceeding maximum depth may trigger emergency surface sequence
 * 
 * @see update_surface_and_bottom_detector()
 * @see failsafe_leak_check()
 */
bool control_depth(int32_t target_depth_cm, bool surface_tracking = false);

/**
 * @brief Update surface and bottom detection
 * 
 * @details Monitors rangefinder and pressure sensors to detect proximity
 *          to surface and bottom boundaries. Updates vehicle state flags
 *          and triggers appropriate safety responses.
 * 
 * @note Called continuously during flight to monitor boundaries
 * @warning Surface/bottom detection affects available flight modes
 * 
 * @see set_surfaced()
 * @see set_bottomed()
 */
void update_surface_and_bottom_detector();

/**
 * @brief Get maximum safe descent speed
 * 
 * @details Calculates maximum safe descent rate based on current depth,
 *          bottom proximity, and vehicle configuration. Used to prevent
 *          bottom collisions during descent operations.
 * 
 * @return Maximum safe descent speed in cm/s (positive = down)
 * 
 * @note Descent speed decreases as bottom proximity increases
 * @warning Ignoring descent limits may result in bottom collision
 */
uint16_t get_pilot_speed_dn() const;
```

### Navigation Integration

```cpp
/**
 * @brief Update waypoint navigation
 * 
 * @details Advances waypoint navigation progress and updates position
 *          control targets based on current mission commands. Handles
 *          waypoint arrival detection and mission progression.
 * 
 * @return true if waypoint navigation is progressing normally
 * @return false if navigation errors or mission completion detected
 * 
 * @note Called continuously during Auto mode navigation
 * @see AC_WPNav integration
 */
bool update_wpnav();

/**
 * @brief Check if vehicle position is acceptable for operations
 * 
 * @details Validates that current position estimate is sufficiently
 *          accurate for position control operations. Checks EKF health,
 *          GPS quality, and optical flow status as applicable.
 * 
 * @return true if position estimate is reliable for control
 * @return false if position uncertainty is too high for safe operation
 * 
 * @note Position control modes are disabled if position estimate is poor
 * @warning Poor position estimates may cause unexpected vehicle behavior
 * 
 * @see ekf_position_ok()
 * @see optflow_position_ok()
 */
bool position_ok();
```

### Safety and Failsafe Integration

```cpp
/**
 * @brief Handle position control failsafe conditions
 * 
 * @details Monitors position control system health and triggers appropriate
 *          failsafe responses when position control failures are detected.
 *          Includes EKF failures, sensor dropouts, and control saturation.
 * 
 * @note Called continuously to monitor position control health
 * @warning Position control failures may trigger automatic mode changes
 * 
 * @see failsafe_ekf_check()
 * @see failsafe_sensors_check()
 */
void position_control_failsafe();

/**
 * @brief Emergency surface command for position control
 * 
 * @details Commands immediate ascent to surface when position control
 *          failures or emergency conditions are detected. Overrides
 *          normal depth limits and navigation targets.
 * 
 * @param[in] emergency_rate Ascent rate for emergency surface (cm/s)
 * 
 * @note Used for leak detection and critical system failures
 * @warning Emergency surface may cause rapid ascent - monitor for surface breach
 * 
 * @see do_surface()
 * @see failsafe_leak_check()
 */
void emergency_surface(float emergency_rate = 50.0f);
```

---

## Safety-Critical Control Features

### Underwater-Specific Safety Systems

```cpp
/**
 * @brief Monitor and respond to water leak detection
 * 
 * @details Continuously monitors leak detector sensors and triggers
 *          emergency surface procedures when water ingress is detected.
 *          Includes leak sensor validation and false alarm filtering.
 * 
 * @note Leak detection is a critical safety system for underwater vehicles
 * @warning Leak detection triggers immediate emergency surface sequence
 * 
 * @see AP_LeakDetector integration
 * @see emergency_surface()
 */
void failsafe_leak_check();

/**
 * @brief Monitor internal pressure limits
 * 
 * @details Checks internal pressure sensors to detect hull integrity
 *          issues or environmental seal failures. Triggers warnings
 *          and emergency procedures when limits are exceeded.
 * 
 * @note Internal pressure monitoring protects electronics from water damage
 * @warning Pressure limit violations may indicate imminent flooding
 * 
 * @see failsafe_internal_pressure_check()
 */
void monitor_internal_pressure();

/**
 * @brief Check sensor health for underwater operation
 * 
 * @details Validates critical sensors required for safe underwater
 *          operation including depth sensors, compass, and leak detectors.
 *          Disables affected flight modes when sensors fail.
 * 
 * @note Sensor health directly affects available flight modes
 * @warning Sensor failures may require immediate surface return
 * 
 * @see failsafe_sensors_check()
 */
void check_underwater_sensors();
```

### Emergency Control Procedures

```cpp
/**
 * @brief Execute emergency motor shutdown
 * 
 * @details Immediately stops all motor output and enters safe configuration
 *          when critical failures are detected. Includes ESC disarming
 *          and control surface neutralization.
 * 
 * @param[in] reason Text description of shutdown reason for logging
 * 
 * @note Emergency shutdown may result in loss of attitude control
 * @warning Use only for critical failures where continued operation is unsafe
 * 
 * @see set_neutral_controls()
 */
void emergency_motor_shutdown(const char* reason);

/**
 * @brief Set all controls to neutral positions
 * 
 * @details Commands all control surfaces and actuators to neutral
 *          positions for emergency situations. Disables active control
 *          inputs while maintaining basic safety functions.
 * 
 * @note Neutral controls prevent uncontrolled vehicle behavior
 * @see emergency_motor_shutdown()
 */
void set_neutral_controls();
```

---

## Performance Considerations

### Real-Time Control Requirements

- **Main Control Loop**: 400Hz execution rate for attitude and position control
- **Motor Output**: Deterministic timing with <2.5ms total latency
- **Sensor Processing**: Up to 8kHz IMU data processing for high-bandwidth control
- **Safety Monitoring**: Continuous background monitoring with <100ms response time

### Underwater-Specific Adaptations

- **Buoyancy Compensation**: Automatic neutral buoyancy maintenance
- **Current Rejection**: Position control adapted for underwater current effects  
- **Depth Pressure**: Accurate depth control using pressure sensors
- **Surface/Bottom Detection**: Boundary detection for safe operation limits

### Resource Management

- **Memory Usage**: Static allocation for real-time deterministic behavior
- **CPU Load**: Optimized control algorithms for embedded processor constraints
- **Power Management**: Motor output limiting during low battery conditions
- **Thermal Management**: ESC thermal protection and current limiting

---

## Integration Examples

### Complete Control System Initialization

```cpp
void Sub::init_ardupilot() {
    // Initialize actuator system
    actuators.initialize_actuators();
    
    // Initialize motor and attitude control
    init_motors();
    attitude_control->parameter_sanity_check();
    pos_control->sanity_check_params();
    
    // Setup safety systems
    leak_detector.init();
    arming.init();
    
    // Configure control parameters
    set_mode(Mode::Number::STABILIZE, ModeReason::INITIALISED);
    
    gcs().send_text(MAV_SEVERITY_INFO, "ArduSub control systems initialized");
}
```

### Autonomous Navigation with Safety

```cpp
bool Sub::navigate_to_position(const Vector3f &target_pos) {
    // Validate position control availability
    if (!position_ok()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Position estimate unreliable");
        return false;
    }
    
    // Check underwater safety conditions
    if (failsafe.leak) {
        gcs().send_text(MAV_SEVERITY_ERROR, "Navigation blocked - leak detected");
        emergency_surface();
        return false;
    }
    
    // Set navigation target
    set_pos_target(target_pos, true, get_yaw_cd());
    
    // Monitor navigation progress
    if (pos_control->get_pos_error().length() < 100.0f) { // Within 1m
        gcs().send_text(MAV_SEVERITY_INFO, "Position target reached");
        return true;
    }
    
    return false; // Navigation in progress
}
```

This comprehensive API documentation provides complete coverage of the ArduSub control systems with safety-critical considerations specific to underwater vehicle operations. All public interfaces are documented with detailed parameter descriptions, return values, usage examples, and safety warnings appropriate for autonomous underwater vehicles.