# ArduPilot Rover Control System API Documentation

## Overview

The ArduPilot Rover control system provides a comprehensive API for ground vehicle control, including steering, throttle, motor control, RC input processing, and specialized vehicle configurations. This documentation covers the complete control architecture from RC input processing through actuator output generation.

## Table of Contents

1. [Core Control System Architecture](#core-control-system-architecture)
2. [RC Input Processing](#rc-input-processing)
3. [Steering Control System](#steering-control-system)
4. [Throttle and Motor Control](#throttle-and-motor-control)
5. [Motor Testing and Calibration](#motor-testing-and-calibration)
6. [Actuator Output Generation](#actuator-output-generation)
7. [Vehicle Frame Types and Mixing](#vehicle-frame-types-and-mixing)
8. [Wheel Encoder Integration](#wheel-encoder-integration)
9. [Specialized Vehicle Systems](#specialized-vehicle-systems)
10. [Parameter Tuning and Optimization](#parameter-tuning-and-optimization)
11. [Configuration Examples](#configuration-examples)

## Core Control System Architecture

### Main Control Classes

The Rover control system is built around several key classes that manage vehicle control:

```cpp
class Rover : public AP_Vehicle {
    // Primary control channels
    RC_Channel *channel_steer;        // Steering input channel
    RC_Channel *channel_throttle;     // Throttle input channel
    RC_Channel *channel_lateral;      // Lateral movement (for omnidirectional vehicles)
    RC_Channel *channel_roll;         // Roll control (for balance bots)
    RC_Channel *channel_pitch;        // Pitch control (for balance bots)
    RC_Channel *channel_walking_height; // Height control (for walking robots)
    
    // Motor control system
    AR_Motors::AP_MotorsUGV motors;   // Unified ground vehicle motor system
    
    // Current operating mode
    Mode *control_mode;               // Active flight mode controller
};
```

### Control Flow Architecture

The control system follows a hierarchical approach:

1. **RC Input Processing** (`radio.cpp`, `RC_Channel_Rover.cpp`)
   - Raw PWM input capture and validation
   - Channel mapping and scaling
   - Failsafe detection and handling

2. **Mode-Specific Control Logic** (`mode_*.cpp`)
   - Manual control interpretation
   - Autonomous navigation commands
   - Safety override processing

3. **Motor Mixing and Output** (`Steering.cpp`, `AR_Motors`)
   - Control signal mixing for different frame types
   - PWM/protocol output generation
   - Motor testing and calibration

## RC Input Processing

### RC Channel Management

The `RC_Channel_Rover` and `RC_Channels_Rover` classes extend the base RC functionality:

```cpp
class RC_Channel_Rover : public RC_Channel {
public:
    // Override auxiliary function handling
    void init_aux_function(AUX_FUNC ch_option, AuxSwitchPos) override;
    bool do_aux_function(const AuxFuncTrigger &trigger) override;
    
    // Handle mode switch changes
    void mode_switch_changed(modeswitch_pos_t new_pos) override;
};

class RC_Channels_Rover : public RC_Channels {
public:
    // Failsafe detection
    bool in_rc_failsafe() const override;
    bool has_valid_input() const override;
    
    // Arming channel management
    RC_Channel *get_arming_channel(void) const override;
};
```

### Primary Control Channel Mapping

The system maps RC inputs to vehicle control functions:

```cpp
// Set control channel assignments (from radio.cpp)
void Rover::set_control_channels(void) {
    // Map primary steering channel
    channel_steer = rc().find_channel_for_option(RC_Channel::AUX_FUNC::STEERING);
    if (channel_steer == nullptr) {
        channel_steer = rc().channel(rcmap.roll() - 1);
    }
    
    // Map primary throttle channel  
    channel_throttle = rc().find_channel_for_option(RC_Channel::AUX_FUNC::THROTTLE);
    if (channel_throttle == nullptr) {
        channel_throttle = rc().channel(rcmap.throttle() - 1);
    }
    
    // Map lateral control for omnidirectional vehicles
    channel_lateral = rc().find_channel_for_option(RC_Channel::AUX_FUNC::LATERAL);
    
    // Map balance bot specific controls
    channel_roll = rc().find_channel_for_option(RC_Channel::AUX_FUNC::ROLL);
    channel_pitch = rc().find_channel_for_option(RC_Channel::AUX_FUNC::PITCH);
    channel_walking_height = rc().find_channel_for_option(RC_Channel::AUX_FUNC::WALKING_HEIGHT);
}
```

### RC Input Reading and Processing

```cpp
// Read and process RC inputs (from radio.cpp)
void Rover::read_radio() {
    // Update all RC channels
    rc().read_input();
    
    // Check for mode switch changes
    rc().read_mode_switch();
    
    // Process auxiliary function switches
    rc().read_aux_switches();
    
    // Verify RC input validity
    if (!rc().has_valid_input()) {
        // Handle invalid input condition
        control_mode->handle_rc_loss();
    }
}
```

### Auxiliary Function Processing

The system supports numerous auxiliary functions mapped to RC switches:

```cpp
// Auxiliary function dispatcher (from RC_Channel_Rover.cpp)
bool RC_Channel_Rover::do_aux_function(const AuxFuncTrigger& trigger) {
    switch (trigger.function) {
        case AUX_FUNC::SAVE_WP:
            // Save current position as waypoint
            if (trigger.ch_flag == AuxSwitchPos::HIGH) {
                add_waypoint_for_current_loc();
            }
            return true;
            
        case AUX_FUNC::SAILBOAT_MOTOR_3POS:
            // Control sailboat motor in 3-position mode
            do_aux_function_sailboat_motor_3pos(trigger.ch_flag);
            return true;
            
        case AUX_FUNC::MODE_MANUAL:
        case AUX_FUNC::MODE_HOLD:
        case AUX_FUNC::MODE_AUTO:
        case AUX_FUNC::MODE_STEERING:
        case AUX_FUNC::MODE_LOITER:
        case AUX_FUNC::MODE_GUIDED:
        case AUX_FUNC::MODE_RTL:
            // Handle mode change requests
            Mode* mode = rover.mode_from_mode_num(mode_number_from_aux_func(trigger.function));
            if (mode != nullptr) {
                do_aux_function_change_mode(*mode, trigger.ch_flag);
            }
            return true;
    }
    
    // Delegate to parent class for common functions
    return RC_Channel::do_aux_function(trigger);
}
```

### RC Failsafe Detection

```cpp
// RC failsafe monitoring (from radio.cpp)
void Rover::radio_failsafe_check(uint16_t pwm) {
    // Check if PWM is below failsafe threshold
    bool failed = (pwm < (uint16_t)g.fs_throttle_value);
    
    if (!failed && failsafe.last_valid_rc_ms == 0) {
        // First valid RC input after startup
        failsafe.last_valid_rc_ms = AP_HAL::millis();
        return;
    }
    
    if (failed) {
        // PWM is below threshold - potential failsafe condition
        if (failsafe.last_valid_rc_ms == 0 || 
            (AP_HAL::millis() - failsafe.last_valid_rc_ms) > 1500) {
            // Trigger RC failsafe after 1.5 seconds
            failsafe_trigger(FAILSAFE_EVENT_RC, "RC", true);
        }
    } else {
        // Valid RC input received
        failsafe.last_valid_rc_ms = AP_HAL::millis();
        failsafe_trigger(FAILSAFE_EVENT_RC, "RC", false);
    }
}
```

## Steering Control System

### Servo Output Management

The primary control output function coordinates all actuator outputs:

```cpp
// Main servo output function (from Steering.cpp)
void Rover::set_servos(void) {
    // During motor test, output test values
    if (motor_test) {
        motor_test_output();
        return;
    }
    
    // Normal operation - output calculated control values
    g2.motors.output(guided_mode, G_Dt);
    
    // Additional servo outputs for specialized functions
    servo_channels.set_servo_out_for(SRV_Channel::k_steering, 
                                     constrain_int16(g2.motors.get_steering(), -4500, 4500));
    servo_channels.set_servo_out_for(SRV_Channel::k_throttle, 
                                     constrain_int16(g2.motors.get_throttle(), -100, 100));
    
    // Update all servo outputs
    servo_channels.calc_pwm();
    servo_channels.output_ch_all();
}
```

### Motor System Integration

The `AR_Motors::AP_MotorsUGV` class provides unified motor control:

```cpp
// Motor system interface (accessed through g2.motors)
class AP_MotorsUGV {
public:
    // Primary output function
    void output(bool armed, float ground_speed, float dt);
    
    // Get current control outputs
    float get_steering() const;
    float get_throttle() const;
    float get_lateral() const;
    
    // Set desired outputs (from mode controllers)
    void set_steering(float steering);      // -1.0 to +1.0
    void set_throttle(float throttle);      // -1.0 to +1.0  
    void set_lateral(float lateral);        // -1.0 to +1.0
    
    // Motor configuration
    void set_frame_type(uint8_t frame_type);
    uint8_t get_frame_type() const;
    
    // Safety functions
    void set_estop(bool estop);
    void armed(bool armed);
};
```

## Throttle and Motor Control

### Control Input Scaling

Motor control inputs are processed through a consistent scaling system:

```cpp
// Example from mode controllers - throttle control
void ModeManual::update() {
    // Get pilot throttle input (-1.0 to +1.0)
    float pilot_throttle = rover.channel_throttle->get_control_in_zero_dz() / 1000.0f;
    
    // Apply deadzone and scaling
    if (fabsf(pilot_throttle) < g.throttle_deadzone) {
        pilot_throttle = 0.0f;
    }
    
    // Set motor throttle
    g2.motors.set_throttle(pilot_throttle);
    
    // Get pilot steering input
    float pilot_steering = rover.channel_steer->get_control_in_zero_dz() / 4500.0f;
    
    // Apply deadzone and scaling  
    if (fabsf(pilot_steering) < g.steering_deadzone) {
        pilot_steering = 0.0f;
    }
    
    // Set motor steering
    g2.motors.set_steering(pilot_steering);
}
```

### Motor Output Generation

The motor system handles various output protocols:

```cpp
// Motor output processing (conceptual from AR_Motors)
void AP_MotorsUGV::output(bool armed, float ground_speed, float dt) {
    // Safety check - disarm if requested
    if (!armed) {
        output_disabled();
        return;
    }
    
    // Process control inputs based on frame type
    switch (frame_type) {
        case FRAME_TYPE_SKID_STEER:
            output_skid_steering(ground_speed, dt);
            break;
            
        case FRAME_TYPE_OMNI3:
        case FRAME_TYPE_OMNIX:
            output_omnidirectional(ground_speed, dt);
            break;
            
        case FRAME_TYPE_BALANCEBOT:
            output_balance_bot(ground_speed, dt);
            break;
            
        case FRAME_TYPE_BOAT:
            output_boat(ground_speed, dt);
            break;
            
        default:
            output_regular(ground_speed, dt);
            break;
    }
    
    // Apply safety limits and output to servos
    output_to_servos();
}
```

### Throttle Cruise Learning

The system includes adaptive throttle learning:

```cpp
// Cruise throttle learning (from cruise_learn.cpp)
void Rover::cruise_learn_update() {
    // Only learn in AUTO mode with valid GPS
    if (control_mode != &mode_auto || !ahrs.have_inertial_nav()) {
        return;
    }
    
    // Get current throttle and speed
    float throttle = g2.motors.get_throttle();
    float speed = ground_speed;
    
    // Filter inputs
    cruise_learn.throttle_filt.apply(throttle, 0.02f);
    cruise_learn.speed_filt.apply(speed, 0.02f);
    
    // Update learned cruise parameters
    if (speed > 0.1f && fabsf(throttle) > 0.1f) {
        float throttle_per_speed = throttle / speed;
        g.speed_cruise.set_and_save(cruise_learn.speed_filt.get());
        g.throttle_cruise.set_and_save(cruise_learn.throttle_filt.get());
    }
}
```

## Motor Testing and Calibration

### Motor Test Implementation

The motor test system provides safe individual motor testing:

```cpp
// Motor test command handler (from motor_test.cpp)
MAV_RESULT Rover::mavlink_motor_test_start(const GCS_MAVLINK &gcs_chan, 
                                           AP_MotorsUGV::motor_test_order motor_instance,
                                           uint8_t throttle_type, 
                                           int16_t throttle_value, 
                                           float timeout_sec) {
    // Validate preconditions
    if (!mavlink_motor_test_check(gcs_chan, true, motor_instance, throttle_type, throttle_value)) {
        return MAV_RESULT_FAILED;
    }
    
    // Stop any existing motor test
    motor_test_stop();
    
    // Configure test parameters
    motor_test.motor_instance = motor_instance;
    motor_test.throttle_type = throttle_type;
    motor_test.throttle_value = throttle_value;
    motor_test.timeout_ms = timeout_sec * 1000;
    motor_test.start_ms = AP_HAL::millis();
    
    // Enable motor test mode
    motor_test = true;
    
    return MAV_RESULT_ACCEPTED;
}

// Motor test output generation
void Rover::motor_test_output() {
    // Check for timeout
    if (AP_HAL::millis() - motor_test.start_ms > motor_test.timeout_ms) {
        motor_test_stop();
        return;
    }
    
    // Generate test output based on throttle type
    int16_t pwm_output;
    switch (motor_test.throttle_type) {
        case MOTOR_TEST_THROTTLE_PERCENT:
            // Convert percentage to PWM
            pwm_output = 1500 + (motor_test.throttle_value * 500 / 100);
            break;
            
        case MOTOR_TEST_THROTTLE_PWM:
            // Direct PWM value
            pwm_output = motor_test.throttle_value;
            break;
            
        case MOTOR_TEST_THROTTLE_PILOT:
            // Use current pilot throttle input
            pwm_output = rover.channel_throttle->get_radio_in();
            break;
            
        default:
            motor_test_stop();
            return;
    }
    
    // Output to specified motor
    g2.motors.output_test(motor_test.motor_instance, pwm_output);
}

// Safety checks for motor testing
bool Rover::mavlink_motor_test_check(const GCS_MAVLINK &gcs_chan, 
                                     bool check_rc,
                                     AP_MotorsUGV::motor_test_order motor_instance, 
                                     uint8_t throttle_type, 
                                     int16_t throttle_value) {
    // Vehicle must be disarmed
    if (arming.is_armed()) {
        gcs_chan.send_text(MAV_SEVERITY_CRITICAL, "Motor Test: Vehicle armed");
        return false;
    }
    
    // RC input required if specified
    if (check_rc && !rc().has_valid_input()) {
        gcs_chan.send_text(MAV_SEVERITY_CRITICAL, "Motor Test: RC not found");
        return false;
    }
    
    // Validate motor instance
    if (motor_instance >= AP_MotorsUGV::MOTOR_TEST_LAST) {
        gcs_chan.send_text(MAV_SEVERITY_CRITICAL, "Motor Test: Invalid motor instance");
        return false;
    }
    
    // Validate throttle type and value
    switch (throttle_type) {
        case MOTOR_TEST_THROTTLE_PERCENT:
            if (throttle_value < -100 || throttle_value > 100) {
                gcs_chan.send_text(MAV_SEVERITY_CRITICAL, "Motor Test: Invalid percentage");
                return false;
            }
            break;
            
        case MOTOR_TEST_THROTTLE_PWM:
            if (throttle_value < 1000 || throttle_value > 2000) {
                gcs_chan.send_text(MAV_SEVERITY_CRITICAL, "Motor Test: Invalid PWM");
                return false;
            }
            break;
            
        case MOTOR_TEST_THROTTLE_PILOT:
            // No validation needed for pilot passthrough
            break;
            
        default:
            gcs_chan.send_text(MAV_SEVERITY_CRITICAL, "Motor Test: Invalid throttle type");
            return false;
    }
    
    return true;
}
```

### Motor Calibration Procedures

```cpp
// ESC calibration support
void setup_esc_calibration() {
    // 1. ESC Calibration Mode
    // Set parameter MOT_PWM_TYPE to appropriate ESC protocol
    // Set SERVO_BLH_AUTO = 1 for automatic BLHeli ESC configuration
    
    // 2. Manual PWM Calibration
    // Use motor test with PWM mode:
    // - Send maximum PWM (2000) to all motors
    // - Power cycle ESCs to enter calibration mode  
    // - Send minimum PWM (1000) to complete calibration
    
    // 3. Automated calibration through mission planner
    // Supports automatic calibration for supported ESC types
}
```

## Actuator Output Generation

### Servo Channel Management

The system uses the `SRV_Channels` library for servo output:

```cpp
// Servo channel configuration
enum servo_functions {
    SRV_Channel::k_steering = 26,    // Primary steering output
    SRV_Channel::k_throttle = 19,    // Primary throttle output  
    SRV_Channel::k_lateral = 27,     // Lateral movement output
    SRV_Channel::k_motor1 = 33,      // Individual motor outputs
    SRV_Channel::k_motor2 = 34,
    SRV_Channel::k_motor3 = 35,
    SRV_Channel::k_motor4 = 36,
    SRV_Channel::k_winch = 88,       // Winch control
    SRV_Channel::k_mainsail_sheet = 89, // Sailboat main sail
    SRV_Channel::k_wing_sail_elevator = 90, // Wing sail elevator
};

// Output protocol configuration
void configure_output_protocols() {
    // PWM outputs (default)
    servo_channels.set_output_pwm(SRV_Channel::k_steering, 1500);
    servo_channels.set_output_pwm(SRV_Channel::k_throttle, 1500);
    
    // DShot support for compatible ESCs
    servo_channels.set_dshot_rate(SRV_Channel::k_motor1, 300); // DShot300
    servo_channels.set_dshot_rate(SRV_Channel::k_motor2, 600); // DShot600
    
    // Serial protocols for advanced ESCs
    servo_channels.set_serial_rate(SRV_Channel::k_motor1, 115200);
}
```

### PWM Output Generation

```cpp
// PWM signal generation (conceptual from SRV_Channels)
void output_servo_channels() {
    // Calculate PWM values for each channel
    for (uint8_t i = 0; i < NUM_SERVO_CHANNELS; i++) {
        SRV_Channel* chan = &channels[i];
        
        if (chan->get_function() == SRV_Channel::k_none) {
            continue;
        }
        
        // Get scaled output value (-1.0 to +1.0)  
        float output = chan->get_output_scaled();
        
        // Convert to PWM (1000-2000 μs)
        uint16_t pwm = 1500 + (output * chan->get_output_max());
        
        // Apply limits and safety checks
        pwm = constrain_int16(pwm, chan->get_output_min(), chan->get_output_max());
        
        // Output to hardware
        hal.rcout->write(chan->get_pin(), pwm);
    }
}
```

## Vehicle Frame Types and Mixing

### Supported Frame Types

The rover supports multiple vehicle configurations:

```cpp
enum frame_type {
    FRAME_TYPE_UNDEFINED = 0,    // Undefined frame type
    FRAME_TYPE_ROVER = 1,        // Standard car-like rover
    FRAME_TYPE_BOAT = 2,         // Boat with rudder and throttle
    FRAME_TYPE_BALANCEBOT = 3,   // Two-wheeled balance bot
    FRAME_TYPE_SKID_STEER = 4,   // Skid-steer rover (tank)
    FRAME_TYPE_OMNI3 = 5,        // Omnidirectional 3-wheel
    FRAME_TYPE_OMNIX = 6,        // Omnidirectional X configuration
    FRAME_TYPE_SAILBOAT = 7,     // Sailboat with wind-powered propulsion
    FRAME_TYPE_SAILBOAT_MOTOR = 8, // Motor sailboat
};
```

### Motor Mixing Algorithms

Each frame type implements specific mixing logic:

```cpp
// Skid-steer mixing (tank drive)
void output_skid_steering(float steering, float throttle) {
    // Calculate left and right motor outputs
    float motor_left = throttle + steering;
    float motor_right = throttle - steering;
    
    // Apply limits to prevent saturation
    float max_output = MAX(fabsf(motor_left), fabsf(motor_right));
    if (max_output > 1.0f) {
        motor_left /= max_output;
        motor_right /= max_output;
    }
    
    // Output to motors
    servo_channels.set_servo_out_for(SRV_Channel::k_motor1, motor_left * 1000);
    servo_channels.set_servo_out_for(SRV_Channel::k_motor2, motor_right * 1000);
}

// Omnidirectional 3-wheel mixing
void output_omni3(float steering, float throttle, float lateral) {
    // Calculate motor outputs for 120-degree spacing
    float motor1 = throttle;                                    // Front motor (0°)
    float motor2 = -0.5f * throttle + 0.866f * lateral;       // Left motor (120°) 
    float motor3 = -0.5f * throttle - 0.866f * lateral;       // Right motor (240°)
    
    // Add steering component
    motor1 += steering;
    motor2 += steering;  
    motor3 += steering;
    
    // Normalize outputs
    float max_output = MAX(MAX(fabsf(motor1), fabsf(motor2)), fabsf(motor3));
    if (max_output > 1.0f) {
        motor1 /= max_output;
        motor2 /= max_output;
        motor3 /= max_output;
    }
    
    // Output to motors
    servo_channels.set_servo_out_for(SRV_Channel::k_motor1, motor1 * 1000);
    servo_channels.set_servo_out_for(SRV_Channel::k_motor2, motor2 * 1000);
    servo_channels.set_servo_out_for(SRV_Channel::k_motor3, motor3 * 1000);
}

// Balance bot control
void output_balance_bot(float steering, float throttle, float pitch_control) {
    // Combine throttle and pitch control for balance
    float motor_output = throttle + pitch_control;
    
    // Calculate differential steering
    float motor_left = motor_output + steering;
    float motor_right = motor_output - steering;
    
    // Output to motors
    servo_channels.set_servo_out_for(SRV_Channel::k_motor1, motor_left * 1000);
    servo_channels.set_servo_out_for(SRV_Channel::k_motor2, motor_right * 1000);
}
```

### Frame Type Configuration

```cpp
// Frame type parameter configuration
void configure_frame_type() {
    // Set frame type parameter
    g2.frame_type.set_and_save(FRAME_TYPE_SKID_STEER);
    
    // Configure motors for frame type
    g2.motors.set_frame_type(g2.frame_type.get());
    
    // Set appropriate servo functions
    switch (g2.frame_type.get()) {
        case FRAME_TYPE_ROVER:
            servo_channels.set_function(0, SRV_Channel::k_steering);
            servo_channels.set_function(2, SRV_Channel::k_throttle);
            break;
            
        case FRAME_TYPE_SKID_STEER:
            servo_channels.set_function(0, SRV_Channel::k_motor1);
            servo_channels.set_function(2, SRV_Channel::k_motor2);
            break;
            
        case FRAME_TYPE_OMNI3:
            servo_channels.set_function(0, SRV_Channel::k_motor1);
            servo_channels.set_function(1, SRV_Channel::k_motor2);
            servo_channels.set_function(2, SRV_Channel::k_motor3);
            break;
    }
}
```

## Wheel Encoder Integration

### Wheel Encoder System

The rover supports wheel encoders for odometry and closed-loop control:

```cpp
// Wheel encoder integration (from sensors.cpp)
void Rover::update_wheel_encoder() {
    // Initialize encoder arrays on first run
    if (!wheel_encoder_initialised) {
        for (uint8_t i = 0; i < WHEELENCODER_MAX_INSTANCES; i++) {
            wheel_encoder_last_angle_rad[i] = wheel_encoder.get_delta_angle(i);
            wheel_encoder_last_distance_m[i] = wheel_encoder.get_distance(i);
            wheel_encoder_last_reading_ms[i] = wheel_encoder.get_last_reading_ms(i);
        }
        wheel_encoder_initialised = true;
        return;
    }
    
    // Update each wheel encoder
    for (uint8_t i = 0; i < WHEELENCODER_MAX_INSTANCES; i++) {
        if (!wheel_encoder.enabled(i)) continue;
        
        // Check for new data
        uint32_t reading_ms = wheel_encoder.get_last_reading_ms(i);
        if (reading_ms == wheel_encoder_last_reading_ms[i]) continue;
        
        // Get change in angle since last update
        float delta_angle = wheel_encoder.get_delta_angle(i) - wheel_encoder_last_angle_rad[i];
        float delta_time = (reading_ms - wheel_encoder_last_reading_ms[i]) * 0.001f;
        
        // Calculate wheel speed (rad/s)
        float wheel_rate = delta_angle / delta_time;
        
        // Send to wheel rate controller
        g2.wheel_rate_control.update_wheel_encoder(i, delta_angle, delta_time);
        
        // Update EKF with wheel odometry
        ahrs.writeWheelOdom(delta_angle, delta_time, reading_ms, 
                           wheel_encoder.get_position(i), wheel_encoder.get_radius(i));
        
        // Update tracking variables
        wheel_encoder_last_angle_rad[i] += delta_angle;
        wheel_encoder_last_distance_m[i] = wheel_encoder.get_distance(i);
        wheel_encoder_last_reading_ms[i] = reading_ms;
    }
}
```

### Wheel Rate Control

The system includes closed-loop wheel speed control:

```cpp
// Wheel rate controller interface (from AP_WheelRateControl)
class AP_WheelRateControl {
public:
    // Update wheel encoder measurement
    void update_wheel_encoder(uint8_t instance, float delta_angle, float delta_time);
    
    // Set desired wheel rates
    void set_desired_rate(uint8_t instance, float rate_rads);
    
    // Get motor output for desired rate
    float get_rate_control_output(uint8_t instance, float dt);
    
    // Configuration
    void set_pid_gains(uint8_t instance, float p, float i, float d);
    void set_integrator_limits(uint8_t instance, float imax);
};

// Usage in motor control
void apply_wheel_rate_control() {
    for (uint8_t i = 0; i < WHEELENCODER_MAX_INSTANCES; i++) {
        if (!wheel_encoder.enabled(i)) continue;
        
        // Set desired rate from navigation controller
        float desired_rate = nav_controller.get_desired_wheel_rate(i);
        g2.wheel_rate_control.set_desired_rate(i, desired_rate);
        
        // Get control output
        float control_output = g2.wheel_rate_control.get_rate_control_output(i, G_Dt);
        
        // Apply to motor
        g2.motors.set_wheel_motor_output(i, control_output);
    }
}
```

### Encoder Configuration Parameters

```cpp
// Wheel encoder parameters
WHEEL_ENCODER_ENABLED     // Enable wheel encoder (0=disabled, 1=enabled)
WHEEL_ENCODER_CPR         // Counts per revolution  
WHEEL_ENCODER_RADIUS      // Wheel radius in meters
WHEEL_ENCODER_POS_X       // X position relative to vehicle center
WHEEL_ENCODER_POS_Y       // Y position relative to vehicle center  
WHEEL_ENCODER_POS_Z       // Z position relative to vehicle center

// Wheel rate controller parameters
WRC_RATE_P               // Proportional gain for rate controller
WRC_RATE_I               // Integral gain for rate controller
WRC_RATE_D               // Derivative gain for rate controller
WRC_RATE_IMAX           // Maximum integrator value
WRC_RATE_FLTE           // Error filter frequency
WRC_RATE_FLTD           // Derivative filter frequency
```

## Specialized Vehicle Systems

### Sailboat Control System

The rover includes comprehensive sailboat support:

```cpp
// Sailboat class (from sailboat.h/cpp)
class Sailboat {
public:
    // Wind sensor integration
    void update_wind_sensor();
    float get_true_wind_speed() const;
    float get_true_wind_direction() const;
    float get_apparent_wind_speed() const; 
    float get_apparent_wind_direction() const;
    
    // Sail control
    void set_sail(float sail_angle);
    void update_mainsail();
    void update_wingsail();
    
    // Motor assistance
    void set_motor_assist_speed(float speed);
    bool motor_assist_enabled() const;
    
    // Navigation assistance
    float get_VMG() const;              // Velocity Made Good
    bool tack_enabled() const;
    void start_tack(bool port_tack);
};

// Sailboat wind sensor update
void Sailboat::update_wind_sensor() {
    // Read wind sensor data
    if (rover.wind_vane.enabled()) {
        apparent_wind_dir = rover.wind_vane.get_apparent_wind_direction_rad();
        apparent_wind_speed = rover.wind_vane.get_apparent_wind_speed_ms();
        
        // Calculate true wind from apparent wind and vehicle motion
        Vector2f vehicle_velocity;
        if (rover.ahrs.get_velocity_NE(vehicle_velocity)) {
            // Vector arithmetic to get true wind
            Vector2f apparent_wind = Vector2f(
                apparent_wind_speed * cosf(apparent_wind_dir),
                apparent_wind_speed * sinf(apparent_wind_dir)
            );
            
            Vector2f true_wind = apparent_wind + vehicle_velocity;
            true_wind_speed = true_wind.length();
            true_wind_dir = atan2f(true_wind.y, true_wind.x);
        }
    }
}

// Sail control implementation
void Sailboat::update_mainsail() {
    if (!rover.servo_channels.function_assigned(SRV_Channel::k_mainsail_sheet)) {
        return;
    }
    
    // Calculate optimal sail angle based on wind direction
    float wind_angle = wrap_PI(true_wind_dir - rover.ahrs.yaw);
    float sail_angle;
    
    if (fabsf(wind_angle) < radians(45)) {
        // Dead zone - no sail efficiency
        sail_angle = 0;
    } else if (fabsf(wind_angle) < radians(90)) {
        // Close hauled - tight sail
        sail_angle = radians(15) * sign(wind_angle);
    } else {
        // Broad reach/running - ease sail progressively
        float ease_factor = (fabsf(wind_angle) - radians(90)) / radians(90);
        sail_angle = radians(15 + 60 * ease_factor) * sign(wind_angle);
    }
    
    // Apply sail limits and servo output
    sail_angle = constrain_float(sail_angle, radians(-75), radians(75));
    rover.servo_channels.set_servo_out_for(SRV_Channel::k_mainsail_sheet, 
                                           degrees(sail_angle) * 100);
}
```

### Balance Bot Control

Balance bots require specialized pitch control:

```cpp
// Balance bot pitch control (from balance_bot.cpp)
void Rover::balancebot_pitch_control(float &throttle) {
    if (!is_balancebot()) {
        return;
    }
    
    // Get current pitch angle
    float pitch_angle = ahrs.get_pitch();
    
    // Target pitch from pilot input or navigation
    float target_pitch = 0;
    if (control_mode == &mode_manual || control_mode == &mode_acro) {
        // Pilot controls target pitch directly
        target_pitch = channel_pitch->get_control_in_zero_dz() * 0.01f; // ±45 degrees
    } else {
        // Navigation controller sets target pitch for speed control
        target_pitch = throttle * g2.bal_pitch_max;
    }
    
    // Pitch error
    float pitch_error = target_pitch - pitch_angle;
    
    // PID control for pitch
    float pitch_output = g2.bal_pitch_angle_p.get_p(pitch_error);
    pitch_output += g2.bal_pitch_angle_i.get_i(pitch_error, G_Dt);
    pitch_output += g2.bal_pitch_angle_d.get_d(pitch_error, G_Dt);
    
    // Limit output
    pitch_output = constrain_float(pitch_output, -1.0f, 1.0f);
    
    // Replace throttle with pitch control output
    throttle = pitch_output;
}

// Balance bot detection
bool Rover::is_balancebot() const {
    return g2.frame_type.get() == FRAME_TYPE_BALANCEBOT;
}
```

### Walking Robot Support

The rover supports walking robots with height control:

```cpp
// Walking robot height control
void update_walking_height() {
    if (!rover.channel_walking_height) {
        return;
    }
    
    // Get pilot height input
    float height_input = rover.channel_walking_height->get_control_in_zero_dz() / 1000.0f;
    
    // Map to height range (configurable via parameters)
    float min_height = g2.walk_height_min;
    float max_height = g2.walk_height_max;  
    float target_height = min_height + (height_input + 1.0f) * 0.5f * (max_height - min_height);
    
    // Set servo output for height actuator
    rover.servo_channels.set_servo_out_for(SRV_Channel::k_walking_height, 
                                          target_height * 1000);
}
```

## Parameter Tuning and Optimization

### Core Control Parameters

```cpp
// Primary control parameters from Parameters.h
GROUPED_PARAMETER(speed_cruise, "SPEED_CRUISE", 2.0f);    // Default cruise speed (m/s)
GROUPED_PARAMETER(throttle_cruise, "THR_CRUISE", 50);     // Cruise throttle (%)
GROUPED_PARAMETER(speed_turn_gain, "SPEED_TURN_GAIN", 50); // Speed reduction in turns
GROUPED_PARAMETER(speed_turn_dist, "SPEED_TURN_DIST", 2.0f); // Turn anticipation distance

// Steering parameters
GROUPED_PARAMETER(steer2srv_p, "STEER2SRV_P", 1.8f);     // Steering P gain
GROUPED_PARAMETER(steer2srv_i, "STEER2SRV_I", 0.2f);     // Steering I gain  
GROUPED_PARAMETER(steer2srv_d, "STEER2SRV_D", 0.005f);   // Steering D gain
GROUPED_PARAMETER(steer2srv_imax, "STEER2SRV_IMAX", 1500); // Steering I max
GROUPED_PARAMETER(steer2srv_minspd, "STEER2SRV_MINSPD", 1.0f); // Min speed for steering

// Turn rate limiting
GROUPED_PARAMETER(turn_max_g, "TURN_MAX_G", 0.2f);       // Max lateral G force
GROUPED_PARAMETER(accel_turn_max, "ACCEL_TURN_MAX", 180); // Max turn rate (deg/s)

// Throttle parameters  
GROUPED_PARAMETER(throttle_min, "THR_MIN", 0);           // Minimum throttle
GROUPED_PARAMETER(throttle_max, "THR_MAX", 100);         // Maximum throttle
GROUPED_PARAMETER(pilot_steer_type, "PILOT_STEER_TYPE", 1); // Steering input type
GROUPED_PARAMETER(pilot_throttle_scaling, "PILOT_THR_SCAL", 100); // Throttle scaling
```

### PID Controller Tuning

```cpp
// PID tuning guidelines for steering control
void tune_steering_controller() {
    /*
    STEER2SRV_P (Proportional Gain): 1.0 - 3.0
    - Start with 1.8 for most vehicles
    - Increase if steering response is sluggish  
    - Decrease if steering oscillates
    
    STEER2SRV_I (Integral Gain): 0.0 - 0.5
    - Start with 0.2 for most vehicles
    - Helps eliminate steady-state error
    - Increase if vehicle doesn't track straight lines
    - Decrease if steering becomes unstable
    
    STEER2SRV_D (Derivative Gain): 0.0 - 0.02
    - Start with 0.005 for most vehicles
    - Helps dampen steering oscillations
    - Increase if steering overshoots turns
    - Set to 0 if steering becomes jittery
    
    STEER2SRV_IMAX: 1000 - 4500
    - Limits maximum integrator contribution
    - Should be about 1/3 of full servo range
    - Increase if steady-state error persists
    - Decrease if integrator causes overshoot
    */
}

// Speed controller tuning
void tune_speed_controller() {
    /*
    SPEED2THR_P (Speed P Gain): 0.1 - 2.0
    - Controls throttle response to speed error
    - Start with 0.2 and increase gradually
    - Too high causes throttle oscillation
    
    SPEED2THR_I (Speed I Gain): 0.0 - 0.5  
    - Eliminates steady-state speed error
    - Start with 0.05 for most vehicles
    - Increase if vehicle can't maintain cruise speed
    
    SPEED2THR_D (Speed D Gain): 0.0 - 0.1
    - Smooths throttle response  
    - Usually not needed for ground vehicles
    - Can help with vehicles that have long throttle lag
    */
}
```

### Vehicle-Specific Tuning

```cpp
// Skid-steer vehicle tuning
void configure_skid_steer() {
    // Frame type
    g2.frame_type.set_and_save(FRAME_TYPE_SKID_STEER);
    
    // Reduced steering gain (differential steering is more effective)
    g.steer2srv_p.set_and_save(1.0f);
    g.steer2srv_i.set_and_save(0.1f);
    
    // Turn rate limit  
    g.accel_turn_max.set_and_save(90);  // Slower turns for skid-steer
    
    // Speed settings
    g.speed_cruise.set_and_save(1.5f);  // Conservative cruise speed
    g.throttle_cruise.set_and_save(40); // Lower throttle for differential drive
}

// Boat configuration
void configure_boat() {
    // Frame type
    g2.frame_type.set_and_save(FRAME_TYPE_BOAT);
    
    // Higher steering gain (rudder less effective at low speed)
    g.steer2srv_p.set_and_save(2.5f);
    g.steer2srv_minspd.set_and_save(0.5f); // Lower minimum speed
    
    // Turn characteristics
    g.turn_max_g.set_and_save(0.1f);      // Gentle turns for boats
    g.accel_turn_max.set_and_save(45);    // Slow turn rate
    
    // Speed control
    g.speed_cruise.set_and_save(3.0f);    // Higher cruise speed
    g.throttle_cruise.set_and_save(60);   // Higher throttle
}

// Balance bot configuration  
void configure_balance_bot() {
    // Frame type
    g2.frame_type.set_and_save(FRAME_TYPE_BALANCEBOT);
    
    // Balance-specific parameters
    g2.bal_pitch_angle_p.set_and_save(4.0f);    // Pitch angle P gain
    g2.bal_pitch_angle_i.set_and_save(0.4f);    // Pitch angle I gain  
    g2.bal_pitch_angle_d.set_and_save(0.15f);   // Pitch angle D gain
    g2.bal_pitch_max.set_and_save(0.1f);        // Max pitch angle (rad)
    
    // Speed control (through pitch)
    g.speed_cruise.set_and_save(1.0f);          // Conservative speed
    g.throttle_cruise.set_and_save(0);          // No direct throttle
}
```

### Performance Optimization

```cpp
// Control loop optimization
void optimize_control_performance() {
    /*
    Main Loop Rate (SCHED_LOOP_RATE): 50-400 Hz
    - Default: 50 Hz for most applications
    - Higher rates for high-speed vehicles or precise control
    - Limited by processor performance
    
    Steering Update Rate: Match main loop
    - Steering calculations run every main loop
    - Higher rates improve steering precision
    
    Navigation Update Rate: 10-50 Hz  
    - Position/attitude updates from EKF
    - Higher rates for aggressive navigation
    
    RC Input Rate: 50+ Hz
    - PWM servo updates
    - DShot protocols support higher rates (300-1200 Hz)
    */
}

// Memory optimization
void optimize_memory_usage() {
    /*
    Logging Rate Reduction:
    - Reduce LOG_BITMASK to essential logs only
    - Lower logging rates for non-critical data
    
    Feature Disabling:
    - Disable unused features via HAL_xxx_ENABLED parameters
    - Remove unused sensor drivers
    - Disable advanced modes if not needed
    
    Buffer Sizing:
    - Adjust EKF buffer sizes for available memory
    - Reduce maximum waypoint storage if needed
    */
}
```

## Configuration Examples

### Example 1: Standard Rover Setup

```cpp
// Basic rover configuration for car-like vehicle
void setup_standard_rover() {
    // Vehicle type
    g2.frame_type.set_and_save(FRAME_TYPE_ROVER);
    
    // RC channel mapping
    g.rcmap.roll().set_and_save(1);      // Steering on channel 1
    g.rcmap.throttle().set_and_save(3);  // Throttle on channel 3
    
    // Servo outputs
    SRV_Channels::set_function(0, SRV_Channel::k_steering);  // Channel 1 = steering
    SRV_Channels::set_function(2, SRV_Channel::k_throttle);  // Channel 3 = throttle
    
    // Control parameters
    g.steer2srv_p.set_and_save(1.8f);
    g.steer2srv_i.set_and_save(0.2f);
    g.steer2srv_d.set_and_save(0.005f);
    
    // Speed parameters
    g.speed_cruise.set_and_save(2.0f);   // 2 m/s cruise speed
    g.throttle_cruise.set_and_save(50);  // 50% cruise throttle
    
    // Safety parameters
    g.fs_throttle_enabled.set_and_save(1);   // Enable RC failsafe
    g.fs_throttle_value.set_and_save(950);   // Failsafe PWM threshold
    g.fs_action.set_and_save(2);             // RTL on failsafe
}
```

### Example 2: Skid-Steer Tank

```cpp
// Tank-style skid-steering rover
void setup_skid_steer_tank() {
    // Vehicle type
    g2.frame_type.set_and_save(FRAME_TYPE_SKID_STEER);
    
    // Motor outputs
    SRV_Channels::set_function(0, SRV_Channel::k_motor1);  // Left motor
    SRV_Channels::set_function(2, SRV_Channel::k_motor2);  // Right motor
    
    // Motor configuration
    SRV_Channels::set_output_min(0, 1000);  // ESC min PWM
    SRV_Channels::set_output_max(0, 2000);  // ESC max PWM
    SRV_Channels::set_output_min(2, 1000);
    SRV_Channels::set_output_max(2, 2000);
    
    // Control parameters (reduced for differential steering)
    g.steer2srv_p.set_and_save(1.0f);
    g.steer2srv_i.set_and_save(0.1f);
    g.steer2srv_d.set_and_save(0.0f);
    
    // Turn rate limiting
    g.accel_turn_max.set_and_save(90);   // 90 deg/s max turn rate
    g.turn_max_g.set_and_save(0.3f);     // Higher G limit for tracked vehicles
    
    // Speed control
    g.speed_cruise.set_and_save(1.5f);   // Conservative speed
    g.throttle_cruise.set_and_save(40);
}
```

### Example 3: Omnidirectional Robot

```cpp
// Three-wheel omnidirectional robot
void setup_omni3_robot() {
    // Vehicle type
    g2.frame_type.set_and_save(FRAME_TYPE_OMNI3);
    
    // Motor outputs (120-degree spacing)
    SRV_Channels::set_function(0, SRV_Channel::k_motor1);  // Front motor (0°)
    SRV_Channels::set_function(1, SRV_Channel::k_motor2);  // Left motor (120°)
    SRV_Channels::set_function(2, SRV_Channel::k_motor3);  // Right motor (240°)
    
    // RC channel mapping
    g.rcmap.roll().set_and_save(1);      // Forward/back on channel 1
    g.rcmap.throttle().set_and_save(3);  // Strafe on channel 3
    g.rcmap.yaw().set_and_save(4);       // Rotation on channel 4
    
    // Enable lateral control
    RC_Channels::set_aux_function(7, RC_Channel::AUX_FUNC::LATERAL);
    
    // Control parameters
    g.steer2srv_p.set_and_save(2.0f);    // Higher gain for omnidirectional
    g.steer2srv_i.set_and_save(0.3f);
    
    // Speed settings
    g.speed_cruise.set_and_save(1.0f);   // Precise control at low speed
    g.accel_turn_max.set_and_save(180);  // Fast rotation capability
}
```

### Example 4: Sailboat Configuration

```cpp
// Wind-powered sailboat setup
void setup_sailboat() {
    // Vehicle type
    g2.frame_type.set_and_save(FRAME_TYPE_SAILBOAT);
    
    // Servo outputs
    SRV_Channels::set_function(0, SRV_Channel::k_steering);     // Rudder
    SRV_Channels::set_function(1, SRV_Channel::k_mainsail_sheet); // Main sail
    SRV_Channels::set_function(2, SRV_Channel::k_throttle);     // Motor (auxiliary)
    
    // Wind sensor configuration
    g2.wind_vane_enabled.set_and_save(1);           // Enable wind sensor
    g2.wind_vane_pin.set_and_save(15);              // Analog pin for wind direction
    g2.wind_vane_cal_offset.set_and_save(0);        // Calibration offset
    g2.wind_vane_speed_pin.set_and_save(50);        // Digital pin for wind speed
    
    // Sailing parameters
    g2.sail_angle_min.set_and_save(-75);            // Min sail angle (degrees)
    g2.sail_angle_max.set_and_save(75);             // Max sail angle (degrees)
    g2.sail_angle_ideal.set_and_save(25);           // Ideal sail angle
    
    // Motor assist
    g2.motor_assist_speed.set_and_save(1.0f);       // Motor assist above 1 m/s
    g2.motor_assist_angle.set_and_save(30);         // Motor assist within 30° of wind
    
    // Navigation parameters (optimized for tacking)
    g.wp_radius.set_and_save(5.0f);                 // Larger waypoint radius
    g.speed_cruise.set_and_save(2.5f);              // Target sailing speed
}
```

### Example 5: Balance Bot Setup

```cpp
// Two-wheeled balance bot configuration  
void setup_balance_bot() {
    // Vehicle type
    g2.frame_type.set_and_save(FRAME_TYPE_BALANCEBOT);
    
    // Motor outputs
    SRV_Channels::set_function(0, SRV_Channel::k_motor1);  // Left wheel
    SRV_Channels::set_function(2, SRV_Channel::k_motor2);  // Right wheel
    
    // Balance control parameters
    g2.bal_pitch_angle_p.set_and_save(4.0f);      // Pitch P gain
    g2.bal_pitch_angle_i.set_and_save(0.4f);      // Pitch I gain
    g2.bal_pitch_angle_d.set_and_save(0.15f);     // Pitch D gain
    g2.bal_pitch_angle_imax.set_and_save(0.4f);   // Pitch I max
    g2.bal_pitch_max.set_and_save(0.15f);         // Max pitch angle (rad)
    
    // Steering parameters (reduced for balance control)
    g.steer2srv_p.set_and_save(3.0f);
    g.steer2srv_i.set_and_save(0.0f);             // No integral for balance bots
    g.steer2srv_d.set_and_save(0.02f);            // Higher derivative
    
    // Speed control (through pitch commands)
    g.speed_cruise.set_and_save(1.0f);            // Conservative speed
    g.throttle_cruise.set_and_save(0);            // No direct throttle
    
    // IMU requirements
    // Balance bots require high-rate IMU (400+ Hz)
    // Ensure INS_GYRO_FILTER ≤ 40 Hz for stability
}
```

### Example 6: Competition Robot

```cpp
// High-performance competition rover
void setup_competition_rover() {
    // High-performance frame
    g2.frame_type.set_and_save(FRAME_TYPE_SKID_STEER);
    
    // High-rate control loops
    g.sched_loop_rate.set_and_save(100);           // 100 Hz main loop
    
    // Aggressive control parameters
    g.steer2srv_p.set_and_save(2.5f);              // High steering gain
    g.steer2srv_i.set_and_save(0.5f);              // Strong integral
    g.steer2srv_d.set_and_save(0.01f);             // Derivative damping
    g.steer2srv_imax.set_and_save(3000);           // High integrator limit
    
    // Speed optimization
    g.speed_cruise.set_and_save(5.0f);             // High cruise speed
    g.throttle_cruise.set_and_save(80);            // High throttle
    g.speed_turn_gain.set_and_save(80);            // Aggressive turn speed reduction
    g.speed_turn_dist.set_and_save(1.0f);          // Early turn anticipation
    
    // Turn performance
    g.accel_turn_max.set_and_save(360);            // Very fast turns
    g.turn_max_g.set_and_save(0.8f);               // High G limit
    
    // Precision navigation
    g.wp_radius.set_and_save(1.0f);                // Tight waypoint radius
    g.wp_overshoot.set_and_save(2.0f);             // Overshoot allowance
    
    // Sensor configuration
    g.gps_type.set_and_save(5);                    // RTK GPS for precision
    g.ins_gyro_filter.set_and_save(80);            // High-rate gyro filtering
    
    // Logging (reduced for performance)
    g.log_bitmask.set_and_save(65535 & ~(MASK_LOG_ATTITUDE_FAST | MASK_LOG_IMU));
}
```

---

## Summary

This comprehensive API documentation covers the complete ArduPilot Rover control system architecture, from RC input processing through actuator output generation. The system provides flexible support for diverse ground vehicle configurations including standard rovers, skid-steer tanks, omnidirectional robots, sailboats, balance bots, and specialized competition vehicles.

Key features include:

- **Modular Architecture**: Clean separation between input processing, control logic, and output generation
- **Multiple Frame Types**: Support for 8+ different vehicle configurations with appropriate mixing algorithms  
- **Advanced Control**: PID-based steering and speed control with extensive tuning parameters
- **Safety Systems**: Comprehensive failsafe detection and response mechanisms
- **Sensor Integration**: Wheel encoders, wind sensors, and other specialized sensors
- **Motor Testing**: Safe individual motor testing and calibration procedures
- **Configuration Flexibility**: Extensive parameter set for customization and optimization

The control system is designed for both hobbyist and professional applications, providing the flexibility needed for custom vehicle development while maintaining the safety and reliability required for autonomous operations.

For additional information, refer to the individual source files and the broader ArduPilot documentation at [ardupilot.org](https://ardupilot.org).