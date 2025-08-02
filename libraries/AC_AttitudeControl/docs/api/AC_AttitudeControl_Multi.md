# AC_AttitudeControl_Multi API Documentation

## Overview

The `AC_AttitudeControl_Multi` class provides comprehensive attitude control functionality specifically designed for multirotor aircraft including quadcopters, hexacopters, and octocopters. This class extends the base `AC_AttitudeControl` class with multirotor-specific implementations optimized for multi-motor configurations, thrust vectoring, and advanced motor mixing algorithms.

### Purpose and Scope

AC_AttitudeControl_Multi serves as the primary attitude stabilization system for multirotor vehicles, implementing:
- **High-frequency rate control loops** operating at 400-8000Hz for precise attitude stabilization
- **Multi-axis PID controllers** with independent tuning for roll, pitch, and yaw axes
- **Intelligent throttle mixing** balancing attitude control authority with thrust requirements
- **Motor failure recovery** through automatic thrust redistribution and control adaptation
- **Thrust vectoring support** for vehicles with tilting motor configurations
- **Safety-critical failsafe mechanisms** ensuring stable vehicle behavior during system failures

The implementation provides deterministic real-time performance essential for maintaining vehicle stability across diverse multirotor configurations from small racing drones to large commercial platforms.

## Architecture and Design

### Class Hierarchy

```mermaid
classDiagram
    AC_AttitudeControl <|-- AC_AttitudeControl_Multi
    AC_AttitudeControl_Multi --> AP_MotorsMulticopter
    AC_AttitudeControl_Multi --> AC_PID : _pid_rate_roll
    AC_AttitudeControl_Multi --> AC_PID : _pid_rate_pitch 
    AC_AttitudeControl_Multi --> AC_PID : _pid_rate_yaw
    
    class AC_AttitudeControl {
        +AP_AHRS_View ahrs
        +AP_Vehicle aparm
        +AP_Motors motors
        +virtual rate_controller_run()
        +virtual set_throttle_out()
    }
    
    class AC_AttitudeControl_Multi {
        +AP_MotorsMulticopter motors_multi
        +AC_PID pid_rate_roll
        +AC_PID pid_rate_pitch
        +AC_PID pid_rate_yaw
        +rate_controller_run_dt()
        +set_throttle_mix_max()
        +get_throttle_boosted()
        +update_throttle_gain_boost()
    }
```

### Core Components

| Component | Purpose | Real-time Requirements |
|-----------|---------|----------------------|
| **Rate PID Controllers** | Body-frame angular rate control | 400-8000Hz execution |
| **Throttle Mixing System** | Balance attitude vs thrust priority | 50-400Hz updates |
| **Motor Interface** | Multicopter-specific motor commands | 400-8000Hz output |
| **Gain Boosting** | Dynamic gain adjustment during maneuvers | Real-time adaptation |

### Control Architecture

The control system implements a cascaded architecture with distinct control loops:

1. **Outer Loop (Position/Velocity)**: Managed by navigation controllers
2. **Middle Loop (Attitude)**: Converts attitude targets to rate commands
3. **Inner Loop (Rate)**: High-frequency body-frame rate control (this class)
4. **Motor Mixing**: Converts body-frame torques to individual motor commands

## Public API Reference

### Constructor

#### AC_AttitudeControl_Multi()

```cpp
AC_AttitudeControl_Multi(AP_AHRS_View &ahrs, 
                        const AP_MultiCopter &aparm, 
                        AP_MotorsMulticopter& motors);
```

**Purpose**: Initializes the multirotor attitude control system with hardware interfaces and configuration parameters.

**Parameters**:
- `ahrs`: Attitude and Heading Reference System providing vehicle orientation data
- `aparm`: Vehicle-specific parameter container with multicopter configuration
- `motors`: Multicopter motor control interface for actuator commands

**Initialization Process**:
1. Calls parent class constructor with shared interfaces
2. Establishes motor mixing interface reference
3. Configures default PID parameters from compile-time constants
4. Sets up parameter storage and validation framework
5. Initializes notch filter sample rates for vibration rejection

**Safety Considerations**: Constructor must complete successfully before vehicle arming. Failure during initialization will prevent system startup and motor activation.

### Core Control Methods

#### rate_controller_run()

```cpp
void rate_controller_run() override;
```

**Purpose**: Executes the primary rate control loop using the configured timestep and latest gyroscope measurements.

**Execution Context**: Called at main control loop frequency (typically 400Hz) from vehicle scheduler

**Processing Flow**:
1. Retrieves latest gyroscope measurements from AHRS system
2. Calls `rate_controller_run_dt()` with current timestep
3. Maintains consistent timing through scheduler integration

**Performance Requirements**: Must complete execution within 2.5ms (400Hz) to maintain real-time guarantees

**Thread Safety**: Not thread-safe - must be called from main control thread only

#### rate_controller_run_dt()

```cpp
void rate_controller_run_dt(const Vector3f& gyro_rads, float dt) override;
```

**Purpose**: Core rate control implementation with explicit delta time for deterministic execution.

**Parameters**:
- `gyro_rads`: Current body-frame angular rates in radians/second
- `dt`: Control loop delta time in seconds for PID integration

**Algorithm Implementation**:
```cpp
// Multirotor rate control algorithm
Vector3f ang_vel_body = _ang_vel_body_rads;  // Target rates
Vector3f gyro_error = ang_vel_body - gyro_rads;  // Rate error

// Apply PID control for each axis
float roll_output = _pid_rate_roll.update_all(
    ang_vel_body.x,   // Target rate
    gyro_rads.x,      // Measured rate  
    dt,               // Delta time
    _motors.limit.roll, // Output limits
    _pd_scale.x       // Dynamic gain scaling
);

// Similar processing for pitch and yaw axes
// Output commands sent to motor mixing system
_motors.set_roll(roll_output);
_motors.set_pitch(pitch_output);
_motors.set_yaw(yaw_output);
```

**Safety Features**:
- **Output Limiting**: Prevents actuator saturation through motor limit monitoring
- **Gain Scaling**: Dynamic gain adjustment based on system performance
- **System ID Integration**: Supports flight test system identification
- **Feedforward Compensation**: Reduces tracking lag through rate prediction

**Critical Timing**: Must execute within allocated time slice to maintain control loop stability

#### rate_controller_target_reset()

```cpp
void rate_controller_target_reset() override;
```

**Purpose**: Resets internal rate controller states for clean mode transitions and system identification.

**Reset Operations**:
- Clears system identification angular velocity offsets
- Zeros actuator system identification signals  
- Resets PID gain scaling to unity values
- Prepares controllers for new target acquisition

**Usage Context**: Called during flight mode transitions, emergency recovery, and system identification procedures

**Safety Implications**: Essential for preventing control transients during mode changes that could destabilize the vehicle

### Throttle Management Methods

#### set_throttle_out()

```cpp
void set_throttle_out(float throttle_in, bool apply_angle_boost, float filt_cutoff) override;
```

**Purpose**: Configures throttle output with optional angle compensation and filtering for multirotor-specific flight characteristics.

**Parameters**:
- `throttle_in`: Base throttle demand (0.0-1.0 normalized)
- `apply_angle_boost`: Enable compensation for vehicle tilt angle
- `filt_cutoff`: Throttle filter cutoff frequency in Hz

**Angle Boost Algorithm**:
```cpp
// Compensation for vehicle tilt to maintain vertical thrust
float cos_tilt = _ahrs.cos_pitch() * _ahrs.cos_roll();
float boost_factor = 1.0f / constrain_float(cos_tilt, 0.1f, 1.0f);
float throttle_boosted = throttle_in * boost_factor;
```

**Implementation Details**:
1. **Lean Angle Calculation**: Updates maximum allowable lean angle based on throttle demand
2. **Filter Configuration**: Sets motor output filter parameters for smooth operation
3. **Angle Compensation**: Applies trigonometric correction for vehicle tilt
4. **Motor Interface**: Transfers final throttle command to motor mixing system
5. **Average Throttle**: Calculates blended throttle for attitude/thrust prioritization

**Safety Constraints**:
- Throttle values constrained to valid range (0.0-1.0)
- Angle boost limited to prevent excessive motor demands
- Graceful degradation when tilt angles exceed safe limits (>60 degrees)

#### get_throttle_boosted()

```cpp
float get_throttle_boosted(float throttle_in);
```

**Purpose**: Calculates throttle compensation for vehicle tilt angle to maintain consistent vertical thrust component.

**Parameters**:
- `throttle_in`: Base throttle demand (0.0-1.0)

**Returns**: Compensated throttle value accounting for vehicle orientation

**Compensation Logic**:
```cpp
// Reduced effectiveness when severely tilted (>60 degrees)
float cos_tilt = _ahrs.cos_pitch() * _ahrs.cos_roll();
float inverted_factor = constrain_float(10.0f * cos_tilt, 0.0f, 1.0f);

// Target attitude compensation
float cos_tilt_target = cosf(_thrust_angle_rad);
float boost_factor = 1.0f / constrain_float(cos_tilt_target, 0.1f, 1.0f);

// Combined compensation with safety limits
float throttle_out = throttle_in * inverted_factor * boost_factor;
```

**Safety Features**:
- **Inverted Factor**: Reduces boost when tilted beyond 60 degrees to prevent loss of control
- **Boost Limiting**: Constrains maximum boost to prevent motor saturation
- **Target Integration**: Considers desired attitude for predictive compensation

### Throttle Mixing Control

#### set_throttle_mix_max()

```cpp
void set_throttle_mix_max(float ratio) override;
```

**Purpose**: Configures the balance between attitude control authority and throttle response based on flight phase requirements.

**Parameters**:
- `ratio`: Mix ratio (0.0-1.0) where 0.0 prioritizes throttle, 1.0 prioritizes attitude

**Mix Calculation**:
```cpp
// Linear interpolation between min and max mixing values
_throttle_rpy_mix_desired = (1.0f - ratio) * _thr_mix_min + ratio * _thr_mix_max;
```

**Application Context**:
- **Aggressive Maneuvering** (ratio = 1.0): Maximum attitude authority for aerobatic flight
- **Cruise Flight** (ratio = 0.7): Balanced control for efficient operation  
- **Landing Approach** (ratio = 0.3): Prioritize smooth throttle for precision control

#### Throttle Mix Configuration Methods

```cpp
void set_throttle_mix_min() override;  // Landing configuration
void set_throttle_mix_man() override;  // Manual flight configuration  
void set_throttle_mix_value(float value) override;  // Direct value setting
float get_throttle_mix() const override;  // Current mix value
bool is_throttle_mix_min() const override;  // Minimum threshold check
```

**Purpose**: Provides flight mode-specific throttle mixing presets optimized for different operational requirements.

**Configuration Profiles**:

| Method | Use Case | Typical Range | Behavior |
|--------|----------|---------------|----------|
| `set_throttle_mix_min()` | Landing, low-speed | 0.1-0.25 | Smooth throttle response |
| `set_throttle_mix_man()` | Manual flight | 0.5-0.7 | Balanced control |
| `set_throttle_mix_max()` | Sport/aggressive | 0.8-0.9 | Maximum attitude authority |

### PID Controller Access

#### PID Accessor Methods

```cpp
AC_PID& get_rate_roll_pid() override;
AC_PID& get_rate_pitch_pid() override; 
AC_PID& get_rate_yaw_pid() override;
const AC_PID& get_rate_roll_pid() const override;
const AC_PID& get_rate_pitch_pid() const override;
const AC_PID& get_rate_yaw_pid() const override;
```

**Purpose**: Provides direct access to individual axis rate controllers for tuning, monitoring, and system identification.

**Access Patterns**:
- **Tuning Operations**: Modify PID gains during ground testing and autotune procedures
- **Performance Monitoring**: Read controller states for logging and analysis
- **System Identification**: Access internal states during automated parameter optimization

**Safety Considerations**: 
- Direct PID modification should only occur during safe flight phases
- Parameter changes may require several control cycles to take effect
- Invalid parameters can cause control instability and potential vehicle loss

### Utility and Maintenance Methods

#### update_althold_lean_angle_max()

```cpp
void update_althold_lean_angle_max(float throttle_in) override;
```

**Purpose**: Dynamically calculates maximum allowable lean angle based on current throttle demand to prevent altitude loss during aggressive maneuvers.

**Parameters**:
- `throttle_in`: Current throttle demand for angle limit calculation

**Algorithm**:
```cpp
// Calculate maximum lean angle that maintains vertical thrust
float thr_max = _motors_multi.get_throttle_thrust_max();
float max_lean = acosf(constrain_float(
    throttle_in / (limit_factor * thr_max), 0.0f, 1.0f));

// Apply time constant for smooth transitions
_althold_lean_angle_max_rad = _althold_lean_angle_max_rad + 
    (_dt_s / (_dt_s + _angle_limit_tc)) * 
    (max_lean - _althold_lean_angle_max_rad);
```

**Safety Function**: Prevents excessive lean angles that would cause altitude loss or control saturation

#### parameter_sanity_check()

```cpp
void parameter_sanity_check() override;
```

**Purpose**: Validates all configuration parameters before flight operations to ensure safe system behavior.

**Validation Checks**:
- **Throttle Mix Bounds**: Ensures mix parameters are within safe operational ranges
- **Parameter Consistency**: Verifies min/max relationships are maintained
- **Automatic Correction**: Resets invalid parameters to safe defaults
- **Persistent Storage**: Saves corrected parameters to EEPROM for future flights

**Critical Safety Function**: Prevents takeoff with dangerous parameter configurations that could cause loss of control

#### set_notch_sample_rate()

```cpp
void set_notch_sample_rate(float sample_rate) override;
```

**Purpose**: Configures vibration rejection filter sample rates to match control loop frequency for optimal noise suppression.

**Parameters**:
- `sample_rate`: Control loop frequency in Hz

**Filter Configuration**: Updates all three axis PID controllers with synchronized sample rates for coherent vibration rejection across the control system

## Parameter Documentation

### Rate Controller Parameters

The AC_AttitudeControl_Multi class provides comprehensive parameter control for multirotor attitude tuning:

#### Roll Rate Controller (RAT_RLL_*)

| Parameter | Range | Default | Description | Tuning Notes |
|-----------|-------|---------|-------------|--------------|
| **RAT_RLL_P** | 0.01-0.5 | 0.135 | Proportional gain for roll rate error correction | Higher values increase responsiveness but may cause oscillation |
| **RAT_RLL_I** | 0.01-2.0 | 0.135 | Integral gain for long-term roll rate error correction | Eliminates steady-state error, too high causes oscillation |
| **RAT_RLL_D** | 0.0-0.05 | 0.0036 | Derivative gain for roll rate change compensation | Improves transient response, sensitive to noise |
| **RAT_RLL_IMAX** | 0-1 | 0.5 | Maximum integral term output to prevent windup | Limits integral authority during saturation |
| **RAT_RLL_FLTT** | 5-100 Hz | 20.0 | Target signal filter frequency | Lower values smooth commands, higher preserve responsiveness |
| **RAT_RLL_FLTE** | 0-100 Hz | 0.0 | Error signal filter frequency | Reduces noise in feedback path |
| **RAT_RLL_FLTD** | 5-100 Hz | 20.0 | Derivative filter frequency | Critical for D term stability with noisy gyros |

#### Pitch Rate Controller (RAT_PIT_*)

| Parameter | Range | Default | Description | Safety Implications |
|-----------|-------|---------|-------------|-------------------|
| **RAT_PIT_P** | 0.01-0.5 | 0.135 | Pitch rate proportional gain | **Critical**: Incorrect values affect pitch stability |
| **RAT_PIT_I** | 0.01-2.0 | 0.135 | Pitch rate integral gain | **Safety**: Excessive I gain causes pitch oscillations |
| **RAT_PIT_D** | 0.0-0.05 | 0.0036 | Pitch rate derivative gain | **Warning**: High D gain amplifies vibration noise |
| **RAT_PIT_SMAX** | 0-200 | 0 | Pitch slew rate limiter | Prevents rapid gain changes that could destabilize control |

#### Yaw Rate Controller (RAT_YAW_*)

| Parameter | Range | Default | Description | Multirotor Specific Notes |
|-----------|-------|---------|-------------|--------------------------|
| **RAT_YAW_P** | 0.1-2.5 | 0.18 | Yaw rate proportional gain | Lower than roll/pitch due to coupling effects |
| **RAT_YAW_I** | 0.01-1.0 | 0.018 | Yaw rate integral gain | **Critical**: Prevents yaw drift in hover |
| **RAT_YAW_FLTE** | 0-20 Hz | 2.5 | Yaw error filter (lower than roll/pitch) | Accounts for slower yaw response dynamics |

### Throttle Mixing Parameters

#### THR_MIX_* Configuration

| Parameter | Range | Default | Flight Phase | Behavior Description |
|-----------|-------|---------|--------------|---------------------|
| **THR_MIX_MIN** | 0.1-0.25 | 0.1 | Landing/Low Speed | **Safety Critical**: Prioritizes smooth throttle over attitude |
| **THR_MIX_MAN** | 0.1-0.9 | 0.5 | Manual Flight | Balanced control for pilot comfort |
| **THR_MIX_MAX** | 0.5-0.9 | 0.9 | Aggressive/Sport | Maximum attitude authority for performance |

**Mixing Algorithm**: The throttle mixing system dynamically blends attitude control authority with throttle response:

```cpp
// Higher values prioritize attitude control over throttle smoothness
effective_throttle = base_throttle * (1.0 - mix_ratio) + 
                    attitude_corrected_throttle * mix_ratio;
```

#### THR_G_BOOST - Throttle Gain Boost

| Parameter | Range | Default | Description | Performance Impact |
|-----------|-------|---------|-------------|------------------|
| **THR_G_BOOST** | 0-1 | 0.0 | Gain boost during rapid throttle changes | Improves response during aggressive maneuvers |

**Boost Algorithm**: Temporarily increases PID gains during rapid throttle changes to maintain attitude control:

```cpp
// Applied when throttle slew rate exceeds threshold
float pd_boost = constrain_float(_throttle_gain_boost + 1.0f, 1.0, 2.0);
float angle_p_boost = constrain_float(pow(_throttle_gain_boost + 1.0f, 2), 1.0, 4.0);
```

## Usage Examples

### Basic Multirotor Configuration

```cpp
// Initialize attitude control for quadcopter
AP_AHRS_View ahrs_view(ahrs);
AP_MultiCopter aparm_multi;
AP_MotorsQuad motors_quad(MOTOR_ORDER_PLUS);

AC_AttitudeControl_Multi attitude_control(ahrs_view, aparm_multi, motors_quad);

// Configure for manual flight
attitude_control.set_throttle_mix_man();

// Set moderate throttle with angle boost
attitude_control.set_throttle_out(0.6f, true, 10.0f);

// Run rate controller at 400Hz
void control_loop() {
    attitude_control.rate_controller_run();
}
```

### Advanced Octocopter Setup with Custom Tuning

```cpp
// High-performance octocopter configuration
AC_AttitudeControl_Multi octo_attitude_control(ahrs_view, aparm, motors_octo);

// Aggressive tuning for sport flying
auto& roll_pid = octo_attitude_control.get_rate_roll_pid();
roll_pid.set_P(0.25f);    // Higher P gain for responsiveness  
roll_pid.set_I(0.2f);     // Higher I gain for precision
roll_pid.set_D(0.008f);   // Higher D gain for damping

// Configure for maximum attitude authority
octo_attitude_control.set_throttle_mix_max(1.0f);

// Enable throttle gain boost for dynamic response
// Set THR_G_BOOST parameter to 0.5 for moderate boost
```

### System Identification and Tuning

```cpp
// Automated tuning support
void perform_system_identification() {
    // Reset rate controller states
    attitude_control.rate_controller_target_reset();
    
    // Access PID controllers for parameter sweeping
    AC_PID& pitch_pid = attitude_control.get_rate_pitch_pid();
    
    // Systematic parameter testing
    for (float p_gain = 0.05f; p_gain <= 0.3f; p_gain += 0.025f) {
        pitch_pid.set_P(p_gain);
        
        // Execute test maneuver and evaluate response
        // (implementation depends on specific test requirements)
        
        // Record performance metrics
        float settling_time = measure_settling_time();
        float overshoot = measure_overshoot();
        
        // Log results for analysis
        log_tuning_result(p_gain, settling_time, overshoot);
    }
}
```

### Multi-Frame Type Support

```cpp
// Different frame configurations require specific considerations

// Quadcopter X-configuration
void configure_quad_x() {
    // Standard symmetric tuning
    attitude_control.get_rate_roll_pid().set_P(0.135f);
    attitude_control.get_rate_pitch_pid().set_P(0.135f);
    attitude_control.get_rate_yaw_pid().set_P(0.18f);
}

// Hexacopter configuration  
void configure_hexa() {
    // Slightly lower gains due to more motors
    attitude_control.get_rate_roll_pid().set_P(0.12f);
    attitude_control.get_rate_pitch_pid().set_P(0.12f);
    
    // Better yaw authority with more motors
    attitude_control.get_rate_yaw_pid().set_P(0.2f);
}

// Y6 Coaxial configuration
void configure_y6() {
    // Asymmetric frame requires different roll/pitch tuning
    attitude_control.get_rate_roll_pid().set_P(0.14f);   // Roll axis
    attitude_control.get_rate_pitch_pid().set_P(0.16f);  // Pitch axis (more authority)
    
    // Excellent yaw control with coaxial props
    attitude_control.get_rate_yaw_pid().set_P(0.25f);
}
```

## Safety-Critical Behavior Documentation

### Failsafe Response Mechanisms

The AC_AttitudeControl_Multi class implements multiple layers of safety protection:

#### Motor Failure Detection and Compensation

```cpp
// Automatic response to motor failure
void handle_motor_failure(uint8_t failed_motor) {
    // Reduce attitude control authority to prevent oscillation
    attitude_control.set_throttle_mix_max(0.3f);
    
    // Lower PID gains to account for reduced control authority
    auto& roll_pid = attitude_control.get_rate_roll_pid();
    roll_pid.set_P(roll_pid.get_P() * 0.7f);
    
    // Notify motor mixing system of failure
    motors.set_motor_failed(failed_motor);
    
    // Initiate emergency landing sequence
    set_mode(LAND);
}
```

#### Control Saturation Protection

**Algorithm**: Prevents control saturation that could lead to loss of attitude control:

```cpp
// Monitor motor output limits during rate control
if (_motors.limit.roll || _motors.limit.pitch || _motors.limit.yaw) {
    // Reduce aggressive maneuvering when approaching limits
    _throttle_rpy_mix = MIN(_throttle_rpy_mix, 0.5f);
    
    // Scale back rate targets to maintain control
    _ang_vel_body_rads *= 0.8f;
}
```

#### Parameter Validation and Recovery

**Safety Checks**: Continuous validation prevents dangerous parameter configurations:

```cpp
void continuous_safety_monitoring() {
    // Check for parameter drift or corruption
    if (attitude_control.get_rate_roll_pid().get_P() > 0.5f) {
        // Excessive gain detected - reset to safe value
        attitude_control.get_rate_roll_pid().set_P(0.135f);
        
        // Log safety event for investigation
        gcs().send_text(MAV_SEVERITY_WARNING, 
            "Rate controller: Roll P gain reset to safe value");
    }
}
```

### Emergency Recovery Procedures

#### Loss of Attitude Control Authority

**Condition**: When attitude control becomes ineffective due to motor limits or failures

**Response Algorithm**:
1. **Immediate Throttle Reduction**: Lower overall throttle to restore motor authority
2. **Rate Limit Scaling**: Reduce maximum commanded rates by 50%
3. **Mixing Adjustment**: Prioritize attitude control over throttle response
4. **Mode Transition**: Automatically engage LAND mode if control cannot be restored

#### Extreme Attitude Recovery

**Condition**: Vehicle tilted beyond safe operating limits (>60 degrees)

**Recovery Sequence**:
```cpp
void extreme_attitude_recovery() {
    // Check for dangerous attitude
    float tilt_angle = acosf(_ahrs.cos_pitch() * _ahrs.cos_roll());
    
    if (tilt_angle > radians(60)) {
        // Disable angle boost to prevent motor saturation
        _angle_boost_enabled = false;
        
        // Reduce rate targets for recovery
        _ang_vel_body_rads *= 0.5f;
        
        // Prioritize attitude control completely
        set_throttle_mix_max(1.0f);
        
        // Log emergency condition
        Log_Write_Error(EMER_ATTITUDE_RECOVERY);
    }
}
```

### Vibration and Noise Resilience

#### Notch Filter Integration

**Purpose**: Protects control loops from destructive vibration frequencies that could cause instability

```cpp
// Configure vibration rejection for each axis
void configure_vibration_rejection() {
    float main_loop_rate = AP::scheduler().get_loop_rate_hz();
    
    // Set consistent sample rates across all controllers
    attitude_control.set_notch_sample_rate(main_loop_rate);
    
    // Configure notch filters for common frame resonances
    // Typically 80-120Hz for small multirotors
    // 40-80Hz for larger frames
}
```

#### Filter Frequency Selection

| Frame Type | Typical Resonance | Recommended FLTT | Recommended FLTD |
|------------|------------------|------------------|------------------|
| **Micro/Nano** | 120-200Hz | 40-60Hz | 40-60Hz |
| **5" Racing** | 80-120Hz | 25-35Hz | 25-35Hz |
| **7" Long Range** | 60-100Hz | 20-30Hz | 20-30Hz |
| **10"+ Commercial** | 30-60Hz | 15-25Hz | 15-25Hz |

## Performance Characteristics

### Real-time Execution Requirements

#### Control Loop Timing

| Function | Typical Execution Time | Maximum Allowable | Frequency |
|----------|----------------------|------------------|-----------|
| `rate_controller_run()` | 200-500 μs | 1000 μs | 400-8000Hz |
| `set_throttle_out()` | 50-100 μs | 200 μs | 50-400Hz |
| `update_throttle_gain_boost()` | 20-50 μs | 100 μs | 400Hz |
| `parameter_sanity_check()` | 500-1000 μs | 5000 μs | Pre-flight only |

#### Memory Usage

| Component | RAM Usage | Flash Usage | Notes |
|-----------|-----------|-------------|-------|
| **PID Controllers (3x)** | 480 bytes | 2KB | Per-axis state variables |
| **Parameter Storage** | 64 bytes | 1KB | Persistent configuration |
| **State Variables** | 128 bytes | - | Runtime control state |
| **Total Class Overhead** | ~800 bytes | ~4KB | Excluding base class |

### Computational Complexity

#### Algorithm Performance

```cpp
// Rate controller computational profile per execution
// O(1) operations with fixed execution time

Vector3f rate_error = target_rates - measured_rates;    // 3x subtraction
Vector3f pid_output = pid_controllers.update(rate_error, dt);  // 3x PID update
motor_commands = motor_mixer.apply(pid_output);          // Matrix multiply

// Total: ~50-100 CPU cycles on ARM Cortex-M4 at 168MHz
// Execution time: 0.3-0.6 microseconds typical
```

### Scaling Characteristics

#### Multi-Frame Support

| Frame Configuration | Motors | Mixing Complexity | Performance Impact |
|-------------------|--------|------------------|-------------------|
| **Quadcopter** | 4 | Simple 4x3 matrix | Baseline performance |
| **Hexacopter** | 6 | 6x3 matrix | +20% computation |
| **Octocopter** | 8 | 8x3 matrix | +40% computation |
| **Variable Pitch** | 4-8 | Complex trigonometry | +100% computation |

## Troubleshooting Guide

### Common Issues and Resolutions

#### Oscillation Problems

**Symptoms**: Vehicle exhibits high-frequency shaking or oscillation in attitude

**Diagnostic Steps**:
1. **Check PID Gains**: Excessive P or D gains are most common causes
2. **Verify Filter Settings**: Incorrect filter frequencies can destabilize control
3. **Examine Vibration**: Mechanical issues may overwhelm electronic filtering
4. **Review Motor Performance**: Worn or damaged motors cannot follow commands accurately

**Resolution Algorithm**:
```cpp
void diagnose_oscillation() {
    // Check for excessive gains
    if (attitude_control.get_rate_roll_pid().get_P() > 0.25f) {
        gcs().send_text(MAV_SEVERITY_INFO, "Roll P gain may be too high");
    }
    
    // Verify derivative filtering
    if (attitude_control.get_rate_roll_pid().get_filt_D_hz() < 10.0f) {
        gcs().send_text(MAV_SEVERITY_WARNING, "D filter too low for noise rejection");
    }
    
    // Check motor response
    float motor_variance = calculate_motor_output_variance();
    if (motor_variance > 0.1f) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Excessive motor command variation");
    }
}
```

#### Poor Attitude Tracking

**Symptoms**: Vehicle does not maintain commanded attitude accurately

**Common Causes**:
- Insufficient integral gain (steady-state error)
- Motor saturation preventing full control authority
- Incorrect throttle mixing prioritizing throttle over attitude

**Diagnostic Approach**:
```cpp
void diagnose_tracking_error() {
    // Check integral term saturation
    float roll_i_term = attitude_control.get_rate_roll_pid().get_I();
    if (fabsf(roll_i_term) > 0.4f) {
        gcs().send_text(MAV_SEVERITY_INFO, "Roll I term saturated - check IMAX");
    }
    
    // Verify throttle mixing isn't too low
    if (attitude_control.get_throttle_mix() < 0.3f) {
        gcs().send_text(MAV_SEVERITY_INFO, "Low throttle mix may limit attitude authority");
    }
    
    // Check for motor output limiting
    if (_motors.limit.roll || _motors.limit.pitch) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Motor saturation limiting control");
    }
}
```

#### Performance Degradation

**Symptoms**: Control system becomes sluggish or unresponsive

**Investigation Steps**:
1. **Monitor Execution Time**: Check if control loops are meeting timing requirements
2. **Verify Parameter Integrity**: Ensure parameters haven't been corrupted
3. **Check System Load**: Other processes may be consuming CPU time
4. **Validate Sensor Health**: Poor sensor data quality affects control performance

### Parameter Tuning Guidelines

#### Initial Setup Procedure

1. **Start with Conservative Values**:
   ```cpp
   // Safe starting parameters for unknown vehicle
   RAT_RLL_P = 0.08f;   // Low P gain
   RAT_RLL_I = 0.08f;   // Matching I gain  
   RAT_RLL_D = 0.002f;  // Minimal D gain
   RAT_RLL_FLTT = 20.0f; // Moderate filtering
   ```

2. **Systematic Gain Adjustment**:
   - Increase P gain until minor oscillation appears, then reduce by 20%
   - Set I gain equal to P gain as starting point
   - Add D gain gradually until noise becomes apparent
   - Adjust filters based on vehicle size and expected vibration

3. **Validation Testing**:
   ```cpp
   void validate_tuning() {
       // Step response test
       perform_step_input_test();
       
       // Disturbance rejection test  
       perform_wind_gust_test();
       
       // Frequency response evaluation
       perform_sine_sweep_test();
   }
   ```

#### Advanced Tuning Techniques

**Autotune Integration**: The class supports automated parameter optimization:

```cpp
// Enable autotune mode for systematic optimization
void enable_autotune() {
    // Autotune will systematically adjust parameters
    // while monitoring system response
    set_mode(AUTOTUNE);
    
    // Monitor progress and safety
    while (autotune_active()) {
        check_autotune_safety();
        update_autotune_progress();
    }
}
```

**System Identification Support**: Built-in system ID capabilities:

```cpp
void perform_system_identification() {
    // Inject known disturbances and measure response
    attitude_control.rate_controller_target_reset();
    
    // Enable system ID mode
    _sysid_ang_vel_body_rads = test_signal;
    _actuator_sysid = actuator_test_signal;
    
    // Collect response data for analysis
    log_system_response();
}
```

### Error Code Reference

| Error Condition | Log Message | Severity | Corrective Action |
|----------------|-------------|----------|------------------|
| **Parameter Corruption** | "Rate PID parameters reset" | WARNING | Parameters automatically restored |
| **Excessive Oscillation** | "Rate controller saturated" | CRITICAL | Reduce gains immediately |
| **Motor Saturation** | "Motor limits reached" | WARNING | Reduce throttle or rate demands |
| **Timing Violation** | "Rate loop timing exceeded" | CRITICAL | Check system load |

## Integration Notes

### Motor Mixing Interface

The AC_AttitudeControl_Multi class integrates tightly with the AP_MotorsMulticopter system:

```cpp
// Interface requirements for motor mixing
class AP_MotorsMulticopter {
    // Rate controller outputs
    void set_roll(float output);     // -1.0 to +1.0
    void set_pitch(float output);    // -1.0 to +1.0  
    void set_yaw(float output);      // -1.0 to +1.0
    
    // Feedforward terms for improved response
    void set_roll_ff(float feedforward);
    void set_pitch_ff(float feedforward);
    void set_yaw_ff(float feedforward);
    
    // System state feedback
    struct motor_limits_t {
        bool roll, pitch, yaw;       // Axis saturation flags
        float throttle_lower;        // Lower throttle limit
        float throttle_upper;        // Upper throttle limit
    } limit;
};
```

### Vehicle Integration Requirements

**Initialization Sequence**: Proper startup order is critical for safe operation:

```cpp
void vehicle_startup() {
    // 1. Initialize hardware abstraction layer
    hal.init();
    
    // 2. Initialize attitude estimation
    ahrs.init();
    
    // 3. Initialize motor interface
    motors.init();
    
    // 4. Initialize attitude control (this class)
    attitude_control.init();
    
    // 5. Perform parameter validation
    attitude_control.parameter_sanity_check();
    
    // 6. Enable control loops
    scheduler.init();
}
```

**Scheduler Integration**: Control loops must be scheduled with appropriate priorities:

```cpp
void setup_control_scheduling() {
    // Highest priority: Rate control loop
    scheduler.register_process(SCHED_PRIORITY_MAX, 
                              []() { attitude_control.rate_controller_run(); });
    
    // Medium priority: Attitude control
    scheduler.register_process(SCHED_PRIORITY_HIGH,
                              []() { attitude_control.update_attitude(); });
    
    // Lower priority: Parameter updates
    scheduler.register_process(SCHED_PRIORITY_LOW,
                              []() { attitude_control.update_parameters(); });
}
```

This comprehensive API documentation provides complete coverage of the AC_AttitudeControl_Multi class functionality, safety considerations, usage patterns, and integration requirements for multirotor attitude control in ArduPilot systems.