# AC_AttitudeControl API Documentation

## Overview

The `AC_AttitudeControl` class provides comprehensive attitude stabilization and control functionality for autonomous vehicles, implementing cascaded control loops that convert attitude setpoints into motor commands. This is a critical safety system that maintains vehicle stability across all flight modes.

**Safety Notice**: This class implements safety-critical flight control algorithms. Improper configuration or usage can result in vehicle loss or injury. All parameter changes must be validated through proper testing procedures.

## Architecture

### Control Loop Hierarchy

```mermaid
graph TD
    A[Attitude Setpoint] --> B[Attitude Controller]
    B --> C[Angular Rate Target]
    C --> D[Rate Controller]
    D --> E[Motor Commands]
    
    F[Gyroscope] --> D
    G[AHRS Attitude] --> B
```

The attitude control system implements a cascaded control architecture:
- **Outer Loop**: Attitude error → Angular rate target (P controller)
- **Inner Loop**: Rate error → Motor output (PID controller)

## Class Definition

```cpp
class AC_AttitudeControl {
public:
    /**
     * @brief Constructor for attitude control system
     * 
     * @param ahrs Reference to Attitude and Heading Reference System
     * @param aparm Reference to vehicle parameters for angle limits
     * @param motors Reference to motor output system
     * 
     * @note This constructor initializes all control parameters to safe defaults
     *       and establishes the singleton instance for system-wide access
     */
    AC_AttitudeControl(AP_AHRS_View &ahrs,
                       const AP_MultiCopter &aparm,
                       AP_Motors& motors);

    /**
     * @brief Get singleton instance of attitude controller
     * 
     * @return Pointer to the active attitude controller instance
     * 
     * @warning Only one attitude controller instance should exist per vehicle
     */
    static AC_AttitudeControl *get_singleton(void);
};
```

## Core Control Functions

### Timing and State Management

```cpp
/**
 * @brief Sets the internal controller timestep
 * 
 * @param dt_s Elapsed time since last controller update in seconds
 * 
 * @details This timestep is critical for proper control loop operation.
 *          It's used in rate limiting, acceleration calculations, and
 *          integration steps. Must be called before each control cycle.
 * 
 * @warning Incorrect timestep values can cause control instability
 */
void set_dt_s(float dt_s);

/**
 * @brief Returns the internal controller timestep
 * 
 * @return Current timestep in seconds
 */
float get_dt_s() const;
```

### Controller Reset and Initialization

```cpp
/**
 * @brief Reset attitude controller to current vehicle state
 * 
 * @details Initializes attitude targets to current vehicle orientation
 *          and angular velocity targets to current gyro readings.
 *          Critical for preventing sudden attitude jumps during mode changes.
 * 
 * @note This function must be called when:
 *       - Switching to stabilized flight modes
 *       - After extended periods without attitude control
 *       - Following control system failures
 * 
 * @warning Failure to reset properly can cause aggressive attitude corrections
 */
void relax_attitude_controllers();

/**
 * @brief Reset rate controller integrator terms
 * 
 * @details Clears accumulated integral errors in rate PIDs.
 *          Used to prevent integrator windup during mode transitions
 *          or after periods of saturated control.
 * 
 * @note Called automatically by relax_attitude_controllers()
 */
void reset_rate_controller_I_terms();

/**
 * @brief Smoothly decay rate controller I-terms to zero
 * 
 * @details Gradually reduces integrator values over ~0.5 seconds
 *          to prevent control overshoots during transitions.
 *          Uses exponential decay with time constant AC_ATTITUDE_RATE_RELAX_TC.
 * 
 * @note Preferred over hard reset for smooth transitions
 */
void reset_rate_controller_I_terms_smoothly();
```

### Safety Systems

```cpp
/**
 * @brief Reduce attitude control gains when vehicle is landed
 * 
 * @param landed True if vehicle is on the ground
 * 
 * @details Progressively reduces control authority to prevent ground
 *          resonance oscillations. Applies configurable gain multipliers
 *          for roll, pitch, and yaw axes independently.
 * 
 * @note Gain reduction prevents:
 *       - Ground resonance that can damage vehicle structure
 *       - Excessive motor heating while landed
 *       - Soil/debris disturbance from propwash
 * 
 * @see Parameters: ATC_LAND_R_MULT, ATC_LAND_P_MULT, ATC_LAND_Y_MULT
 */
void landed_gain_reduction(bool landed);

/**
 * @brief Reset attitude targets to current vehicle state
 * 
 * @param reset_rate If true, also reset angular rate targets to current gyro
 * 
 * @details Critical safety function that prevents attitude discontinuities.
 *          Sets both attitude and rate targets to current measured values,
 *          ensuring smooth control handover.
 * 
 * @warning Must be called before enabling attitude control to prevent
 *          sudden attitude corrections that could destabilize the vehicle
 */
void reset_target_and_rate(bool reset_rate = true);

/**
 * @brief Reset only yaw target to current heading
 * 
 * @param reset_rate If true, also reset yaw rate target to current rate
 * 
 * @details Used when maintaining roll/pitch control but allowing
 *          yaw to reset to current heading. Common in GPS rescue modes.
 * 
 * @note Preserves roll and pitch targets while resetting yaw
 */
void reset_yaw_target_and_rate(bool reset_rate = true);
```

## Parameter Access and Configuration

### Acceleration Limits

```cpp
/**
 * @brief Get roll acceleration limit in centidegrees/s²
 * 
 * @return Maximum roll acceleration in centidegrees/s²
 * 
 * @details Limits aggressive roll maneuvers to prevent:
 *          - Structural stress on vehicle frame
 *          - Loss of altitude during aggressive turns
 *          - Passenger discomfort in manned vehicles
 */
float get_accel_roll_max_cdss() const;

/**
 * @brief Set roll acceleration limit
 * 
 * @param accel_roll_max Maximum acceleration in centidegrees/s²
 * 
 * @note Valid range: AC_ATTITUDE_ACCEL_RP_CONTROLLER_MIN_RADSS to
 *       AC_ATTITUDE_ACCEL_RP_CONTROLLER_MAX_RADSS
 * 
 * @warning Excessive values can cause control instability
 */
void set_accel_roll_max_cdss(float accel_roll_max);

/**
 * @brief Set and save roll acceleration limit to persistent storage
 * 
 * @param accel_roll_max Maximum acceleration in centidegrees/s²
 * 
 * @details Identical to set_accel_roll_max_cdss() but also saves
 *          the value to EEPROM for persistence across reboots.
 * 
 * @note Only use when parameter should persist across power cycles
 */
void save_accel_roll_max_cdss(float accel_roll_max);
```

### Angular Velocity Limits

```cpp
/**
 * @brief Get maximum roll angular velocity in degrees/s
 * 
 * @return Maximum roll rate in degrees/s, or 0 if unlimited
 * 
 * @details Angular velocity limits prevent:
 *          - Exceeding actuator bandwidth limitations
 *          - Gyroscopic effects that could affect other axes
 *          - Rates that exceed sensor measurement capabilities
 */
float get_ang_vel_roll_max_degs() const;

/**
 * @brief Set maximum roll angular velocity
 * 
 * @param vel_roll_max Maximum rate in degrees/s (0 = unlimited)
 * 
 * @warning Values above 1080°/s may exceed sensor capabilities
 */
void set_ang_vel_roll_max_degs(float vel_roll_max);
```

### Input Shaping Parameters

```cpp
/**
 * @brief Get rate control input smoothing time constant
 * 
 * @return Time constant in seconds for input smoothing
 * 
 * @details Lower values create sharper response but may cause:
 *          - Increased motor heating
 *          - Higher susceptibility to noise
 *          - Reduced passenger comfort
 */
float get_input_tc() const;

/**
 * @brief Set rate control input smoothing time constant
 * 
 * @param input_tc Time constant in seconds (0.0-1.0)
 * 
 * @details Input shaping provides jerk limiting and noise filtering:
 *          - 0.05s: Very crisp response, high motor stress
 *          - 0.15s: Medium response, balanced performance
 *          - 0.5s: Very soft response, smooth operation
 * 
 * @note Parameter is automatically constrained to valid range
 */
void set_input_tc(float input_tc);
```

## Attitude Control Input Functions

### Quaternion-Based Control

```cpp
/**
 * @brief Set desired attitude using quaternion and angular velocity
 * 
 * @param attitude_desired_quat Desired orientation quaternion (modified by function)
 * @param ang_vel_body_rads Desired angular velocity in body frame [rad/s]
 * 
 * @details Most fundamental attitude control interface. The quaternion is
 *          incrementally updated each timestep, allowing smooth trajectory
 *          following. Angular velocity is shaped by acceleration limits.
 * 
 * @note The input quaternion is modified to track the integrated motion
 * 
 * @warning Ensure quaternion is normalized before calling
 */
virtual void input_quaternion(Quaternion& attitude_desired_quat, 
                            Vector3f ang_vel_body_rads);
```

### Euler Angle Control

```cpp
/**
 * @brief Set desired roll and pitch angles with yaw rate
 * 
 * @param euler_roll_angle_rad Desired roll angle [rad]
 * @param euler_pitch_angle_rad Desired pitch angle [rad]  
 * @param euler_yaw_rate_rads Desired yaw rate [rad/s]
 * 
 * @details Common interface for stabilized flight modes where:
 *          - Roll/pitch are position controlled (angle feedback)
 *          - Yaw is rate controlled (no angle feedback)
 * 
 * @note Used in: Stabilize, AltHold, Loiter, PosHold modes
 * 
 * @warning Roll/pitch angles limited by vehicle angle_max parameter
 */
virtual void input_euler_angle_roll_pitch_euler_rate_yaw_rad(
    float euler_roll_angle_rad, 
    float euler_pitch_angle_rad, 
    float euler_yaw_rate_rads);

/**
 * @brief Set desired roll, pitch, and yaw angles
 * 
 * @param euler_roll_angle_rad Desired roll angle [rad]
 * @param euler_pitch_angle_rad Desired pitch angle [rad]
 * @param euler_yaw_angle_rad Desired yaw angle [rad]
 * @param slew_yaw Enable yaw slew rate limiting
 * 
 * @details Full attitude control with angle feedback on all axes.
 *          Input shaping and yaw slew limits prevent aggressive maneuvers.
 * 
 * @note Used in: Auto, Guided, RTL modes for precise positioning
 * 
 * @warning Rapid yaw changes can cause altitude loss in multicopters
 */
virtual void input_euler_angle_roll_pitch_yaw_rad(
    float euler_roll_angle_rad, 
    float euler_pitch_angle_rad, 
    float euler_yaw_angle_rad, 
    bool slew_yaw);
```

### Rate Control

```cpp
/**
 * @brief Set desired angular rates in earth frame
 * 
 * @param euler_roll_rate_rads Desired roll rate [rad/s] 
 * @param euler_pitch_rate_rads Desired pitch rate [rad/s]
 * @param euler_yaw_rate_rads Desired yaw rate [rad/s]
 * 
 * @details Applies angular rate targets in earth-fixed frame.
 *          Rates are shaped using acceleration limits and converted
 *          to body frame for the rate controller.
 * 
 * @note Earth frame rates are intuitive for pilot input but require
 *       coordinate transformation for implementation
 */
virtual void input_euler_rate_roll_pitch_yaw_rads(
    float euler_roll_rate_rads, 
    float euler_pitch_rate_rads, 
    float euler_yaw_rate_rads);

/**
 * @brief Set desired angular rates in body frame
 * 
 * @param roll_rate_bf_rads Desired roll rate in body frame [rad/s]
 * @param pitch_rate_bf_rads Desired pitch rate in body frame [rad/s] 
 * @param yaw_rate_bf_rads Desired yaw rate in body frame [rad/s]
 * 
 * @details Direct body-frame rate control with acceleration limiting.
 *          Used by fully stabilized acro modes where pilot inputs
 *          are translated to body-frame angular velocities.
 * 
 * @note Body frame control provides consistent feel regardless of attitude
 * 
 * @warning High rates can exceed actuator capabilities
 */
virtual void input_rate_bf_roll_pitch_yaw_rads(
    float roll_rate_bf_rads, 
    float pitch_rate_bf_rads, 
    float yaw_rate_bf_rads);
```

### Advanced Control Functions

```cpp
/**
 * @brief Set thrust vector direction with heading control
 * 
 * @param thrust_vector Desired thrust direction (typically up = [0,0,-1])
 * @param heading_rate_rads Desired heading change rate [rad/s]
 * @param slew_yaw Enable yaw slew rate limiting
 * 
 * @details Advanced control mode that separates thrust direction from
 *          vehicle heading. Used for:
 *          - Tilt-based navigation where thrust points toward waypoint
 *          - Independent payload pointing and vehicle orientation
 *          - Advanced aerobatic maneuvers
 * 
 * @note Thrust vector should be unit length for proper operation
 * 
 * @warning Large thrust angles can reduce vertical thrust authority
 */
virtual void input_thrust_vector_rate_heading_rads(
    const Vector3f& thrust_vector, 
    float heading_rate_rads, 
    bool slew_yaw = true);

/**
 * @brief Apply step change in body-frame angles
 * 
 * @param roll_angle_step_bf_rad Step change in roll [rad]
 * @param pitch_angle_step_bf_rad Step change in pitch [rad]
 * @param yaw_angle_step_bf_rad Step change in yaw [rad]
 * 
 * @details Used for autotuning and system identification.
 *          Applies discrete angular offsets for step response testing.
 * 
 * @note Step inputs bypass normal input shaping for test purposes
 * 
 * @warning Only use during controlled test conditions
 */
virtual void input_angle_step_bf_roll_pitch_yaw_rad(
    float roll_angle_step_bf_rad, 
    float pitch_angle_step_bf_rad, 
    float yaw_angle_step_bf_rad);
```

## Core Control Algorithm

```cpp
/**
 * @brief Main attitude controller computation
 * 
 * @details Implements the core attitude control algorithm:
 *          1. Compute attitude error between target and current attitude
 *          2. Apply P gains to convert angle error to rate target
 *          3. Limit angular acceleration and velocity
 *          4. Update body-frame angular velocity target
 * 
 * @note This function must be called after setting attitude targets
 *       and before running the rate controller
 * 
 * @warning Do not call directly - use appropriate input functions
 */
void attitude_controller_run_quat();

/**
 * @brief Update attitude target based on angular velocity
 * 
 * @details Integrates target angular velocity to update target attitude.
 *          Ensures smooth attitude progression and prevents discontinuities.
 * 
 * @note Called automatically by attitude input functions
 */
void update_attitude_target();
```

## Rate Controller Interface

```cpp
/**
 * @brief Run angular velocity controller and send outputs to motors
 * 
 * @details Pure virtual function that must be implemented by derived classes.
 *          Converts angular velocity targets to motor commands using PID control.
 * 
 * @note Implementation is vehicle-specific (multicopter vs helicopter)
 */
virtual void rate_controller_run() = 0;

/**
 * @brief Reset rate controller internal state
 * 
 * @details Resets smoothing filters and other internal state.
 *          Default implementation is empty - override if needed.
 */
virtual void rate_controller_target_reset();
```

## Utility Functions

### Coordinate Transformations

```cpp
/**
 * @brief Convert euler angle rates to angular velocity
 * 
 * @param att Current attitude quaternion
 * @param euler_rate_rads Euler angle rates [rad/s]
 * @param ang_vel_rads Output angular velocity [rad/s]
 * 
 * @details Transforms 321-intrinsic euler angle derivatives to 
 *          body-frame angular velocity using proper rotation matrices.
 * 
 * @note Required for converting pilot inputs to control commands
 */
void euler_rate_to_ang_vel(const Quaternion& att, 
                          const Vector3f& euler_rate_rads, 
                          Vector3f& ang_vel_rads);

/**
 * @brief Convert angular velocity to euler angle rates
 * 
 * @param att Current attitude quaternion
 * @param ang_vel_rads Angular velocity [rad/s]
 * @param euler_rate_rads Output euler angle rates [rad/s]
 * 
 * @return false if vehicle is pitched ±90° (singularity condition)
 * 
 * @details Inverse transformation from body rates to euler rates.
 *          Fails at gimbal lock conditions (pitch = ±90°).
 * 
 * @warning Check return value to detect singularity conditions
 */
bool ang_vel_to_euler_rate(const Quaternion& att, 
                          const Vector3f& ang_vel_rads, 
                          Vector3f& euler_rate_rads);

/**
 * @brief Convert thrust vector and heading to attitude quaternion
 * 
 * @param thrust_vector Desired thrust direction
 * @param heading_angle_rad Desired heading [rad]
 * @return Target attitude quaternion
 * 
 * @details Computes vehicle orientation that points thrust in the
 *          desired direction while maintaining specified heading.
 */
Quaternion attitude_from_thrust_vector(Vector3f thrust_vector, 
                                     float heading_angle_rad) const;
```

### Input Shaping Algorithms

```cpp
/**
 * @brief Apply acceleration-limited input shaping to angle error
 * 
 * @param error_angle Angle error [rad]
 * @param input_tc Input time constant for smoothing [s]
 * @param accel_max Maximum angular acceleration [rad/s²]
 * @param target_ang_vel Current angular velocity target [rad/s]
 * @param desired_ang_vel Desired angular velocity [rad/s]  
 * @param max_ang_vel Maximum angular velocity [rad/s]
 * @param dt Timestep [s]
 * @return Shaped angular velocity [rad/s]
 * 
 * @details Implements sqrt controller with jerk limiting:
 *          - Provides smooth acceleration to target
 *          - Prevents overshoot with predictive braking
 *          - Applies exponential decay near target
 * 
 * @note This is the core input shaping algorithm used throughout the system
 */
static float input_shaping_angle(float error_angle, float input_tc, 
                               float accel_max, float target_ang_vel, 
                               float desired_ang_vel, float max_ang_vel, 
                               float dt);

/**
 * @brief Apply acceleration limiting to angular velocity request
 * 
 * @param target_ang_vel Current target angular velocity [rad/s]
 * @param desired_ang_vel Desired angular velocity [rad/s]
 * @param accel_max Maximum angular acceleration [rad/s²]
 * @param dt Timestep [s]
 * @param input_tc Input time constant [s]
 * @return Acceleration-limited angular velocity [rad/s]
 * 
 * @details Rate-limited approach to desired angular velocity.
 *          Prevents sudden rate changes that could excite structural modes.
 */
static float input_shaping_ang_vel(float target_ang_vel, 
                                 float desired_ang_vel, 
                                 float accel_max, float dt, 
                                 float input_tc);
```

## Status and Diagnostic Functions

```cpp
/**
 * @brief Get current attitude target as euler angles
 * 
 * @return Target attitude [centidegrees]
 * 
 * @note Centidegrees used for legacy compatibility with telemetry systems
 */
Vector3f get_att_target_euler_cd() const;

/**
 * @brief Get current attitude target as euler angles in radians
 * 
 * @return Target attitude [rad]
 */
const Vector3f& get_att_target_euler_rad() const;

/**
 * @brief Get current attitude target as quaternion
 * 
 * @return Target attitude quaternion
 */
Quaternion get_attitude_target_quat() const;

/**
 * @brief Get angular velocity of attitude target
 * 
 * @return Target angular velocity in target frame [rad/s]
 */
const Vector3f& get_attitude_target_ang_vel() const;

/**
 * @brief Get angle between target and current thrust vectors
 * 
 * @return Thrust angle error [degrees]
 * 
 * @details Indicates how far the vehicle is from its target attitude.
 *          Large errors may indicate:
 *          - Insufficient control authority
 *          - Actuator saturation
 *          - External disturbances
 */
float get_att_error_angle_deg() const;

/**
 * @brief Get current body-frame rate targets
 * 
 * @return Angular velocity targets including system ID offsets [rad/s]
 * 
 * @note Includes both control targets and system identification signals
 */
Vector3f rate_bf_targets() const;
```

## Advanced Features

### System Identification Support

```cpp
/**
 * @brief Set system identification angular velocity for roll axis
 * 
 * @param rate_rads Angular velocity for system ID [rad/s]
 * 
 * @details Adds specified angular velocity to roll rate target for
 *          system identification and autotuning purposes.
 * 
 * @note Signal is reset to zero after each use
 */
void rate_bf_roll_sysid_rads(float rate_rads);

/**
 * @brief Set system identification actuator override for roll
 * 
 * @param command Actuator command override [-1 to +1]
 * 
 * @details Directly overrides motor commands for system identification.
 *          Bypasses normal control loops for excitation testing.
 * 
 * @warning Only use during controlled system identification procedures
 */
void actuator_roll_sysid(float command);

/**
 * @brief Get maximum rate step for system identification
 * 
 * @return Maximum roll rate step that produces full output [rad/s]
 * 
 * @details Calculates rate step size that will result in maximum
 *          controller output after 4 time steps. Used for autotuning.
 */
float max_rate_step_bf_roll();
```

### Throttle and Mixing Control

```cpp
/**
 * @brief Set output throttle with angle boost compensation
 * 
 * @param throttle_in Requested throttle [0-1]
 * @param apply_angle_boost Enable automatic thrust compensation
 * @param filt_cutoff Filter cutoff frequency [Hz]
 * 
 * @details Pure virtual function implemented by vehicle-specific classes.
 *          Applies throttle with compensation for attitude tilt.
 * 
 * @note Angle boost maintains vertical thrust during attitude maneuvers
 */
virtual void set_throttle_out(float throttle_in, bool apply_angle_boost, 
                            float filt_cutoff) = 0;

/**
 * @brief Get throttle increase from angle boost
 * 
 * @return Additional throttle applied for tilt compensation [0-1]
 * 
 * @details Angle boost compensates for reduced vertical thrust
 *          component when vehicle is tilted from vertical.
 */
float angle_boost() const;

/**
 * @brief Get maximum lean angle for altitude hold
 * 
 * @return Maximum safe lean angle [rad]
 * 
 * @details Calculates maximum lean angle that maintains sufficient
 *          vertical thrust for altitude control. Prevents altitude
 *          loss during aggressive attitude maneuvers.
 * 
 * @note Based on available throttle margin and vehicle configuration
 */
virtual float get_althold_lean_angle_max_rad() const;
```

## Safety and Pre-flight Checks

```cpp
/**
 * @brief Perform attitude controller pre-arm safety checks
 * 
 * @param param_prefix Parameter prefix for error reporting
 * @param failure_msg Buffer for error message output
 * @param failure_msg_len Size of error message buffer
 * @return true if all checks pass, false if failures detected
 * 
 * @details Validates attitude controller configuration before flight:
 *          - Parameter ranges within safe limits
 *          - PID gains properly configured
 *          - Angular rate and acceleration limits reasonable
 *          - Required sensors available and healthy
 * 
 * @note Must pass before vehicle arming is permitted
 * 
 * @warning Flying with failed pre-arm checks can result in vehicle loss
 */
bool pre_arm_checks(const char *param_prefix,
                   char *failure_msg,
                   const uint8_t failure_msg_len);

/**
 * @brief Validate attitude control parameters
 * 
 * @details Checks parameter consistency and range limits.
 *          Default implementation is empty - override for vehicle-specific checks.
 * 
 * @note Called once before takeoff to catch configuration errors
 */
virtual void parameter_sanity_check();
```

## Configuration Parameters

### Primary Control Parameters

| Parameter | Description | Range | Default | Safety Notes |
|-----------|-------------|-------|---------|--------------|
| **ATC_ANG_RLL_P** | Roll angle P gain | 3.0-12.0 | 4.5 | Higher values increase responsiveness but may cause oscillation |
| **ATC_ANG_PIT_P** | Pitch angle P gain | 3.0-12.0 | 4.5 | Must match roll gain for balanced control |
| **ATC_ANG_YAW_P** | Yaw angle P gain | 3.0-12.0 | 4.5 | Lower values reduce yaw authority |

### Rate and Acceleration Limits

| Parameter | Description | Range | Default | Safety Notes |
|-----------|-------------|-------|---------|--------------|
| **ATC_ACCEL_R_MAX** | Roll acceleration limit | 0-180000 cd/s² | 110000 | Zero disables limiting - not recommended |
| **ATC_ACCEL_P_MAX** | Pitch acceleration limit | 0-180000 cd/s² | 110000 | Should match roll limit for consistent feel |
| **ATC_ACCEL_Y_MAX** | Yaw acceleration limit | 0-72000 cd/s² | 27000 | Lower than roll/pitch due to yaw coupling |
| **ATC_RATE_R_MAX** | Roll rate limit | 0-1080 deg/s | 0 (unlimited) | Zero allows unlimited rates |
| **ATC_RATE_P_MAX** | Pitch rate limit | 0-1080 deg/s | 0 (unlimited) | Should not exceed actuator capabilities |
| **ATC_RATE_Y_MAX** | Yaw rate limit | 0-1080 deg/s | 0 (unlimited) | High rates can cause altitude loss |

### Input Shaping Parameters

| Parameter | Description | Range | Default | Safety Notes |
|-----------|-------------|-------|---------|--------------|
| **ATC_INPUT_TC** | Input time constant | 0.0-1.0 s | 0.15 | Lower values create sharper response |
| **ATC_SLEW_YAW** | Yaw slew rate limit | 500-18000 cd/s | 6000 | Prevents rapid yaw changes in auto modes |

### Landing Configuration

| Parameter | Description | Range | Default | Safety Notes |
|-----------|-------------|-------|---------|--------------|
| **ATC_LAND_R_MULT** | Landed roll gain multiplier | 0.25-1.0 | 1.0 | Reduce to prevent ground resonance |
| **ATC_LAND_P_MULT** | Landed pitch gain multiplier | 0.25-1.0 | 1.0 | Should match roll multiplier |
| **ATC_LAND_Y_MULT** | Landed yaw gain multiplier | 0.25-1.0 | 1.0 | Can be lower than roll/pitch |

### Advanced Parameters

| Parameter | Description | Values | Default | Safety Notes |
|-----------|-------------|--------|---------|--------------|
| **ATC_RATE_FF_ENAB** | Rate feedforward enable | 0=Disabled, 1=Enabled | 1 | Improves tracking but may increase noise sensitivity |
| **ATC_ANGLE_BOOST** | Angle boost enable | 0=Disabled, 1=Enabled | 1 | Maintains altitude during attitude maneuvers |

## Usage Examples

### Basic Initialization

```cpp
// Initialize attitude controller
AC_AttitudeControl attitude_control(ahrs, vehicle_params, motors);

// Set control timestep (400Hz control loop)
float dt = 0.0025f;  // 2.5ms
attitude_control.set_dt_s(dt);

// Reset to current state before enabling control
attitude_control.relax_attitude_controllers();
```

### Stabilize Mode Implementation

```cpp
// Get pilot inputs (typically from RC receiver)
float pilot_roll_cd = get_pilot_roll_input();    // ±4500 centidegrees
float pilot_pitch_cd = get_pilot_pitch_input();  // ±4500 centidegrees  
float pilot_yaw_rate_cds = get_pilot_yaw_rate(); // Rate in cd/s

// Apply angle limits based on throttle margin
float max_angle_cd = attitude_control.get_althold_lean_angle_max_cd();
pilot_roll_cd = constrain_float(pilot_roll_cd, -max_angle_cd, max_angle_cd);
pilot_pitch_cd = constrain_float(pilot_pitch_cd, -max_angle_cd, max_angle_cd);

// Send to attitude controller
attitude_control.input_euler_angle_roll_pitch_euler_rate_yaw_cd(
    pilot_roll_cd, pilot_pitch_cd, pilot_yaw_rate_cds);

// Run attitude controller
attitude_control.attitude_controller_run_quat();

// Run rate controller (implementation depends on vehicle type)
attitude_control.rate_controller_run();
```

### Auto Mode with Waypoint Navigation

```cpp
// Calculate desired attitude from navigation controller
Vector3f thrust_vector = nav_controller.get_thrust_vector();
float target_heading_rad = nav_controller.get_target_heading();

// Apply thrust vector control with independent heading
attitude_control.input_thrust_vector_heading_rad(
    thrust_vector, target_heading_rad);

// Run control loops
attitude_control.attitude_controller_run_quat();
attitude_control.rate_controller_run();
```

### Acro Mode with Rate Control

```cpp
// Get pilot rate inputs
float roll_rate_rads = get_pilot_roll_rate();
float pitch_rate_rads = get_pilot_pitch_rate();
float yaw_rate_rads = get_pilot_yaw_rate();

// Apply body-frame rate control
attitude_control.input_rate_bf_roll_pitch_yaw_rads(
    roll_rate_rads, pitch_rate_rads, yaw_rate_rads);

// Run only rate controller (no attitude feedback)
attitude_control.rate_controller_run();
```

### Mode Transition Handling

```cpp
void switch_to_stabilize_mode() {
    // Always reset controllers when changing modes
    attitude_control.relax_attitude_controllers();
    
    // Enable rate feedforward for smooth response
    attitude_control.bf_feedforward(true);
    
    // Reset any special configurations
    attitude_control.use_sqrt_controller(true);
    attitude_control.accel_limiting(true);
}

void switch_to_land_mode() {
    // Reset attitude targets to current state
    attitude_control.reset_target_and_rate(true);
    
    // Enable gain reduction for ground contact
    attitude_control.landed_gain_reduction(true);
    
    // Smooth I-term decay to prevent bounce
    attitude_control.reset_rate_controller_I_terms_smoothly();
}
```

### Parameter Tuning Example

```cpp
void configure_attitude_controller() {
    // Set conservative acceleration limits for smooth flight
    attitude_control.set_accel_roll_max_cdss(72000);   // 720 deg/s²
    attitude_control.set_accel_pitch_max_cdss(72000);  // 720 deg/s²
    attitude_control.set_accel_yaw_max_cdss(27000);    // 270 deg/s²
    
    // Set angular velocity limits
    attitude_control.set_ang_vel_roll_max_degs(180);   // 180 deg/s
    attitude_control.set_ang_vel_pitch_max_degs(180);  // 180 deg/s
    attitude_control.set_ang_vel_yaw_max_degs(90);     // 90 deg/s
    
    // Configure input shaping for smooth response
    attitude_control.set_input_tc(0.15f);  // Medium response
    
    // Save critical parameters to persistent storage
    attitude_control.save_accel_roll_max_cdss(72000);
}
```

## Safety Considerations

### Critical Safety Requirements

1. **Always reset controllers during mode changes**
   ```cpp
   attitude_control.relax_attitude_controllers();
   ```

2. **Validate parameters before flight**
   ```cpp
   char error_msg[50];
   if (!attitude_control.pre_arm_checks("ATC", error_msg, sizeof(error_msg))) {
       // Report error and prevent arming
       gcs().send_text(MAV_SEVERITY_CRITICAL, "Attitude controller: %s", error_msg);
       return false;
   }
   ```

3. **Monitor control performance**
   ```cpp
   float attitude_error = attitude_control.get_att_error_angle_deg();
   if (attitude_error > 45.0f) {
       // Excessive attitude error - possible control failure
       trigger_failsafe();
   }
   ```

### Common Failure Modes

| Failure Mode | Symptoms | Mitigation |
|--------------|----------|------------|
| **Oscillation** | High-frequency attitude/rate oscillation | Reduce P gains, increase input time constant |
| **Sluggish Response** | Slow attitude corrections, poor disturbance rejection | Increase P gains, reduce input time constant |
| **Altitude Loss** | Vehicle descends during attitude maneuvers | Enable angle boost, check thrust margins |
| **Ground Resonance** | Oscillation while landed | Enable landed gain reduction |
| **Rate Limiting** | Jerky or stepped responses | Increase acceleration limits |

### Emergency Procedures

```cpp
void attitude_controller_emergency_reset() {
    // Complete controller reset for emergency situations
    attitude_control.relax_attitude_controllers();
    attitude_control.reset_rate_controller_I_terms();
    attitude_control.use_sqrt_controller(true);
    attitude_control.accel_limiting(true);
    
    // Set conservative limits
    attitude_control.set_input_tc(0.25f);  // Soft response
    attitude_control.set_ang_vel_roll_max_degs(90);
    attitude_control.set_ang_vel_pitch_max_degs(90);
    attitude_control.set_ang_vel_yaw_max_degs(45);
}
```

## Thread Safety and Real-Time Considerations

### Thread Safety Notes

- The attitude controller is **not thread-safe** by design for performance reasons
- All attitude control functions must be called from the same thread
- Rate controller may run in a separate thread with proper synchronization
- Use `get_latest_gyro()` for lowest-latency rate control in multi-threaded systems

### Real-Time Performance

- Attitude controller typically runs at 50-400Hz depending on vehicle type
- Rate controller should run at higher frequency (400-8000Hz) for best performance  
- Total execution time should be <25% of loop period to maintain real-time guarantees
- Input shaping algorithms are optimized for deterministic execution time

### Memory Usage

- Attitude controller uses approximately 2KB of RAM for state variables
- No dynamic memory allocation during normal operation
- Parameter storage uses EEPROM/Flash with wear leveling
- Log messages use pre-allocated circular buffers

## Integration with ArduPilot Systems

### Required Dependencies

- **AP_AHRS**: Provides attitude and heading reference
- **AP_Motors**: Motor output and mixing
- **AC_PID**: Rate controller implementation  
- **AP_Param**: Parameter storage and management

### Interface with Flight Modes

```cpp
// Each flight mode implements attitude control differently
class FlightMode {
public:
    virtual void run_attitude_control() {
        // Mode-specific attitude control implementation
        // Must call attitude_controller_run_quat() and rate_controller_run()
    }
};
```

### Logging Integration

The attitude controller automatically logs performance data:
- **RATE**: Rate controller performance and targets
- **ANG**: Attitude targets and current angles  
- Control performance metrics are logged at configurable rates

## Conclusion

The AC_AttitudeControl class provides the foundation for safe and precise vehicle attitude control across all ArduPilot flight modes. Proper understanding and configuration of this system is essential for safe autonomous vehicle operation.

For additional information, consult:
- ArduPilot documentation: https://ardupilot.org/dev/
- Parameter reference: https://ardupilot.org/copter/docs/parameters.html
- Tuning guides: https://ardupilot.org/copter/docs/common-tuning.html

**Remember**: Attitude control is safety-critical. Always test parameter changes in simulation before flight testing, and follow proper test procedures with appropriate safety margins.