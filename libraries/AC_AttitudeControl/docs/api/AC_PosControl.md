# AC_PosControl API Documentation

## Overview

The `AC_PosControl` class provides comprehensive 3D position control for autonomous vehicles, implementing advanced algorithms for waypoint navigation, velocity control, and trajectory generation. This class serves as the core position controller for ArduPilot's autonomous navigation system, supporting precise position hold, smooth waypoint following, and terrain-following capabilities.

**Key Capabilities:**
- **3D Position Control**: Independent horizontal (NE) and vertical (U) axis control with configurable limits
- **Trajectory Generation**: Jerk-limited path planning for smooth, comfortable flight profiles
- **Waypoint Navigation**: Precise waypoint following with configurable approach parameters
- **Terrain Following**: Adaptive altitude control maintaining safe terrain clearance
- **Safety Systems**: Built-in failsafes, boundary checking, and emergency recovery modes
- **Multi-Vehicle Support**: Optimized control gains for planes, copters, rovers, and submarines

## Architecture

```mermaid
classDiagram
    class AC_PosControl {
        +Vector3p _pos_estimate_neu_m
        +Vector3f _vel_estimate_neu_ms
        +Vector3f _accel_target_neu_mss
        +AC_P_2D _p_pos_ne_m
        +AC_PID_2D _pid_vel_ne_cm
        +AC_PID_Basic _pid_vel_u_cm
        +update_NE_controller()
        +update_U_controller()
        +input_pos_NEU_m()
        +get_pos_target_NEU_m()
    }
    
    AC_PosControl --> AP_AHRS_View
    AC_PosControl --> AP_Motors
    AC_PosControl --> AC_AttitudeControl
    AC_PosControl --> AC_P_2D
    AC_PosControl --> AC_PID_2D
    AC_PosControl --> AC_PID_Basic
```

## Safety-Critical Design Principles

**⚠️ WARNING: This controller directly affects vehicle stability and safety. Improper configuration can result in loss of control, crashes, or injury.**

### Critical Safety Features

1. **Position Error Limits**: Maximum position errors are constrained to prevent flyaways
2. **Acceleration Limiting**: Output acceleration is bounded by lean angle limits
3. **Velocity Saturation**: Speed limits prevent excessive velocities that could cause instability
4. **EKF Reset Handling**: Automatic recovery from navigation system resets
5. **Vibration Compensation**: Fallback modes when sensor data becomes unreliable

## Core Control Loops

### Horizontal Position Control (NE Axis)

The horizontal position controller implements a cascaded control structure:

**Position → Velocity → Acceleration → Attitude**

```cpp
/**
 * @brief Updates the horizontal (NE) position controller
 * @details Implements a three-stage cascaded controller:
 *          1. Position P controller: converts position error to velocity setpoint
 *          2. Velocity PID controller: converts velocity error to acceleration command
 *          3. Acceleration limiter: constrains output within lean angle limits
 * 
 * @warning This method must be called at consistent intervals (typically 400Hz)
 * @warning All desired targets must be set before calling this method
 * 
 * Control Flow:
 * - Position Error → P Controller → Velocity Target
 * - Velocity Error → PID Controller → Acceleration Target  
 * - Acceleration → Lean Angle Conversion → Attitude Commands
 * 
 * Safety Features:
 * - Automatic lean angle limiting prevents dangerous attitudes
 * - EKF reset detection and recovery
 * - Vibration compensation fallback modes
 * 
 * @note Output acceleration is limited by ANGLE_MAX parameter
 * @note I-term windup protection during external limiting
 */
void update_NE_controller();
```

### Vertical Position Control (U Axis)

The vertical controller provides altitude and climb rate control:

```cpp
/**
 * @brief Updates the vertical (U) position controller
 * @details Implements altitude control through cascaded position and velocity loops
 *          with acceleration feedforward for improved response
 * 
 * Control Stages:
 * 1. Position P controller: altitude error → climb rate command
 * 2. Velocity PID controller: climb rate error → acceleration command
 * 3. Acceleration PID controller: acceleration → throttle output
 * 
 * @warning Vertical control directly affects altitude safety
 * @warning Improper tuning can cause altitude oscillations or loss of altitude hold
 * 
 * Safety Features:
 * - Configurable climb/descent rate limits
 * - Altitude error bounds to prevent excessive climb rates
 * - Throttle saturation detection and compensation
 * 
 * @note Positive acceleration commands climb, negative commands descend
 * @note Controller automatically compensates for gravity (9.81 m/s²)
 */
void update_U_controller();
```

## Position Input Methods

### 3D Position Control

```cpp
/**
 * @brief Sets target position with terrain-aware trajectory generation
 * @param pos_neu_m Target position in NEU frame relative to EKF origin [m]
 * @param pos_terrain_target_alt_m Target terrain altitude for terrain following [m]
 * @param terrain_buffer_m Minimum clearance above terrain [m]
 * 
 * @details Generates smooth, jerk-limited trajectory to target position while
 *          maintaining safe terrain clearance. Uses configurable acceleration
 *          and jerk limits for comfortable flight profiles.
 * 
 * Trajectory Generation:
 * - S-curve acceleration profiles minimize jerk for passenger comfort
 * - Terrain clearance maintained throughout horizontal movement
 * - Automatic speed reduction near terrain obstacles
 * 
 * @warning terrain_buffer_m must be positive to ensure terrain clearance
 * @warning Large position changes may take significant time to complete
 * 
 * @note Terrain following requires valid terrain database
 * @note Position updates are smoothed over multiple control cycles
 */
void input_pos_NEU_m(const Vector3p& pos_neu_m, 
                     float pos_terrain_target_alt_m, 
                     float terrain_buffer_m);
```

### Horizontal Position and Velocity Control

```cpp
/**
 * @brief Sets horizontal position, velocity, and acceleration targets with jerk limiting
 * @param pos_ne_m [in/out] Desired NE position [m], updated with shaped trajectory
 * @param vel_ne_ms [in/out] Desired NE velocity [m/s], updated with shaped trajectory  
 * @param accel_ne_mss Desired NE acceleration [m/s²]
 * @param limit_output Apply acceleration limits to combined (desired + correction) output
 * 
 * @details Implements sophisticated trajectory shaping to ensure smooth, 
 *          jerk-limited motion profiles. Input values are modified to follow
 *          physically realizable trajectories within configured constraints.
 * 
 * Kinematic Constraints:
 * - Maximum velocity: set via set_max_speed_accel_NE_m()
 * - Maximum acceleration: limited by lean angle constraints
 * - Maximum jerk: prevents abrupt acceleration changes
 * 
 * @warning Input vectors are modified by this function
 * @warning limit_output=true may significantly reduce response for large errors
 * 
 * Algorithm Details:
 * - Uses fourth-order kinematic equations for smooth transitions
 * - Jerk limiting prevents uncomfortable acceleration changes
 * - Automatic trajectory modification to respect vehicle limits
 * 
 * @param limit_output true: limit total output, false: limit only desired trajectory
 * 
 * @note Call update_NE_controller() after setting targets
 * @note Trajectory shaping may extend time to reach target
 */
void input_pos_vel_accel_NE_m(Vector2p& pos_ne_m, 
                              Vector2f& vel_ne_ms, 
                              const Vector2f& accel_ne_mss, 
                              bool limit_output = true);
```

### Vertical Control Methods

```cpp
/**
 * @brief Controls descent rate for landing operations
 * @param vel_u_ms Desired vertical velocity [m/s] (negative = descent)
 * @param ignore_descent_limit Override configured maximum descent rate
 * 
 * @details Specialized landing controller that provides smooth, controlled
 *          descent with optional override of normal speed limits for
 *          emergency landing scenarios.
 * 
 * Landing Safety Features:
 * - Gradual acceleration changes prevent hard landings
 * - Configurable descent rate limiting (unless overridden)
 * - Automatic ground detection integration
 * 
 * @warning ignore_descent_limit=true can cause hard landings
 * @warning Excessive descent rates may damage vehicle or payload
 * 
 * @param vel_u_ms Negative values indicate descent (e.g., -1.5 m/s)
 * @param ignore_descent_limit true for emergency landings, false for normal descent
 * 
 * @note Designed for final approach phase of landing
 * @note Integrates with ground detection systems
 */
void land_at_climb_rate_m(float vel_u_ms, bool ignore_descent_limit);

/**
 * @brief Sets altitude target with smooth trajectory generation
 * @param pos_u_m Target altitude above EKF origin [m]
 * 
 * @details Generates jerk-limited vertical trajectory to new altitude while
 *          respecting configured climb/descent rate limits. Provides smooth
 *          altitude changes for passenger comfort.
 * 
 * Altitude Control Features:
 * - Smooth acceleration profiles prevent altitude oscillations
 * - Automatic rate limiting based on vehicle configuration
 * - Integration with terrain following systems
 * 
 * @warning Large altitude changes may take significant time
 * @warning Does not include obstacle avoidance - use with caution
 * 
 * @note Altitude is relative to EKF origin, not ground level
 * @note Trajectory may be modified by terrain following logic
 */
void set_alt_target_with_slew_m(float pos_u_m);
```

## Waypoint Navigation

### Stopping Point Calculations

```cpp
/**
 * @brief Calculates horizontal stopping distance based on current motion
 * @param stopping_point_neu_m [out] Calculated stopping position [m]
 * 
 * @details Computes the position where the vehicle would naturally stop
 *          given current velocity and maximum deceleration constraints.
 *          Used for waypoint approach and obstacle avoidance planning.
 * 
 * Calculation Method:
 * - Uses kinematic equations with current velocity and acceleration
 * - Applies maximum deceleration limits from configuration
 * - Accounts for vehicle-specific performance characteristics
 * 
 * Applications:
 * - Waypoint approach distance calculation
 * - Obstacle avoidance planning
 * - Emergency stopping distance estimation
 * 
 * @warning Stopping distance increases with velocity squared
 * @warning Does not account for external forces (wind, current)
 * 
 * @note Calculation assumes optimal deceleration conditions
 * @note Used internally for waypoint transition timing
 */
void get_stopping_point_NE_m(Vector2p &stopping_point_neu_m) const;

/**
 * @brief Calculates vertical stopping distance for current climb/descent
 * @param stopping_point_u_m [out] Calculated stopping altitude [m]
 * 
 * @details Determines altitude where vehicle would stop given current
 *          vertical velocity and maximum deceleration. Critical for
 *          terrain avoidance and altitude waypoint planning.
 * 
 * @warning Stopping distance calculation critical for terrain safety
 * @warning Upward motion requires significant stopping distance
 * 
 * @note Used for terrain collision avoidance
 * @note Integrates with altitude waypoint logic
 */
void get_stopping_point_U_m(postype_t &stopping_point_u_m) const;
```

## Configuration and Limits

### Speed and Acceleration Limits

```cpp
/**
 * @brief Configures horizontal speed and acceleration limits
 * @param speed_ms Maximum horizontal speed [m/s]
 * @param accel_mss Maximum horizontal acceleration [m/s²]
 * 
 * @details Sets kinematic limits for horizontal trajectory generation.
 *          These limits directly affect waypoint approach speeds,
 *          stopping distances, and overall flight performance.
 * 
 * Parameter Guidelines:
 * - speed_ms: Balance between efficiency and safety (typical: 5-15 m/s)
 * - accel_mss: Limited by lean angle capability (typical: 1-3 m/s²)
 * 
 * @warning Excessive speeds may cause loss of control in wind
 * @warning Acceleration limited by ANGLE_MAX parameter
 * 
 * Vehicle-Specific Recommendations:
 * - Copter: speed=5-10 m/s, accel=2-3 m/s²
 * - Plane: speed=10-20 m/s, accel=1-2 m/s²
 * - Rover: speed=2-8 m/s, accel=1-2 m/s²
 * 
 * @note Changes take effect on next trajectory generation
 * @note Actual performance may be limited by vehicle dynamics
 */
void set_max_speed_accel_NE_m(float speed_ms, float accel_mss);

/**
 * @brief Configures vertical speed and acceleration limits
 * @param speed_down_ms Maximum descent rate [m/s] (negative value)
 * @param speed_up_ms Maximum climb rate [m/s] (positive value)
 * @param accel_mss Maximum vertical acceleration [m/s²]
 * 
 * @details Sets vertical motion limits for safe altitude control.
 *          Descent rates are automatically made negative for safety.
 * 
 * Safety Considerations:
 * - speed_down_ms: Prevent hard landings (typical: -1.5 to -3 m/s)
 * - speed_up_ms: Prevent stall conditions (typical: 2-5 m/s)
 * - accel_mss: Match vehicle thrust capability (typical: 2-4 m/s²)
 * 
 * @warning Excessive descent rates can cause hard landings
 * @warning Climb rates must not exceed vehicle thrust capability
 * 
 * @param speed_down_ms Descent rate (automatically made negative)
 * @param speed_up_ms Climb rate (must be positive)
 * @param accel_mss Vertical acceleration limit
 * 
 * @note Actual rates may be limited by throttle saturation
 */
void set_max_speed_accel_U_m(float speed_down_ms, float speed_up_ms, float accel_mss);
```

### Position Error Limits

```cpp
/**
 * @brief Sets maximum allowed horizontal position error
 * @param error_max_m Maximum position error before saturation [m]
 * 
 * @details Constrains the output of the horizontal position P controller
 *          to prevent excessive velocity commands from large position errors.
 *          Critical for preventing flyaways and maintaining stable control.
 * 
 * Error Limiting Strategy:
 * - Large position errors are clamped to prevent excessive response
 * - Maintains proportional control for small errors
 * - Prevents integrator windup in downstream controllers
 * 
 * Tuning Guidelines:
 * - Small values (1-2m): Conservative, stable, slower response
 * - Large values (5-10m): Aggressive, faster, potentially unstable
 * - Match to expected navigation accuracy and vehicle size
 * 
 * @warning Small limits may cause slow response to waypoint changes
 * @warning Large limits may cause overshoot and oscillation
 * 
 * @note Does not affect accuracy, only response to large errors
 * @note Typical values: 2-5 meters for most applications
 */
void set_pos_error_max_NE_m(float error_max_m);
```

## State Accessors

### Position Information

```cpp
/**
 * @brief Returns current estimated position in NEU frame
 * @return Current position relative to EKF origin [m]
 * 
 * @details Provides the latest position estimate from the navigation system.
 *          This is the controller's best estimate of actual vehicle position
 *          used for all control calculations.
 * 
 * Coordinate System:
 * - North: Positive values indicate north of EKF origin
 * - East: Positive values indicate east of EKF origin  
 * - Up: Positive values indicate above EKF origin
 * 
 * @note Position is relative to EKF origin, not GPS coordinates
 * @note Updated by update_estimates() before each control cycle
 * @note Accuracy depends on EKF health and sensor quality
 */
const Vector3p& get_pos_estimate_NEU_m() const { return _pos_estimate_neu_m; }

/**
 * @brief Returns current position target in NEU frame
 * @return Target position for controller [m]
 * 
 * @details Provides the current target position that the controller is
 *          attempting to reach. This may differ from desired position
 *          due to trajectory shaping and kinematic constraints.
 * 
 * Target vs Desired Position:
 * - Target: Actual setpoint sent to controller (shaped trajectory)
 * - Desired: Ultimate goal position (may be reached gradually)
 * 
 * @note Target position changes smoothly due to trajectory generation
 * @note May lag behind desired position for large position changes
 */
const Vector3p& get_pos_target_NEU_m() const { return _pos_target_neu_m; }

/**
 * @brief Returns position error vector between target and estimated position
 * @return Position error in NEU frame [m]
 * 
 * @details Calculates the error vector from estimated position to target
 *          position. Used for monitoring controller performance and
 *          detecting navigation problems.
 * 
 * Error Interpretation:
 * - Small errors (<1m): Good tracking performance
 * - Medium errors (1-5m): Acceptable tracking, check tuning
 * - Large errors (>5m): Poor tracking, investigate navigation/tuning
 * 
 * @note Persistent large errors may indicate EKF problems
 * @note Error magnitude affects controller aggressiveness
 */
const Vector3f get_pos_error_NEU_m() const;
```

### Velocity Information

```cpp
/**
 * @brief Returns current estimated velocity in NEU frame
 * @return Current velocity estimate [m/s]
 * 
 * @details Provides velocity estimate from navigation system used for
 *          velocity control and trajectory generation. Quality of this
 *          estimate directly affects control performance.
 * 
 * Velocity Sources:
 * - GPS velocity (high accuracy, low frequency)
 * - IMU integration (high frequency, drift prone)
 * - Optical flow (indoor/GPS-denied environments)
 * 
 * @note Velocity estimate quality affects control stability
 * @note Vibration can degrade velocity estimation accuracy
 */
const Vector3f& get_vel_estimate_NEU_ms() const { return _vel_estimate_neu_ms; }

/**
 * @brief Returns current velocity target in NEU frame
 * @return Target velocity for controller [m/s]
 * 
 * @details Current velocity setpoint generated by position controller
 *          and trajectory shaping algorithms. Used as reference for
 *          velocity control loop.
 * 
 * @note Target velocity includes feedforward and correction components
 * @note May differ from desired velocity due to controller corrections
 */
const Vector3f& get_vel_target_NEU_ms() const { return _vel_target_neu_ms; }
```

### Acceleration and Attitude Outputs

```cpp
/**
 * @brief Returns target acceleration command in NEU frame
 * @return Acceleration command [m/s²]
 * 
 * @details Final acceleration command sent to attitude controller for
 *          conversion to roll/pitch commands. Represents the sum of
 *          feedforward and feedback control components.
 * 
 * @note Horizontal acceleration limited by lean angle constraints
 * @note Vertical acceleration accounts for gravity compensation
 */
const Vector3f& get_accel_target_NEU_mss() const { return _accel_target_neu_mss; }

/**
 * @brief Returns desired roll angle for attitude controller
 * @return Roll angle command [radians]
 * 
 * @details Roll angle computed from horizontal acceleration commands.
 *          Positive roll = right roll for standard vehicle conventions.
 * 
 * @warning Roll angle limited by ANGLE_MAX parameter
 * @note Computed from north acceleration via vehicle dynamics
 */
float get_roll_rad() const { return _roll_target_rad; }

/**
 * @brief Returns desired pitch angle for attitude controller  
 * @return Pitch angle command [radians]
 * 
 * @details Pitch angle computed from horizontal acceleration commands.
 *          Positive pitch = nose up for standard vehicle conventions.
 * 
 * @warning Pitch angle limited by ANGLE_MAX parameter
 * @note Computed from east acceleration via vehicle dynamics
 */
float get_pitch_rad() const { return _pitch_target_rad; }

/**
 * @brief Returns desired yaw angle for attitude controller
 * @return Yaw angle command [radians]
 * 
 * @details Yaw angle computed to align with direction of travel when
 *          horizontal velocity exceeds 5% of maximum configured speed.
 *          Provides coordinated turns for efficient flight.
 * 
 * @note Yaw automatically aligns with velocity vector
 * @note Zero yaw rate command when hovering or moving slowly
 */
float get_yaw_rad() const { return _yaw_target_rad; }
```

## Initialization and Control Flow

### Controller Initialization

```cpp
/**
 * @brief Initializes horizontal controller to stationary stopping point
 * 
 * @details Configures NE controller for smooth startup from unknown initial
 *          position. Sets targets to current estimated position with zero
 *          velocity and acceleration for bump-free initialization.
 * 
 * Use Cases:
 * - Vehicle startup when position is unknown
 * - Recovery from navigation system resets
 * - Transition from manual to automatic control
 * 
 * @note Does not require prior knowledge of vehicle position
 * @note Results in immediate stable hover at current location
 * @note Call before first position command in new flight mode
 */
void init_NE_controller_stopping_point();

/**
 * @brief Initializes vertical controller preventing descent
 * 
 * @details Sets up altitude controller to maintain or gain altitude only.
 *          Used during takeoff and safety scenarios where descent must
 *          be prevented until safe altitude is reached.
 * 
 * Safety Features:
 * - Prevents downward velocity commands
 * - Maintains current altitude as minimum
 * - Allows climb commands for altitude gain
 * 
 * @warning Only use when ground clearance is uncertain
 * @note Typically used during takeoff sequences
 * @note Must be reset for normal altitude control
 */
void init_U_controller_no_descent();
```

### Control Loop Flow

```cpp
/**
 * @brief Updates position estimates from navigation system
 * @param high_vibes Enable vibration compensation mode
 * 
 * @details Retrieves latest position and velocity estimates from EKF and
 *          updates internal state. When high_vibes is true, disables use
 *          of horizontal velocity estimates to prevent vibration-induced
 *          instability.
 * 
 * Vibration Compensation:
 * - Detects high-vibration conditions from IMU data
 * - Falls back to GPS-only horizontal velocity
 * - Maintains vertical velocity estimates
 * - Reduces control authority to prevent oscillation
 * 
 * @warning Must be called before controller updates
 * @warning High vibration mode reduces performance but improves safety
 * 
 * @param high_vibes true: enable vibration compensation, false: normal operation
 * 
 * @note Call at beginning of each control cycle
 * @note Vibration mode automatically reduces aggressiveness
 */
void update_estimates(bool high_vibes = false);
```

## Advanced Features

### Terrain Following

```cpp
/**
 * @brief Returns terrain-aware velocity scaling factor
 * @param pos_terrain_u_m Current terrain altitude [m]
 * @param pos_terrain_u_buffer_m Required terrain clearance [m]
 * @return Velocity scale factor [0-1]
 * 
 * @details Calculates horizontal velocity scaling to maintain safe terrain
 *          clearance during horizontal movement. Reduces speed when
 *          approaching terrain limits to prevent buffer violations.
 * 
 * Terrain Safety Algorithm:
 * - Monitors terrain clearance vs. required buffer
 * - Reduces horizontal speed when clearance decreases
 * - Prevents rapid descent into terrain during horizontal movement
 * 
 * @warning Returns 0 when terrain clearance is critically low
 * @warning Requires valid terrain database for accurate operation
 * 
 * @note Scale factor multiplies horizontal velocity commands
 * @note Used internally by position controller for terrain safety
 */
float pos_terrain_U_scaler_m(float pos_terrain_u_m, float pos_terrain_u_buffer_m) const;
```

### Offset Control

```cpp
/**
 * @brief Sets position/velocity/acceleration offsets for advanced control
 * @param pos_offset_target_ne_m Position offset target [m]
 * @param vel_offset_target_ne_ms Velocity offset target [m/s]  
 * @param accel_offset_target_ne_mss Acceleration offset target [m/s²]
 * 
 * @details Provides additional control layer for advanced applications like
 *          formation flying, obstacle avoidance, or precision positioning.
 *          Offsets are smoothly applied using trajectory shaping.
 * 
 * Applications:
 * - Formation flying: maintain relative positions
 * - Obstacle avoidance: temporary position adjustments  
 * - Precision operations: fine position corrections
 * - Wind compensation: velocity bias corrections
 * 
 * @warning Offsets must be refreshed every 3 seconds or they timeout
 * @warning Large offsets may violate position/velocity limits
 * 
 * @note Offsets are added to base position/velocity commands
 * @note Timeout prevents runaway offsets from lost communications
 */
void set_posvelaccel_offset_target_NE_m(const Vector2p& pos_offset_target_ne_m,
                                        const Vector2f& vel_offset_target_ne_ms,
                                        const Vector2f& accel_offset_target_ne_mss);
```

### Diagnostic and Debug Features

```cpp
/**
 * @brief Returns crosstrack error for trajectory following
 * @return Lateral distance to trajectory [m]
 * 
 * @details Calculates perpendicular distance from current position to
 *          active trajectory path. Used for navigation performance
 *          monitoring and path following assessment.
 * 
 * @note Positive values indicate right of track
 * @note Used for navigation accuracy assessment
 * @note Zero when following straight-line segments perfectly
 */
float crosstrack_error() const;

/**
 * @brief Returns vertical control authority confidence
 * @return Control confidence [0-1]
 * 
 * @details Provides measure of vertical control effectiveness based on
 *          throttle usage and PID performance. Values near 1 indicate
 *          good control authority, values near 0 indicate limited
 *          authority due to throttle saturation or other constraints.
 * 
 * Authority Assessment:
 * - 1.0: Full control authority available
 * - 0.5: Moderate control authority  
 * - 0.0: Minimal control authority (saturated)
 * 
 * @note Low values may indicate overweight vehicle or component failure
 * @note Used for automatic failsafe decisions
 */
float get_vel_U_control_ratio() const;

/**
 * @brief Writes position controller logs for analysis
 * 
 * @details Outputs comprehensive logging data including desired, target,
 *          and actual positions, velocities, and accelerations for all axes.
 *          Essential for performance analysis and tuning.
 * 
 * Log Messages Generated:
 * - PSCN: North axis position/velocity/acceleration tracking
 * - PSCE: East axis position/velocity/acceleration tracking  
 * - PSCD: Down axis position/velocity/acceleration tracking
 * - PSON/PSOE/PSOD: Offset tracking per axis
 * 
 * @note Call after controller updates for complete log data
 * @note High-rate logging may impact performance on slow systems
 */
void write_log();
```

## Parameter Configuration

### Horizontal Control Parameters

| Parameter | Description | Units | Range | Default |
|-----------|-------------|-------|-------|---------|
| `PSC_POSXY_P` | Horizontal position P gain | - | 0.5-2.0 | 1.0 |
| `PSC_VELXY_P` | Horizontal velocity P gain | - | 1.0-3.0 | 2.0 |
| `PSC_VELXY_I` | Horizontal velocity I gain | - | 0.5-2.0 | 1.0 |
| `PSC_VELXY_D` | Horizontal velocity D gain | - | 0.0-0.5 | 0.25 |
| `PSC_VELXY_IMAX` | Horizontal velocity I limit | m/s² | 100-1000 | 1000 |
| `PSC_VELXY_FLTE` | Horizontal velocity error filter | Hz | 1-10 | 5.0 |

### Vertical Control Parameters

| Parameter | Description | Units | Range | Default |
|-----------|-------------|-------|-------|---------|
| `PSC_POSZ_P` | Vertical position P gain | - | 1.0-3.0 | 1.0 |
| `PSC_VELZ_P` | Vertical velocity P gain | - | 3.0-8.0 | 5.0 |
| `PSC_VELZ_I` | Vertical velocity I gain | - | 0.1-2.0 | 1.0 |
| `PSC_VELZ_IMAX` | Vertical velocity I limit | m/s² | 100-1000 | 1000 |
| `PSC_ACCZ_P` | Vertical acceleration P gain | - | 0.3-0.8 | 0.5 |
| `PSC_ACCZ_I` | Vertical acceleration I gain | - | 0.5-2.0 | 1.0 |
| `PSC_ACCZ_IMAX` | Vertical acceleration I limit | - | 400-800 | 800 |

### Advanced Parameters

| Parameter | Description | Units | Range | Default |
|-----------|-------------|-------|-------|---------|
| `PSC_ANGLE_MAX` | Maximum lean angle override | degrees | 0-45 | 0 (use ANGLE_MAX) |
| `PSC_JERK_NE` | Horizontal jerk limit | m/s³ | 1-10 | 5.0 |
| `PSC_JERK_U` | Vertical jerk limit | m/s³ | 1-10 | 5.0 |

### Parameter Tuning Guidelines

**Conservative Tuning (Stable, Slower Response):**
```
PSC_POSXY_P = 0.8
PSC_VELXY_P = 1.5
PSC_VELXY_I = 0.8
PSC_VELXY_D = 0.15
```

**Aggressive Tuning (Fast Response, Less Stable):**
```
PSC_POSXY_P = 1.5
PSC_VELXY_P = 2.5
PSC_VELXY_I = 1.5
PSC_VELXY_D = 0.35
```

**Safety Notes:**
- Start with conservative values and increase gradually
- Monitor position hold performance and waypoint tracking
- Reduce gains if oscillations or overshoot occur
- Verify stable flight before autonomous missions

## Usage Examples

### Basic Position Control

```cpp
// Initialize position controller
pos_control.init_NE_controller_stopping_point();
pos_control.init_U_controller_stopping_point();

// Set speed and acceleration limits
pos_control.set_max_speed_accel_NE_m(5.0f, 2.0f);
pos_control.set_max_speed_accel_U_m(-2.0f, 2.5f, 2.5f);

// Navigate to target position
Vector3p target_pos_m{10.0f, 5.0f, 20.0f};
pos_control.input_pos_NEU_m(target_pos_m, 15.0f, 2.0f);

// Run control loop
pos_control.update_estimates(false);
pos_control.update_NE_controller();
pos_control.update_U_controller();

// Get attitude commands for attitude controller
float roll_rad = pos_control.get_roll_rad();
float pitch_rad = pos_control.get_pitch_rad();
float yaw_rad = pos_control.get_yaw_rad();
```

### Waypoint Navigation

```cpp
// Check if close to current waypoint
Vector2p stopping_point_ne_m;
pos_control.get_stopping_point_NE_m(stopping_point_ne_m);

Vector3p current_target = pos_control.get_pos_target_NEU_m();
float distance_to_wp = (stopping_point_ne_m - current_target.xy()).length();

if (distance_to_wp < 2.0f) {
    // Advance to next waypoint
    Vector3p next_waypoint_m{25.0f, 15.0f, 25.0f};
    pos_control.input_pos_NEU_m(next_waypoint_m, 20.0f, 3.0f);
}
```

### Landing Control

```cpp
// Soften position control for landing
pos_control.soften_for_landing_NE();

// Controlled descent
pos_control.land_at_climb_rate_m(-1.0f, false);
pos_control.update_U_controller();

// Check for ground contact (implementation dependent)
if (ground_detected) {
    // Emergency stop - ignore descent limits
    pos_control.land_at_climb_rate_m(-0.5f, true);
}
```

## Integration with ArduPilot Systems

### Attitude Controller Interface

The position controller generates attitude commands consumed by `AC_AttitudeControl`:

```cpp
// Position controller outputs attitude setpoints
float roll_target = pos_control.get_roll_rad();
float pitch_target = pos_control.get_pitch_rad();
float yaw_target = pos_control.get_yaw_rad();
float yaw_rate_target = pos_control.get_yaw_rate_rads();

// Pass to attitude controller
attitude_control.input_euler_angle_roll_pitch_yaw(
    roll_target, pitch_target, yaw_target, true);
attitude_control.input_rate_bf_yaw_target(yaw_rate_target);
```

### Navigation System Integration

Position estimates come from the ArduPilot navigation system:

```cpp
// Update estimates from AHRS/EKF
bool high_vibration = imu.get_vibration_level() > 30;
pos_control.update_estimates(high_vibration);

// EKF position and velocity automatically retrieved
Vector3p current_pos = pos_control.get_pos_estimate_NEU_m();
Vector3f current_vel = pos_control.get_vel_estimate_NEU_ms();
```

### Mission Planning Integration

```cpp
// Mission command: Navigate to waypoint
void handle_nav_waypoint(const Vector3f& wp_location) {
    // Convert GPS to local coordinates
    Vector3p local_pos_m = convert_gps_to_local(wp_location);
    
    // Get terrain altitude if available
    float terrain_alt_m = get_terrain_altitude(wp_location);
    float terrain_buffer_m = 10.0f; // 10m clearance
    
    // Command position controller
    pos_control.input_pos_NEU_m(local_pos_m, terrain_alt_m, terrain_buffer_m);
}
```

## Error Handling and Failsafes

### EKF Reset Recovery

```cpp
/**
 * @brief Handles EKF position resets automatically
 * 
 * @details The position controller automatically detects and responds to
 *          EKF position resets that can occur due to GPS glitches,
 *          sensor failures, or other navigation anomalies.
 * 
 * Reset Response:
 * - Detects position discontinuities in EKF
 * - Adjusts internal targets to prevent control transients
 * - Maintains stable control during navigation system resets
 * - Logs reset events for analysis
 * 
 * @warning Large resets may indicate serious navigation problems
 * @note Automatic reset handling prevents control system upsets
 */
void handle_ekf_NE_reset();
void handle_ekf_U_reset();
```

### Vibration Compensation

```cpp
/**
 * @brief Enables vibration compensation mode
 * @param on_off true: enable compensation, false: normal operation
 * 
 * @details High vibration can corrupt velocity estimates and cause
 *          position control instability. Vibration compensation mode
 *          reduces reliance on velocity estimates and limits
 *          control aggressiveness.
 * 
 * Compensation Features:
 * - Reduced velocity estimation weight
 * - Lower control gains
 * - Increased position error tolerance
 * - Alternative throttle control methods
 * 
 * @warning Compensation mode reduces position hold performance
 * @note Automatically enabled by flight mode logic when needed
 */
void set_vibe_comp(bool on_off);
```

### Position Error Monitoring

```cpp
// Monitor position errors for failsafe decisions
Vector3f pos_error = pos_control.get_pos_error_NEU_m();
float horizontal_error = pos_error.xy().length();
float vertical_error = fabsf(pos_error.z);

// Check for excessive position errors
if (horizontal_error > 10.0f) {
    // Large horizontal error - possible GPS problem
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Large position error: %.1fm", horizontal_error);
    // Consider switching to stabilize mode
}

if (vertical_error > 5.0f) {
    // Large altitude error - check barometer/EKF
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Large altitude error: %.1fm", vertical_error);
    // Consider altitude hold only
}
```

## Performance Optimization

### High-Frequency Operation

The position controller is designed for high-frequency operation (400Hz typical):

```cpp
// Efficient control loop structure
void fast_loop() {
    // Update position estimates (lightweight)
    pos_control.update_estimates();
    
    // Run position controllers (optimized algorithms)
    pos_control.update_NE_controller();
    pos_control.update_U_controller();
    
    // Extract attitude commands (simple accessors)
    attitude_control.input_euler_angle_roll_pitch_yaw(
        pos_control.get_roll_rad(),
        pos_control.get_pitch_rad(), 
        pos_control.get_yaw_rad(), true);
}
```

### Memory Usage Optimization

```cpp
// Position controller uses fixed memory allocation
// No dynamic memory allocation during operation
// Suitable for resource-constrained embedded systems

// Stack usage is minimal and deterministic
// Safe for real-time operation without heap fragmentation
```

## Thread Safety and Real-Time Considerations

### Real-Time Safety

```cpp
/**
 * @warning The position controller is NOT thread-safe
 * @warning All methods must be called from the same thread
 * @warning Timing between calls must be consistent for proper operation
 * 
 * Real-Time Requirements:
 * - update_estimates() must be called before controller updates
 * - Controller updates must occur at consistent intervals (400Hz typical)
 * - Avoid blocking operations during controller execution
 * - Input methods can be called at lower rates (50Hz typical)
 */
```

### Timing Requirements

```cpp
// Proper timing sequence
void control_loop() {
    static uint64_t last_time_us = 0;
    uint64_t now_us = AP_HAL::micros64();
    float dt_s = (now_us - last_time_us) * 1e-6f;
    last_time_us = now_us;
    
    // Set timestep for consistent operation
    pos_control.set_dt_s(dt_s);
    
    // Update estimates first
    pos_control.update_estimates();
    
    // Then run controllers
    pos_control.update_NE_controller();
    pos_control.update_U_controller();
}
```

---

## See Also

- **AC_AttitudeControl**: Attitude controller that receives position controller outputs
- **AP_AHRS**: Navigation system providing position and velocity estimates  
- **AP_WPNav**: Waypoint navigation library building on position control
- **AP_Mission**: Mission planning system using position control for navigation
- **AC_PID**: PID controller implementations used internally
- **ArduPilot Flight Modes**: Various flight modes utilizing position control

## Version History

- **4.0.0**: Initial comprehensive API documentation
- **4.1.0**: Added terrain following and offset control documentation
- **4.2.0**: Enhanced safety documentation and parameter guidelines
- **4.3.0**: Added vibration compensation and EKF reset handling

---

*This documentation covers ArduPilot 4.3+ position control implementation. For vehicle-specific integration details, refer to the individual vehicle documentation (ArduCopter, ArduPlane, ArduRover, ArduSub).*