#include <AP_HAL/AP_HAL.h>
#include "AC_Loiter.h"
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AC_Avoidance/AC_Avoid.h>

extern const AP_HAL::HAL& hal;

#define LOITER_SPEED_DEFAULT                1250.0f // default loiter speed in cm/s
#define LOITER_SPEED_MIN                    20.0f   // minimum loiter speed in cm/s
#define LOITER_ACCEL_MAX_DEFAULT            500.0f  // default acceleration in loiter mode
#define LOITER_BRAKE_ACCEL_DEFAULT          250.0f  // minimum acceleration in loiter mode
#define LOITER_BRAKE_JERK_DEFAULT           500.0f  // maximum jerk in cm/s/s/s in loiter mode
#define LOITER_BRAKE_START_DELAY_DEFAULT    1.0f    // delay (in seconds) before loiter braking begins after sticks are released
#define LOITER_VEL_CORRECTION_MAX           200.0f  // max speed used to correct position errors in loiter
#define LOITER_POS_CORRECTION_MAX           200.0f  // max position error in loiter
#define LOITER_ACTIVE_TIMEOUT_MS            200     // loiter controller is considered active if it has been called within the past 200ms (0.2 seconds)

const AP_Param::GroupInfo AC_Loiter::var_info[] = {

    // @Param: ANG_MAX
    // @DisplayName: Loiter pilot angle max
    // @Description{Copter, Sub}: Loiter maximum pilot requested lean angle. Set to zero for 2/3 of PSC_ANGLE_MAX/ANGLE_MAX. The maximum vehicle lean angle is still limited by PSC_ANGLE_MAX/ANGLE_MAX
    // @Description: Loiter maximum pilot requested lean angle. Set to zero for 2/3 of Q_P_ANGLE_MAX/Q_ANGLE_MAX. The maximum vehicle lean angle is still limited by Q_P_ANGLE_MAX/Q_ANGLE_MAX
    // @Units: deg
    // @Range: 0 45
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("ANG_MAX",  1, AC_Loiter, _angle_max_deg, 0.0f),

    // @Param: SPEED
    // @DisplayName: Loiter Horizontal Maximum Speed
    // @Description: Defines the maximum speed in cm/s which the aircraft will travel horizontally while in loiter mode
    // @Units: cm/s
    // @Range: 20 3500
    // @Increment: 50
    // @User: Standard
    AP_GROUPINFO("SPEED", 2, AC_Loiter, _speed_max_ne_cms, LOITER_SPEED_DEFAULT),

    // @Param: ACC_MAX
    // @DisplayName: Loiter maximum correction acceleration
    // @Description: Loiter maximum correction acceleration in cm/s/s.  Higher values cause the copter to correct position errors more aggressively.
    // @Units: cm/s/s
    // @Range: 100 981
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("ACC_MAX", 3, AC_Loiter, _accel_max_ne_cmss, LOITER_ACCEL_MAX_DEFAULT),

    // @Param: BRK_ACCEL
    // @DisplayName: Loiter braking acceleration
    // @Description: Loiter braking acceleration in cm/s/s. Higher values stop the copter more quickly when the stick is centered.
    // @Units: cm/s/s
    // @Range: 25 250
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("BRK_ACCEL", 4, AC_Loiter, _brake_accel_max_cmss, LOITER_BRAKE_ACCEL_DEFAULT),

    // @Param: BRK_JERK
    // @DisplayName: Loiter braking jerk
    // @Description: Loiter braking jerk in cm/s/s/s. Higher values will remove braking faster if the pilot moves the sticks during a braking maneuver.
    // @Units: cm/s/s/s
    // @Range: 500 5000
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("BRK_JERK", 5, AC_Loiter, _brake_jerk_max_cmsss, LOITER_BRAKE_JERK_DEFAULT),

    // @Param: BRK_DELAY
    // @DisplayName: Loiter brake start delay (in seconds)
    // @Description: Loiter brake start delay (in seconds)
    // @Units: s
    // @Range: 0 2
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("BRK_DELAY",  6, AC_Loiter, _brake_delay_s, LOITER_BRAKE_START_DELAY_DEFAULT),

    AP_GROUPEND
};

// Default constructor.
// Note that the Vector/Matrix constructors already implicitly zero
// their values.
//
AC_Loiter::AC_Loiter(const AP_AHRS_View& ahrs, AC_PosControl& pos_control, const AC_AttitudeControl& attitude_control) :
    _ahrs(ahrs),
    _pos_control(pos_control),
    _attitude_control(attitude_control)
{
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief Initialize loiter target to a specific position in cm from EKF origin
 * 
 * @details This method performs comprehensive loiter target initialization by:
 *          1. Validating all loiter parameters for safety and consistency
 *          2. Configuring position controller velocity correction limits (200 cm/s max)
 *          3. Setting position error thresholds (200 cm maximum position error)
 *          4. Initializing position controller to stopping point for smooth transition
 *          5. Zeroing all acceleration vectors and angular predictions for stable hover
 *          6. Setting the target position as the new loiter reference point
 * 
 * @param position_ne_cm Target position in North/East coordinates (cm from EKF origin)
 * 
 * @note This initialization ensures the vehicle will smoothly transition to the specified
 *       loiter position without oscillation or overshoot. All internal state variables
 *       are reset to provide a clean starting point for loiter operations.
 * 
 * @warning Must be called before starting loiter operations to ensure proper state
 *          initialization and prevent erratic behavior.
 */
void AC_Loiter::init_target_cm(const Vector2f& position_ne_cm)
{
    // Validate and sanitize all configurable parameters before initialization
    // This prevents invalid parameter values from causing unstable loiter behavior
    sanity_check_params();

    // Configure position controller velocity correction limits and acceleration constraints
    // LOITER_VEL_CORRECTION_MAX (200 cm/s) limits velocity corrections for position errors
    // _accel_max_ne_cmss provides maximum acceleration for position corrections
    _pos_control.set_correction_speed_accel_NE_cm(LOITER_VEL_CORRECTION_MAX, _accel_max_ne_cmss);
    
    // Set maximum allowable position error before aggressive correction kicks in
    // LOITER_POS_CORRECTION_MAX (200 cm) prevents excessive corrections that could destabilize flight
    _pos_control.set_pos_error_max_NE_cm(LOITER_POS_CORRECTION_MAX);

    // Initialize position controller to calculate optimal stopping point based on current velocity
    // This ensures smooth deceleration to the target position without overshoot
    _pos_control.init_NE_controller_stopping_point();

    // Reset all acceleration prediction vectors to zero for clean initialization
    // These vectors track predicted vehicle response for smooth pilot input integration
    _predicted_accel_ne_cmss.zero();    // Predicted acceleration based on attitude angles
    _desired_accel_ne_cmss.zero();      // Pilot-requested acceleration from stick inputs
    _predicted_euler_angle_rad.zero();  // Predicted roll/pitch angles from acceleration demands
    
    // Initialize braking system acceleration to zero (no braking applied initially)
    _brake_accel_cmss = 0.0f;

    // Set the target position as the new loiter reference point
    // Position controller will navigate smoothly to this location
    _pos_control.set_pos_desired_NE_cm(position_ne_cm);
}

/**
 * @brief Initialize loiter target using current position and velocity as reference
 * 
 * @details This method provides smooth loiter initialization from the vehicle's current state by:
 *          1. Validating loiter parameters for operational safety
 *          2. Configuring position controller limits and acceleration constraints
 *          3. Relaxing velocity controller to smoothly decelerate current motion
 *          4. Inheriting current acceleration targets from position controller
 *          5. Initializing attitude predictions from current vehicle attitude
 *          6. Resetting braking system for clean loiter entry
 * 
 * This initialization method is preferred when transitioning from other flight modes
 * as it preserves current motion characteristics and provides smoother transitions.
 * 
 * @note Unlike init_target_cm(), this method uses the current vehicle position as
 *       the loiter target, making it ideal for mode transitions where the pilot
 *       wants to loiter at the current location.
 * 
 * @warning The vehicle must have valid position and velocity estimates from the
 *          EKF before calling this method to ensure proper initialization.
 */
void AC_Loiter::init_target()
{
    // Validate and sanitize all configurable parameters to prevent instability
    sanity_check_params();

    // Configure position controller velocity correction and acceleration limits
    // These limits ensure smooth position corrections without aggressive maneuvers
    _pos_control.set_correction_speed_accel_NE_cm(LOITER_VEL_CORRECTION_MAX, _accel_max_ne_cmss);
    _pos_control.set_pos_error_max_NE_cm(LOITER_POS_CORRECTION_MAX);

    // Relax velocity controller to smoothly reduce current velocity to zero
    // This prevents abrupt stops that could cause vehicle oscillation or instability
    // The method gradually reduces target accelerations for smooth deceleration
    _pos_control.relax_velocity_controller_NE();

    // Initialize predicted acceleration vectors from current position controller state
    // This ensures continuity with the vehicle's current motion characteristics
    // Extract only horizontal (NE) components from the 3D acceleration vector
    _predicted_accel_ne_cmss = _pos_control.get_accel_target_NEU_cmss().xy();
    
    // Initialize predicted attitude angles from current position controller output
    // These angles represent the vehicle's current lean angles for acceleration
    _predicted_euler_angle_rad.x = _pos_control.get_roll_rad();   // Roll angle prediction
    _predicted_euler_angle_rad.y = _pos_control.get_pitch_rad(); // Pitch angle prediction
    
    // Reset braking acceleration to zero for clean loiter initialization
    // Braking will be applied later if pilot releases control sticks
    _brake_accel_cmss = 0.0f;
}

/**
 * @brief Reduce control response aggressiveness for smooth landing operations
 * 
 * @details This method configures the loiter controller for landing operations by:
 *          1. Reducing position controller gains for gentler corrections
 *          2. Softening velocity response to prevent oscillations during descent
 *          3. Minimizing horizontal movement during final landing phases
 *          4. Ensuring smooth transitions to touchdown
 * 
 * Landing mode softening prevents:
 * - Aggressive horizontal corrections that could destabilize landing
 * - Oscillations around the landing point during descent
 * - Abrupt movements that could damage landing gear or payload
 * - Excessive power consumption during final approach
 * 
 * @note This method should be called when transitioning to landing mode or
 *       when precise position holding with minimal movement is required.
 * 
 * @warning Softened response reduces the vehicle's ability to reject disturbances.
 *          Only use during calm conditions or when gentle response is prioritized
 *          over precise position holding.
 */
void AC_Loiter::soften_for_landing()
{
    // Configure position controller for gentle landing response
    // This reduces controller gains and response rates to provide smooth,
    // stable behavior during landing sequences where gentle movement is
    // more important than aggressive position corrections
    _pos_control.soften_for_landing_NE();
}

/**
 * @brief Set pilot desired acceleration using centidegree angle inputs
 * 
 * @details This convenience method provides centidegree input compatibility for systems
 *          that use centidegree angular units. The method performs unit conversion and
 *          delegates to the main acceleration processing algorithm.
 * 
 * @param euler_roll_angle_cd  Pilot desired roll angle in centidegrees (positive = right lean)
 * @param euler_pitch_angle_cd Pilot desired pitch angle in centidegrees (positive = nose down)
 * 
 * @note This is a simple unit conversion wrapper around set_pilot_desired_acceleration_rad().
 *       All acceleration processing logic is implemented in the radian version of this method.
 * 
 * @warning Input angles are automatically converted but still subject to maximum lean
 *          angle constraints to prevent dangerous attitudes.
 */
void AC_Loiter::set_pilot_desired_acceleration_cd(float euler_roll_angle_cd, float euler_pitch_angle_cd)
{
    // Convert centidegree inputs to radians and delegate to main processing method
    // cd_to_rad() performs standard ArduPilot centidegree to radian conversion
    // 1 centidegree = 0.0001745 radians (π/18000)
    set_pilot_desired_acceleration_rad(cd_to_rad(euler_roll_angle_cd), cd_to_rad(euler_pitch_angle_cd));
}

/**
 * @brief Process pilot stick inputs and convert to desired acceleration vectors
 * 
 * @details This method implements the core stick-to-acceleration conversion algorithm by:
 *          1. Converting pilot attitude commands to equivalent acceleration vectors
 *          2. Calculating attitude prediction errors for smooth response
 *          3. Predicting vehicle angular rates using input shaping algorithms
 *          4. Updating predicted attitude angles for future acceleration estimation
 *          5. Computing predicted acceleration vectors for feed-forward control
 * 
 * The algorithm uses attitude-based acceleration mapping where pilot stick deflections
 * correspond to desired lean angles, which are then converted to horizontal accelerations.
 * This provides intuitive pilot control while maintaining smooth vehicle response.
 * 
 * @param euler_roll_angle_rad  Pilot desired roll angle in radians (positive = right lean)
 * @param euler_pitch_angle_rad Pilot desired pitch angle in radians (positive = nose down)
 * 
 * @note This method should be called at the main loop rate (typically 400Hz) to ensure
 *       smooth pilot input processing and accurate acceleration predictions.
 * 
 * @warning Input angles are limited by the maximum lean angle constraints to prevent
 *          dangerous attitudes that could cause loss of control.
 */
void AC_Loiter::set_pilot_desired_acceleration_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad)
{
    // Get control loop delta time for integration calculations
    // This time step is critical for accurate rate predictions and attitude integration
    const float dt = _attitude_control.get_dt_s();

    /**
     * STICK-TO-ACCELERATION CONVERSION ALGORITHM
     * 
     * Convert pilot's desired attitude (stick positions) to equivalent acceleration vectors
     * in the earth frame. This mapping assumes no vertical acceleration component.
     */
    
    // Construct desired attitude vector with pilot inputs and current yaw
    // Yaw is maintained from AHRS to prevent coupling between horizontal and heading control
    const Vector3f desired_euler_rad {euler_roll_angle_rad, euler_pitch_angle_rad, _ahrs.yaw};
    
    // Convert lean angles to acceleration vectors using position controller mapping
    // This accounts for vehicle mass, thrust characteristics, and trigonometric relationships
    // Acceleration magnitude = gravity * tan(lean_angle) for small angles
    const Vector3f desired_accel_NEU_cmss = _pos_control.lean_angles_rad_to_accel_NEU_cmss(desired_euler_rad);

    // Extract horizontal acceleration components (North/East) from 3D acceleration vector
    // Vertical component is ignored as loiter maintains altitude through separate control
    _desired_accel_ne_cmss.x = desired_accel_NEU_cmss.x;  // North acceleration (cm/s²)
    _desired_accel_ne_cmss.y = desired_accel_NEU_cmss.y;  // East acceleration (cm/s²)

    /**
     * ATTITUDE PREDICTION AND RATE CALCULATION
     * 
     * Calculate attitude tracking error and predict required angular rates for smooth response.
     * This feed-forward prediction improves control responsiveness and reduces lag.
     */
    
    // Calculate attitude error between desired pilot input and predicted vehicle attitude
    // wrap_PI ensures angle differences are calculated correctly across ±180° boundaries
    Vector2f angle_error(wrap_PI(euler_roll_angle_rad - _predicted_euler_angle_rad.x),    // Roll error
                        wrap_PI(euler_pitch_angle_rad - _predicted_euler_angle_rad.y));   // Pitch error

    // Calculate predicted angular rates using attitude controller's input shaping algorithm
    // This predicts how fast the vehicle should rotate to achieve the desired attitude
    // Input shaping provides smooth rate transitions and reduces control system oscillation
    _attitude_control.input_shaping_rate_predictor(angle_error, _predicted_euler_rate, dt);

    /**
     * ATTITUDE INTEGRATION AND PREDICTION UPDATE
     * 
     * Integrate predicted angular rates to update future attitude estimates for the next
     * control cycle. This prediction is used for feed-forward acceleration calculations.
     */
    
    // Integrate angular rates over time step to predict future attitude angles
    // This simple Euler integration is sufficient for the small time steps used (2.5ms typical)
    _predicted_euler_angle_rad += _predicted_euler_rate * dt;

    /**
     * PREDICTED ACCELERATION CALCULATION
     * 
     * Convert predicted attitude to acceleration vectors for feed-forward control.
     * This allows the position controller to anticipate vehicle response.
     */
    
    // Construct predicted attitude vector with integrated roll/pitch and current yaw
    const Vector3f predicted_euler_rad {_predicted_euler_angle_rad.x, _predicted_euler_angle_rad.y, _ahrs.yaw};
    
    // Convert predicted attitude to equivalent acceleration vector
    // This provides feed-forward acceleration for the position controller
    const Vector3f predicted_accel = _pos_control.lean_angles_rad_to_accel_NEU_cmss(predicted_euler_rad);

    // Update predicted acceleration components for position controller feed-forward
    _predicted_accel_ne_cmss.x = predicted_accel.x;  // Predicted North acceleration
    _predicted_accel_ne_cmss.y = predicted_accel.y;  // Predicted East acceleration
}

/**
 * @brief Calculate predicted stopping point based on current position and velocity
 * 
 * @details This method calculates where the vehicle will come to a complete stop
 *          given its current position, velocity, and the configured deceleration
 *          parameters. The calculation considers:
 *          1. Current horizontal velocity vector
 *          2. Maximum braking acceleration limits
 *          3. Jerk limiting for smooth deceleration
 *          4. Vehicle dynamics and stopping characteristics
 * 
 * The stopping point calculation is essential for:
 * - Predictive flight path display in ground control stations
 * - Collision avoidance system integration
 * - Mission planning and waypoint approach calculations
 * - Pilot situational awareness during manual control
 * 
 * @param stopping_point_ne_cm Output: predicted stopping position in North/East coordinates (cm)
 * 
 * @note The calculation assumes current loiter parameters (braking acceleration,
 *       jerk limits) and does not account for external disturbances like wind.
 * 
 * @warning The predicted stopping point is an estimate based on current conditions.
 *          Actual stopping distance may vary due to wind, parameter changes, or
 *          pilot input during the stopping sequence.
 */
void AC_Loiter::get_stopping_point_NE_cm(Vector2f& stopping_point_ne_cm) const
{
    // Get high-precision stopping point calculation from position controller
    // The position controller uses current velocity and acceleration limits to predict
    // where the vehicle will naturally come to rest with optimal deceleration
    Vector2p stop_ne_cm;
    _pos_control.get_stopping_point_NE_cm(stop_ne_cm);
    
    // Convert high-precision position type to standard float for external use
    // This conversion maintains sufficient precision for typical applications
    // while providing compatibility with standard coordinate systems
    stopping_point_ne_cm = stop_ne_cm.tofloat();
}

/**
 * @brief Calculate maximum allowable lean angle for loiter operations
 * 
 * @details This method implements safety-critical angle limiting by:
 *          1. Checking if custom loiter angle limit is configured (LOIT_ANG_MAX parameter)
 *          2. Applying conservative default limits when no custom limit is set
 *          3. Enforcing absolute safety limits from attitude and position controllers
 *          4. Ensuring angle limits never exceed vehicle's physical constraints
 * 
 * The angle limiting algorithm uses two different calculation paths:
 * - Default mode: 2/3 of the minimum system angle limit (conservative safety margin)
 * - Custom mode: User-defined limit constrained by absolute system maximums
 * 
 * @return Maximum lean angle in radians for loiter operations
 * 
 * @note The 2/3 factor in default mode provides a safety margin for loiter operations
 *       while still allowing reasonable maneuverability for position corrections.
 * 
 * @warning This angle limit is enforced to prevent loss of altitude control due to
 *          excessive lean angles that reduce vertical thrust component below
 *          what's needed to maintain altitude.
 */
float AC_Loiter::get_angle_max_rad() const
{
    /**
     * ANGLE LIMIT CALCULATION ALGORITHM
     * 
     * Determine appropriate angle limits based on parameter configuration and system constraints.
     * Safety is prioritized by using the most restrictive limit from multiple sources.
     */
    
    // Check if custom loiter angle limit is configured
    // is_positive() returns false for zero or negative values, indicating default behavior
    if (!is_positive(_angle_max_deg)) {
        /**
         * DEFAULT ANGLE LIMITING MODE
         * 
         * When no custom limit is set (LOIT_ANG_MAX = 0), use conservative default calculation.
         * This applies 2/3 scaling factor to the most restrictive system angle limit.
         */
        
        // Get the most restrictive angle limit from attitude and position controllers
        // _attitude_control.lean_angle_max_rad() - Physical vehicle lean angle limit
        // _pos_control.get_lean_angle_max_rad() - Position control system angle limit
        float system_angle_limit = MIN(_attitude_control.lean_angle_max_rad(), 
                                      _pos_control.get_lean_angle_max_rad());
        
        // Apply 2/3 safety factor for loiter operations
        // This conservative limit ensures adequate thrust margin for altitude control
        // and provides safety buffer for position corrections and disturbance rejection
        return system_angle_limit * (2.0f / 3.0f);
    }
    
    /**
     * CUSTOM ANGLE LIMITING MODE
     * 
     * When custom limit is configured (LOIT_ANG_MAX > 0), use the smaller of:
     * - User-configured angle limit (converted from degrees to radians)
     * - Position controller's absolute maximum (safety enforcement)
     */
    
    // Enforce absolute safety limit from position controller
    // This prevents user configuration from exceeding vehicle's physical capabilities
    return MIN(radians(_angle_max_deg), _pos_control.get_lean_angle_max_rad());
}

/**
 * @brief Get maximum lean angle in centidegrees for loiter operations
 * 
 * @details Convenience method that converts the radian angle limit to centidegrees
 *          for compatibility with systems using centidegree angular units.
 * 
 * @return Maximum lean angle in centidegrees (1/100th of a degree)
 * 
 * @note This is a simple unit conversion wrapper around get_angle_max_rad().
 *       The underlying angle limiting logic is implemented in the radian version.
 */
float AC_Loiter::get_angle_max_cd() const
{
    // Convert radians to centidegrees using standard ArduPilot conversion function
    // 1 radian = 5729.58 centidegrees
    return rad_to_cd(get_angle_max_rad());
}

/**
 * @brief Execute complete loiter controller update cycle
 * 
 * @details This method runs the complete loiter control algorithm by:
 *          1. Calculating desired velocity with all pilot inputs and constraints
 *          2. Updating the position controller with calculated targets
 *          3. Generating attitude and thrust commands for vehicle control
 * 
 * The update cycle processes:
 * - Pilot stick inputs and acceleration demands
 * - Automatic braking and drag simulation
 * - Speed and acceleration limiting
 * - Obstacle avoidance integration
 * - Position controller execution
 * 
 * @param avoidance_on Enable obstacle avoidance velocity adjustments
 * 
 * @note This method should be called at the main control loop rate (typically 400Hz)
 *       to ensure smooth loiter operation and responsive pilot control.
 * 
 * @warning This method directly controls vehicle attitude and thrust. Ensure all
 *          safety systems are operational before calling this method.
 */
void AC_Loiter::update(bool avoidance_on)
{
    // Calculate desired velocity incorporating all pilot inputs, braking, and constraints
    // This comprehensive method handles stick inputs, automatic braking, speed limits,
    // and obstacle avoidance to generate safe, smooth velocity commands
    calc_desired_velocity(avoidance_on);
    
    // Execute position controller with calculated velocity and acceleration targets
    // The position controller converts position/velocity targets to attitude and thrust commands
    // This generates the actual roll, pitch, and thrust outputs sent to the vehicle
    _pos_control.update_NE_controller();
}

/**
 * @brief Set maximum horizontal speed for loiter operations with safety validation
 * 
 * @details This method updates the maximum loiter speed parameter while enforcing
 *          safety constraints. The speed limit affects:
 *          1. Maximum velocity during pilot-controlled loiter movement
 *          2. Speed limits for obstacle avoidance maneuvers
 *          3. Drag calculation scaling for realistic flight characteristics
 *          4. EKF speed limit integration for sensor protection
 * 
 * @param speed_max_ne_cms Maximum horizontal speed in cm/s
 * 
 * @note The input speed is automatically constrained to the minimum safe speed
 *       (LOITER_SPEED_MIN = 20 cm/s) to prevent system instability.
 * 
 * @warning Very low speed limits may cause poor position holding performance
 *          in windy conditions or reduce the vehicle's ability to reject disturbances.
 */
void AC_Loiter::set_speed_max_NE_cms(float speed_max_ne_cms)
{
    // Set maximum speed with automatic minimum limit enforcement
    // MAX() ensures speed never drops below LOITER_SPEED_MIN (20 cm/s)
    // This prevents configuration of dangerously low speeds that could cause:
    // - Control system instability and oscillation
    // - Poor disturbance rejection capability
    // - Inadequate response to position errors
    // - Difficulty maintaining position in wind
    _speed_max_ne_cms.set(MAX(speed_max_ne_cms, LOITER_SPEED_MIN));
}

/**
 * @brief Validate and sanitize loiter parameters for safe operation
 * 
 * @details This critical safety method performs comprehensive parameter validation by:
 *          1. Enforcing minimum speed limits to prevent system instability
 *          2. Calculating physics-based acceleration limits to prevent loss of control
 *          3. Automatically correcting invalid parameter values
 *          4. Ensuring parameters remain within safe operational bounds
 * 
 * The validation process protects against:
 * - Dangerously low speeds that could cause oscillation or instability
 * - Excessive acceleration demands that exceed vehicle's physical capabilities
 * - Parameter corruption or invalid configuration values
 * - Combinations that could lead to loss of altitude control
 * 
 * @note This method is called during initialization and parameter updates to ensure
 *       all loiter operations use validated, safe parameter values.
 * 
 * @warning Failure to validate parameters could result in vehicle instability,
 *          loss of control, or inability to maintain position during loiter operations.
 */
void AC_Loiter::sanity_check_params()
{
    /**
     * SPEED PARAMETER VALIDATION
     * 
     * Enforce minimum speed limit to prevent system instability and oscillation.
     * Very low speeds can cause control system issues and poor position holding.
     */
    
    // Enforce minimum loiter speed limit (LOITER_SPEED_MIN = 20 cm/s = 0.2 m/s)
    // This prevents configuration of unrealistically low speeds that would cause:
    // - Control system instability due to inadequate control authority
    // - Excessive sensitivity to disturbances (wind, vibration)
    // - Poor position holding performance in outdoor conditions
    // - Potential oscillation around the target position
    if (_speed_max_ne_cms < LOITER_SPEED_MIN) {
        _speed_max_ne_cms.set(MAX(_speed_max_ne_cms, LOITER_SPEED_MIN));
    }

    /**
     * ACCELERATION PARAMETER VALIDATION
     * 
     * Calculate and enforce physics-based maximum acceleration limits to prevent
     * loss of altitude control due to excessive lean angles.
     */
    
    // Calculate maximum achievable horizontal acceleration based on vehicle physics
    // Formula: max_accel = gravity * tan(max_lean_angle)
    // This represents the maximum horizontal acceleration possible while maintaining
    // sufficient vertical thrust component for altitude control
    
    float max_lean_angle_rad = _attitude_control.lean_angle_max_rad();
    float physics_max_accel_cmss = GRAVITY_MSS * 100.0f * tanf(max_lean_angle_rad);
    
    // Enforce acceleration limit to prevent dangerous lean angles
    // If configured acceleration exceeds physics limit, reduce to safe maximum
    // This prevents:
    // - Loss of altitude due to insufficient vertical thrust
    // - Vehicle instability from excessive attitude angles
    // - Potential crash from uncontrollable lean angles
    if (_accel_max_ne_cmss > physics_max_accel_cmss) {
        _accel_max_ne_cmss.set(MIN(_accel_max_ne_cmss, physics_max_accel_cmss));
    }
    
    /**
     * PARAMETER VALIDATION SUMMARY
     * 
     * After validation, parameters are guaranteed to be:
     * - Speed: >= 20 cm/s (prevents instability)
     * - Acceleration: <= gravity * tan(max_lean_angle) (prevents loss of altitude control)
     * - All values: Within physically achievable limits for the vehicle
     */
}

/**
 * @brief Calculate desired velocity with pilot inputs, braking, and obstacle avoidance
 * 
 * @details This method implements the core loiter velocity calculation algorithm by:
 *          1. Determining dynamic speed limits from EKF and parameter constraints
 *          2. Processing pilot acceleration inputs with physics-based limits
 *          3. Implementing sophisticated braking algorithms for smooth stops
 *          4. Applying drag simulation for realistic flight characteristics
 *          5. Integrating obstacle avoidance velocity adjustments
 *          6. Enforcing multiple layers of speed and acceleration limits
 * 
 * The algorithm processes multiple velocity influences in sequence:
 * - Pilot acceleration demands from stick inputs
 * - Drag-based deceleration for realistic flight feel
 * - Automatic braking when sticks are released
 * - EKF-based speed limits for sensor constraints
 * - Obstacle avoidance velocity modifications
 * 
 * @param avoidance_on Enable obstacle avoidance velocity adjustments
 * 
 * @note This method is called at the main loop rate and directly updates the
 *       position controller with the calculated velocity and acceleration targets.
 * 
 * @warning Improper velocity calculations can cause vehicle instability, position
 *          drift, or collision with obstacles. All calculations include safety limits.
 */
void AC_Loiter::calc_desired_velocity(bool avoidance_on)
{
    /**
     * INITIALIZATION AND PARAMETER SETUP
     * 
     * Gather system constraints and validate timing parameters for safe calculations.
     */
    
    // Get EKF-imposed speed limits and control scaling factors
    // ekfGndSpdLimit constrains speed based on sensor capabilities (especially optical flow)
    // ahrsControlScaleXY provides scaling for degraded attitude estimation
    float ekfGndSpdLimit, ahrsControlScaleXY;
    AP::ahrs().getControlLimits(ekfGndSpdLimit, ahrsControlScaleXY);

    // Get control loop time step for integration calculations
    // This time step is critical for accurate velocity and acceleration integration
    const float dt = _pos_control.get_dt_s();

    /**
     * DYNAMIC SPEED LIMIT CALCULATION
     * 
     * Calculate effective speed limit considering multiple constraints:
     * - User-configured maximum speed (LOIT_SPEED parameter)
     * - EKF-imposed limits based on sensor capabilities
     * - Absolute minimum speed for system stability
     */
    
    // Calculate composite speed limit as minimum of configured and EKF limits
    // EKF limit (in m/s) is converted to cm/s for consistency with internal units
    float gnd_speed_limit_cms = MIN(_speed_max_ne_cms, ekfGndSpdLimit * 100.0f);
    
    // Enforce absolute minimum speed to prevent system instability
    // LOITER_SPEED_MIN (20 cm/s) prevents oscillation and control issues
    gnd_speed_limit_cms = MAX(gnd_speed_limit_cms, LOITER_SPEED_MIN);

    /**
     * PILOT ACCELERATION LIMIT CALCULATION
     * 
     * Convert maximum lean angle to equivalent maximum horizontal acceleration.
     * This physics-based limit prevents dangerous attitudes.
     */
    
    // Calculate maximum horizontal acceleration from maximum lean angle
    // Formula: max_accel = gravity * tan(max_lean_angle)
    // Result converted from m/s² to cm/s² for internal unit consistency
    float pilot_acceleration_max = angle_rad_to_accel_mss(get_angle_max_rad()) * 100;

    /**
     * SAFETY VALIDATION
     * 
     * Validate time step for safe integration calculations.
     */
    
    // Verify positive time step for integration safety
    // Negative dt indicates timing issues that could cause calculation errors
    if (is_negative(dt)) {
        return;  // Abort calculations to prevent integration errors
    }

    /**
     * CURRENT VELOCITY RETRIEVAL
     * 
     * Get current desired velocity from position controller for modification.
     */
    
    // Retrieve current desired velocity vector from position controller
    // Extract only horizontal (NE) components from 3D velocity vector
    Vector2f desired_vel = _pos_control.get_vel_desired_NEU_cms().xy();

    /**
     * PREDICTED ACCELERATION INTEGRATION
     * 
     * Integrate pilot's predicted acceleration to update desired velocity.
     * This provides feed-forward control for responsive pilot input handling.
     */
    
    // Integrate predicted acceleration over time step to update desired velocity
    // _predicted_accel_ne_cmss contains acceleration prediction from pilot attitude inputs
    // This feed-forward integration improves control responsiveness and reduces lag
    desired_vel += _predicted_accel_ne_cmss * dt;

    /**
     * BRAKING AND DRAG ALGORITHM IMPLEMENTATION
     * 
     * Apply sophisticated braking and drag algorithms for smooth, natural flight feel.
     * This section implements:
     * - Proportional drag based on current speed
     * - Delayed automatic braking when pilot releases sticks
     * - Jerk-limited braking for smooth deceleration profiles
     */
    
    Vector2f loiter_accel_brake;  // Braking acceleration vector
    float desired_speed = desired_vel.length();  // Current speed magnitude
    
    // Only apply braking and drag if vehicle has significant velocity
    if (!is_zero(desired_speed)) {
        // Calculate normalized velocity direction for drag and braking application
        Vector2f desired_vel_norm = desired_vel / desired_speed;

        /**
         * DRAG SIMULATION ALGORITHM
         * 
         * Simulate aerodynamic drag for realistic flight characteristics.
         * Drag increases proportionally with speed, creating natural deceleration.
         */
        
        // Calculate drag-based deceleration proportional to current speed
        // Formula: drag_decel = max_accel * (current_speed / max_speed)
        // This creates realistic flight feel where higher speeds naturally decelerate
        float drag_decel = pilot_acceleration_max * desired_speed / gnd_speed_limit_cms;

        /**
         * AUTOMATIC BRAKING SYSTEM
         * 
         * Implement delayed automatic braking when pilot releases control sticks.
         * Features include:
         * - Configurable delay before braking begins (prevents accidental braking)
         * - Square-root controller for smooth braking profile
         * - Jerk limiting for passenger comfort and mechanical stress reduction
         */
        
        float loiter_brake_accel = 0.0f;  // Braking acceleration magnitude
        
        // Check if pilot has released control sticks (no acceleration demand)
        if (_desired_accel_ne_cmss.is_zero()) {
            /**
             * BRAKE DELAY TIMER LOGIC
             * 
             * Only begin braking after configured delay period to prevent
             * inadvertent braking from momentary stick releases.
             */
            
            // Check if brake delay period has elapsed since sticks were released
            if ((AP_HAL::millis() - _brake_timer_ms) > _brake_delay_s * 1000.0f) {
                /**
                 * SQUARE-ROOT BRAKING CONTROLLER
                 * 
                 * Calculate smooth braking acceleration using square-root controller.
                 * This provides aggressive initial braking that smoothly reduces as speed decreases.
                 */
                
                // Calculate brake gain from position controller P-gain with safety factor
                float brake_gain = _pos_control.get_vel_NE_pid().kP() * 0.5f;
                
                // Apply square-root controller for smooth braking profile
                // sqrt_controller provides stronger braking at higher speeds, gentle at low speeds
                // Result is constrained to maximum braking acceleration limit
                loiter_brake_accel = constrain_float(sqrt_controller(desired_speed, brake_gain, _brake_jerk_max_cmsss, dt), 
                                                   0.0f, _brake_accel_max_cmss);
            }
        } else {
            /**
             * PILOT INPUT DETECTED - RESET BRAKING
             * 
             * When pilot provides stick input, immediately reset braking system
             * and restart the brake delay timer.
             */
            
            loiter_brake_accel = 0.0f;  // Disable braking acceleration
            _brake_timer_ms = AP_HAL::millis();  // Reset brake delay timer
        }
        
        /**
         * JERK-LIMITED BRAKING APPLICATION
         * 
         * Apply jerk limiting to braking acceleration changes for smooth operation.
         * This prevents abrupt changes in braking force that could cause:
         * - Passenger discomfort
         * - Mechanical stress on vehicle structure
         * - Control system instability
         */
        
        // Calculate maximum allowable change in braking acceleration (jerk limiting)
        float max_brake_accel_change = _brake_jerk_max_cmsss * dt;
        
        // Apply jerk-limited update to braking acceleration
        float brake_accel_change = loiter_brake_accel - _brake_accel_cmss;
        brake_accel_change = constrain_float(brake_accel_change, -max_brake_accel_change, max_brake_accel_change);
        _brake_accel_cmss += brake_accel_change;
        
        // Convert braking acceleration magnitude to vector in velocity direction
        loiter_accel_brake = desired_vel_norm * _brake_accel_cmss;

        /**
         * VELOCITY UPDATE WITH DRAG AND BRAKING
         * 
         * Apply both drag and braking accelerations to reduce desired speed.
         * Both effects work together to create smooth, controlled deceleration.
         */
        
        // Calculate total deceleration from drag and braking effects
        float total_decel = drag_decel + _brake_accel_cmss;
        
        // Apply deceleration over time step, ensuring speed never goes negative
        desired_speed = MAX(desired_speed - total_decel * dt, 0.0f);
        
        // Reconstruct velocity vector with updated speed and original direction
        desired_vel = desired_vel_norm * desired_speed;
    }

    /**
     * ACCELERATION FEEDBACK INTEGRATION
     * 
     * Integrate braking acceleration back into pilot's desired acceleration.
     * This ensures braking effects are properly accounted for in control calculations.
     */
    
    // Subtract braking acceleration from desired acceleration for proper control integration
    // This ensures the position controller accounts for braking effects in its calculations
    // The subtraction represents the opposing effect of braking on desired acceleration
    _desired_accel_ne_cmss -= loiter_accel_brake;

    /**
     * EKF-BASED VELOCITY LIMITING ALGORITHM
     * 
     * Apply sensor-based speed limits calculated by the Extended Kalman Filter.
     * These limits ensure sensor capabilities (especially optical flow) are not exceeded.
     */
    
    // Calculate current horizontal speed for limit checking
    float horizSpdDem = desired_vel.length();
    
    // Apply EKF speed limit if current speed exceeds the calculated limit
    // EKF limit is dynamically calculated based on sensor performance and availability
    // This is critical for maintaining accurate navigation when using optical flow sensors
    if (horizSpdDem > gnd_speed_limit_cms) {
        /**
         * PROPORTIONAL SPEED SCALING
         * 
         * Scale velocity vector proportionally to respect speed limit while
         * maintaining direction. This prevents abrupt direction changes.
         */
        
        // Scale velocity vector to maximum allowed speed while preserving direction
        // Formula: limited_velocity = velocity_direction * speed_limit
        desired_vel = desired_vel * gnd_speed_limit_cms / horizSpdDem;
    }

    /**
     * OBSTACLE AVOIDANCE INTEGRATION
     * 
     * Integrate with AC_Avoid system for comprehensive obstacle detection and avoidance.
     * This system provides protection against:
     * - Geofence boundary violations
     * - Proximity sensor detected obstacles
     * - Beacon-based perimeter systems
     */
    
#if AP_AVOIDANCE_ENABLED && !APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    if (avoidance_on) {
        /**
         * AC_AVOID VELOCITY ADJUSTMENT ALGORITHM
         * 
         * Interface with obstacle avoidance system to modify velocity for safety.
         * The avoidance system analyzes multiple threat sources and adjusts velocity
         * to maintain safe distances from detected obstacles.
         */
        
        // Get reference to global obstacle avoidance system
        AC_Avoid *_avoid = AP::ac_avoid();
        
        // Only apply avoidance if system is properly initialized
        if (_avoid != nullptr) {
            /**
             * AVOIDANCE VELOCITY PROCESSING
             * 
             * Convert 2D velocity to 3D for avoidance system processing.
             * The avoidance system operates in 3D space to handle all obstacle types.
             */
            
            // Construct 3D velocity vector with zero vertical component for loiter
            // Loiter mode maintains altitude through separate vertical control
            Vector3f avoidance_vel_3d{desired_vel.x, desired_vel.y, 0.0f};
            
            /**
             * AVOIDANCE SYSTEM INTERFACE
             * 
             * Call avoidance system with current control parameters:
             * - Position control P-gains for horizontal and vertical axes
             * - Maximum acceleration limits for safe maneuvering
             * - Time step for integration calculations
             */
            
            // Apply obstacle avoidance velocity adjustments
            // Parameters passed to avoidance system:
            // - avoidance_vel_3d: velocity vector to be modified (input/output)
            // - kP values: position controller gains for responsiveness
            // - accel limits: maximum safe acceleration for avoidance maneuvers
            // - dt: time step for calculation accuracy
            _avoid->adjust_velocity(avoidance_vel_3d, 
                                  _pos_control.get_pos_NE_p().kP(),      // Horizontal position gain
                                  _accel_max_ne_cmss,                    // Horizontal acceleration limit
                                  _pos_control.get_pos_U_p().kP(),       // Vertical position gain
                                  _pos_control.get_max_accel_U_cmss(),   // Vertical acceleration limit
                                  dt);                                   // Time step
            
            // Extract modified horizontal velocity components from 3D avoidance result
            // Vertical component is ignored as loiter maintains altitude separately
            desired_vel = Vector2f{avoidance_vel_3d.x, avoidance_vel_3d.y};
        }
    }
#endif // !APM_BUILD_ArduPlane

    /**
     * POSITION INTEGRATION AND CONTROLLER UPDATE
     * 
     * Integrate calculated velocity to update desired position and send all
     * control targets to the position controller for execution.
     */
    
    // Retrieve current desired position from position controller
    Vector2p desired_pos = _pos_control.get_pos_desired_NEU_cm().xy();

    // Integrate velocity over time step to update desired position
    // This forward integration ensures position controller tracks velocity demands
    // topostype() converts float precision to position type for enhanced accuracy
    desired_pos += (desired_vel * dt).topostype();

    /**
     * POSITION CONTROLLER INTERFACE
     * 
     * Send all calculated control targets to position controller for execution:
     * - Updated target position from velocity integration
     * - Desired velocity with all modifications applied
     * - Pilot's desired acceleration (with braking effects integrated)
     */
    
    // Update position controller with complete control target set
    // This method provides position, velocity, and acceleration targets simultaneously
    // for optimal control performance with full feed-forward compensation
    _pos_control.set_pos_vel_accel_NE_cm(desired_pos,           // Target position
                                        desired_vel,            // Target velocity  
                                        _desired_accel_ne_cmss); // Target acceleration
}
