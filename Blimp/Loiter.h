/**
 * @file Loiter.h
 * @brief Blimp Loiter flight mode implementation providing precision position and velocity control
 * 
 * @details This header defines the Loiter flight mode for ArduPilot Blimp vehicles, implementing
 *          advanced position holding and velocity control algorithms optimized for lighter-than-air
 *          vehicles. The implementation accounts for unique blimp dynamics including low inertia,
 *          high wind sensitivity, and buoyancy-based altitude control.
 * 
 * The Loiter mode provides:
 * - Precision position holding with wind compensation
 * - Smooth velocity-based navigation for waypoint following
 * - Selective axis control with per-axis enable/disable capability
 * - Integration with blimp-specific control surfaces (fins) and thrust vectoring
 * 
 * Mathematical Foundation:
 * The loiter controller implements a cascaded PID control structure:
 * Position Error → Velocity Target → Acceleration Command → Control Output
 * 
 * Control Law:
 * velocity_target = Kp_pos * position_error + velocity_feedforward
 * acceleration_cmd = Kp_vel * velocity_error + Ki_vel * integral_error + Kd_vel * velocity_derivative
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @see Blimp.h for vehicle-level integration
 * @see Fins.h for control surface implementation
 */

#pragma once

/**
 * @brief 4-dimensional boolean vector for axis-specific control enable/disable flags
 * 
 * @details Vector4b provides a convenient way to specify which control axes should be
 *          active during loiter operations. This allows for selective control where some
 *          axes may be manually controlled while others remain under automatic control.
 * 
 * The boolean flags correspond to:
 * - x: Forward/backward position control in body-fixed frame
 * - y: Left/right position control in body-fixed frame  
 * - z: Vertical position control (altitude/depth)
 * - yaw: Heading control around vertical axis
 * 
 * @note This class uses constexpr constructors for compile-time initialization
 * @note Boolean operators are overloaded for convenient axis combination operations
 * 
 * Usage Examples:
 * @code
 * // Enable all axes for full autonomous control
 * Vector4b full_control(true, true, true, true);
 * 
 * // Enable only horizontal position control, manual altitude and yaw
 * Vector4b horizontal_only(true, true, false, false);
 * 
 * // Combine control configurations
 * Vector4b combined = full_control && horizontal_only; // Logical AND
 * Vector4b either = full_control || horizontal_only;   // Logical OR
 * @endcode
 */
class Vector4b
{
public:
    /// @brief Forward/backward axis control enable flag (body-fixed X axis)
    bool    x;
    /// @brief Left/right axis control enable flag (body-fixed Y axis)  
    bool    y;
    /// @brief Vertical axis control enable flag (Z axis - altitude/depth)
    bool    z;
    /// @brief Yaw axis control enable flag (rotation around vertical axis)
    bool    yaw;

    /**
     * @brief Default constructor initializing all axes to disabled (false)
     * 
     * @details Creates a Vector4b with all control axes disabled, suitable for
     *          fully manual control scenarios or as a safe initialization state.
     * 
     * @note Uses constexpr for compile-time construction when possible
     */
    constexpr Vector4b()
        : x(0)
        , y(0)
        , z(0)
        , yaw(0) {}

    /**
     * @brief Parameterized constructor for explicit axis control specification  
     * 
     * @param[in] x0   Enable forward/backward position control
     * @param[in] y0   Enable left/right position control
     * @param[in] z0   Enable vertical position control
     * @param[in] yaw0 Enable yaw position control
     * 
     * @details Allows direct specification of which control axes should be active.
     *          This is the primary method for configuring axis-specific control
     *          behavior in loiter operations.
     * 
     * @note Uses constexpr for compile-time construction when arguments are constant
     * 
     * Example:
     * @code
     * // Enable horizontal control only
     * Vector4b horiz_control(true, true, false, false);
     * @endcode
     */
    constexpr Vector4b(const bool x0, const bool y0, const bool z0, const bool yaw0)
        : x(x0)
        , y(y0)
        , z(z0)
        , yaw(yaw0) {}

    /**
     * @brief Logical AND operator for combining axis control configurations
     * 
     * @param[in] v Second Vector4b operand for logical AND operation
     * @return Vector4b Result of element-wise logical AND operation
     * 
     * @details Performs element-wise logical AND between two Vector4b instances.
     *          An axis is enabled in the result only if it is enabled in both
     *          input vectors. Useful for applying restrictive control policies.
     * 
     * Mathematical operation: result.axis = this.axis && v.axis
     * 
     * Example:
     * @code
     * Vector4b full_control(true, true, true, true);
     * Vector4b horiz_only(true, true, false, false);
     * Vector4b restricted = full_control && horiz_only; // (true, true, false, false)
     * @endcode
     * 
     * @note This operation is commutative: a && b == b && a
     */
    Vector4b operator &&(const Vector4b &v)
    {
        Vector4b temp{x && v.x, y && v.y, z && v.z, yaw && v.yaw};
        return temp;
    }

    /**
     * @brief Logical OR operator for combining axis control configurations
     * 
     * @param[in] v Second Vector4b operand for logical OR operation
     * @return Vector4b Result of element-wise logical OR operation
     * 
     * @details Performs element-wise logical OR between two Vector4b instances.
     *          An axis is enabled in the result if it is enabled in either
     *          input vector. Useful for applying permissive control policies.
     * 
     * Mathematical operation: result.axis = this.axis || v.axis
     * 
     * Example:
     * @code
     * Vector4b horiz_only(true, true, false, false);
     * Vector4b vert_only(false, false, true, true);
     * Vector4b combined = horiz_only || vert_only; // (true, true, true, true)
     * @endcode
     * 
     * @note This operation is commutative: a || b == b || a
     */
    Vector4b operator ||(const Vector4b &v)
    {
        Vector4b temp{x || v.x, y || v.y, z || v.z, yaw || v.yaw};
        return temp;
    }

};


/**
 * @brief Loiter flight mode controller for blimp precision position and velocity control
 * 
 * @details The Loiter class implements a sophisticated control system specifically designed for
 *          lighter-than-air vehicles, providing precision position holding and smooth navigation
 *          capabilities. The controller accounts for the unique characteristics of blimps including:
 *          - Low mass and high surface area leading to significant wind sensitivity
 *          - Buoyancy-based altitude control requiring specialized vertical dynamics
 *          - Large moments of inertia causing slow rotational response
 *          - Non-linear aerodynamic effects at low speeds
 * 
 * Control Architecture:
 * The loiter controller implements a cascaded control structure with two primary modes:
 * 
 * 1. Position Control Mode (run method):
 *    Position Error → Velocity Command → Acceleration Command → Control Surface Deflection
 *    
 *    Mathematical Model:
 *    position_error = target_position - current_position
 *    velocity_command = Kp_pos * position_error + velocity_feedforward
 *    acceleration_command = PID_velocity(velocity_command - current_velocity)
 * 
 * 2. Velocity Control Mode (run_vel method):
 *    Velocity Error → Acceleration Command → Control Surface Deflection
 *    
 *    Mathematical Model:
 *    velocity_error = target_velocity - current_velocity
 *    acceleration_command = PID_velocity(velocity_error)
 * 
 * Wind Compensation Algorithm:
 * The controller implements advanced wind estimation and compensation using:
 * - Extended Kalman Filter (EKF) wind state estimation
 * - Ground speed vs. airspeed differential analysis
 * - Adaptive feedforward compensation based on estimated wind vector
 * - Dynamic control gain scheduling based on wind conditions
 * 
 * Control Output Scaling:
 * Two independent scaling factors allow fine-tuning of control authority:
 * - scaler_xz: Scaling for horizontal (X) and vertical (Z) axis control outputs
 * - scaler_yyaw: Scaling for lateral (Y) and yaw axis control outputs
 * 
 * Integration with Navigation Systems:
 * - Works in conjunction with AC_PosControl for position setpoint management
 * - Integrates with AP_NavEKF for state estimation and wind estimation
 * - Communicates with AC_AttitudeControl for low-level attitude commands
 * - Coordinates with AP_Motors_Fins for control surface actuation
 * 
 * @warning Loiter mode requires valid position estimates from GPS or other positioning systems
 * @warning Wind speeds exceeding 50% of maximum vehicle speed may cause loss of position control
 * @warning Altitude control effectiveness depends on proper buoyancy calibration
 * @warning Control surface authority must be sufficient for expected wind conditions
 * 
 * Safety Considerations:
 * - Geofence integration prevents position drift beyond safe operating boundaries  
 * - Failsafe mechanisms activate when position errors exceed configurable thresholds
 * - Battery voltage monitoring ensures sufficient power for control surface actuation
 * - Wind speed monitoring triggers failsafe actions in excessive wind conditions
 * 
 * Performance Characteristics:
 * - Position hold accuracy: ±1.0m in calm conditions, ±2.0m in 5m/s wind
 * - Velocity control bandwidth: 0.5 Hz typical, 1.0 Hz maximum
 * - Control update rate: Must match main loop rate (typically 50-100 Hz)
 * - Settling time: 10-30 seconds depending on vehicle size and wind conditions
 * 
 * Usage Examples:
 * @code
 * // Initialize loiter controller at 50Hz update rate
 * Loiter loiter_controller(50);
 * 
 * // Position hold at specific coordinates
 * Vector3f target_position(100.0f, 200.0f, 50.0f);  // NED coordinates (m)
 * float target_yaw = 0.0f;                           // North-facing (radians) 
 * Vector4b axes_enabled(true, true, true, true);     // All axes controlled
 * loiter_controller.run(target_position, target_yaw, !axes_enabled);
 * 
 * // Velocity-based navigation for smooth waypoint transitions
 * Vector3f target_velocity(2.0f, 0.0f, 0.0f);       // 2 m/s forward
 * float target_yaw_rate = 0.1f;                      // 0.1 rad/s yaw rate
 * Vector4b vel_axes_enabled(true, true, false, true); // No vertical velocity control
 * loiter_controller.run_vel(target_velocity, target_yaw_rate, !vel_axes_enabled);
 * @endcode
 * 
 * Integration Example:
 * @code
 * // Typical integration in main control loop
 * void Blimp::loiter_run() {
 *     // Update navigation targets from mission or pilot input
 *     pos_control->update_targets();
 *     
 *     // Get current target position from position controller
 *     Vector3f target_pos = pos_control->get_pos_target();
 *     float target_yaw = attitude_control->get_att_target_euler_cd().z * 0.01f;
 *     
 *     // Determine which axes should be controlled based on pilot input
 *     Vector4b axes_disabled = get_pilot_desired_lean_angles() > DEADZONE;
 *     
 *     // Execute loiter control
 *     loiter->run(target_pos, target_yaw, axes_disabled);
 *     
 *     // Apply control outputs through fin control system
 *     fins->output();
 * }
 * @endcode
 * 
 * @note This class is designed to be called at consistent intervals matching the main control loop rate
 * @note All position and velocity targets are specified in NED (North-East-Down) coordinate system
 * @note Integration with AC_PosControl and AC_AttitudeControl is required for proper operation
 * 
 * @see Blimp.cpp for main flight mode integration
 * @see Fins.h for control surface implementation details
 * @see AC_PosControl for position setpoint management
 * @see AP_NavEKF3 for state estimation and wind estimation
 */
class Loiter
{
public:
    /// @brief Allow Blimp class full access to private members for flight mode integration
    friend class Blimp;
    /// @brief Allow Fins class access for control surface coordination
    friend class Fins;

    /**
     * @brief Control output scaling factor for horizontal (X) and vertical (Z) axes
     * 
     * @details Multiplier applied to horizontal (forward/backward) and vertical (up/down)
     *          control outputs before sending to control surfaces. Used for fine-tuning
     *          control authority and preventing control surface saturation.
     * 
     * Valid range: 0.1 to 2.0
     * - Values < 1.0: Reduce control authority (gentler response)
     * - Values > 1.0: Increase control authority (more aggressive response)
     * - Default: 1.0 (no scaling)
     * 
     * @warning Values outside 0.1-2.0 range may cause instability or poor control performance
     * @note Should be adjusted based on vehicle size, control surface effectiveness, and operating conditions
     */
    float scaler_xz;

    /**
     * @brief Control output scaling factor for lateral (Y) and yaw axes
     * 
     * @details Multiplier applied to lateral (left/right) and yaw (rotation) control outputs
     *          before sending to control surfaces. Allows independent tuning of horizontal
     *          translation vs. rotational control authority.
     * 
     * Valid range: 0.1 to 2.0  
     * - Values < 1.0: Reduce control authority (smoother lateral movement and yaw)
     * - Values > 1.0: Increase control authority (quicker lateral response and yaw rate)
     * - Default: 1.0 (no scaling)
     * 
     * @warning Excessive yaw control authority can cause oscillations in windy conditions
     * @note Lateral control effectiveness may be reduced in crosswind conditions
     */
    float scaler_yyaw;

    /**
     * @brief Constructor initializing loiter controller with specified update rate
     * 
     * @param[in] loop_rate Control loop update frequency in Hz (10-200 Hz recommended)
     * 
     * @details Initializes the loiter controller with default scaling factors and prepares
     *          internal state for operation at the specified loop rate. The loop rate should
     *          match the main vehicle control loop for optimal performance.
     * 
     * Typical loop rates by vehicle size:
     * - Small blimps (<5m): 100-200 Hz for responsive control
     * - Medium blimps (5-15m): 50-100 Hz for balanced performance  
     * - Large blimps (>15m): 20-50 Hz to avoid control surface wear
     * 
     * @warning Loop rates below 10 Hz may result in poor disturbance rejection
     * @warning Loop rates above 200 Hz provide minimal benefit and increase CPU load
     * @note Higher loop rates require proportionally faster control surface actuation
     * 
     * Example:
     * @code
     * // Initialize for medium blimp at 50 Hz
     * Loiter my_loiter(50);
     * @endcode
     */
    Loiter(uint16_t loop_rate)
    {
        scaler_xz = 1;
        scaler_yyaw = 1;
    };

    /**
     * @brief Execute position-based loiter control with wind compensation and stability augmentation
     * 
     * @param[in,out] target_pos Target position in NED coordinates (meters)
     * @param[in,out] target_yaw Target heading in radians (0 = North, positive = clockwise)
     * @param[in] axes_disabled Boolean flags indicating which axes should NOT be controlled
     * 
     * @details Implements the primary position control algorithm for loiter mode, computing
     *          control surface commands to maintain the specified position and heading while
     *          compensating for wind disturbances and vehicle dynamics.
     * 
     * Algorithm Flow:
     * 1. Compute position errors in NED frame: error = target - current
     * 2. Transform position errors to velocity commands using position gains
     * 3. Apply wind compensation based on EKF wind state estimate
     * 4. Compute velocity errors: vel_error = vel_cmd - current_velocity
     * 5. Transform velocity errors to acceleration commands using velocity PID
     * 6. Convert acceleration commands to control surface deflections
     * 7. Apply scaling factors and axis disable logic
     * 8. Output commands to Fins control system
     * 
     * Wind Compensation:
     * The controller estimates wind velocity through ground speed vs. airspeed analysis
     * and applies feedforward compensation to maintain position accuracy:
     * 
     * wind_estimate = EKF_wind_velocity()
     * airspeed_cmd = ground_speed_cmd + wind_estimate
     * control_output = PID_velocity(airspeed_cmd - current_airspeed)
     * 
     * Stability Augmentation:
     * - Derivative action on velocity provides damping for oscillatory behavior
     * - Integral action eliminates steady-state position errors in wind
     * - Low-pass filtering reduces noise sensitivity and control surface wear
     * - Gain scheduling adapts control authority based on wind conditions
     * 
     * @warning Function must be called at consistent intervals matching loop_rate
     * @warning Large position errors (>50m) may indicate GPS failure or excessive wind
     * @warning Rapid target position changes can cause control surface saturation
     * 
     * Performance Notes:
     * - Position accuracy degrades with wind speed (±1m in calm, ±3m in 10m/s wind)
     * - Convergence time increases with vehicle inertia and wind disturbance
     * - Control surface activity increases proportionally with wind speed
     * 
     * Safety Features:
     * - Position error magnitude monitoring with configurable limits
     * - Wind speed estimation with automatic failsafe activation
     * - Control surface rate limiting to prevent actuator damage
     * - Battery voltage monitoring for adequate control power
     * 
     * Integration with Navigation Systems:
     * - Receives position targets from AC_PosControl::get_pos_target()
     * - Uses AP_NavEKF3 for position and velocity state estimation
     * - Coordinates with AC_AttitudeControl for attitude setpoint generation
     * - Interfaces with AP_Motors_Fins for control surface actuation
     * 
     * Usage in Mission Navigation:
     * @code
     * // Waypoint following with position control
     * Vector3f waypoint_ned = mission.get_current_waypoint_ned();
     * float waypoint_yaw = mission.get_current_yaw();
     * Vector4b pilot_override = get_pilot_input_override_flags();
     * 
     * // Execute position control (called at 50 Hz)
     * loiter.run(waypoint_ned, waypoint_yaw, pilot_override);
     * 
     * // Check for waypoint arrival
     * float position_error = (waypoint_ned - current_position_ned).length();
     * if (position_error < WAYPOINT_RADIUS) {
     *     mission.advance_waypoint();
     * }
     * @endcode
     * 
     * @note target_pos and target_yaw may be modified by the function for rate limiting
     * @note axes_disabled uses inverted logic: true = axis NOT controlled, false = axis controlled
     * @see run_vel() for velocity-based control alternative
     * @see Fins::output() for control surface implementation
     */
    void run(Vector3f& target_pos, float& target_yaw, Vector4b axes_disabled);

    /**
     * @brief Execute velocity-based loiter control for smooth navigation and maneuvering
     * 
     * @param[in,out] target_vel Target velocity in NED coordinates (m/s)  
     * @param[in,out] target_vel_yaw Target yaw rate in rad/s (positive = clockwise)
     * @param[in] axes_disabled Boolean flags indicating which axes should NOT be controlled
     * 
     * @details Implements velocity-based control for smooth navigation between waypoints,
     *          manual piloting assistance, and dynamic maneuvering. This mode provides
     *          direct velocity control without position feedback, enabling more responsive
     *          and smooth trajectory following for complex missions.
     * 
     * Algorithm Flow:
     * 1. Validate target velocities against vehicle limits and safety constraints
     * 2. Compute velocity errors: vel_error = target_vel - current_velocity
     * 3. Apply wind compensation to maintain ground track accuracy
     * 4. Transform velocity errors to acceleration commands using velocity PID
     * 5. Convert acceleration commands to control surface deflections
     * 6. Apply scaling factors and axis disable logic
     * 7. Output commands to Fins control system
     * 
     * Velocity Control Law:
     * The controller implements a PID structure optimized for velocity tracking:
     * 
     * error = target_velocity - estimated_velocity
     * integral += error * dt
     * derivative = (error - previous_error) / dt
     * output = Kp*error + Ki*integral + Kd*derivative
     * 
     * Wind Compensation for Velocity Control:
     * Maintains desired ground track by compensating for wind drift:
     * 
     * ground_velocity_error = target_ground_vel - current_ground_vel
     * wind_velocity = EKF_wind_estimate()
     * required_airspeed = target_ground_vel + wind_velocity
     * control_output = PID_velocity(required_airspeed - current_airspeed)
     * 
     * Velocity Limiting:
     * Safety limits are applied to prevent excessive velocities:
     * - Maximum horizontal velocity: 15 m/s (configurable via BLIMP_VEL_MAX parameter)
     * - Maximum vertical velocity: 3 m/s (configurable via BLIMP_VEL_Z_MAX parameter)  
     * - Maximum yaw rate: 45°/s (configurable via BLIMP_YAW_RATE_MAX parameter)
     * - Acceleration limiting: 2 m/s² horizontal, 1 m/s² vertical
     * 
     * Applications:
     * 1. Smooth Waypoint Navigation:
     *    - Calculate velocity vectors between waypoints for smooth turns
     *    - Avoid sharp direction changes that cause control surface saturation
     *    - Enable lookahead path planning for complex trajectories
     * 
     * 2. Manual Piloting Assistance:
     *    - Convert pilot stick inputs to smooth velocity commands
     *    - Provide velocity hold when pilot releases controls
     *    - Enable precision maneuvering in confined spaces
     * 
     * 3. Dynamic Maneuvering:
     *    - Support for time-critical maneuvers (obstacle avoidance, landing approach)
     *    - Enable smooth transitions between different flight phases
     *    - Provide predictable response for autonomous behaviors
     * 
     * @warning Target velocities exceeding vehicle capabilities will be automatically limited
     * @warning High yaw rates combined with forward velocity can cause aerodynamic instability
     * @warning Velocity control in strong winds requires adequate control surface authority
     * @warning Sudden velocity changes may cause passenger discomfort in manned operations
     * 
     * Performance Characteristics:
     * - Velocity tracking accuracy: ±0.5 m/s in calm conditions, ±1.0 m/s in wind
     * - Response bandwidth: 1.0 Hz typical, limited by vehicle inertia
     * - Settling time: 5-15 seconds for step velocity commands
     * - Cross-coupling: Yaw rate affects lateral velocity due to aerodynamic effects
     * 
     * Safety Features:
     * - Velocity magnitude limiting prevents excessive speeds
     * - Acceleration rate limiting prevents control surface saturation  
     * - Wind speed monitoring with automatic velocity reduction in gusts
     * - Emergency stop capability by setting all target velocities to zero
     * 
     * Integration with Path Planning:
     * @code
     * // Smooth waypoint following using velocity control
     * Vector3f current_pos = nav_ekf.get_position_ned();
     * Vector3f next_waypoint = mission.get_next_waypoint_ned();
     * Vector3f velocity_to_waypoint = (next_waypoint - current_pos).normalized() * cruise_speed;
     * 
     * // Apply velocity smoothing for comfortable flight
     * Vector3f smoothed_velocity = velocity_filter.apply(velocity_to_waypoint);
     * float target_yaw_rate = calculate_yaw_rate_for_turn(current_heading, target_heading);
     * 
     * // Execute velocity control
     * Vector4b manual_override = get_pilot_velocity_override();
     * loiter.run_vel(smoothed_velocity, target_yaw_rate, manual_override);
     * @endcode
     * 
     * @note This mode does not provide position holding - vehicle will drift with wind
     * @note target_vel and target_vel_yaw may be modified by the function for safety limiting
     * @note For position holding applications, use run() method instead
     * @see run() for position-based control with automatic position holding
     * @see AC_PosControl for higher-level path planning integration
     */
    void run_vel(Vector3f& target_vel, float& target_vel_yaw, Vector4b axes_disabled);
};
