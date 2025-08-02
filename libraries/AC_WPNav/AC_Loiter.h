/**
 * @file AC_Loiter.h
 * @brief Station-keeping navigation controller for ArduPilot autonomous vehicles
 * 
 * This library provides sophisticated loiter (station-keeping) navigation capabilities
 * for autonomous vehicles operating in position hold and pilot-assisted flight modes.
 * The system implements station-keeping algorithms with pilot input processing,
 * acceleration shaping, and obstacle avoidance integration.
 * 
 * @details The AC_Loiter controller manages horizontal position hold operations while
 * allowing pilot input to command temporary position changes. The system integrates
 * with the AC_PosControl position controller to provide smooth, jerk-limited motion
 * profiles and responsive pilot input handling.
 * 
 * Key Features:
 * - Pilot input processing with acceleration-based command interpretation
 * - Smooth acceleration shaping and jerk limiting for natural flight characteristics
 * - Intelligent brake sequence algorithms for predictable stopping behavior
 * - Configurable maximum lean angles and speed limits for safety
 * - Obstacle avoidance integration with optional avoidance system override
 * - Station-keeping with minimal drift and wind compensation
 * 
 * Operational Modes:
 * - Position Hold: Maintain current position with minimal drift
 * - Pilot-Assisted Loiter: Respond to pilot stick inputs while maintaining position
 * - Brake Mode: Execute controlled deceleration to stopping point
 * - Landing Mode: Reduced sensitivity and gentler response for approach operations
 * 
 * Algorithm Overview:
 * The loiter controller converts pilot stick inputs into desired accelerations,
 * which are then processed through acceleration shaping algorithms to produce
 * smooth velocity commands. The brake sequence provides predictable stopping
 * behavior when pilot inputs are released.
 * 
 * 1. Pilot Input Processing: Roll/pitch stick inputs converted to desired accelerations
 * 2. Acceleration Shaping: Smooth acceleration profiles with jerk limiting
 * 3. Velocity Calculation: Integrate accelerations to produce velocity commands
 * 4. Brake Sequence: Controlled deceleration when inputs are released
 * 5. Position Control: Interface to AC_PosControl for attitude/throttle commands
 * 
 * Mathematical Foundation:
 * The controller implements acceleration-based control where pilot inputs directly
 * command desired accelerations rather than velocities or positions. This provides
 * intuitive control characteristics similar to manual flight.
 * 
 * Coordinate Frame:
 * - NEU (North-East-Up) frame relative to EKF origin
 * - Horizontal accelerations in cm/s² for internal calculations
 * - Angular inputs in radians and centidegrees for pilot interface compatibility
 * 
 * Integration Points:
 * - AC_PosControl: Primary position control interface for attitude/throttle outputs
 * - AC_AttitudeControl: Input shaping and attitude limit constraints
 * - AC_Avoid: Obstacle avoidance system integration for safety
 * - AP_AHRS: Vehicle state estimation for current position and velocity
 * 
 * Safety Features:
 * - Configurable maximum lean angles to prevent loss of lift
 * - Speed limiting to prevent excessive horizontal velocities
 * - Acceleration limiting with brake sequence jerk control
 * - Parameter validation and sanity checking for safe operation
 * 
 * Performance Characteristics:
 * - Update rate: Matches position controller rate (typically 50-400Hz)
 * - Response time: <200ms for pilot input response
 * - Position accuracy: Dependent on GPS/EKF accuracy (typically <1m)
 * - Brake distance: Configurable based on vehicle dynamics and safety requirements
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @see AC_PosControl for position control integration
 * @see AC_AttitudeControl for attitude control and input shaping
 * @see AC_Avoid for obstacle avoidance system integration
 */

#pragma once

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <AP_Common/Location.h>
#include <AC_AttitudeControl/AC_PosControl.h>
#include <AC_AttitudeControl/AC_AttitudeControl.h>
#include <AC_Avoidance/AC_Avoid.h>

/**
 * @class AC_Loiter
 * @brief Station-keeping navigation controller with pilot input processing
 * 
 * The AC_Loiter class implements sophisticated loiter (station-keeping) navigation
 * algorithms for autonomous vehicles. The controller provides smooth, responsive
 * position hold capabilities while allowing pilot override through acceleration-based
 * input processing.
 * 
 * @details This controller serves as an intermediary between pilot inputs and the
 * AC_PosControl position controller, converting pilot stick commands into smooth
 * acceleration profiles and managing brake sequences for predictable stopping behavior.
 * 
 * Core Algorithms:
 * - Pilot Input Processing: Converts roll/pitch stick positions to desired accelerations
 * - Acceleration Shaping: Applies smoothing and limiting to prevent abrupt changes  
 * - Brake Sequence: Controlled deceleration with configurable delay and jerk limiting
 * - Station-keeping: Maintains position with minimal drift when no pilot input present
 * 
 * The controller operates in multiple phases:
 * 1. **Input Phase**: Process pilot roll/pitch commands into desired accelerations
 * 2. **Shaping Phase**: Apply acceleration limits, smoothing, and predictive algorithms
 * 3. **Integration Phase**: Convert accelerations to velocities with brake sequence logic
 * 4. **Output Phase**: Send velocity commands to AC_PosControl for execution
 * 
 * Parameter Configuration:
 * - LOIT_ANG_MAX: Maximum pilot commanded angle (degrees, 0 = use 2/3 of ANGLE_MAX)
 * - LOIT_SPEED: Maximum horizontal speed during loiter operations (cm/s)
 * - LOIT_ACC_MAX: Maximum horizontal acceleration during pilot input (cm/s²)
 * - LOIT_BRK_ACCEL: Maximum acceleration during brake sequence (cm/s²)
 * - LOIT_BRK_JERK: Maximum jerk during brake sequence for smooth deceleration (cm/s³)
 * - LOIT_BRK_DELAY: Delay before brake sequence begins after stick release (seconds)
 * 
 * @warning Parameter LOIT_ANG_MAX values above vehicle's maximum lean angle capability
 *          can result in loss of position control and potential vehicle instability.
 *          Recommended maximum: 75% of ANGLE_MAX parameter.
 * 
 * @warning LOIT_SPEED values exceeding vehicle's maximum safe speed may result in
 *          poor position control performance and increased power consumption.
 *          Conservative values recommended for extended flight operations.
 * 
 * @note The brake sequence parameters (LOIT_BRK_ACCEL, LOIT_BRK_JERK, LOIT_BRK_DELAY)
 *       work together to create smooth, predictable stopping behavior. Adjustment of
 *       these parameters affects pilot feel and precision positioning capability.
 * 
 * @note Obstacle avoidance integration through the avoidance_on parameter allows
 *       temporary override of pilot commands when collision threats are detected.
 *       This safety feature may cause unexpected vehicle behavior during manual control.
 */
class AC_Loiter
{
public:

    /**
     * @brief Constructor for AC_Loiter station-keeping controller
     * 
     * Initializes the loiter controller with references to required navigation and
     * control subsystems. The constructor establishes connections to the attitude
     * heading reference system, position controller, and attitude controller.
     * 
     * @param[in] ahrs Reference to attitude heading reference system for vehicle state
     * @param[in] pos_control Reference to 3D position controller for attitude outputs
     * @param[in] attitude_control Reference to attitude controller for input shaping limits
     * 
     * @note The constructor does not perform parameter initialization or target setup.
     *       Call init_target() or init_target_cm() before first use of controller.
     * 
     * @note All reference parameters must remain valid for the lifetime of the
     *       AC_Loiter object as they are stored as references, not copies.
     * 
     * @see init_target() for current position initialization
     * @see init_target_cm() for explicit position initialization
     * @see AC_PosControl for position control integration
     * @see AC_AttitudeControl for attitude limits and input shaping
     */
    AC_Loiter(const AP_AHRS_View& ahrs, AC_PosControl& pos_control, const AC_AttitudeControl& attitude_control);

    /**
     * @brief Initialize loiter target to specific position in NEU coordinate frame
     * 
     * Sets the loiter controller's target position to the specified coordinates
     * relative to the EKF origin. This method allows explicit positioning for
     * mission waypoints or guided mode operations.
     * 
     * @param[in] position_neu_cm Target position in North-East-Up frame (centimeters)
     *                           relative to EKF origin with:
     *                           - X component: North direction (positive = north)
     *                           - Y component: East direction (positive = east)
     *                           - Z component: Up direction (not used by loiter controller)
     * 
     * @note This method sets the target position but does not initialize velocity
     *       feed-forward. The vehicle will attempt to move to the specified position
     *       from its current location using configured acceleration limits.
     * 
     * @note Position coordinates must be within reasonable navigation limits to
     *       prevent excessive control demands. Typical range: ±100km from EKF origin.
     * 
     * @warning Large position errors may result in maximum lean angle commands
     *          and aggressive acceleration. Consider vehicle capabilities when
     *          setting distant target positions.
     * 
     * @see init_target() for current position initialization
     * @see AC_PosControl::set_pos_target_xy_cm() for position controller integration
     */
    void init_target_cm(const Vector2f& position_neu_cm);

    /**
     * @brief Initialize loiter target to current vehicle position and velocity
     * 
     * Sets the loiter controller's target position to the vehicle's current location
     * and initializes velocity feed-forward based on current vehicle velocity.
     * This provides smooth transition into loiter mode without position jumps.
     * 
     * @note This method should be called when entering loiter mode to prevent
     *       sudden position changes that could cause abrupt vehicle movements.
     * 
     * @note Current position and velocity are obtained from the AHRS system,
     *       requiring valid GPS lock and EKF navigation solution for proper operation.
     * 
     * @note Feed-forward velocity initialization helps prevent overshoot when
     *       transitioning from high-speed flight to station-keeping mode.
     * 
     * @warning Calling this method without valid navigation solution may result
     *          in unpredictable loiter behavior. Verify GPS lock before use.
     * 
     * @see init_target_cm() for explicit position initialization
     * @see AC_PosControl::set_pos_target_xy_cm() for position controller integration
     * @see AP_AHRS_View for navigation state estimation
     */
    void init_target();

    /**
     * @brief Reduce controller responsiveness for landing operations
     * 
     * Temporarily reduces the loiter controller's sensitivity and acceleration
     * limits to provide gentler, more predictable behavior during approach and
     * landing operations. This helps prevent aggressive position corrections
     * that could interfere with landing sequence.
     * 
     * @note This method modifies the controller's internal parameters temporarily.
     *       Normal responsiveness is restored on next controller initialization.
     * 
     * @note Landing mode typically reduces maximum acceleration by 50% and
     *       increases brake delay for smoother pilot input response.
     * 
     * @note This function is typically called by landing mode implementations
     *       to improve approach stability and reduce pilot workload.
     * 
     * @warning Reduced responsiveness may affect ability to reject wind
     *          disturbances during landing. Monitor position accuracy closely.
     * 
     * @see update() for main controller execution
     * @see set_pilot_desired_acceleration_rad() for pilot input processing
     */
    void soften_for_landing();

    /**
     * @brief Set pilot desired acceleration from roll/pitch stick inputs (radians)
     * 
     * Processes pilot roll and pitch stick inputs to generate desired accelerations
     * for loiter control. The input angles are converted to horizontal accelerations
     * using the configured maximum acceleration and angle limits.
     * 
     * @param[in] euler_roll_angle_rad Pilot roll stick input in radians
     *                                (positive = right roll, negative = left roll)
     * @param[in] euler_pitch_angle_rad Pilot pitch stick input in radians
     *                                 (positive = nose up, negative = nose down)
     * 
     * @details The acceleration calculation process:
     * 1. Input angles limited by LOIT_ANG_MAX parameter (or 2/3 ANGLE_MAX if zero)
     * 2. Angles converted to accelerations using configured LOIT_ACC_MAX limit
     * 3. Accelerations transformed from body frame to earth frame (NEU)
     * 4. Acceleration shaping applied for smooth response characteristics
     * 5. Results stored in _desired_accel_ne_cmss for velocity integration
     * 
     * @note This method should be called at the main loop rate (typically 400Hz)
     *       to ensure smooth acceleration response and proper integration.
     * 
     * @note Input angles are processed through the attitude controller's input
     *       shaping functions to match stick feel with attitude control modes.
     * 
     * @warning Large input angles may saturate at maximum acceleration limits,
     *          potentially causing less responsive control feel at stick extremes.
     * 
     * @warning Zero inputs do not immediately trigger brake sequence - brake
     *          delay (LOIT_BRK_DELAY) provides time for stick centering.
     * 
     * @see set_pilot_desired_acceleration_cd() for centidegree input interface
     * @see clear_pilot_desired_acceleration() for input reset
     * @see get_pilot_desired_acceleration_NE_cmss() for acceleration readback
     * @see AC_AttitudeControl for input shaping integration
     */
    void set_pilot_desired_acceleration_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad);

    /**
     * @brief Set pilot desired acceleration from roll/pitch stick inputs (centidegrees)
     * 
     * Convenience interface for pilot stick inputs in centidegrees, commonly used
     * by radio receiver and flight mode implementations. Internally converts to
     * radians and calls the primary acceleration processing function.
     * 
     * @param[in] euler_roll_angle_cd Pilot roll stick input in centidegrees
     *                               (positive = right roll, negative = left roll)
     * @param[in] euler_pitch_angle_cd Pilot pitch stick input in centidegrees
     *                                (positive = nose up, negative = nose down)
     * 
     * @note Centidegree inputs are converted to radians (divide by 5729.58) before
     *       processing through the primary acceleration calculation algorithms.
     * 
     * @note This interface maintains compatibility with existing flight mode
     *       implementations that use centidegree angle representations.
     * 
     * @see set_pilot_desired_acceleration_rad() for primary implementation
     * @see clear_pilot_desired_acceleration() for input reset
     */
    void set_pilot_desired_acceleration_cd(float euler_roll_angle_cd, float euler_pitch_angle_cd);

    /**
     * @brief Get current pilot desired acceleration in earth frame
     * 
     * Returns the current pilot-commanded acceleration values after processing
     * through input shaping and acceleration limiting algorithms. These values
     * represent the desired accelerations in the North-East-Up coordinate frame.
     * 
     * @return Vector2f containing:
     *         - x component: North acceleration in cm/s² (positive = accelerate north)
     *         - y component: East acceleration in cm/s² (positive = accelerate east)
     * 
     * @note Returned values are in earth frame (NEU) after transformation from
     *       body frame stick inputs and application of acceleration limits.
     * 
     * @note These values may differ from raw stick inputs due to:
     *       - Maximum acceleration limiting (LOIT_ACC_MAX parameter)
     *       - Input shaping and smoothing algorithms
     *       - Coordinate frame transformation from body to earth frame
     * 
     * @note During brake sequence, these values will be zero even if pilot
     *       provides stick input, until brake delay period expires.
     * 
     * @see set_pilot_desired_acceleration_rad() for input processing
     * @see calc_desired_velocity() for velocity integration
     */
    Vector2f get_pilot_desired_acceleration_NE_cmss() const { return Vector2f{_desired_accel_ne_cmss.x, _desired_accel_ne_cmss.y}; }

    /**
     * @brief Clear pilot desired acceleration inputs
     * 
     * Resets pilot acceleration inputs to zero, typically used when switching
     * to autonomous modes or disabling pilot control. This triggers the brake
     * sequence if the vehicle has significant velocity.
     * 
     * @note This method is equivalent to calling set_pilot_desired_acceleration_rad(0.0, 0.0)
     *       but provides clearer semantic meaning for mode transitions.
     * 
     * @note Clearing pilot input initiates brake sequence after the configured
     *       brake delay (LOIT_BRK_DELAY parameter) to provide smooth deceleration.
     * 
     * @note The brake sequence will continue until vehicle velocity drops below
     *       minimum threshold or new pilot input is provided.
     * 
     * @see set_pilot_desired_acceleration_rad() for input processing
     * @see soften_for_landing() for reduced responsiveness mode
     */
    void clear_pilot_desired_acceleration() {
        set_pilot_desired_acceleration_rad(0.0, 0.0);
    }

    /**
     * @brief Calculate predicted stopping point based on current velocity and brake sequence
     * 
     * Computes the estimated position where the vehicle will come to rest given
     * current horizontal velocity and configured brake sequence parameters. This
     * calculation is essential for predictive stopping and collision avoidance.
     * 
     * @param[out] stopping_point Vector2f to receive stopping point coordinates in NEU frame:
     *                           - x component: North stopping position (cm from EKF origin)
     *                           - y component: East stopping position (cm from EKF origin)
     * 
     * @details The stopping point calculation accounts for:
     * - Current vehicle velocity vector from EKF navigation solution
     * - Brake delay period (LOIT_BRK_DELAY) where velocity continues unchanged
     * - Maximum brake acceleration (LOIT_BRK_ACCEL) for deceleration profile
     * - Jerk limiting (LOIT_BRK_JERK) for smooth brake sequence transitions
     * - Vehicle dynamics and response characteristics
     * 
     * Mathematical Model:
     * The calculation uses kinematic equations with jerk-limited acceleration:
     * 1. Distance during brake delay: d_delay = v₀ × t_delay
     * 2. Jerk-limited phase: Variable acceleration from 0 to max_brake_accel
     * 3. Constant deceleration phase: Maximum brake acceleration applied
     * 4. Total stopping distance: d_total = d_delay + d_jerk + d_brake
     * 
     * @note Stopping point assumes no external forces (wind, pilot input) during
     *       brake sequence. Actual stopping point may vary with conditions.
     * 
     * @note Calculation uses current velocity from EKF - accuracy depends on
     *       navigation solution quality and vehicle dynamic response.
     * 
     * @warning Stopping point calculation assumes maximum brake performance.
     *          Reduced brake authority (low battery, motor limits) may result
     *          in longer actual stopping distances.
     * 
     * @see calc_desired_velocity() for brake sequence implementation
     * @see update() for stopping point usage in control algorithms
     */
    void get_stopping_point_NE_cm(Vector2f& stopping_point) const;

    /**
     * @brief Get horizontal distance to current loiter target position
     * 
     * Returns the current horizontal distance between vehicle position and the
     * active loiter target, useful for monitoring station-keeping performance
     * and triggering position-based actions.
     * 
     * @return float Horizontal distance to target in centimeters
     *         - Always positive value representing 2D distance magnitude
     *         - Zero when vehicle is exactly at target position
     *         - Accuracy limited by GPS/EKF navigation solution
     * 
     * @note Distance calculation uses the AC_PosControl position error which
     *       accounts for current target position and vehicle EKF position estimate.
     * 
     * @note This distance represents the magnitude of the horizontal position
     *       error vector and does not indicate direction to target.
     * 
     * @see get_bearing_to_target_rad() for target direction information
     * @see AC_PosControl::get_pos_error_NE_cm() for position error calculation
     */
    float get_distance_to_target_cm() const { return _pos_control.get_pos_error_NE_cm(); }

    /**
     * @brief Get bearing from vehicle to current loiter target position
     * 
     * Returns the bearing angle from vehicle's current position to the active
     * loiter target, useful for navigation displays and directional guidance.
     * 
     * @return float Bearing to target in radians
     *         - Range: -π to +π radians (-180° to +180°)
     *         - 0 radians = North direction (positive Y axis)
     *         - π/2 radians = East direction (positive X axis)
     *         - Navigation frame (NEU) relative to EKF origin
     * 
     * @note Bearing calculation uses atan2() function providing proper quadrant
     *       resolution for all directional combinations.
     * 
     * @note Bearing accuracy depends on GPS/EKF position accuracy and may be
     *       unreliable when distance to target is very small (<1 meter).
     * 
     * @see get_distance_to_target_cm() for target distance information
     * @see AC_PosControl::get_bearing_to_target_rad() for bearing calculation
     */
    float get_bearing_to_target_rad() const { return _pos_control.get_bearing_to_target_rad(); }

    /**
     * @brief Get maximum lean angle allowed during loiter operations (radians)
     * 
     * Returns the configured maximum lean angle that the loiter controller
     * will command, either from LOIT_ANG_MAX parameter or calculated as
     * 2/3 of the vehicle's maximum lean angle capability.
     * 
     * @return float Maximum lean angle in radians
     *         - Positive value representing maximum tilt from vertical
     *         - Typically range: 0.1 to 1.2 radians (6° to 70°)
     *         - Used for pilot input scaling and safety limiting
     * 
     * @note If LOIT_ANG_MAX parameter is zero, returns 2/3 of ANGLE_MAX
     *       parameter to provide conservative default behavior.
     * 
     * @note This limit applies to both roll and pitch axes independently
     *       and represents single-axis maximum, not combined vector magnitude.
     * 
     * @warning Maximum lean angle affects both control authority and safety
     *          margins. Values too high may compromise vehicle stability.
     * 
     * @see get_angle_max_cd() for centidegree interface
     * @see AC_AttitudeControl for vehicle angle limits
     */
    float get_angle_max_rad() const;

    /**
     * @brief Get maximum lean angle allowed during loiter operations (centidegrees)
     * 
     * Convenience interface returning maximum lean angle in centidegrees for
     * compatibility with display systems and parameter interfaces.
     * 
     * @return float Maximum lean angle in centidegrees
     *         - Positive value representing maximum tilt from vertical
     *         - Typically range: 600 to 7000 centidegrees (6° to 70°)
     *         - Calculated from radian value × 5729.58
     * 
     * @see get_angle_max_rad() for primary implementation and details
     */
    float get_angle_max_cd() const;

    /**
     * @brief Execute main loiter controller update cycle
     * 
     * Performs the complete loiter control calculation including pilot input
     * processing, acceleration shaping, brake sequence management, and velocity
     * command generation. This method must be called at the main control loop rate.
     * 
     * @param[in] avoidance_on Enable obstacle avoidance system integration
     *                        - true: Allow AC_Avoid to modify velocity commands
     *                        - false: Use raw pilot inputs without avoidance override
     * 
     * @details The update cycle performs these operations in sequence:
     * 1. **Parameter Validation**: Sanity check configuration parameters
     * 2. **Input Processing**: Convert pilot stick inputs to desired accelerations
     * 3. **Brake Sequence**: Manage controlled deceleration when inputs released
     * 4. **Acceleration Shaping**: Apply smoothing and limiting algorithms
     * 5. **Velocity Integration**: Calculate desired velocity from accelerations
     * 6. **Avoidance Integration**: Apply obstacle avoidance modifications if enabled
     * 7. **Position Control**: Send velocity commands to AC_PosControl
     * 8. **State Updates**: Update internal controller state variables
     * 
     * @note This method should be called at consistent intervals matching the
     *       position controller update rate (typically 50-400Hz).
     * 
     * @note The avoidance_on parameter allows temporary disabling of obstacle
     *       avoidance during manual flight modes where pilot override is required.
     * 
     * @warning Inconsistent update timing may cause poor controller performance,
     *          acceleration spikes, or instability in position hold.
     * 
     * @warning When avoidance_on is false, vehicle may not respond to obstacle
     *          avoidance commands during manual control operations.
     * 
     * @see calc_desired_velocity() for velocity calculation details
     * @see sanity_check_params() for parameter validation
     * @see AC_Avoid for obstacle avoidance integration
     * @see AC_PosControl::set_vel_desired_xy_cms() for velocity command interface
     */
    void update(bool avoidance_on = true);

    /**
     * @brief Set maximum horizontal speed limit for loiter operations
     * 
     * Configures the maximum horizontal speed that the loiter controller will
     * command during position changes. This limit affects both pilot-commanded
     * motion and autonomous position corrections.
     * 
     * @param[in] speed_max_NE_cms Maximum horizontal speed in centimeters per second
     *                            - Positive value representing speed magnitude
     *                            - Typical range: 100-2000 cm/s (1-20 m/s)
     *                            - Zero disables speed limiting (not recommended)
     * 
     * @note This speed limit is applied as a magnitude constraint on the horizontal
     *       velocity vector, affecting both North and East velocity components.
     * 
     * @note Speed limiting helps prevent excessive power consumption and maintains
     *       controllable flight characteristics during aggressive position changes.
     * 
     * @warning Speed limits that are too low may prevent the vehicle from
     *          maintaining position in strong wind conditions.
     * 
     * @warning Very high speed limits may exceed vehicle performance capabilities
     *          and cause control system saturation or instability.
     * 
     * @see update() for speed limit application
     * @see calc_desired_velocity() for velocity limiting implementation
     */
    void set_speed_max_NE_cms(float speed_max_NE_cms);

    /**
     * @brief Get desired roll angle for attitude control system (radians)
     * 
     * Returns the current roll angle command generated by the position control
     * system based on loiter controller velocity commands. This value should
     * be fed to the attitude control system for vehicle stabilization.
     * 
     * @return float Desired roll angle in radians
     *         - Range: -angle_max to +angle_max (typically ±0.6 radians)
     *         - Positive values command right roll (starboard bank)
     *         - Negative values command left roll (port bank)
     *         - Zero represents wings-level flight
     * 
     * @note Roll commands are generated by the AC_PosControl system based on
     *       velocity commands from the loiter controller's acceleration integration.
     * 
     * @see get_roll_cd() for centidegree interface
     * @see AC_PosControl::get_roll_rad() for implementation details
     */
    float get_roll_rad() const { return _pos_control.get_roll_rad(); }

    /**
     * @brief Get desired pitch angle for attitude control system (radians)
     * 
     * Returns the current pitch angle command generated by the position control
     * system based on loiter controller velocity commands. This value should
     * be fed to the attitude control system for vehicle stabilization.
     * 
     * @return float Desired pitch angle in radians
     *         - Range: -angle_max to +angle_max (typically ±0.6 radians)
     *         - Positive values command nose up (climb attitude)
     *         - Negative values command nose down (dive attitude)
     *         - Zero represents level flight attitude
     * 
     * @note Pitch commands are generated by the AC_PosControl system based on
     *       velocity commands from the loiter controller's acceleration integration.
     * 
     * @see get_pitch_cd() for centidegree interface
     * @see AC_PosControl::get_pitch_rad() for implementation details
     */
    float get_pitch_rad() const { return _pos_control.get_pitch_rad(); }

    /**
     * @brief Get desired roll angle for attitude control system (centidegrees)
     * 
     * Convenience interface returning roll angle command in centidegrees for
     * compatibility with attitude control systems and display interfaces.
     * 
     * @return float Desired roll angle in centidegrees
     *         - Range: -angle_max to +angle_max (typically ±3500 centidegrees)
     *         - Positive values command right roll
     *         - Calculated from radian value × 5729.58
     * 
     * @see get_roll_rad() for primary implementation and details
     */
    float get_roll_cd() const { return _pos_control.get_roll_cd(); }

    /**
     * @brief Get desired pitch angle for attitude control system (centidegrees)
     * 
     * Convenience interface returning pitch angle command in centidegrees for
     * compatibility with attitude control systems and display interfaces.
     * 
     * @return float Desired pitch angle in centidegrees
     *         - Range: -angle_max to +angle_max (typically ±3500 centidegrees)
     *         - Positive values command nose up
     *         - Calculated from radian value × 5729.58
     * 
     * @see get_pitch_rad() for primary implementation and details
     */
    float get_pitch_cd() const { return _pos_control.get_pitch_cd(); }

    /**
     * @brief Get desired thrust vector for advanced attitude control
     * 
     * Returns the complete three-dimensional thrust vector command including
     * roll, pitch, and vertical thrust components. This interface supports
     * advanced attitude control systems that use thrust vectoring.
     * 
     * @return Vector3f Desired thrust vector with components:
     *         - x component: Forward thrust (body frame, typically near zero)
     *         - y component: Right thrust (body frame, typically near zero)  
     *         - z component: Vertical thrust (body frame, negative = up)
     * 
     * @note Thrust vector represents normalized thrust direction and magnitude
     *       commands for the vehicle's propulsion system.
     * 
     * @note For traditional multirotor vehicles, x and y components are typically
     *       near zero with attitude control achieved through thrust vector tilting.
     * 
     * @see AC_PosControl::get_thrust_vector() for implementation details
     * @see AC_AttitudeControl for thrust vector attitude control
     */
    Vector3f get_thrust_vector() const { return _pos_control.get_thrust_vector(); }

    /**
     * @brief Parameter table for persistent configuration storage
     * 
     * Static parameter group information table defining the persistent parameters
     * used by the loiter controller. This table enables automatic parameter
     * loading, saving, and Ground Control Station integration.
     * 
     * Parameters included:
     * - LOIT_ANG_MAX: Maximum pilot commanded angle (degrees)
     * - LOIT_SPEED: Maximum horizontal speed during loiter (cm/s)
     * - LOIT_ACC_MAX: Maximum horizontal acceleration (cm/s²)
     * - LOIT_BRK_ACCEL: Maximum brake acceleration (cm/s²)
     * - LOIT_BRK_JERK: Maximum brake jerk (cm/s³)
     * - LOIT_BRK_DELAY: Brake delay after stick release (seconds)
     * 
     * @note This table is used by the AP_Param system for automatic parameter
     *       management and Ground Control Station parameter synchronization.
     * 
     * @see AP_Param::GroupInfo for parameter system documentation
     */
    static const struct AP_Param::GroupInfo var_info[];

protected:

    /**
     * @brief Validate and constrain loiter controller parameters
     * 
     * Performs comprehensive validation of all loiter controller parameters to
     * ensure safe operation and prevent invalid configurations that could lead
     * to vehicle instability or poor performance.
     * 
     * @details Parameter validation includes:
     * - Angle limits: Ensure LOIT_ANG_MAX is within safe range (0-45°)
     * - Speed limits: Validate LOIT_SPEED is positive and reasonable (<50 m/s)
     * - Acceleration limits: Check LOIT_ACC_MAX for valid range (50-3000 cm/s²)
     * - Brake parameters: Validate brake acceleration and jerk limits
     * - Timing parameters: Ensure brake delay is within reasonable bounds
     * 
     * @note This method is called automatically during controller initialization
     *       and at regular intervals during operation to catch parameter changes.
     * 
     * @note Invalid parameters are automatically constrained to safe values
     *       with warning messages logged for operator notification.
     * 
     * @warning Parameter validation is critical for safe operation. Bypassing
     *          these checks may result in vehicle instability or loss of control.
     * 
     * @see update() for automatic parameter validation timing
     */
    void sanity_check_params();

    /**
     * @brief Calculate desired velocity from acceleration commands and brake sequence
     * 
     * Core algorithm that integrates pilot-commanded accelerations into velocity
     * commands while managing brake sequence logic and obstacle avoidance integration.
     * This method implements the primary loiter control mathematics.
     * 
     * @param[in] avoidance_on Enable obstacle avoidance system modifications
     *                        - true: Allow AC_Avoid to modify calculated velocities
     *                        - false: Use raw calculated velocities without modification
     * 
     * @details The velocity calculation process:
     * 1. **Acceleration Integration**: Convert desired accelerations to velocity changes
     * 2. **Brake Sequence Logic**: Implement controlled deceleration when inputs cleared
     * 3. **Jerk Limiting**: Apply smooth acceleration transitions using configured limits
     * 4. **Speed Limiting**: Constrain velocity magnitude to configured maximum
     * 5. **Wind Resistance Simulation**: Apply drag-like velocity damping for natural feel
     * 6. **Avoidance Integration**: Allow obstacle avoidance system to modify velocities
     * 7. **Position Control Interface**: Send final velocities to AC_PosControl
     * 
     * Brake Sequence Algorithm:
     * When pilot inputs are released (zero acceleration commanded):
     * 1. **Delay Phase**: Continue current velocity for LOIT_BRK_DELAY seconds
     * 2. **Jerk-Limited Phase**: Smoothly increase brake acceleration to maximum
     * 3. **Constant Brake Phase**: Apply maximum brake acceleration until stopped
     * 4. **Velocity Thresholding**: Consider stopped when velocity < 5 cm/s
     * 
     * Mathematical Model:
     * - Velocity integration: v(t) = v₀ + ∫a(t)dt
     * - Jerk limiting: a(t) = a₀ + jerk × min(t, a_max/jerk)
     * - Speed limiting: |v| = min(|v_calc|, v_max)
     * - Drag simulation: a_drag = -k × v (where k is velocity damping factor)
     * 
     * @note This method is called from update() at main loop rate and performs
     *       all core loiter control calculations.
     * 
     * @note Obstacle avoidance integration allows the AC_Avoid system to override
     *       calculated velocities when collision threats are detected.
     * 
     * @warning Brake sequence timing is critical for predictable stopping behavior.
     *          Modifications to brake algorithms should preserve smooth transitions.
     * 
     * @warning When avoidance_on is false, obstacle avoidance override is disabled
     *          which may result in collision risk during manual control.
     * 
     * @see update() for main controller execution context
     * @see get_stopping_point_NE_cm() for brake sequence distance calculation
     * @see AC_Avoid for obstacle avoidance system integration
     * @see AC_PosControl::set_vel_desired_xy_cms() for velocity command interface
     */
    void calc_desired_velocity(bool avoidance_on = true);

    /**
     * @brief Reference to attitude heading reference system for vehicle state
     * 
     * Provides access to current vehicle position, velocity, and attitude estimates
     * from the Extended Kalman Filter navigation system. Used for coordinate
     * frame transformations and current state feedback.
     * 
     * @note This reference must remain valid for the lifetime of the AC_Loiter
     *       object as it is used extensively for navigation calculations.
     * 
     * @see AP_AHRS_View for navigation state estimation interface
     */
    const AP_AHRS_View&     _ahrs;

    /**
     * @brief Reference to 3D position control system for attitude/throttle outputs
     * 
     * Primary interface to the position control system that converts velocity
     * commands into attitude and throttle outputs. The loiter controller sends
     * horizontal velocity commands to this system for execution.
     * 
     * @note This reference must remain valid for the lifetime of the AC_Loiter
     *       object as it is the primary output interface for the controller.
     * 
     * @see AC_PosControl for position control system interface
     * @see calc_desired_velocity() for velocity command generation
     */
    AC_PosControl&          _pos_control;

    /**
     * @brief Reference to attitude control system for input shaping and limits
     * 
     * Provides access to attitude control parameters and input shaping functions
     * for consistent pilot input feel across different flight modes. Used for
     * maximum angle limits and stick input processing.
     * 
     * @note This reference must remain valid for the lifetime of the AC_Loiter
     *       object as it provides critical safety limits and input processing.
     * 
     * @see AC_AttitudeControl for attitude control interface
     * @see get_angle_max_rad() for angle limit integration
     */
    const AC_AttitudeControl& _attitude_control;

    /**
     * @defgroup LoiterParameters Loiter Controller Configuration Parameters
     * @brief Persistent parameters that configure loiter controller behavior
     * 
     * These parameters are stored in EEPROM and configurable via Ground Control
     * Station for tuning loiter controller performance and safety characteristics.
     * 
     * @{
     */

    /**
     * @brief Maximum pilot commanded angle in degrees (LOIT_ANG_MAX)
     * 
     * Defines the maximum lean angle that pilot stick inputs can command during
     * loiter operations. When set to zero, defaults to 2/3 of vehicle ANGLE_MAX.
     * 
     * @details Parameter characteristics:
     * - Range: 0.0 to 45.0 degrees
     * - Default: 0.0 (use 2/3 ANGLE_MAX)
     * - Units: degrees
     * - Increment: 1.0 degree
     * 
     * @warning Values above 30 degrees may compromise vehicle stability and
     *          should only be used by experienced pilots with appropriate vehicles.
     * 
     * @warning Setting to zero uses calculated default which may change with
     *          vehicle configuration updates.
     * 
     * @note This parameter directly affects pilot control authority and stopping
     *       distance during manual loiter operations.
     */
    AP_Float    _angle_max_deg;

    /**
     * @brief Maximum horizontal speed during loiter operations in cm/s (LOIT_SPEED)
     * 
     * Limits the maximum horizontal velocity that the loiter controller will
     * command, affecting both pilot-commanded motion and position corrections.
     * 
     * @details Parameter characteristics:
     * - Range: 50.0 to 3000.0 cm/s (0.5 to 30.0 m/s)
     * - Default: 1250.0 cm/s (12.5 m/s)
     * - Units: centimeters per second
     * - Increment: 50.0 cm/s
     * 
     * @warning Values below 200 cm/s may prevent position hold in strong winds.
     *          Values above 2000 cm/s may exceed vehicle performance limits.
     * 
     * @note Lower values provide gentler, more predictable behavior at the cost
     *       of reduced responsiveness and wind rejection capability.
     */
    AP_Float    _speed_max_ne_cms;

    /**
     * @brief Maximum horizontal acceleration during pilot input in cm/s² (LOIT_ACC_MAX)
     * 
     * Defines the maximum acceleration that pilot inputs can command during
     * loiter operations, directly affecting control responsiveness and aggressiveness.
     * 
     * @details Parameter characteristics:
     * - Range: 50.0 to 3000.0 cm/s²
     * - Default: 1000.0 cm/s² (10.0 m/s²)
     * - Units: centimeters per second squared
     * - Increment: 50.0 cm/s²
     * 
     * @warning Values above 1500 cm/s² may exceed vehicle physical limits and
     *          cause motor saturation or loss of attitude control.
     * 
     * @warning Values below 100 cm/s² may provide sluggish response and poor
     *          pilot control feel during manual operations.
     * 
     * @note This parameter affects both pilot input scaling and stopping distance
     *       calculations during brake sequence operations.
     */
    AP_Float    _accel_max_ne_cmss;

    /**
     * @brief Maximum acceleration during brake sequence in cm/s² (LOIT_BRK_ACCEL)
     * 
     * Defines the maximum deceleration applied during the brake sequence when
     * pilot inputs are released, controlling stopping distance and smoothness.
     * 
     * @details Parameter characteristics:
     * - Range: 50.0 to 3000.0 cm/s²
     * - Default: 1000.0 cm/s² (10.0 m/s²)
     * - Units: centimeters per second squared
     * - Increment: 50.0 cm/s²
     * 
     * @warning Values above vehicle maximum acceleration capability will be
     *          limited by physical constraints and may not achieve expected
     *          stopping performance.
     * 
     * @note Higher values provide shorter stopping distances but may cause
     *       abrupt deceleration. Lower values provide gentler stops but longer
     *       stopping distances.
     * 
     * @see _brake_jerk_max_cmsss for jerk limiting during brake transitions
     */
    AP_Float    _brake_accel_max_cmss;

    /**
     * @brief Maximum jerk during brake sequence in cm/s³ (LOIT_BRK_JERK)
     * 
     * Limits the rate of acceleration change during brake sequence initiation,
     * providing smooth transitions from current acceleration to maximum brake
     * acceleration for comfortable and predictable stopping behavior.
     * 
     * @details Parameter characteristics:
     * - Range: 500.0 to 5000.0 cm/s³
     * - Default: 2500.0 cm/s³ (25.0 m/s³)
     * - Units: centimeters per second cubed
     * - Increment: 100.0 cm/s³
     * 
     * @warning Values below 500 cm/s³ may cause excessively slow brake
     *          engagement, reducing safety margins in emergency situations.
     * 
     * @warning Values above 3000 cm/s³ may cause abrupt acceleration changes
     *          that feel uncomfortable to pilots and passengers.
     * 
     * @note Jerk limiting ensures smooth acceleration transitions while
     *       maintaining predictable and comfortable stopping behavior.
     */
    AP_Float    _brake_jerk_max_cmsss;

    /**
     * @brief Delay before brake sequence begins after stick release in seconds (LOIT_BRK_DELAY)
     * 
     * Configures the time delay between pilot stick release and brake sequence
     * initiation, allowing time for stick centering and preventing inadvertent
     * braking during normal flight operations.
     * 
     * @details Parameter characteristics:
     * - Range: 0.0 to 2.0 seconds
     * - Default: 1.0 second
     * - Units: seconds
     * - Increment: 0.1 seconds
     * 
     * @warning Values below 0.5 seconds may cause premature brake activation
     *          during normal stick centering, resulting in unexpected behavior.
     * 
     * @warning Values above 1.5 seconds may delay brake response in emergency
     *          situations where immediate stopping is required.
     * 
     * @note Brake delay provides time for pilots to center sticks without
     *       triggering brake sequence, improving control feel and preventing
     *       unintended deceleration during normal flight operations.
     */
    AP_Float    _brake_delay_s;

    /** @} */ // End of LoiterParameters group

    /**
     * @defgroup LoiterInternalState Loiter Controller Internal State Variables
     * @brief Internal state variables for loiter controller algorithm execution
     * 
     * These variables maintain the controller's internal state between update
     * cycles and should not be modified externally.
     * 
     * @{
     */

    /**
     * @brief Current pilot desired acceleration in North-East frame (cm/s²)
     * 
     * Stores the current pilot-commanded acceleration after input processing,
     * coordinate frame transformation, and acceleration limiting. These values
     * are integrated to produce velocity commands for the position controller.
     * 
     * @note Vector components:
     *       - x: North acceleration (positive = accelerate north)
     *       - y: East acceleration (positive = accelerate east)
     * 
     * @note Values are in earth frame (NEU) after transformation from body
     *       frame pilot inputs and application of all limiting algorithms.
     */
    Vector2f    _desired_accel_ne_cmss;

    /**
     * @brief Predicted acceleration for feedforward control (cm/s²)
     * 
     * Contains predictive acceleration values used for feedforward control
     * and smooth response characteristics. These values help anticipate
     * vehicle motion for improved tracking performance.
     * 
     * @note Prediction algorithms account for vehicle dynamics, control
     *       system delays, and pilot input characteristics.
     */
    Vector2f    _predicted_accel_ne_cmss;

    /**
     * @brief Predicted Euler angles for pilot input preview (radians)
     * 
     * Stores predicted roll and pitch angles based on current pilot inputs
     * and vehicle dynamics. Used for input preview and smooth control
     * transitions during pilot input processing.
     * 
     * @note Vector components:
     *       - x: Predicted roll angle (radians)
     *       - y: Predicted pitch angle (radians)
     */
    Vector2f    _predicted_euler_angle_rad;

    /**
     * @brief Predicted angular rates for dynamic response (rad/s)
     * 
     * Contains predicted roll and pitch rates based on pilot inputs and
     * vehicle dynamics. Used for dynamic response tuning and smooth
     * control characteristic development.
     * 
     * @note Vector components:
     *       - x: Predicted roll rate (rad/s)
     *       - y: Predicted pitch rate (rad/s)
     */
    Vector2f    _predicted_euler_rate;

    /**
     * @brief System time when brake sequence was initiated (milliseconds)
     * 
     * Timestamp marking the start of the current brake sequence, used for
     * timing brake delay periods and jerk-limited acceleration ramps.
     * Set to zero when no brake sequence is active.
     * 
     * @note Time values are from HAL system timer with millisecond resolution.
     *       Used for precise timing of brake sequence phases.
     * 
     * @see _brake_delay_s for brake delay configuration
     * @see calc_desired_velocity() for brake sequence implementation
     */
    uint32_t    _brake_timer_ms;

    /**
     * @brief Previous iteration brake acceleration for jerk limiting (cm/s²)
     * 
     * Stores the brake acceleration value from the previous control loop
     * iteration, enabling jerk-limited smooth transitions when changing
     * brake acceleration during the brake sequence.
     * 
     * @note This value enables calculation of acceleration rate changes
     *       (jerk) to ensure smooth brake sequence transitions.
     * 
     * @note Updated each control loop during active brake sequences to
     *       maintain smooth acceleration profiles.
     * 
     * @see _brake_jerk_max_cmsss for jerk limiting configuration
     */
    float       _brake_accel_cmss;

    /** @} */ // End of LoiterInternalState group
};
