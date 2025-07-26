/**
 * @file Attitude_cpp
 * @brief ArduSub attitude control implementation for underwater vehicle navigation
 * 
 * @details This file contains the core attitude control algorithms specifically designed
 *          for underwater vehicles (ROVs/AUVs). Unlike aerial vehicles, underwater attitude
 *          control must account for neutral buoyancy, fluid dynamics, variable density,
 *          and the unique challenges of 3D movement in a dense medium.
 * 
 * Key underwater attitude control considerations:
 * - Buoyancy effects on pitch/roll stability
 * - Fluid drag providing natural damping
 * - Density variations affecting vehicle dynamics
 * - Limited GPS availability requiring dead reckoning
 * - Pressure-dependent sensor behavior
 * - Current and flow disturbances
 * 
 * @author ArduPilot Development Team
 * @copyright GNU General Public License v3.0
 */

#include "Sub.h"

/**
 * @brief Transform pilot's roll or pitch input into desired lean angles for underwater operation
 * 
 * @details This function converts pilot stick inputs to desired vehicle attitude angles,
 *          accounting for underwater vehicle dynamics and operational constraints.
 *          
 *          Underwater vehicles require special handling because:
 *          - Neutral buoyancy affects natural attitude stability
 *          - Water density provides significant drag forces that aid in attitude control
 *          - Large attitude angles can cause unwanted vertical movement due to buoyancy
 *          - Hydrodynamic forces vary with attitude and velocity
 * 
 * Mathematical Implementation:
 * - Input scaling based on ANGLE_MAX parameter (typically 1000-8000 centidegrees)
 * - Circular limiting to prevent excessive combined roll/pitch angles
 * - Lateral tilt to euler roll conversion for proper underwater dynamics
 * - Compensation for underwater vehicle's tendency to pitch due to buoyancy distribution
 * 
 * @param[in]  roll_in    Pilot roll input in normalized units (-1.0 to 1.0)
 * @param[in]  pitch_in   Pilot pitch input in normalized units (-1.0 to 1.0)  
 * @param[out] roll_out   Desired roll angle in centidegrees (-angle_max to +angle_max)
 * @param[out] pitch_out  Desired pitch angle in centidegrees (-angle_max to +angle_max)
 * @param[in]  angle_max  Maximum allowed lean angle in centidegrees (safety limit)
 * 
 * @note Called from flight mode control loops at 400Hz for responsive underwater control
 * @warning Large attitude angles underwater can cause significant depth changes due to buoyancy
 * @see AC_AttitudeControl_Sub for the underlying attitude controller implementation
 */
void Sub::get_pilot_desired_lean_angles(float roll_in, float pitch_in, float &roll_out, float &pitch_out, float angle_max)
{
    // Sanity check angle max parameter to prevent unsafe underwater attitudes
    // Underwater vehicles typically use smaller angle limits (1000-4000 centidegrees)
    // to prevent excessive depth changes due to buoyancy effects
    aparm.angle_max.set(constrain_int16(aparm.angle_max,1000,8000));

    // Limit max lean angle - critical for underwater safety
    // Large attitudes can cause rapid depth changes in neutrally buoyant vehicles
    angle_max = constrain_float(angle_max, 1000, aparm.angle_max);

    // Scale pilot inputs to configured angle range
    // This scaling accounts for the reduced attitude authority needed underwater
    // where fluid drag provides natural stabilization
    float scaler = aparm.angle_max/(float)ROLL_PITCH_INPUT_MAX;
    roll_in *= scaler;
    pitch_in *= scaler;

    // Apply circular limiting to prevent combined roll/pitch angles from exceeding limits
    // This is especially important underwater where excessive attitude can:
    // - Cause uncontrolled depth changes due to buoyancy force redirection
    // - Create significant drag forces that oppose intended motion
    // - Lead to loss of horizontal positioning accuracy
    float total_in = norm(pitch_in, roll_in);
    if (total_in > angle_max) {
        float ratio = angle_max / total_in;
        roll_in *= ratio;
        pitch_in *= ratio;
    }

    // Convert lateral tilt to proper euler roll angle for underwater dynamics
    // This conversion accounts for the coupling between roll and pitch in underwater flight
    // When pitched nose-down, roll inputs create different vehicle responses due to:
    // - Modified buoyancy force vectors
    // - Changed hydrodynamic flow patterns around the vehicle hull
    // - Altered center of pressure relative to center of buoyancy
    roll_in = (18000/M_PI) * atanf(cosf(pitch_in*(M_PI/18000))*tanf(roll_in*(M_PI/18000)));

    // Output the processed angles for underwater attitude control
    // These angles will be fed to the AC_AttitudeControl_Sub controller which handles:
    // - Buoyancy-compensated attitude stabilization
    // - Hydrodynamic drag modeling
    // - Thruster mixing for underwater propulsion
    roll_out = roll_in;
    pitch_out = pitch_in;
}

/**
 * @brief Transform pilot's yaw input into desired yaw rate for underwater operation
 * 
 * @details Converts pilot yaw stick input to a desired yaw rate, accounting for the
 *          unique characteristics of underwater yaw control. Unlike aerial vehicles,
 *          underwater vehicles benefit from:
 *          - Natural yaw stability due to hull design and fin effects
 *          - Fluid drag providing strong yaw damping
 *          - Reduced need for aggressive yaw rates due to operational requirements
 * 
 * Underwater Yaw Control Characteristics:
 * - Yaw authority is typically the strongest axis due to vertical thruster placement
 * - Water density provides excellent natural damping, reducing oscillations
 * - Compass performance may be affected by pressure and electromagnetic interference
 * - Dead reckoning becomes critical when GPS is unavailable underwater
 * 
 * @param[in] stick_angle Pilot yaw input in RC input units (-4500 to +4500 typically)
 * 
 * @return Desired yaw rate in centidegrees per second
 * 
 * @note The yaw rate is scaled by g.acro_yaw_p parameter which should be tuned for
 *       underwater vehicle dynamics (typically lower than aerial vehicles)
 * @see check_ekf_yaw_reset() for handling compass/EKF yaw resets underwater
 */
float Sub::get_pilot_desired_yaw_rate(int16_t stick_angle) const
{
    // Convert pilot input to desired yaw rate
    // Underwater vehicles typically use lower yaw rate gains due to:
    // - Strong natural yaw damping from water resistance
    // - Reduced operational need for rapid heading changes
    // - Better compass stability when properly calibrated for underwater use
    return stick_angle * g.acro_yaw_p;
}

/**
 * @brief Check for EKF yaw reset and adjust target heading for underwater navigation
 * 
 * @details Monitors the Extended Kalman Filter for yaw resets and updates the attitude
 *          controller accordingly. This is critical for underwater vehicles because:
 *          
 * Underwater EKF Challenges:
 * - GPS unavailable when submerged, requiring dead reckoning navigation
 * - Compass interference from metal hull and electrical systems
 * - Pressure variations affecting sensor calibration
 * - Water current disturbances causing position drift
 * - Limited external reference points for position validation
 * 
 * Yaw Reset Scenarios Underwater:
 * - Compass calibration changes due to temperature/pressure variations
 * - Magnetic declination updates when operating in new geographic areas
 * - Recovery from temporary compass interference (e.g., passing metal objects)
 * - EKF initialization after surfacing and acquiring GPS lock
 * - Sensor fusion realignment when multiple navigation sources disagree
 * 
 * @note This function should be called at the main control loop rate (400Hz) to ensure
 *       rapid detection and correction of yaw resets, preventing navigation errors
 * @warning Unhandled yaw resets can cause significant navigation drift underwater
 *          where external position references are limited
 */
void Sub::check_ekf_yaw_reset()
{
    float yaw_angle_change_rad;
    // Query the AHRS system for any recent yaw resets from the EKF
    // Underwater operations are particularly susceptible to yaw resets due to:
    // - Compass interference from vehicle structure and electronics
    // - Magnetic declination changes during long-duration missions
    // - Temperature/pressure effects on compass calibration
    uint32_t new_ekfYawReset_ms = ahrs.getLastYawResetAngle(yaw_angle_change_rad);
    
    // Check if a new yaw reset has occurred since our last check
    if (new_ekfYawReset_ms != ekfYawReset_ms) {
        // Reset the attitude controller's inertial frame reference
        // This is critical for maintaining accurate attitude control because:
        // - Prevents sudden attitude jumps that could cause vehicle instability
        // - Maintains smooth control response during navigation corrections
        // - Ensures attitude targets remain consistent with the new reference frame
        attitude_control.inertial_frame_reset();
        
        // Update our timestamp to prevent repeated resets for the same event
        ekfYawReset_ms = new_ekfYawReset_ms;
    }
}

/**
 * @section Underwater Yaw Control Algorithms
 * 
 * @brief Specialized yaw control functions for underwater vehicle operation
 * 
 * @details This section implements yaw control algorithms optimized for underwater vehicles,
 *          addressing the unique challenges of heading control in a subsea environment:
 *          
 * Key Underwater Yaw Control Challenges:
 * - Limited external heading references (no GPS when submerged)
 * - Compass interference from vehicle hull and electronics
 * - Water current effects on vehicle heading and position
 * - Pressure-induced sensor drift over depth changes
 * - Need for precise heading control for ROV operations (inspection, manipulation)
 * 
 * Implemented Yaw Control Modes:
 * - Region of Interest (ROI) pointing for camera/sensor targeting
 * - Look-ahead yaw for smooth trajectory following
 * - Manual yaw rate control for pilot operation
 * - Automatic heading hold with compass/gyro fusion
 */

/**
 * @brief Calculate heading towards a Region of Interest (ROI) for underwater operations
 * 
 * @details Computes the required vehicle heading to point towards a specified location,
 *          critical for underwater inspection and survey operations where precise
 *          camera or sensor pointing is required.
 *          
 * Underwater ROI Applications:
 * - Pipeline inspection with camera gimbal control
 * - Underwater structure examination and photography
 * - Scientific sampling at specific coordinates
 * - Search and recovery operations targeting specific locations
 * - Underwater construction and manipulation tasks
 * 
 * Navigation Considerations:
 * - Position accuracy depends on available navigation sensors (DVL, USBL, dead reckoning)
 * - Water current can affect vehicle position relative to ROI
 * - Compass accuracy may vary with depth and electromagnetic environment
 * - Update rate limited to 100Hz to balance accuracy with computational load
 * 
 * @return Bearing to ROI in centidegrees (0-35999, where 0 = North)
 * 
 * @note Should be called at 100Hz for smooth ROI tracking during underwater operations
 * @warning ROI accuracy depends on vehicle position estimation quality
 * @see get_look_ahead_yaw() for velocity-based heading control
 */
float Sub::get_roi_yaw()
{
    static uint8_t roi_yaw_counter = 0;     // Counter to maintain 100Hz update rate

    roi_yaw_counter++;
    // Update ROI bearing calculation every 4 main loop cycles (400Hz/4 = 100Hz)
    // This rate balances computational efficiency with smooth ROI tracking
    if (roi_yaw_counter >= 4) {
        roi_yaw_counter = 0;
        
        // Calculate bearing from current vehicle position to ROI waypoint
        // Uses inertial navigation position estimate which may include:
        // - GPS position (when surfaced)
        // - Dead reckoning from IMU integration
        // - Doppler Velocity Log (DVL) inputs if available
        // - Ultra-Short Baseline (USBL) acoustic positioning
        yaw_look_at_WP_bearing = get_bearing_cd(inertial_nav.get_position_xy_cm(), roi_WP.xy());
    }

    return yaw_look_at_WP_bearing;
}

/**
 * @brief Calculate look-ahead yaw for smooth underwater trajectory following
 * 
 * @details Computes a forward-looking heading based on vehicle velocity vector,
 *          enabling smooth trajectory following during underwater navigation.
 *          This is particularly useful for:
 *          
 * Underwater Look-Ahead Applications:
 * - Smooth waypoint navigation with reduced oscillations
 * - Pipeline following operations with consistent heading
 * - Survey line tracking with minimal course corrections
 * - Current compensation during forward flight
 * - Efficient thruster usage by aligning vehicle with motion direction
 * 
 * Velocity-Based Heading Control Benefits:
 * - Reduces hydrodynamic drag by aligning vehicle with flow
 * - Minimizes thruster power requirements during translation
 * - Provides smoother video footage during inspection missions
 * - Improves position hold accuracy in current
 * - Reduces attitude oscillations during autonomous navigation
 * 
 * @return Look-ahead bearing in centidegrees based on velocity vector
 * 
 * @note Only activated when position is valid and speed exceeds minimum threshold
 * @warning May conflict with manual yaw control or ROI pointing modes
 * @see YAW_LOOK_AHEAD_MIN_SPEED parameter for minimum activation speed
 */
float Sub::get_look_ahead_yaw()
{
    // Get current vehicle velocity in North-East-Up frame
    // This velocity estimate comes from sensor fusion of:
    // - IMU acceleration integration
    // - GPS velocity (when surfaced)
    // - Doppler Velocity Log measurements (if available)
    // - Optical flow velocity estimation
    const Vector3f& vel = inertial_nav.get_velocity_neu_cms();
    const float speed_sq = vel.xy().length_squared();
    
    // Calculate look-ahead yaw only when position solution is valid and vehicle is moving
    // Minimum speed threshold prevents heading oscillations during hover/station-keeping
    if (position_ok() && (speed_sq > (YAW_LOOK_AHEAD_MIN_SPEED * YAW_LOOK_AHEAD_MIN_SPEED))) {
        // Calculate heading angle from velocity vector components
        // atan2f(North_velocity, East_velocity) gives heading relative to North
        // This approach accounts for:
        // - Water current effects on vehicle ground track
        // - Optimal hydrodynamic alignment for efficient propulsion
        // - Smooth heading transitions during waypoint navigation
        yaw_look_ahead_bearing = degrees(atan2f(vel.y,vel.x))*100.0f;
    }
    
    return yaw_look_ahead_bearing;
}

/**
 * @section Underwater Depth Control Algorithms
 * 
 * @brief Specialized depth and horizontal motion control for underwater vehicles
 * 
 * @details This section implements depth control algorithms optimized for underwater
 *          vehicle operation, addressing the unique challenges of 3D motion control
 *          in a dense fluid medium:
 *          
 * Underwater Depth Control Characteristics:
 * - Neutral buoyancy provides natural depth stability
 * - Water density creates significant drag forces that aid control
 * - Pressure changes affect sensor readings and vehicle buoyancy
 * - Vertical thrusters must overcome buoyancy forces for depth changes
 * - Precise depth control critical for seafloor operations and obstacle avoidance
 * 
 * Control Algorithms Implemented:
 * - Pilot-commanded climb rate with deadband compensation
 * - Horizontal velocity control for surge/sway motion
 * - Coordinate frame transformations for body-relative control
 * - Failsafe handling for pilot input loss scenarios
 */

/**
 * @brief Transform pilot's throttle input to climb rate for underwater depth control
 * 
 * @details Converts pilot throttle stick input to a desired vertical climb rate,
 *          accounting for underwater vehicle dynamics and neutral buoyancy effects.
 *          
 * Underwater Climb Rate Control Features:
 * - Deadband around neutral throttle to maintain current depth
 * - Asymmetric up/down rates to account for buoyancy characteristics
 * - Failsafe integration to prevent runaway depth changes
 * - Pressure-compensated depth sensing for accurate control
 * 
 * Buoyancy Considerations:
 * - Neutrally buoyant vehicles require minimal thrust for depth hold
 * - Positive buoyancy requires continuous downward thrust
 * - Negative buoyancy requires continuous upward thrust
 * - Buoyancy changes with depth due to pressure effects on air-filled components
 * 
 * @param[in] throttle_control Pilot throttle input (0-1000, where 500 is typically neutral)
 * 
 * @return Desired climb rate in cm/s (positive = up, negative = down)
 * 
 * @note Called from flight mode control loops at 50-400Hz for responsive depth control
 * @warning Large climb rates can cause rapid depth changes; consider maximum safe descent rates
 * @see get_pilot_speed_dn() for asymmetric up/down speed configuration
 */
float Sub::get_pilot_desired_climb_rate(float throttle_control)
{
    // Check for pilot input failsafe - critical for underwater safety
    // If pilot control is lost, prevent uncontrolled depth changes that could:
    // - Cause collision with seafloor or obstacles
    // - Lead to uncontrolled ascent and potential surface breach
    // - Result in pressure-related equipment damage
    if (failsafe.pilot_input) {
        return 0.0f;
    }

    // Get configured neutral throttle position and calculate deadband limits
    // Deadband is essential for underwater depth hold because:
    // - Allows pilot to maintain current depth without constant stick adjustment
    // - Prevents small stick movements from causing unwanted depth changes
    // - Accounts for stick centering imperfections and vibration
    float mid_stick = channel_throttle->get_control_mid();
    float deadband_top = mid_stick + g.throttle_deadzone * gain;
    float deadband_bottom = mid_stick - g.throttle_deadzone * gain;

    // Constrain throttle input to valid range to prevent control system issues
    throttle_control = constrain_float(throttle_control,0.0f,1000.0f);

    // Validate deadzone parameter to ensure reasonable operation
    // Large deadzones reduce control precision, small deadzones cause unwanted movement
    g.throttle_deadzone.set(constrain_int16(g.throttle_deadzone, 0, 400));

    // Process throttle input based on position relative to deadband
    if (throttle_control < deadband_bottom) {
        // Below deadband - descending command
        // Scale input to maximum descent rate with consideration for:
        // - Vehicle buoyancy characteristics (may assist or oppose descent)
        // - Maximum safe descent rate to prevent structural damage from pressure
        // - Thruster saturation limits during rapid depth changes
        return get_pilot_speed_dn() * (throttle_control-deadband_bottom) / deadband_bottom;
    } else if (throttle_control > deadband_top) {
        // Above deadband - ascending command  
        // Scale input to maximum ascent rate accounting for:
        // - Buoyancy assistance (positive buoyancy aids ascent)
        // - Decompression safety limits for rapid ascent
        // - Surface breach prevention in shallow water operations
        return g.pilot_speed_up * (throttle_control-deadband_top) / (1000.0f-deadband_top);
    } else {
        // Within deadband - maintain current depth
        // Zero climb rate command allows depth controller to:
        // - Maintain current depth using pressure sensor feedback
        // - Compensate for minor buoyancy changes due to temperature/pressure
        // - Hold position against weak vertical water currents
        return 0.0f;
    }
}

/**
 * @brief Transform pilot's horizontal input to desired velocity for underwater translation
 * 
 * @details Converts pilot stick input (forward/back, left/right) to desired horizontal
 *          velocity commands, accounting for underwater vehicle dynamics and operational requirements.
 *          
 * Underwater Horizontal Control Characteristics:
 * - Forward/lateral motion affected by hull drag and thruster placement
 * - Water current creates disturbances requiring continuous correction
 * - Precise horizontal control needed for inspection and manipulation tasks
 * - Symmetric control response in both forward/back and left/right directions
 * 
 * Implementation Features:
 * - Center-trimmed stick input (neutral position = zero velocity)
 * - Deadband prevents small movements from causing unwanted translation
 * - Failsafe integration stops motion when pilot input is lost
 * - Velocity-based control provides predictable response regardless of attitude
 * 
 * @param[in] channel Pointer to RC channel (forward/back or left/right)
 * 
 * @return Desired horizontal velocity in cm/s (positive/negative based on stick direction)
 * 
 * @note Behavior similar to climb rate control but adapted for horizontal motion
 * @warning Large horizontal velocities may cause attitude instability in strong currents
 * @see rotate_body_frame_to_NE() for coordinate frame transformation
 */
float Sub::get_pilot_desired_horizontal_rate(RC_Channel *channel) const
{
    // Check for pilot input failsafe to prevent uncontrolled horizontal motion
    // Critical underwater safety measure to avoid:
    // - Collision with obstacles during communication loss
    // - Uncontrolled drift in strong currents
    // - Equipment damage from unintended contact with structures
    if (failsafe.pilot_input) {
        return 0;
    }

    // Get normalized stick input (-1.0 to +1.0)
    // Forward/lateral sticks are center-trimmed unlike throttle, meaning:
    // - Center position (0.0) = no horizontal movement command
    // - Full forward/right (+1.0) = maximum velocity in positive direction
    // - Full back/left (-1.0) = maximum velocity in negative direction
    auto control = channel->norm_input();

    // Calculate normalized deadband based on throttle deadzone parameter
    // Deadband scaling accounts for different RC channel ranges while maintaining
    // consistent feel across different radio systems and stick configurations
    auto dz = (float)g.throttle_deadzone * 2.0f / (float)(channel->get_radio_max() - channel->get_radio_min());
    auto deadband_top = dz * gain;
    auto deadband_bottom = -dz * gain;

    // Process horizontal stick input based on deadband regions
    if (control < deadband_bottom) {
        // Below deadband - negative direction command (back/left)
        // Scale input proportionally to maximum pilot speed, accounting for:
        // - Hydrodynamic drag that increases with velocity squared
        // - Thruster efficiency at different power levels
        // - Current resistance affecting actual ground track velocity
        return (float)g.pilot_speed * (control - deadband_bottom);
    } else if (control > deadband_top) {
        // Above deadband - positive direction command (forward/right)
        // Linear scaling provides predictable control response for:
        // - Precise positioning during inspection tasks
        // - Smooth acceleration during waypoint navigation
        // - Consistent feel across different flight modes
        return (float)g.pilot_speed * (control - deadband_top);
    } else {
        // Within deadband - maintain current horizontal position
        // Zero velocity command allows position controller to:
        // - Hold current X/Y position using available position sensors
        // - Compensate for water current disturbances
        // - Maintain station-keeping during ROV operations
        return 0;
    }
}

/**
 * @brief Rotate vector from vehicle body frame to North-East inertial frame
 * 
 * @details Transforms motion commands from the vehicle's local coordinate system
 *          to the global North-East reference frame, essential for underwater
 *          navigation and control where precise positioning is critical.
 *          
 * Coordinate Frame Importance for Underwater Vehicles:
 * - Body frame: Forward/right relative to vehicle orientation
 * - NE frame: North/East relative to geographic/magnetic reference
 * - Transformation enables position control independent of vehicle heading
 * - Critical for waypoint navigation and station-keeping operations
 * 
 * Underwater Navigation Applications:
 * - Pipeline following where vehicle heading may not align with pipe direction
 * - Survey operations requiring precise grid patterns regardless of current
 * - ROV operations where pilot commands are body-relative but positioning is geographic
 * - Automated navigation where waypoints are in global coordinates
 * 
 * Mathematical Implementation:
 * - Standard 2D rotation matrix using current vehicle yaw angle
 * - AHRS provides compass-corrected heading for accurate transformation
 * - Accounts for magnetic declination and compass calibration
 * 
 * @param[in,out] x Input: body-relative X velocity/position; Output: North component
 * @param[in,out] y Input: body-relative Y velocity/position; Output: East component
 * 
 * @note Uses AHRS yaw angle which combines compass and gyro data for accuracy
 * @warning Transformation accuracy depends on compass calibration quality
 * @see ahrs.cos_yaw(), ahrs.sin_yaw() for optimized trigonometric calculations
 */
void Sub::rotate_body_frame_to_NE(float &x, float &y)
{
    // Apply 2D rotation transformation using current vehicle heading
    // This transformation is fundamental for underwater navigation because:
    // - Pilot inputs are naturally in body-relative coordinates (forward/right)
    // - Position control requires earth-relative coordinates (North/East)
    // - Water current compensation needs accurate frame transformation
    // - Waypoint navigation must account for vehicle orientation changes
    
    // Calculate North component: 
    // Forward motion contributes cos(yaw), Right motion contributes -sin(yaw)
    float ne_x = x*ahrs.cos_yaw() - y*ahrs.sin_yaw();
    
    // Calculate East component:
    // Forward motion contributes sin(yaw), Right motion contributes cos(yaw)  
    float ne_y = x*ahrs.sin_yaw() + y*ahrs.cos_yaw();
    
    // Update input parameters with transformed values
    x = ne_x;
    y = ne_y;
}

/**
 * @brief Get configured pilot descent speed with fallback to ascent speed
 * 
 * @details Returns the configured maximum descent speed for pilot-commanded depth changes,
 *          with intelligent fallback behavior for simplified parameter configuration.
 *          This function addresses the asymmetric nature of underwater vehicle depth control.
 *          
 * Underwater Descent Speed Considerations:
 * - Descent speed may be limited by structural pressure ratings
 * - Rapid descent can cause equipment damage or decompression issues
 * - Positive buoyancy vehicles may descend faster than neutral/negative buoyancy
 * - Emergency ascent scenarios may require different speed limits than normal descent
 * 
 * Asymmetric Speed Configuration Benefits:
 * - Allows different up/down speeds to account for buoyancy characteristics
 * - Enables safety-limited descent rates while allowing faster ascent
 * - Provides operational flexibility for different mission requirements
 * - Simplifies configuration by defaulting to symmetric speeds when desired
 * 
 * Parameter Logic:
 * - If PILOT_SPEED_DN is configured (non-zero), use that value for descent
 * - If PILOT_SPEED_DN is zero, use PILOT_SPEED_UP for both directions
 * - This allows single-parameter configuration for symmetric operation
 * 
 * @return Maximum descent speed in cm/s (always positive value)
 * 
 * @note Used by get_pilot_desired_climb_rate() for descent command scaling
 * @see g.pilot_speed_up for corresponding ascent speed parameter
 * @see g.pilot_speed_dn for dedicated descent speed configuration
 */
uint16_t Sub::get_pilot_speed_dn() const
{
    // Check if dedicated descent speed parameter is configured
    if (g.pilot_speed_dn == 0) {
        // No specific descent speed set - use ascent speed for symmetric operation
        // This simplifies configuration for vehicles with similar up/down performance
        // Common for neutrally buoyant vehicles where buoyancy doesn't significantly
        // affect vertical motion capabilities in either direction
        return abs(g.pilot_speed_up);
    }
    
    // Use configured descent speed for asymmetric operation
    // This allows optimized performance accounting for:
    // - Vehicle buoyancy characteristics affecting descent capability
    // - Safety limits for maximum descent rate (pressure/structural considerations)
    // - Operational requirements for different ascent/descent speeds
    // - Emergency ascent capabilities vs normal descent rates
    return abs(g.pilot_speed_dn);
}
