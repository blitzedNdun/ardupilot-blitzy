/**
 * @file AC_AttitudeControl_Multi_6DoF.cpp
 * @brief 6 Degrees of Freedom (6DoF) attitude control implementation for multicopter platforms
 * 
 * @details This module implements advanced 6DoF attitude control for multicopter vehicles,
 *          enabling independent control of thrust vectoring and vehicle attitude. The system
 *          separates desired angles (used for thrust direction) from vehicle attitude,
 *          allowing the vehicle to maintain level flight while directing thrust in any direction.
 *          
 *          The 6DoF control system provides several key capabilities:
 *          - Independent forward/lateral thrust vectoring control
 *          - Separation of thrust direction from vehicle attitude
 *          - Integration with standard multicopter rate controllers
 *          - Scripting engine integration for runtime configuration
 *          - Safety mechanisms for 6DoF parameter validation
 * 
 * @note This implementation is only available when AP_SCRIPTING_ENABLED is true,
 *       as it's primarily intended for advanced scripted flight behaviors.
 * 
 * @warning 6DoF control requires careful parameter tuning and should only be used
 *          with vehicles specifically designed for vectored thrust operation.
 *          Improper configuration can result in unstable flight behavior.
 * 
 * Source: /libraries/AC_AttitudeControl/AC_AttitudeControl_Multi_6DoF.cpp
 */

#include <AP_Scripting/AP_Scripting_config.h>

#if AP_SCRIPTING_ENABLED

#include "AC_AttitudeControl_Multi_6DoF.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>

/**
 * @brief 6DoF Control Architecture Overview
 * 
 * @details The 6DoF control system fundamentally changes how attitude commands are interpreted:
 *          
 *          Traditional Multicopter Control:
 *          - Desired angles directly control vehicle attitude
 *          - Vehicle tilts to create horizontal thrust components
 *          - Roll/pitch angles determine movement direction
 *          
 *          6DoF Control Architecture:
 *          - Desired angles control thrust vector direction instead of vehicle attitude
 *          - Vehicle attitude is controlled independently (typically maintained level)
 *          - Thrust vectoring motors provide horizontal force without vehicle tilt
 *          - Rate commands still operate as traditional copter for compatibility
 * 
 * @note This approach enables advanced flight behaviors such as:
 *       - Maintaining level flight while moving horizontally
 *       - Independent camera/payload stabilization
 *       - Precise positioning without attitude coupling
 *       - Advanced autonomous maneuvers with decoupled control axes
 */

/**
 * @brief Execute the lowest level body-frame rate controller and send outputs to motors
 * 
 * @details This function coordinates the motor mixing integration for independent thrust 
 *          vector control in 6DoF mode. It manages the critical relationship between 
 *          vehicle attitude and motor output by applying roll/pitch offsets appropriately.
 *          
 *          The motor mixing process:
 *          1. Determines appropriate roll/pitch reference for motor mixing
 *          2. Applies runtime offset adjustments based on 6DoF enable flags
 *          3. Updates motor system with current attitude reference
 *          4. Executes base multicopter rate controller
 * 
 * @note This function is called at the main control loop rate (typically 400-8000Hz)
 *       and must maintain real-time performance for stable flight control.
 * 
 * @warning Incorrect roll/pitch offset application can cause horizontal drift
 *          or unstable flight behavior in 6DoF mode.
 */
void AC_AttitudeControl_Multi_6DoF::rate_controller_run() {

    /**
     * @brief Motor Mixing Integration and Roll/Pitch Offset Application
     * 
     * @details The motor system requires knowledge of the vehicle's "up" direction
     *          to properly mix thrust commands. In 6DoF mode, this reference can be:
     *          - Static offset values (traditional behavior)
     *          - Current vehicle attitude (6DoF behavior)
     *          
     *          The choice depends on which axes have 6DoF control enabled.
     */
    
    // Initialize with configured static offsets for motor mixing reference
    float roll_deg = roll_offset_deg;
    float pitch_deg = pitch_offset_deg;
    
    /**
     * @brief Dynamic Attitude Reference for 6DoF Control
     * 
     * @details When 6DoF control is enabled on an axis, use the current vehicle
     *          attitude as the motor mixing reference instead of static offsets.
     *          This prevents horizontal drift caused by errors between target
     *          and actual vehicle attitude.
     *          
     *          Mathematical basis:
     *          - Traditional: motor_mix_ref = static_offset
     *          - 6DoF: motor_mix_ref = current_attitude
     *          
     *          This ensures thrust vectoring operates relative to the actual
     *          vehicle orientation rather than an assumed orientation.
     */
    if (lateral_enable) {
        // Use current vehicle roll for motor mixing when lateral 6DoF is active
        roll_deg = degrees(AP::ahrs().get_roll_rad());
    }
    if (forward_enable) {
        // Use current vehicle pitch for motor mixing when forward 6DoF is active  
        pitch_deg = degrees(AP::ahrs().get_pitch_rad());
    }
    
    // Update motor system with the determined roll/pitch reference for mixing
    _motors.set_roll_pitch(roll_deg, pitch_deg);

    // Execute the base multicopter rate controller with updated motor references
    AC_AttitudeControl_Multi::rate_controller_run();
}

/**
 * @brief 6DoF Attitude Input Processing Overview
 * 
 * @details All attitude input functions are overridden to intercept desired angles
 *          and convert them into thrust vector commands instead of vehicle attitude
 *          commands. This fundamental transformation enables 6DoF control behavior.
 *          
 *          The conversion process:
 *          1. Extract thrust vector components from desired angles
 *          2. Apply thrust vector to motor mixing system
 *          3. Substitute offset angles for vehicle attitude control
 *          4. Pass modified commands to base controller
 * 
 * @note This approach maintains API compatibility while completely changing
 *       the control behavior underneath.
 */

/**
 * @brief Set desired roll/pitch angles with yaw rate control for 6DoF operation
 * 
 * @details This function implements the core 6DoF attitude control transformation,
 *          converting desired Euler angles into independent thrust vectoring commands
 *          while maintaining vehicle attitude control through offset angles.
 *          
 *          6DoF Transformation Process:
 *          1. Process input roll/pitch as thrust vector directions
 *          2. Extract forward/lateral thrust components using trigonometric conversion
 *          3. Apply acceleration and slew limiting through base controller integration
 *          4. Substitute offset angles to maintain vehicle attitude stability
 *          5. Pass modified commands to base multicopter controller
 * 
 * @param[in] euler_roll_angle_rad  Desired roll angle in radians (converted to lateral thrust)
 * @param[in] euler_pitch_angle_rad Desired pitch angle in radians (converted to forward thrust) 
 * @param[in] euler_yaw_rate_rads   Desired yaw rate in radians/s (passed through unchanged)
 * 
 * @note This function is called at control loop rates up to 400Hz and must maintain
 *       real-time performance for responsive flight control.
 * 
 * @warning Excessive input angles (>45°) may saturate thrust vectoring capability
 *          and cause degraded control performance or instability.
 */
void AC_AttitudeControl_Multi_6DoF::input_euler_angle_roll_pitch_euler_rate_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_rate_rads) {

    /**
     * @brief Convert Euler angles to thrust vector commands
     * 
     * @details This call performs the critical 6DoF transformation:
     *          - Processes pitch angle → forward thrust component
     *          - Processes roll angle → lateral thrust component  
     *          - Modifies input angles to offset values for vehicle attitude control
     *          
     *          Mathematical transformation:
     *          forward_thrust = -sin(pitch_angle)  [negative for forward convention]
     *          lateral_thrust = sin(roll_angle)    [positive for right convention]
     */
    set_forward_lateral_rad(euler_pitch_angle_rad, euler_roll_angle_rad);

    /**
     * @brief Execute base controller with modified angle commands
     * 
     * @details The base multicopter controller receives offset angles instead of
     *          the original desired angles, enabling independent vehicle attitude
     *          control while thrust vectoring provides the desired motion.
     *          
     *          Acceleration and slew limiting are applied by the base controller:
     *          - Input shaping for smooth transitions
     *          - Acceleration limits prevent aggressive maneuvers
     *          - Angular velocity target computation
     *          - Integration with rate controller
     */
    AC_AttitudeControl_Multi::input_euler_angle_roll_pitch_euler_rate_yaw_rad(euler_roll_angle_rad, euler_pitch_angle_rad, euler_yaw_rate_rads);
}


/**
 * @brief Set desired roll/pitch/yaw angles for absolute attitude control in 6DoF mode
 * 
 * @details This function handles absolute attitude setpoint commands, converting them
 *          into 6DoF thrust vectoring while maintaining independent yaw control.
 *          Compared to rate-based yaw control, this function manages yaw slew limiting
 *          for smooth heading transitions.
 *          
 *          Key differences from rate-based control:
 *          - Yaw angle instead of yaw rate input
 *          - Slew limiting applied to yaw transitions
 *          - Absolute setpoint tracking instead of rate following
 *          - Enhanced stability for waypoint navigation
 * 
 * @param[in] euler_roll_angle_rad  Desired roll angle in radians (converted to lateral thrust)
 * @param[in] euler_pitch_angle_rad Desired pitch angle in radians (converted to forward thrust)
 * @param[in] euler_yaw_angle_rad   Desired yaw angle in radians (absolute heading setpoint)
 * @param[in] slew_yaw             Enable yaw slew rate limiting for smooth transitions
 * 
 * @note Input shaping and yaw slew limits are applied by the base controller to
 *       ensure smooth attitude transitions and prevent aggressive maneuvers.
 * 
 * @warning Large angle steps without slew limiting can cause rapid yaw rotations
 *          that may destabilize the vehicle or exceed actuator capabilities.
 */
void AC_AttitudeControl_Multi_6DoF::input_euler_angle_roll_pitch_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_angle_rad, bool slew_yaw) {

    /**
     * @brief Apply 6DoF transformation to roll/pitch angles
     * 
     * @details Identical transformation as rate-based control, converting desired
     *          roll/pitch angles into thrust vector components while substituting
     *          offset angles for vehicle attitude control.
     */
    set_forward_lateral_rad(euler_pitch_angle_rad, euler_roll_angle_rad);

    /**
     * @brief Execute base controller with yaw slew limiting
     * 
     * @details The base controller applies additional processing for absolute angle control:
     *          - Yaw slew rate limiting when slew_yaw is enabled
     *          - Attitude tracking with setpoint management
     *          - Enhanced stability for autonomous navigation
     *          - Integration with mission planning systems
     */
    AC_AttitudeControl_Multi::input_euler_angle_roll_pitch_yaw_rad(euler_roll_angle_rad, euler_pitch_angle_rad, euler_yaw_angle_rad, slew_yaw);
}

/**
 * @brief Set desired thrust vector with heading rate control for 6DoF navigation
 * 
 * @details This function implements thrust vector to Euler angle conversion, enabling
 *          advanced navigation modes where thrust direction is specified as a 3D vector
 *          rather than traditional roll/pitch angles. This is particularly useful for
 *          precision positioning and advanced autonomous behaviors.
 *          
 *          Thrust Vector Control Advantages:
 *          - Direct specification of desired thrust direction
 *          - Simplified navigation mathematics for 3D positioning
 *          - Natural integration with computer vision and SLAM systems
 *          - Enhanced precision for autonomous operations
 *          
 *          Mathematical Process:
 *          1. Thrust vector defines desired force direction in 3D space
 *          2. Convert vector to equivalent roll/pitch angles using attitude_from_thrust_vector()
 *          3. Apply 6DoF transformation to generate motor commands
 *          4. Maintain independent yaw rate control
 * 
 * @param[in] thrust_vector      Desired thrust vector in body frame (normalized direction)
 * @param[in] heading_rate_rads  Desired yaw rate in radians/s for independent heading control
 * @param[in] slew_yaw          Enable yaw slew rate limiting (default: true)
 * 
 * @note The thrust vector should be normalized or the magnitude will affect the
 *       conversion accuracy. The conversion process maintains the relative thrust
 *       direction while enabling 6DoF control behavior.
 * 
 * @warning This conversion negates some advantages of direct thrust vector control
 *          by converting back to Euler angles, but maintains compatibility with
 *          the existing 6DoF control architecture.
 */
void AC_AttitudeControl_Multi_6DoF::input_thrust_vector_rate_heading_rads(const Vector3f& thrust_vector, float heading_rate_rads, bool slew_yaw)
{
    /**
     * @brief Thrust Vector to Euler Angle Conversion Process
     * 
     * @details This mathematical transformation converts a 3D thrust vector into
     *          equivalent roll and pitch angles that would produce the same thrust
     *          direction using traditional attitude control.
     *          
     *          Conversion Mathematics:
     *          1. attitude_from_thrust_vector() computes the quaternion representing
     *             the attitude needed to align the Z-axis with the thrust vector
     *          2. Current yaw angle is preserved to maintain heading reference
     *          3. Quaternion is converted to Euler angles (roll, pitch, yaw)
     *          4. to_vector312() extracts roll, pitch, yaw as Vector3f components
     *          
     *          Mathematical relationships:
     *          - roll_angle = atan2(thrust_y, thrust_z)
     *          - pitch_angle = atan2(-thrust_x, sqrt(thrust_y² + thrust_z²))
     *          - yaw_angle = preserved from current heading
     */
    
    // Convert 3D thrust vector to equivalent Euler angles
    // Note: This conversion reduces thrust vector control to angle-based control
    // but enables integration with the existing 6DoF control framework
    Vector3f angle_target = attitude_from_thrust_vector(thrust_vector, _ahrs.yaw).to_vector312();

    /**
     * @brief Apply converted angles to 6DoF control system
     * 
     * @details The converted roll/pitch angles are processed through the standard
     *          6DoF transformation pipeline, converting them into thrust vectoring
     *          commands while maintaining vehicle attitude control.
     *          
     *          Processing flow:
     *          thrust_vector → euler_angles → thrust_commands → motor_outputs
     */
    input_euler_angle_roll_pitch_euler_rate_yaw_rad(angle_target.x, angle_target.y, heading_rate_rads);
}

/**
 * @brief Set desired thrust vector with absolute heading control for advanced 6DoF operations
 * 
 * @details This function provides the most advanced form of 6DoF control by completely
 *          separating thrust direction from vehicle orientation. It enables precise
 *          positioning with independent heading control, ideal for advanced autonomous
 *          behaviors requiring decoupled motion control.
 *          
 *          Advanced Control Capabilities:
 *          - Independent thrust vector and heading control
 *          - Decoupled motion and orientation for precision operations
 *          - Enhanced autonomous behavior capabilities
 *          - Optimal for computer vision and sensor-based navigation
 *          
 *          Use Cases:
 *          - Precision landing with independent camera orientation
 *          - Sensor positioning without affecting motion direction
 *          - Advanced inspection maneuvers with optimal sensor angles
 *          - Coordinated multi-vehicle operations with formation control
 * 
 * @param[in] thrust_vector       Desired thrust vector in body frame (normalized direction)
 * @param[in] heading_angle_rad   Desired absolute heading angle in radians
 * @param[in] heading_rate_rads   Desired heading rate in radians/s (currently unused)
 * 
 * @note The heading rate parameter is currently discarded in favor of automatic
 *       slew rate limiting provided by the base controller. This may be enhanced
 *       in future implementations to provide more precise rate control.
 * 
 * @warning Rapid heading changes combined with thrust vector changes can create
 *          complex 3D motions that may challenge vehicle stability or actuator limits.
 */
void AC_AttitudeControl_Multi_6DoF::input_thrust_vector_heading_rad(const Vector3f& thrust_vector, float heading_angle_rad, float heading_rate_rads)
{
    /**
     * @brief Thrust Vector to Euler Conversion for Advanced Control
     * 
     * @details Identical mathematical conversion as the rate-based function,
     *          but optimized for absolute heading control scenarios where
     *          precise heading tracking is more important than rate control.
     */
    
    // Convert thrust vector to equivalent roll/pitch angles
    Vector3f angle_target = attitude_from_thrust_vector(thrust_vector, _ahrs.yaw).to_vector312();

    /**
     * @brief Apply absolute heading control with slew limiting
     * 
     * @details The heading rate parameter is intentionally discarded here to allow
     *          the base controller's slew limiting to manage heading transitions.
     *          This provides more stable behavior for absolute heading tracking.
     *          
     *          Implementation note: Future enhancements could utilize the heading
     *          rate parameter for feed-forward control or enhanced rate limiting.
     */
    
    // Process with absolute heading control (heading rate discarded for stability)
    input_euler_angle_roll_pitch_yaw_rad(angle_target.x, angle_target.y, heading_angle_rad, true);
}

/**
 * @brief Core 6DoF transformation: Convert Euler angles to thrust vectoring commands
 * 
 * @details This function implements the fundamental mathematical transformation that
 *          enables 6DoF control. It converts desired pitch/roll angles into forward/lateral
 *          thrust components while substituting offset angles for vehicle attitude control.
 *          
 *          Mathematical Transformation Equations:
 *          - Forward thrust = -sin(pitch_angle)  [negative for forward convention]
 *          - Lateral thrust = sin(roll_angle)    [positive for rightward convention]
 *          
 *          The trigonometric relationships derive from the small-angle approximation
 *          where thrust vectoring angles map directly to normalized thrust components:
 *          - sin(small_angle) ≈ thrust_component for angles < 30°
 *          - Larger angles provide full trigonometric accuracy
 *          
 *          6DoF Control State Machine:
 *          - If axis enabled: Extract thrust component, use offset for attitude
 *          - If axis disabled: Zero thrust component, add offset to attitude
 * 
 * @param[in,out] euler_pitch_angle_rad Pitch angle input, modified to offset for attitude control
 * @param[in,out] euler_roll_angle_rad  Roll angle input, modified to offset for attitude control
 * 
 * @note This function modifies the input angles in place, substituting offset values
 *       that will be used for vehicle attitude control by the base controller.
 * 
 * @warning Thrust vectoring is limited to ±1.0 range. Input angles > 90° will saturate
 *          thrust output and may cause unpredictable control behavior.
 */
void AC_AttitudeControl_Multi_6DoF::set_forward_lateral_rad(float &euler_pitch_angle_rad, float &euler_roll_angle_rad)
{
    /**
     * @brief Forward/Pitch Axis 6DoF Transformation
     * 
     * @details Processes pitch angle input based on forward control enable state:
     *          
     *          Forward Control Enabled (6DoF mode):
     *          1. Extract forward thrust component using trigonometric conversion
     *          2. Apply negative sign for forward thrust convention (positive = forward)
     *          3. Substitute pitch offset angle for vehicle attitude control
     *          4. Vehicle maintains configured pitch offset instead of tilting
     *          
     *          Forward Control Disabled (Traditional mode):
     *          1. Zero forward thrust vectoring
     *          2. Add pitch offset to desired angle for traditional tilt control
     *          3. Vehicle tilts normally to create forward thrust
     *          
     *          Mathematical basis:
     *          thrust_forward = -sin(pitch_desired)
     *          attitude_pitch = pitch_offset (when 6DoF enabled)
     */
    if (forward_enable) {
        /**
         * @brief 6DoF Forward Thrust Calculation Algorithm
         * 
         * @details Mathematical transformation from pitch angle to forward thrust:
         *          - Uses sine function for accurate thrust vector calculation
         *          - Negative sign converts pitch-up angle to forward thrust
         *          - Output range: [-1.0, +1.0] representing normalized thrust
         *          
         *          Physical interpretation:
         *          - Positive pitch angle (nose up) → Negative forward thrust (backward)
         *          - Negative pitch angle (nose down) → Positive forward thrust (forward)
         */
        _motors.set_forward(-sinf(euler_pitch_angle_rad));
        
        // Substitute offset angle for vehicle attitude control
        euler_pitch_angle_rad = radians(pitch_offset_deg);
    } else {
        /**
         * @brief Traditional Control Mode for Forward Axis
         * 
         * @details When 6DoF forward control is disabled:
         *          - Zero thrust vectoring component
         *          - Add offset to desired angle for traditional control
         *          - Vehicle will tilt to create horizontal thrust component
         */
        _motors.set_forward(0.0f);
        euler_pitch_angle_rad += radians(pitch_offset_deg);
    }
    
    // Ensure pitch angle remains within [-π, π] range for stability
    euler_pitch_angle_rad = wrap_PI(euler_pitch_angle_rad);

    /**
     * @brief Lateral/Roll Axis 6DoF Transformation
     * 
     * @details Identical mathematical approach as forward axis, but for lateral motion:
     *          
     *          Lateral Control Enabled (6DoF mode):
     *          1. Extract lateral thrust component using trigonometric conversion
     *          2. Positive sign for rightward thrust convention
     *          3. Substitute roll offset angle for vehicle attitude control
     *          
     *          Lateral Control Disabled (Traditional mode):
     *          1. Zero lateral thrust vectoring
     *          2. Add roll offset to desired angle for traditional tilt control
     *          
     *          Mathematical basis:
     *          thrust_lateral = sin(roll_desired)
     *          attitude_roll = roll_offset (when 6DoF enabled)
     */
    if (lateral_enable) {
        /**
         * @brief 6DoF Lateral Thrust Calculation Algorithm
         * 
         * @details Mathematical transformation from roll angle to lateral thrust:
         *          - Uses sine function for accurate thrust vector calculation
         *          - Positive sign for consistent rightward thrust convention
         *          - Output range: [-1.0, +1.0] representing normalized thrust
         *          
         *          Physical interpretation:
         *          - Positive roll angle (right wing down) → Positive lateral thrust (rightward)
         *          - Negative roll angle (left wing down) → Negative lateral thrust (leftward)
         */
        _motors.set_lateral(sinf(euler_roll_angle_rad));
        
        // Substitute offset angle for vehicle attitude control
        euler_roll_angle_rad = radians(roll_offset_deg);
    } else {
        /**
         * @brief Traditional Control Mode for Lateral Axis
         * 
         * @details When 6DoF lateral control is disabled:
         *          - Zero thrust vectoring component
         *          - Add offset to desired angle for traditional control
         *          - Vehicle will roll to create lateral thrust component
         */
        _motors.set_lateral(0.0f);
        euler_roll_angle_rad += radians(roll_offset_deg);
    }
    
    // Ensure roll angle remains within [-π, π] range for stability
    euler_roll_angle_rad = wrap_PI(euler_roll_angle_rad);
}

/**
 * @brief Traditional Control Mode Input Functions
 * 
 * @details All remaining input functions disable 6DoF thrust vectoring and operate
 *          in traditional multicopter mode. This ensures compatibility with existing
 *          flight modes and control systems that don't require 6DoF capabilities.
 *          
 *          Traditional Mode Behavior:
 *          - Zero all thrust vectoring components (forward = 0, lateral = 0)
 *          - Pass commands directly to base multicopter controller
 *          - Vehicle behaves as standard multicopter (tilts to move)
 *          - Full compatibility with existing flight modes and tuning
 *          
 *          Safety Rationale:
 *          These functions provide safe fallback behavior for flight modes that
 *          haven't been specifically designed for 6DoF operation, preventing
 *          unexpected thrust vectoring behavior in traditional flight modes.
 */

/**
 * @brief Traditional tailsitter quadplane control with disabled 6DoF thrust vectoring
 * 
 * @details This function supports tailsitter quadplane operations by providing
 *          specialized attitude control with body-frame roll angles. Thrust vectoring
 *          is disabled to maintain compatibility with tailsitter flight dynamics
 *          and transition behaviors.
 *          
 *          Tailsitter-Specific Requirements:
 *          - Body-frame roll control for VTOL transition phases
 *          - Plane-style control authority during forward flight
 *          - Traditional multicopter hover behavior without thrust vectoring
 *          - Seamless transition between flight modes
 * 
 * @param[in] plane_controls        Enable airplane-style control authority
 * @param[in] euler_roll_angle_rad  Roll angle in body frame (for tailsitter dynamics)
 * @param[in] euler_pitch_angle_rad Pitch angle for nose-up/down control
 * @param[in] euler_yaw_rate_rads   Yaw rate for heading control
 * 
 * @note This function is specialized for tailsitter quadplanes and is not used
 *       in standard multicopter configurations. Thrust vectoring is explicitly
 *       disabled to prevent interference with tailsitter control logic.
 * 
 * @warning Enabling 6DoF control during tailsitter transitions could cause
 *          unpredictable flight behavior or loss of control authority.
 */
void AC_AttitudeControl_Multi_6DoF::input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(bool plane_controls, float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_rate_rads) {
    // Disable all thrust vectoring for tailsitter compatibility
    _motors.set_lateral(0.0f);
    _motors.set_forward(0.0f);

    // Execute base tailsitter control without 6DoF interference
    AC_AttitudeControl_Multi::input_euler_rate_yaw_euler_angle_pitch_bf_roll_rad(plane_controls, euler_roll_angle_rad, euler_pitch_angle_rad, euler_yaw_rate_rads);
}

/**
 * @brief Earth-frame angular rate control with traditional multicopter behavior
 * 
 * @details This function processes earth-frame angular rate commands using traditional
 *          multicopter control methods. Thrust vectoring is disabled to ensure
 *          compatibility with rate-based flight modes and manual control systems.
 *          
 *          Earth-Frame Rate Control Characteristics:
 *          - Angular rates specified relative to earth coordinate system
 *          - Acceleration limiting applied for smooth rate transitions
 *          - Time constant shaping for responsive but stable control
 *          - Conversion to body-frame rates for rate controller execution
 *          - Traditional multicopter behavior (tilting to create motion)
 *          
 *          Use Cases:
 *          - Manual rate control modes (Acro, Sport)
 *          - Automated flight testing and system identification
 *          - Advanced flight modes requiring precise rate control
 *          - Integration with external guidance systems
 * 
 * @param[in] euler_roll_rate_rads  Desired roll rate in earth frame (rad/s)
 * @param[in] euler_pitch_rate_rads Desired pitch rate in earth frame (rad/s)  
 * @param[in] euler_yaw_rate_rads   Desired yaw rate in earth frame (rad/s)
 * 
 * @note Earth-frame rates are converted to body-frame rates by the base controller
 *       accounting for current vehicle attitude and kinematic relationships.
 * 
 * @warning High rate commands without acceleration limiting can cause aggressive
 *          maneuvers that may exceed vehicle performance limits or cause instability.
 */
void AC_AttitudeControl_Multi_6DoF::input_euler_rate_roll_pitch_yaw_rads(float euler_roll_rate_rads, float euler_pitch_rate_rads, float euler_yaw_rate_rads) {
    // Disable thrust vectoring for traditional rate control compatibility
    _motors.set_lateral(0.0f);
    _motors.set_forward(0.0f);

    // Execute earth-frame rate control with acceleration limiting and shaping
    AC_AttitudeControl_Multi::input_euler_rate_roll_pitch_yaw_rads(euler_roll_rate_rads, euler_pitch_rate_rads, euler_yaw_rate_rads);
}


/**
 * @brief Body-frame angular rate control for fully stabilized acrobatic modes
 * 
 * @details This function implements body-frame rate control with full stabilization
 *          and acceleration limiting. It's designed for advanced manual control modes
 *          that provide precise rate control while maintaining vehicle stability.
 *          Thrust vectoring is disabled for traditional multicopter behavior.
 *          
 *          Fully Stabilized Acro Characteristics:
 *          - Angular rates specified in vehicle body frame
 *          - Acceleration limits prevent aggressive rate changes
 *          - Stabilization systems remain active for safety
 *          - Smooth rate transitions with configurable time constants
 *          - Traditional multicopter control response
 *          
 *          Control Architecture:
 *          1. Body-frame rate targets are acceleration-limited
 *          2. Rate shaping applied using configured time constants
 *          3. Stabilization systems provide automatic recovery assistance
 *          4. Rate controller executes final motor commands
 * 
 * @param[in] roll_rate_bf_rads  Desired roll rate in body frame (rad/s)
 * @param[in] pitch_rate_bf_rads Desired pitch rate in body frame (rad/s)
 * @param[in] yaw_rate_bf_rads   Desired yaw rate in body frame (rad/s)
 * 
 * @note Body-frame rates provide more intuitive control for aerobatic maneuvers
 *       as they remain consistent regardless of vehicle orientation.
 * 
 * @warning Excessive rate commands can overwhelm stabilization systems and
 *          lead to loss of control, especially in high-wind conditions.
 */
void AC_AttitudeControl_Multi_6DoF::input_rate_bf_roll_pitch_yaw_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) {
    // Disable thrust vectoring for traditional acrobatic mode compatibility
    _motors.set_lateral(0.0f);
    _motors.set_forward(0.0f);

    // Execute stabilized body-frame rate control with acceleration limiting
    AC_AttitudeControl_Multi::input_rate_bf_roll_pitch_yaw_rads(roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads);
}

/**
 * @brief Raw body-frame rate control for Copter's rate-only acrobatic mode
 * 
 * @details This function implements the most direct form of rate control, providing
 *          raw angular velocity targets with minimal processing. It's designed for
 *          advanced pilots who want direct rate control without stabilization
 *          assistance. Thrust vectoring is disabled for pure traditional behavior.
 *          
 *          Rate-Only Acro Characteristics:
 *          - Direct angular rate commands with minimal filtering
 *          - No attitude feedback or automatic stabilization
 *          - Raw pilot input translation to motor commands
 *          - Maximum control authority and responsiveness
 *          - Requires skilled pilot for safe operation
 *          
 *          Control Philosophy:
 *          - Minimal system intervention between pilot and vehicle
 *          - Direct rate response for aerobatic maneuvers
 *          - Pilot responsible for all stability and recovery
 *          - Maximum performance capability for expert pilots
 * 
 * @param[in] roll_rate_bf_rads  Raw desired roll rate in body frame (rad/s)
 * @param[in] pitch_rate_bf_rads Raw desired pitch rate in body frame (rad/s)
 * @param[in] yaw_rate_bf_rads   Raw desired yaw rate in body frame (rad/s)
 * 
 * @note This mode provides the most direct control possible but requires
 *       significant pilot skill to maintain safe flight conditions.
 * 
 * @warning Rate-only acro mode can quickly lead to unrecoverable attitudes
 *          if the pilot loses situational awareness or control. Not recommended
 *          for inexperienced pilots or in challenging conditions.
 */
void AC_AttitudeControl_Multi_6DoF::input_rate_bf_roll_pitch_yaw_2_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) {
    // Disable thrust vectoring for pure rate-only acro mode compatibility
    _motors.set_lateral(0.0f);
    _motors.set_forward(0.0f);

    // Execute raw rate control with minimal filtering and no stabilization
    AC_AttitudeControl_Multi::input_rate_bf_roll_pitch_yaw_2_rads(roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads);
}

/**
 * @brief Body-frame rate control with error integration for Plane's acrobatic mode
 * 
 * @details This function implements advanced rate control with attitude error
 *          integration, originally designed for fixed-wing aircraft but compatible
 *          with multicopter operations. It provides enhanced tracking performance
 *          by integrating attitude errors over time to generate refined rate targets.
 *          
 *          Rate Error Integration Characteristics:
 *          - Attitude error accumulated over multiple control cycles
 *          - Enhanced tracking accuracy for sustained maneuvers
 *          - Compensation for steady-state rate errors
 *          - Improved performance in disturbances (wind, turbulence)
 *          - Traditional multicopter control behavior without thrust vectoring
 *          
 *          Integration Algorithm:
 *          1. Compare desired vs actual attitude continuously
 *          2. Accumulate attitude errors with appropriate time weighting
 *          3. Generate corrective rate commands based on integrated error
 *          4. Combine with direct rate commands for enhanced performance
 * 
 * @param[in] roll_rate_bf_rads  Desired roll rate with error integration (rad/s)
 * @param[in] pitch_rate_bf_rads Desired pitch rate with error integration (rad/s)
 * @param[in] yaw_rate_bf_rads   Desired yaw rate with error integration (rad/s)
 * 
 * @note Error integration improves steady-state tracking but may introduce
 *       lag in dynamic maneuvers. Tuning parameters balance responsiveness
 *       and stability for specific vehicle configurations.
 * 
 * @warning Excessive integration gain can cause oscillations or instability,
 *          particularly in vehicles with slow attitude response characteristics.
 */
void AC_AttitudeControl_Multi_6DoF::input_rate_bf_roll_pitch_yaw_3_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) {
    // Disable thrust vectoring for Plane-style acro mode compatibility
    _motors.set_lateral(0.0f);
    _motors.set_forward(0.0f);

    // Execute rate control with attitude error integration for enhanced tracking
    AC_AttitudeControl_Multi::input_rate_bf_roll_pitch_yaw_3_rads(roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads);
}

/**
 * @brief Apply one-time angular step inputs for autotuning and system identification
 * 
 * @details This function generates precise step response inputs for automated tuning
 *          procedures and system identification testing. It applies instantaneous
 *          angular offsets to evaluate vehicle response characteristics and optimize
 *          control parameters. Thrust vectoring is disabled for traditional analysis.
 *          
 *          Step Response Testing Applications:
 *          - Automated PID tuning procedures (AutoTune)
 *          - System identification for control system design
 *          - Performance validation and regression testing
 *          - Manual flight test procedures and evaluation
 *          - Control authority and bandwidth measurement
 *          
 *          Step Input Characteristics:
 *          - Instantaneous angular offset application
 *          - Body-frame reference for consistent testing
 *          - Precise amplitude control for repeatable results
 *          - Integration with automated analysis systems
 * 
 * @param[in] roll_angle_step_bf_rad  Roll angle step in body frame (rad)
 * @param[in] pitch_angle_step_bf_rad Pitch angle step in body frame (rad)
 * @param[in] yaw_angle_step_bf_rad   Yaw angle step in body frame (rad)
 * 
 * @note Step inputs are typically small (5-20 degrees) to remain within
 *       linear response regions for accurate system identification.
 * 
 * @warning Large step inputs can cause aggressive maneuvers that may exceed
 *          vehicle performance limits or compromise safety during testing.
 */
void AC_AttitudeControl_Multi_6DoF::input_angle_step_bf_roll_pitch_yaw_rad(float roll_angle_step_bf_rad, float pitch_angle_step_bf_rad, float yaw_angle_step_bf_rad) {
    // Disable thrust vectoring for traditional step response testing
    _motors.set_lateral(0.0f);
    _motors.set_forward(0.0f);

    // Execute step response for autotuning and system identification
    AC_AttitudeControl_Multi::input_angle_step_bf_roll_pitch_yaw_rad(roll_angle_step_bf_rad, pitch_angle_step_bf_rad, yaw_angle_step_bf_rad);
}

/**
 * @brief Quaternion-based attitude control with SITL implementation warning
 * 
 * @details This function provides quaternion-based attitude control for advanced
 *          applications requiring smooth attitude interpolation and singularity-free
 *          attitude representation. However, full 6DoF quaternion integration is
 *          not yet implemented, so SITL testing triggers a panic to prevent
 *          unexpected behavior during simulation.
 *          
 *          Quaternion Control Advantages:
 *          - Singularity-free attitude representation (no gimbal lock)
 *          - Smooth interpolation for complex attitude trajectories
 *          - Efficient attitude composition and mathematical operations
 *          - Natural integration with 3D graphics and simulation systems
 *          
 *          Current Implementation Status:
 *          - Basic quaternion support through base controller
 *          - 6DoF thrust vectoring integration not yet implemented
 *          - SITL protection prevents undefined behavior during testing
 *          - Real hardware operation falls back to base controller
 * 
 * @param[in,out] attitude_desired_quat Desired attitude quaternion (incrementally updated)
 * @param[in]     ang_vel_body         Body-frame angular velocity for feedforward (rad/s)
 * 
 * @note The quaternion is incrementally updated each timestep to provide smooth
 *       attitude tracking with predictable numerical behavior.
 * 
 * @warning SITL-specific panic handling prevents simulation with unsupported
 *          quaternion control. This protection prevents undefined flight behavior
 *          during software-in-the-loop testing and development.
 */
void AC_AttitudeControl_Multi_6DoF::input_quaternion(Quaternion& attitude_desired_quat, Vector3f ang_vel_body) {
    /**
     * @brief SITL-Specific Panic Handling for Unsupported Quaternion Control
     * 
     * @details This compile-time check prevents execution of unsupported quaternion
     *          control in SITL environments where the behavior is not yet fully
     *          implemented for 6DoF systems. The panic provides clear indication
     *          that this functionality requires additional development.
     *          
     *          Safety Rationale:
     *          - Prevents unpredictable simulation behavior
     *          - Provides clear error message for developers
     *          - Ensures testing uses supported control methods
     *          - Facilitates controlled development of quaternion integration
     */
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    AP_HAL::panic("input_quaternion not implemented AC_AttitudeControl_Multi_6DoF");
#endif

    /**
     * @brief Disable thrust vectoring for quaternion control compatibility
     * 
     * @details Until full 6DoF quaternion integration is implemented, thrust
     *          vectoring is disabled to ensure predictable behavior through
     *          the base controller's quaternion handling.
     */
    _motors.set_lateral(0.0f);
    _motors.set_forward(0.0f);

    /**
     * @brief Execute base quaternion control without 6DoF modifications
     * 
     * @details The base controller provides standard quaternion attitude control
     *          with angular velocity feedforward and acceleration limiting.
     *          Future implementations will integrate 6DoF thrust vectoring
     *          with quaternion-based attitude commands.
     */
    AC_AttitudeControl_Multi::input_quaternion(attitude_desired_quat, ang_vel_body);
}


/**
 * @brief Singleton Management for Scripting Engine Integration
 * 
 * @details The 6DoF attitude controller implements singleton pattern to enable
 *          integration with the ArduPilot scripting engine. This design ensures
 *          only one instance exists per vehicle and provides controlled access
 *          for script-based configuration and runtime parameter adjustment.
 *          
 *          Singleton Design Rationale:
 *          - Ensures single point of 6DoF control per vehicle
 *          - Provides clean interface for scripting engine access
 *          - Prevents conflicting 6DoF controller instances
 *          - Enables runtime configuration through scripts
 *          - Maintains thread-safe access patterns
 *          
 *          Scripting Engine Integration:
 *          - Scripts can access singleton instance for parameter adjustment
 *          - Runtime enable/disable of forward/lateral control axes
 *          - Dynamic offset angle configuration during flight
 *          - Advanced autonomous behavior implementation
 *          
 *          Safety Considerations:
 *          - Constructor enforces single instance creation with panic on violation
 *          - Singleton pattern prevents accidental multiple instantiation
 *          - Controlled access ensures consistent 6DoF behavior
 * 
 * @note The singleton is only available when AP_SCRIPTING_ENABLED is true,
 *       as 6DoF control is primarily intended for advanced scripted behaviors.
 * 
 * @warning Multiple instantiation attempts will trigger AP_HAL::panic() to
 *          prevent system inconsistency or undefined control behavior.
 */
AC_AttitudeControl_Multi_6DoF *AC_AttitudeControl_Multi_6DoF::_singleton = nullptr;

#endif // AP_SCRIPTING_ENABLED
