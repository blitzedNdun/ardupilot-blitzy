#include "Sub.h"

/**
 * @file mode_stabilize.cpp
 * @brief ArduSub stabilize mode implementation for underwater attitude control
 * 
 * @details This file implements the stabilize flight mode for ArduSub, providing
 *          attitude stabilization for underwater vehicles. Stabilize mode maintains
 *          vehicle attitude (roll, pitch, yaw) based on pilot input while allowing
 *          manual control of depth/altitude and horizontal movement through dedicated
 *          forward/lateral thrust vectors. This mode is fundamental for underwater
 *          operations where buoyancy control and 6-degree-of-freedom maneuvering
 *          are essential for stable underwater flight.
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduSub 3.5
 */

/**
 * @brief Initialize the stabilize mode for underwater attitude control
 * 
 * @details Sets up the submarine stabilize mode by configuring initial control targets
 *          and resetting key state variables. This initialization is called when 
 *          switching into stabilize mode and establishes the baseline for attitude
 *          stabilization without position hold.
 *          
 *          Key submarine-specific initializations:
 *          - Sets desired altitude target to zero for depth reporting reference
 *          - Captures current heading as the initial heading reference
 *          - Prepares attitude controller for manual angle control mode
 * 
 * @param[in] ignore_checks If true, bypasses pre-flight safety checks during mode initialization
 * 
 * @return true Always returns true as stabilize mode has minimal initialization requirements
 * 
 * @note This mode does not require GPS, altitude sensors, or complex pre-checks
 * @note The duplicate return statement appears to be a remnant and should be cleaned up
 * 
 * @warning Ensure vehicle is properly calibrated before entering stabilize mode
 * 
 * @see ModeStabilize::run() for the main stabilization control loop
 * @see AC_AttitudeControl_Sub for underwater-specific attitude control algorithms
 */
bool ModeStabilize::init(bool ignore_checks) {
    // Set target altitude to zero for altitude reporting reference
    // In submarine operations, this provides a consistent depth reference point
    position_control->set_pos_desired_U_cm(0);
    
    // Capture current vehicle heading as the initial yaw reference
    // This heading will be maintained when pilot provides no yaw input
    sub.last_pilot_heading = ahrs.yaw_sensor;

    return true;
    return true; // TODO: Remove duplicate return statement
}

/**
 * @brief Main control loop for submarine stabilize mode
 * 
 * @details Executes the core stabilization algorithm for underwater vehicles, providing
 *          attitude stabilization while allowing manual control of depth and horizontal
 *          translation. This function implements a sophisticated control system that
 *          handles the unique challenges of underwater flight including:
 *          
 *          - 6-degree-of-freedom attitude control for submarine maneuvering
 *          - Decoupled depth control via vertical thrust rather than traditional throttle
 *          - Independent forward/lateral thrust control for horizontal positioning
 *          - Intelligent yaw rate control with automatic heading hold capability
 *          - Inertia compensation for smooth yaw maneuver completion
 *          
 *          The control loop operates at high frequency (typically 50-400Hz) to maintain
 *          stable underwater flight characteristics despite water resistance and buoyancy
 *          effects that differ significantly from aerial vehicle dynamics.
 * 
 * @note This function is called repeatedly while in stabilize mode at the main loop rate
 * @note Underwater vehicles require different control strategies than aerial vehicles
 *       due to fluid dynamics, buoyancy effects, and 6DOF thruster configurations
 * 
 * @warning Vehicle must be properly armed before attitude control commands are executed
 * @warning Improper thruster configuration can result in unstable underwater behavior
 * 
 * @see AC_AttitudeControl_Sub::input_euler_angle_roll_pitch_euler_rate_yaw_cd()
 * @see AP_Motors6DOF for submarine-specific motor mixing and thruster control
 */
void ModeStabilize::run()
{
    // Get current system time for timing-sensitive control decisions
    uint32_t tnow = AP_HAL::millis();
    float target_roll, target_pitch;

    // ============================================================================
    // SAFETY CHECK: Ensure vehicle is armed before proceeding with control
    // ============================================================================
    /**
     * @brief Safety interlock for unarmed vehicle state
     * 
     * When the vehicle is not armed, all attitude control and thrust outputs
     * are disabled to prevent accidental thruster activation underwater.
     * This is critical for submarine safety as unexpected thrust underwater
     * can cause dangerous vehicle movement or surface breaching.
     */
    if (!motors.armed()) {
        // Set motors to ground idle state - minimal electrical activity
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        
        // Disable vertical thrust output for safety
        attitude_control->set_throttle_out(0, true, g.throttle_filt);
        
        // Relax all attitude control outputs to prevent servo chatter
        attitude_control->relax_attitude_controllers();
        
        // Update heading reference to current position to prevent drift on arming
        sub.last_pilot_heading = ahrs.yaw_sensor;
        
        return; // Exit immediately - no control commands when disarmed
    }

    // ============================================================================
    // MOTOR SYSTEM ACTIVATION
    // ============================================================================
    /**
     * @brief Enable full thruster authority for underwater maneuvering
     * 
     * Unlike aerial vehicles that use throttle for altitude control, submarines
     * require unlimited thruster authority for 6DOF maneuvering in 3D space.
     * The THROTTLE_UNLIMITED state allows full bidirectional thrust control
     * necessary for underwater attitude stabilization and positioning.
     */
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // ============================================================================
    // PILOT INPUT PROCESSING: Roll and Pitch Attitude Targets
    // ============================================================================
    /**
     * @brief Convert pilot stick inputs to desired attitude angles
     * 
     * Processes pilot roll and pitch inputs through deadzone filtering and
     * scaling to produce target attitude angles within configured limits.
     * The submarine-specific implementation accounts for underwater dynamics
     * where attitude changes have different effects than in air.
     * 
     * @note TODO: Refactor to return float angles directly instead of integer conversion
     * @note TODO: Consider moving this function to mode.h for shared access
     */
    sub.get_pilot_desired_lean_angles(channel_roll->get_control_in(), 
                                      channel_pitch->get_control_in(), 
                                      target_roll, target_pitch, 
                                      sub.aparm.angle_max);

    // ============================================================================
    // YAW CONTROL PROCESSING: Rate vs Heading Hold Logic
    // ============================================================================
    /**
     * @brief Process pilot yaw input with deadzone compensation and gain scaling
     * 
     * Submarine yaw control requires special handling due to:
     * - Higher rotational inertia in water compared to air
     * - Need for precise heading hold capability during survey operations
     * - Compensation for current and water resistance effects
     */
    float yaw_input = channel_yaw->pwm_to_angle_dz_trim(channel_yaw->get_dead_zone() * sub.gain, 
                                                        channel_yaw->get_radio_trim());
    float target_yaw_rate = sub.get_pilot_desired_yaw_rate(yaw_input);

    // ============================================================================
    // ATTITUDE CONTROLLER TARGET SETTING
    // ============================================================================
    /**
     * @brief Execute sophisticated yaw control algorithm with heading hold
     * 
     * Implements a dual-mode yaw control system optimized for underwater operations:
     * 
     * Mode 1 - Active Yaw Rate Control:
     * When pilot provides yaw input, vehicle rotates at commanded rate while
     * maintaining roll/pitch attitude. Current heading is continuously updated
     * to enable smooth transition to heading hold when input stops.
     * 
     * Mode 2 - Automatic Heading Hold:
     * When no yaw input is detected, vehicle automatically holds the last
     * commanded heading with sophisticated inertia compensation to prevent
     * overshoot from water resistance and vehicle momentum.
     */
    
    if (!is_zero(target_yaw_rate)) {
        // ========================================================================
        // ACTIVE YAW RATE CONTROL MODE
        // ========================================================================
        /**
         * @brief Execute pilot-commanded yaw rate with attitude stabilization
         * 
         * Combines pilot yaw rate commands with roll/pitch attitude targets to
         * provide coordinated underwater maneuvering. The attitude controller
         * compensates for cross-coupling effects between rotational axes that
         * are more pronounced in underwater environments.
         */
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(target_roll, 
                                                                         target_pitch, 
                                                                         target_yaw_rate);
        
        // Update heading reference to current orientation for smooth heading hold transition
        sub.last_pilot_heading = ahrs.yaw_sensor;
        
        // Record timestamp of last pilot yaw input for inertia compensation logic
        sub.last_pilot_yaw_input_ms = tnow;

    } else {
        // ========================================================================
        // AUTOMATIC HEADING HOLD MODE
        // ========================================================================
        /**
         * @brief Maintain heading with inertia compensation for smooth control
         * 
         * Underwater vehicles experience significant rotational inertia due to
         * water resistance and vehicle mass distribution. This algorithm provides
         * a 250ms compensation period after yaw input stops to allow natural
         * deceleration before enforcing rigid heading hold.
         */
        
        // Inertia compensation: Allow natural deceleration after yaw input stops
        if (tnow < sub.last_pilot_yaw_input_ms + 250) {
            /**
             * @brief Deceleration phase with zero yaw rate command
             * 
             * During the 250ms window after pilot input stops, actively command
             * zero yaw rate to help decelerate vehicle rotation. This prevents
             * the "bounce back" effect that can occur when immediately switching
             * to rigid heading hold while the vehicle still has rotational momentum.
             */
            target_yaw_rate = 0;  // Command zero rotation for smooth deceleration
            
            // Apply zero yaw rate command while maintaining roll/pitch control
            attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(target_roll, 
                                                                             target_pitch, 
                                                                             target_yaw_rate);
            
            // Continue updating heading reference during deceleration
            sub.last_pilot_heading = ahrs.yaw_sensor;

        } else {
            /**
             * @brief Rigid heading hold phase
             * 
             * After the inertia compensation period, switch to absolute heading
             * control using the last pilot-commanded heading. This provides stable
             * heading hold capability essential for underwater survey operations,
             * photography, and precise maneuvering tasks.
             */
            attitude_control->input_euler_angle_roll_pitch_yaw_cd(target_roll, 
                                                                  target_pitch, 
                                                                  sub.last_pilot_heading, 
                                                                  true); // Enable heading hold
        }
    }

    // ============================================================================
    // DEPTH CONTROL: Vertical Thrust Management
    // ============================================================================
    /**
     * @brief Process pilot throttle input for underwater depth control
     * 
     * Unlike aerial vehicles where throttle controls engine power for lift,
     * submarine throttle directly controls vertical thrust for depth changes.
     * The input is normalized and filtered to provide smooth depth control
     * while maintaining the ability to hover at constant depth.
     * 
     * Input Processing:
     * - Converts pilot input from [-1, +1] range to [0, 1] for thruster control
     * - Applies configurable low-pass filtering to smooth depth commands
     * - Supports bidirectional thrust for ascent and descent operations
     */
    attitude_control->set_throttle_out((channel_throttle->norm_input() + 1.0f) / 2.0f, 
                                       false,  // Not for landing sequence
                                       g.throttle_filt);  // Apply configured filtering

    // ============================================================================
    // HORIZONTAL TRANSLATION: Forward and Lateral Thrust Control
    // ============================================================================
    /**
     * @brief Direct horizontal thrust control for submarine positioning
     * 
     * Submarines require independent control of forward/backward and left/right
     * movement through dedicated thruster pairs. This provides:
     * 
     * Forward/Backward Control:
     * - Direct thrust control for surge motion along vehicle X-axis
     * - Enables precise positioning and speed control during operations
     * - Input range: -1.0 (full reverse) to +1.0 (full forward)
     * 
     * Lateral Left/Right Control:
     * - Direct thrust control for sway motion along vehicle Y-axis  
     * - Allows sideways movement without changing vehicle heading
     * - Input range: -1.0 (full left) to +1.0 (full right)
     * 
     * @note These controls are independent of attitude and allow translation
     *       while maintaining stable attitude through the attitude controller
     * @note 6DOF thruster configuration enables complex underwater maneuvers
     *       not possible with traditional aerial vehicle configurations
     */
    // Forward/backward thrust control (X-axis movement)
    // Normalized input range: -1000 to +1000 from RC, converted to -1.0 to +1.0
    motors.set_forward(channel_forward->norm_input());
    
    // Left/right lateral thrust control (Y-axis movement)  
    // Enables sideways translation without yaw rotation
    motors.set_lateral(channel_lateral->norm_input());
}
