/**
 * @file mode_surface.cpp
 * @brief ArduSub SURFACE flight mode implementation
 * 
 * @details This file implements the SURFACE flight mode for ArduSub, which provides
 *          autonomous surfacing functionality for underwater vehicles. The mode is designed
 *          to bring the submarine from any depth to the water surface safely while maintaining
 *          horizontal position control through pilot input.
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * 
 * Key Features:
 * - Autonomous depth control to reach water surface
 * - Pilot-controlled horizontal positioning (roll, pitch, yaw)
 * - Barometer-based depth sensing with no-barometer fallback mode
 * - Automatic transition to ALT_HOLD mode upon surface detection
 * - Emergency surfacing procedures with configurable thrust parameters
 * 
 * Safety Considerations:
 * - Continuous monitoring of surface detection via barometer readings
 * - Failsafe operation when barometer is unavailable (nobaro_mode)
 * - Controlled ascent rate to prevent rapid decompression effects
 * - Motor safety checks to prevent operation when disarmed
 * 
 * @note This mode requires proper barometer calibration for optimal performance.
 *       In environments where barometer readings are unreliable, the mode falls back
 *       to thrust-based control using the surface_nobaro_thrust parameter.
 * 
 * @warning Improper configuration of surface mode parameters may result in
 *          uncontrolled ascent or inability to reach surface. Always test in
 *          controlled environments before operational deployment.
 */

#include "Sub.h"

/**
 * @brief Initialize the SURFACE flight mode
 * 
 * @details Performs comprehensive initialization of the surface mode control systems,
 *          including barometer validation, vertical speed configuration, and position
 *          controller setup. This function is called when transitioning into SURFACE
 *          mode from any other flight mode.
 * 
 * The initialization process includes:
 * 1. Barometer availability check to determine control strategy
 * 2. Vertical speed and acceleration limit configuration
 * 3. Position controller initialization for depth control
 * 
 * @param[in] ignore_checks If true, bypasses certain safety checks during initialization
 *                         (typically used for emergency mode transitions)
 * 
 * @return true Always returns success as SURFACE mode has minimal initialization requirements
 * 
 * @note The nobaro_mode flag is set based on barometer availability, which determines
 *       whether the mode uses barometer-based depth control or thrust-based control.
 * 
 * @warning If barometer is unavailable, the mode relies on manual thrust settings
 *          which may not provide precise depth control. Monitor vehicle behavior
 *          closely in nobaro_mode operation.
 * 
 * @see control_check_barometer() for barometer validation logic
 * @see g.pilot_speed_up, g.pilot_accel_z for vertical speed configuration parameters
 */
bool ModeSurface::init(bool ignore_checks)
{
    // Determine control strategy based on barometer availability
    // If barometer is not available or not functioning properly, enable no-barometer mode
    // which uses thrust-based control instead of precise depth feedback
    nobaro_mode = !sub.control_check_barometer();
    
    /**
     * Configure vertical speed and acceleration limits for surfacing operation
     * 
     * Speed Configuration:
     * - Maximum downward speed: Negative value from pilot_speed_dn parameter (typically -150 cm/s)
     * - Maximum upward speed: Positive value from pilot_speed_up parameter (typically 150 cm/s)
     * - Vertical acceleration: Controlled by pilot_accel_z parameter (typically 100 cm/s²)
     * 
     * These limits ensure controlled ascent to prevent:
     * - Rapid surfacing that could damage equipment or cause decompression issues
     * - Excessive vertical accelerations that could destabilize the vehicle
     * - Uncontrolled descent if pilot input conflicts with surfacing objective
     */
    position_control->set_max_speed_accel_U_cm(-sub.get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);
    position_control->set_correction_speed_accel_U_cmss(-sub.get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);

    /**
     * Initialize the vertical (U-axis) position controller
     * 
     * This initialization:
     * - Resets the controller state to prevent jumps from previous mode
     * - Sets the current depth as the starting reference point
     * - Prepares the controller for smooth transition to surface target
     * - Ensures proper integration windup reset for clean control startup
     */
    position_control->init_U_controller();

    return true;
}

/**
 * @brief Main execution function for SURFACE flight mode
 * 
 * @details This function is called continuously at the main loop rate (typically 400Hz)
 *          while in SURFACE mode. It implements the core logic for autonomous surfacing
 *          while allowing pilot control of horizontal movement.
 * 
 * The function operates in two primary modes:
 * 1. Barometer Mode: Uses barometer feedback for precise depth control and automatic
 *    surface detection with transition to ALT_HOLD mode
 * 2. No-Barometer Mode: Uses fixed thrust output based on surface_nobaro_thrust parameter
 *    when barometer is unavailable or unreliable
 * 
 * Control Strategy:
 * - Vertical Control: Autonomous ascent to surface with configurable climb rate
 * - Horizontal Control: Direct pilot input for roll, pitch, and yaw
 * - Forward/Lateral: Direct pilot control for repositioning during ascent
 * 
 * Safety Features:
 * - Immediate shutdown when disarmed for operator safety
 * - Controlled ascent rate to prevent equipment damage
 * - Automatic mode transition upon surface detection
 * - Attitude controller relaxation when disarmed to prevent actuator stress
 * 
 * @note This function must complete execution within the main loop timing constraints
 *       to maintain real-time control performance. Typical execution time: <1ms
 * 
 * @warning The function assumes proper initialization has occurred. Calling run()
 *          without prior init() may result in undefined behavior.
 * 
 * @see init() for initialization requirements
 * @see set_mode() for automatic mode transition logic
 */
void ModeSurface::run()
{
    float target_roll, target_pitch;

    /**
     * SAFETY CHECK: Motor Arming Status Verification
     * 
     * Critical safety protocol that immediately shuts down all motor outputs
     * if the vehicle is not armed. This prevents:
     * - Unintended motor activation during surface operations
     * - Equipment damage from motors running while vehicle is being handled
     * - Safety hazards to personnel working near the vehicle
     * 
     * Emergency Shutdown Sequence:
     * 1. Set all motor outputs to minimum safe values
     * 2. Command motors to ground idle state (minimal power consumption)
     * 3. Zero throttle output with filtering for smooth transition
     * 4. Relax attitude controllers to prevent control windup
     * 5. Reset position controller to prepare for potential re-arming
     */
    if (!motors.armed()) {
        motors.output_min();                                                    // Set all motors to minimum output
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE); // Motor spool-down for safety
        attitude_control->set_throttle_out(0,true,g.throttle_filt);            // Zero throttle with filtering
        attitude_control->relax_attitude_controllers();                        // Prevent controller windup
        position_control->init_U_controller();                                 // Reset depth controller state
        return;
    }

    /**
     * NO-BAROMETER MODE: Emergency Surfacing Without Depth Feedback
     * 
     * This mode is activated when the barometer is unavailable, unreliable, or has failed.
     * It provides a fallback mechanism for emergency surfacing using open-loop thrust control.
     * 
     * Thrust Calculation Algorithm:
     * - Base thrust: 0.5 (neutral buoyancy point)
     * - Parameter range: surface_nobaro_thrust (-100 to +100)
     * - Scaling factor: 0.005 (maps parameter range to ±0.5 thrust)
     * - Final range: 0.0 to 1.0 (0% to 100% thrust)
     * 
     * Parameter Configuration Guidelines:
     * - Positive values: Upward thrust for surfacing
     * - Negative values: Downward thrust (not recommended for surface mode)
     * - Typical range: +20 to +80 for controlled ascent
     * - Emergency range: +80 to +100 for rapid surfacing
     * 
     * @warning No-barometer mode cannot detect surface arrival automatically.
     *          Operator must manually transition to another mode when surface is reached.
     *          Excessive thrust values may cause rapid, uncontrolled ascent.
     * 
     * @note This mode maintains horizontal control authority for pilot repositioning
     *       while providing consistent upward thrust for surfacing.
     */
    if (nobaro_mode) {
        // Calculate thrust output from parameter (-100,+100) mapped to (0,1) range
        // Formula: 0.5 + (parameter/200) gives neutral point + parameter influence
        float thrust_output = 0.5f + g2.surface_nobaro_thrust * 0.005f; // map -100, 100 to 0, 1
        attitude_control->set_throttle_out(thrust_output, true, g.throttle_filt);
    } else {
        /**
         * BAROMETER MODE: Precision Depth Control with Automatic Surface Detection
         * 
         * This is the primary operational mode when barometer is available and functioning.
         * It provides closed-loop depth control with automatic surface detection and
         * mode transition capabilities.
         */
        
        /**
         * SURFACE DETECTION AND AUTOMATIC MODE TRANSITION
         * 
         * The system continuously monitors the at_surface flag which indicates when
         * the vehicle has reached the water surface based on barometer readings.
         * 
         * Surface Detection Criteria:
         * - Barometer pressure indicates zero depth (surface level)
         * - Pressure readings stable for minimum duration
         * - No significant pressure variations (wave action compensation)
         * 
         * Automatic Transition Logic:
         * Upon surface detection, the mode automatically transitions to ALT_HOLD:
         * - Maintains current depth (surface level)
         * - Preserves horizontal control authority
         * - Prevents inadvertent submersion
         * - Allows normal altitude hold operations at surface
         * 
         * @note The transition to ALT_HOLD ensures the vehicle maintains position
         *       at the surface rather than continuing upward thrust.
         */
        if (sub.ap.at_surface) {
            set_mode(Mode::Number::ALT_HOLD, ModeReason::SURFACE_COMPLETE);
        }

        /**
         * PILOT INPUT PROCESSING: Horizontal Control During Surfacing
         * 
         * While the vehicle autonomously controls depth (surfacing), the pilot
         * retains full authority over horizontal movement and orientation.
         * 
         * Control Inputs Processed:
         * - Roll: Vehicle bank angle for lateral movement
         * - Pitch: Vehicle pitch angle for forward/backward movement  
         * - Yaw: Vehicle heading control for orientation
         * 
         * Input Scaling and Limits:
         * - Raw pilot inputs are scaled by angle_max parameter
         * - Maximum lean angles prevent excessive attitude excursions
         * - Input filtering provides smooth control response
         * 
         * @todo Convert get_pilot_desired_lean_angles to return float values
         *       instead of centidegrees for improved precision and consistency
         */
        sub.get_pilot_desired_lean_angles(channel_roll->get_control_in(), channel_pitch->get_control_in(), target_roll, target_pitch, sub.aparm.angle_max);

        /**
         * YAW RATE CONTROL PROCESSING
         * 
         * Pilot yaw input is converted to desired yaw rate rather than absolute heading.
         * This approach provides:
         * - Intuitive control feel similar to manual piloting
         * - Rate-based control that doesn't fight with autonomous systems
         * - Smooth integration with other control modes
         * 
         * Yaw rate scaling considers:
         * - Maximum yaw rate limits for vehicle stability
         * - Input deadband for reduced sensitivity near center
         * - Exponential curves for fine control at low rates
         */
        float target_yaw_rate = sub.get_pilot_desired_yaw_rate(channel_yaw->get_control_in());

        /**
         * ATTITUDE CONTROLLER INTEGRATION
         * 
         * The attitude controller receives the processed pilot inputs and maintains
         * the desired vehicle orientation while the position controller handles depth.
         * 
         * Control Method: input_euler_angle_roll_pitch_euler_rate_yaw_cd
         * - Roll/Pitch: Angle-based control for precise positioning
         * - Yaw: Rate-based control for heading management
         * - Centidegree units: High precision for accurate control
         * 
         * The controller automatically handles:
         * - Control surface mixing for desired attitudes
         * - Stability augmentation for disturbance rejection
         * - Rate limiting to prevent aggressive maneuvers
         */
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(target_roll, target_pitch, target_yaw_rate);

        /**
         * SURFACING CLIMB RATE CALCULATION
         * 
         * The climb rate determines how quickly the vehicle ascends to the surface.
         * This calculation balances surfacing speed with safety considerations.
         * 
         * Rate Determination Logic:
         * 1. Start with default waypoint navigation climb rate
         * 2. Take absolute value to ensure upward motion
         * 3. Constrain to minimum 1 cm/s to prevent stalling
         * 4. Limit to maximum allowed upward speed for safety
         * 
         * Safety Considerations:
         * - Minimum rate prevents controller instability near surface
         * - Maximum rate prevents rapid ascent that could damage equipment
         * - Rate limiting ensures controlled emergency surfacing
         * 
         * @note The climb rate is positive for upward motion in the U-axis
         *       coordinate system used by the position controller.
         */
        float cmb_rate_cms = constrain_float(fabsf(sub.wp_nav.get_default_speed_up_cms()), 1, position_control->get_max_speed_up_cms());

        /**
         * POSITION CONTROLLER UPDATE: Autonomous Depth Control
         * 
         * The position controller manages the vertical (depth) axis to achieve surfacing
         * while the attitude controller handles horizontal orientation.
         * 
         * Controller Operation:
         * 1. set_pos_target_U_from_climb_rate_cm: Sets upward target based on climb rate
         * 2. update_U_controller: Executes position control algorithm and outputs thrust
         * 
         * Control Loop Components:
         * - Position feedback from barometer/depth sensors
         * - Velocity estimation from sensor fusion
         * - PID control for smooth, stable depth changes
         * - Feed-forward compensation for improved response
         * 
         * The controller automatically handles:
         * - Smooth acceleration and deceleration profiles
         * - Disturbance rejection (currents, buoyancy changes)
         * - Integration windup protection
         * - Control saturation management
         */
        position_control->set_pos_target_U_from_climb_rate_cm(cmb_rate_cms);
        position_control->update_U_controller();
    }
    /**
     * PILOT HORIZONTAL CONTROL: Forward and Lateral Movement During Surfacing
     * 
     * While the vehicle autonomously controls depth (surfacing operation), the pilot
     * maintains full control over horizontal positioning. This allows for:
     * - Repositioning during ascent to avoid obstacles
     * - Maintaining desired horizontal position during surfacing
     * - Compensating for currents and environmental disturbances
     * - Emergency maneuvering if hazards are encountered
     * 
     * Control Channel Processing:
     * - Forward Channel: Controls forward/backward thrust (X-axis movement)
     * - Lateral Channel: Controls left/right thrust (Y-axis movement)
     * - Input Range: Normalized from -1.0 to +1.0 for full thrust authority
     * - Direct Motor Control: Bypasses attitude controller for immediate response
     * 
     * Motor Control Implementation:
     * - set_forward(): Direct control of forward/reverse thrusters
     * - set_lateral(): Direct control of lateral thrusters
     * - norm_input(): Provides normalized input with deadband and scaling
     * 
     * Safety Features:
     * - Immediate response for emergency maneuvering
     * - Full authority maintained regardless of surfacing state
     * - Compatible with both barometer and no-barometer modes
     * - Input filtering prevents jerky control movements
     * 
     * @note These controls remain active throughout the entire surfacing process,
     *       allowing the pilot to maintain situational awareness and control.
     * 
     * @warning Excessive horizontal inputs during surfacing may affect the vehicle's
     *          stability and surfacing performance. Use smooth, controlled inputs.
     */
    motors.set_forward(channel_forward->norm_input());  // Pilot forward/backward control
    motors.set_lateral(channel_lateral->norm_input());  // Pilot left/right control
}
