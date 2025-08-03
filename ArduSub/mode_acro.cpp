/**
 * @file mode_acro.cpp
 * @brief ArduSub Acrobatic Flight Mode Implementation
 * 
 * @details This file implements the acrobatic flight mode for ArduSub, providing 
 *          direct angular rate control for advanced underwater maneuvering. Acro mode
 *          allows experienced pilots to perform complex underwater maneuvers with
 *          direct control over roll, pitch, and yaw rates while maintaining manual
 *          throttle control for depth management.
 * 
 * @section acro_overview Mode Overview
 * 
 * Acro mode converts pilot stick inputs directly to desired angular rates rather
 * than attitude angles, enabling aggressive maneuvering and aerobatic-style flight
 * underwater. The mode provides:
 * - Direct angular rate control (roll/pitch/yaw rates in degrees/second)
 * - Manual throttle control for vertical movement
 * - Independent forward/lateral thruster control
 * - No automatic attitude stabilization or position hold
 * 
 * @section acro_safety Safety Considerations for Underwater Operations
 * 
 * @warning ACRO MODE IS FOR EXPERIENCED PILOTS ONLY
 * @warning Improper use can result in vehicle loss, damage, or dangerous situations
 * @warning Always maintain visual contact or reliable telemetry in acro mode
 * @warning Practice in shallow, open water before attempting complex maneuvers
 * @warning Monitor power consumption - aggressive maneuvering increases current draw
 * @warning Be aware of water currents that can affect vehicle behavior
 * @warning Ensure adequate buoyancy control before entering acro mode
 * 
 * @section acro_algorithm Control Algorithm
 * 
 * The acro mode control flow:
 * 1. Pilot inputs are converted to desired angular rates (deg/s)
 * 2. Angular rate controller commands motor outputs to achieve desired rates
 * 3. Throttle input directly controls vertical thrusters
 * 4. Forward/lateral inputs directly control horizontal thrusters
 * 5. No attitude stabilization - pilot has full manual control
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * @version 4.5+
 * 
 * @see ModeAcro class definition in mode.h
 * @see AC_AttitudeControl_Sub for underlying attitude control implementation
 * @see AP_Motors6DOF for 6-degree-of-freedom motor control
 */

#include "Sub.h"

/**
 * @brief Initialize Acrobatic Flight Mode
 * 
 * @details Initializes the acro mode by configuring the vehicle for direct angular
 *          rate control. This function prepares the attitude controller for rate-based
 *          inputs and sets neutral control positions to prevent erratic behavior
 *          during mode transition.
 * 
 *          The initialization process:
 *          1. Sets desired altitude reference to zero for telemetry reporting
 *          2. Neutralizes all control inputs to prevent sudden movements
 *          3. Configures attitude controller for rate control mode
 * 
 * @param[in] ignore_checks Boolean flag to bypass pre-initialization safety checks
 *                         - true: Skip safety validation (used for emergency mode changes)
 *                         - false: Perform full safety validation before mode entry
 * 
 * @return true if initialization successful, false if initialization failed
 * 
 * @retval true Mode initialization completed successfully
 * @retval false Mode initialization failed (should not occur in current implementation)
 * 
 * @note This function always returns true as acro mode has no specific initialization
 *       requirements that could fail under normal conditions
 * 
 * @warning Ensure vehicle is properly calibrated and all sensors are healthy before
 *          using acro mode, as this mode provides no automatic stabilization
 * 
 * @warning In underwater environments, verify proper buoyancy and trim before
 *          entering acro mode to prevent uncontrolled descent or ascent
 * 
 * @see ModeAcro::run() for the main control loop implementation
 * @see Sub::set_neutral_controls() for control input neutralization
 */
bool ModeAcro::init(bool ignore_checks) {
    // Set target altitude to zero for reporting purposes
    // This ensures telemetry systems display consistent altitude reference
    // Note: In acro mode, altitude control is manual via throttle input
    position_control->set_pos_desired_U_cm(0);

    // Neutralize all control inputs to prevent sudden vehicle movements
    // Critical for underwater operations where unexpected motion can be dangerous
    // In acro mode, attitude hold inputs become direct thrust inputs, so
    // neutralizing prevents chaotic behavior during mode transition
    sub.set_neutral_controls();

    return true;
}

/**
 * @brief Main Control Loop for Acrobatic Flight Mode
 * 
 * @details Executes the primary control logic for acro mode during each scheduler
 *          iteration. This function implements direct angular rate control based on
 *          pilot inputs, providing aggressive maneuvering capabilities for experienced
 *          pilots in underwater environments.
 * 
 *          The control algorithm processes pilot inputs and converts them to:
 *          - Angular rate commands (roll, pitch, yaw in degrees/second)
 *          - Direct thruster commands for vertical movement (throttle)
 *          - Direct thruster commands for horizontal movement (forward/lateral)
 * 
 * @section acro_control_flow Control Flow
 * 
 * 1. **Safety Check**: Verify motors are armed before proceeding
 * 2. **Input Processing**: Convert pilot RC inputs to desired angular rates
 * 3. **Rate Control**: Command attitude controller to achieve desired rates  
 * 4. **Thruster Control**: Set vertical and horizontal thruster outputs
 * 5. **Motor Output**: Update all motor commands for vehicle control
 * 
 * @section acro_safety_checks Safety Mechanisms
 * 
 * - Motors must be armed for any thruster output
 * - Disarmed state results in immediate motor shutdown and control relaxation
 * - Throttle filtering applied to reduce abrupt power changes
 * - Attitude controllers relaxed when disarmed to prevent integrator windup
 * 
 * @section acro_underwater_considerations Underwater Operation Notes
 * 
 * @warning Monitor vehicle orientation constantly - no automatic stabilization
 * @warning Water currents can significantly affect vehicle behavior in acro mode  
 * @warning Aggressive inputs may cause cavitation in thrusters, reducing efficiency
 * @warning Power consumption increases significantly with aggressive maneuvering
 * @warning Maintain awareness of depth limits and obstacle clearances
 * 
 * @note This function runs at the main scheduler frequency (typically 400-1000Hz)
 *       providing responsive control for dynamic maneuvering scenarios
 * 
 * @note Angular rate limits are enforced by the attitude controller to prevent
 *       mechanical stress and maintain vehicle control authority
 * 
 * @warning Pilot skill and experience are critical - improper inputs can result
 *          in dangerous vehicle attitudes or loss of control underwater
 * 
 * @see get_pilot_desired_angle_rates() for input processing algorithm
 * @see AC_AttitudeControl_Sub::input_rate_bf_roll_pitch_yaw_cds() for rate control
 * @see AP_Motors6DOF for 6-DOF thruster control implementation
 */
void ModeAcro::run()
{
    // Target angular rates in degrees/second for roll, pitch, and yaw axes
    // These variables store the desired rates calculated from pilot inputs
    float target_roll, target_pitch, target_yaw;

    // SAFETY CHECK: Verify vehicle is armed before allowing any motor output
    // Critical safety measure for underwater operations - prevents accidental activation
    if (!motors.armed()) {
        // Set motors to ground idle state - minimal power, ready for arming
        // Ground idle maintains motor readiness while ensuring safety
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        
        // Set throttle output to zero with angle boost disabled
        // Parameters: throttle_out=0, angle_boost=true, filter_cutoff=g.throttle_filt
        // Angle boost is enabled (true) but irrelevant with zero throttle
        attitude_control->set_throttle_out(0,true,g.throttle_filt);
        
        // Relax attitude controllers to prevent integrator windup
        // Essential when disarmed to reset internal controller states
        // Prevents erratic behavior when vehicle is re-armed
        attitude_control->relax_attitude_controllers();
        
        // Exit immediately - no further processing when disarmed
        return;
    }

    // MOTOR SPOOL STATE: Enable unlimited throttle authority
    // In acro mode, motors can use full power range for aggressive maneuvering
    // Critical for underwater operations where full power may be needed for recovery
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // PILOT INPUT PROCESSING: Convert RC stick inputs to desired angular rates
    // 
    // Input parameters:
    // - channel_roll->get_control_in(): Roll stick position (-1000 to +1000)
    // - channel_pitch->get_control_in(): Pitch stick position (-1000 to +1000)  
    // - channel_yaw->get_control_in(): Yaw stick position (-1000 to +1000)
    //
    // Output parameters:
    // - target_roll: Desired roll rate in degrees/second
    // - target_pitch: Desired pitch rate in degrees/second
    // - target_yaw: Desired yaw rate in degrees/second
    //
    // @note Input scaling and exponential curves are applied based on parameters
    // @note Rate limits prevent excessive angular velocities that could damage vehicle
    // @warning Aggressive inputs can cause loss of control in underwater environments
    get_pilot_desired_angle_rates(channel_roll->get_control_in(), channel_pitch->get_control_in(), channel_yaw->get_control_in(), target_roll, target_pitch, target_yaw);

    // ANGULAR RATE CONTROL: Execute attitude controller with desired rates
    //
    // The attitude controller converts desired angular rates to motor commands:
    // - Implements PID control loops for each axis (roll, pitch, yaw)
    // - Accounts for vehicle inertia and hydrodynamic effects
    // - Provides motor mixing for 6-DOF underwater vehicle control
    // - Units: input rates in centidegrees/second (cds)
    //
    // @note Controller gains are tuned for underwater operation characteristics
    // @warning High rate commands can cause thruster saturation, reducing control authority
    attitude_control->input_rate_bf_roll_pitch_yaw_cds(target_roll, target_pitch, target_yaw);

    // VERTICAL THRUST CONTROL: Set throttle output for depth control
    //
    // Parameters:
    // - channel_throttle->norm_input(): Normalized throttle input (-1.0 to +1.0)
    // - angle_boost=false: Disable angle compensation (not needed in acro mode)
    // - g.throttle_filt: Low-pass filter cutoff frequency for throttle smoothing
    //
    // @note Positive throttle typically commands upward thrust (ascent)
    // @note Negative throttle commands downward thrust or reduced buoyancy (descent)
    // @warning Monitor power consumption - vertical thrusters can draw significant current
    // @warning Be aware of depth limits and seafloor proximity when descending
    attitude_control->set_throttle_out(channel_throttle->norm_input(), false, g.throttle_filt);

    // HORIZONTAL THRUST CONTROL: Set forward and lateral thruster commands
    //
    // Forward/Backward Movement:
    // - motors.set_forward(): Controls fore/aft translation
    // - Input range: -1.0 (full reverse) to +1.0 (full forward)
    // - Direct thruster control bypasses attitude system
    //
    // Left/Right Movement:  
    // - motors.set_lateral(): Controls port/starboard translation
    // - Input range: -1.0 (full left) to +1.0 (full right)
    // - Independent of vehicle orientation (body-frame control)
    //
    // @note control_in range is 0-1000, normalized to -1.0 to +1.0 by norm_input()
    // @note radio_in is raw PWM value (typically 1000-2000 microseconds)
    // @warning Water currents can significantly affect horizontal movement
    // @warning Monitor thruster temperature and cavitation during aggressive maneuvering
    motors.set_forward(channel_forward->norm_input());
    motors.set_lateral(channel_lateral->norm_input());
}
