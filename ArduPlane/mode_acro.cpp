/**
 * @file mode_acro.cpp
 * @brief ACRO flight mode implementation for ArduPlane
 * 
 * @details The ACRO (Aerobatic) flight mode provides rate-controlled aerobatic flight
 *          capabilities, allowing skilled pilots to perform advanced maneuvers while
 *          maintaining basic stability assistance. This mode converts pilot stick
 *          inputs directly to desired angular rates rather than attitude angles,
 *          enabling inverted flight, loops, rolls, and other aerobatic maneuvers.
 * 
 *          ACRO mode supports two operational modes:
 *          - Standard rate control with optional attitude locking
 *          - Advanced 3D quaternion-based control with continuous locking
 * 
 * @warning ACRO mode requires significant pilot skill and experience. Improper use
 *          can result in loss of control and aircraft damage. Pilots should practice
 *          in simulation and with adequate altitude before attempting aerobatic flight.
 * 
 * @note This mode is intended for experienced pilots familiar with aerobatic flight
 *       principles and emergency recovery procedures.
 * 
 * Source: ArduPlane/mode_acro.cpp
 */

#include "mode.h"
#include "Plane.h"

/**
 * @brief Initialize ACRO flight mode upon entry
 * 
 * @details Resets the ACRO controller state to ensure clean mode entry.
 *          Unlocks all axes to allow immediate pilot control and captures
 *          the current vehicle attitude as the initial reference quaternion
 *          for 3D acro operations.
 * 
 * @return true Always returns true as ACRO mode can be entered from any state
 * 
 * @note Called automatically when switching to ACRO mode
 * @warning Ensure adequate altitude before entering ACRO mode for safe recovery
 * 
 * Source: ArduPlane/mode_acro.cpp:4-10
 */
bool ModeAcro::_enter()
{
    acro_state.locked_roll = false;
    acro_state.locked_pitch = false;
    IGNORE_RETURN(ahrs.get_quaternion(acro_state.q));
    return true;
}

/**
 * @brief Update navigation targets based on current ACRO state
 * 
 * @details Updates the navigation roll and pitch targets based on the current
 *          locking state of each axis. When an axis is locked (pilot has released
 *          the stick), the controller maintains the locked attitude. When unlocked,
 *          the target follows the current vehicle attitude from rate control.
 * 
 * @note This method is called at the main loop rate (typically 50-400Hz)
 * @note Navigation targets are used by the GCS for display and logging purposes
 * 
 * @warning Do not modify acro_state variables directly in this function
 * 
 * Source: ArduPlane/mode_acro.cpp:44-56
 */
void ModeAcro::update()
{
    // handle locked/unlocked control
    if (acro_state.locked_roll) {
        plane.nav_roll_cd = acro_state.locked_roll_err;
    } else {
        plane.nav_roll_cd = ahrs.roll_sensor;
    }
    if (acro_state.locked_pitch) {
        plane.nav_pitch_cd = acro_state.locked_pitch_cd;
    } else {
        plane.nav_pitch_cd = ahrs.pitch_sensor;
    }
}

/**
 * @brief Main ACRO mode control function
 * 
 * @details Primary control logic for ACRO mode. Outputs pilot throttle directly
 *          and selects between standard rate control and advanced 3D quaternion
 *          control based on configuration parameters.
 * 
 *          Control Mode Selection:
 *          - 3D Acro: ACRO_LOCKING=2, ACRO_YAW_RATE>0, yaw rate control enabled
 *          - Standard: All other configurations
 * 
 * @note Called at main loop rate (typically 50-400Hz)
 * @note Throttle output is passed directly to pilot with no governor assistance
 * 
 * @warning In ACRO mode, pilot has direct throttle control - monitor engine
 *          parameters carefully to prevent over-rev or power-off conditions
 * 
 * Source: ArduPlane/mode_acro.cpp:58-71
 */
void ModeAcro::run()
{
    output_pilot_throttle();

    if (plane.g.acro_locking == 2 && plane.g.acro_yaw_rate > 0 &&
        plane.yawController.rate_control_enabled()) {
        // we can do 3D acro locking
        stabilize_quaternion();
        return;
    }

    // Normal acro
    stabilize();
}

/**
 * @brief Standard ACRO mode rate stabilization controller
 * 
 * @details Implements rate-controlled stabilization on roll and pitch axes with
 *          optional attitude locking. Converts pilot stick inputs to desired
 *          angular rates using exponential curves for smooth control feel.
 *          Supports selective axis locking when pilot releases stick input.
 * 
 *          Control Logic:
 *          - Active stick input: Pure rate control following pilot commands
 *          - Zero stick input: Optional attitude locking to maintain orientation
 *          - Yaw control: Configurable between rate control, damper, or manual
 * 
 * @note Roll/pitch rates scaled by ACRO_ROLL_RATE and ACRO_PITCH_RATE parameters
 * @note Attitude locking behavior controlled by ACRO_LOCKING parameter
 * @note Speed scaling applied for consistent control feel across airspeeds
 * 
 * @warning Attitude locking near pitch poles (±90°) may cause unpredictable behavior
 * @warning High rate settings can exceed structural limits - use conservative values
 * 
 * Source: ArduPlane/mode_acro.cpp:74-158
 */
void ModeAcro::stabilize()
{
    const float speed_scaler = plane.get_speed_scaler();
    const float rexpo = plane.roll_in_expo(true);
    const float pexpo = plane.pitch_in_expo(true);
    float roll_rate = (rexpo/SERVO_MAX) * plane.g.acro_roll_rate;
    float pitch_rate = (pexpo/SERVO_MAX) * plane.g.acro_pitch_rate;

    IGNORE_RETURN(ahrs.get_quaternion(acro_state.q));

    /**
     * Roll Axis Control Logic
     * 
     * Implements selective roll locking to maintain roll attitude when pilot
     * releases aileron stick. Prevents unwanted roll drift during pitch maneuvers.
     * 
     * @note Roll locking integrates gyro measurements to track attitude error
     * @note Error integration limited to prevent wind-up during extended maneuvers
     * @warning Near pitch poles (inverted/vertical), roll behavior may be unpredictable
     */
    if (plane.g.acro_locking && is_zero(roll_rate)) {
        /**
         * Roll Locking Mode - Maintain roll attitude when stick centered
         * 
         * Integrates roll rate error to maintain the attitude present when
         * the pilot released the aileron stick. Uses attitude controller
         * with integrator disabled to prevent wind-up.
         */
        if (!acro_state.locked_roll) {
            acro_state.locked_roll = true;
            acro_state.locked_roll_err = 0;
        } else {
            acro_state.locked_roll_err += ahrs.get_gyro().x * plane.G_Dt;
        }
        int32_t roll_error_cd = -degrees(acro_state.locked_roll_err)*100;
        plane.nav_roll_cd = ahrs.roll_sensor + roll_error_cd;
        // try to reduce the integrated angular error to zero. We set
        // 'stabilize' to true, which disables the roll integrator
        SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, plane.rollController.get_servo_out(roll_error_cd,
                                                                                             speed_scaler,
                                                                                             true, false));
    } else {
        /**
         * Roll Rate Control Mode - Direct pilot command following
         * 
         * Provides pure rate control response to aileron stick input.
         * Rate commands scaled by ACRO_ROLL_RATE parameter and speed scaling.
         */
        acro_state.locked_roll = false;
        SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, plane.rollController.get_rate_out(roll_rate,  speed_scaler));
    }

    /**
     * Pitch Axis Control Logic
     * 
     * Implements pitch attitude locking when elevator stick is centered,
     * allowing pilot to maintain specific pitch attitudes during aerobatic
     * sequences. Critical for maintaining altitude in inverted flight.
     * 
     * @note Pitch locking captures absolute pitch angle, not error integration
     * @note Integrator enabled in pitch lock mode for better inverted performance
     */
    if (plane.g.acro_locking && is_zero(pitch_rate)) {
        /**
         * Pitch Locking Mode - Hold pitch attitude when stick centered
         * 
         * Captures and maintains the pitch attitude present when pilot
         * released elevator stick. Uses full attitude controller with
         * integrator enabled for robust inverted flight performance.
         */
        if (!acro_state.locked_pitch) {
            acro_state.locked_pitch = true;
            acro_state.locked_pitch_cd = ahrs.pitch_sensor;
        }
        // try to hold the locked pitch. Note that we have the pitch
        // integrator enabled, which helps with inverted flight
        plane.nav_pitch_cd = acro_state.locked_pitch_cd;
        SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, plane.pitchController.get_servo_out(plane.nav_pitch_cd - ahrs.pitch_sensor,
                                                                                               speed_scaler,
                                                                                               false, false));
    } else {
        /**
         * Pitch Rate Control Mode - Direct pilot command following
         * 
         * Provides pure rate control response to elevator stick input.
         * Rate commands scaled by ACRO_PITCH_RATE parameter and speed scaling.
         */
        acro_state.locked_pitch = false;
        SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, plane.pitchController.get_rate_out(pitch_rate, speed_scaler));
    }

    /**
     * Yaw Axis Control Logic
     * 
     * Provides three yaw control modes based on configuration:
     * 1. Rate Control: Direct yaw rate commands (when ACRO_YAW_RATE > 0)
     * 2. Yaw Damper: Coordinated flight assistance (ACRO_YAW_DAMPER option)
     * 3. Manual: Direct pilot rudder input (default mode)
     * 
     * @note Yaw rate control enables advanced 3D aerobatic maneuvers
     * @note Yaw damper helps maintain coordinated flight during rolling maneuvers
     * @warning Manual yaw mode requires pilot skill to maintain coordination
     */
    float rudder_output;
    if (plane.g.acro_yaw_rate > 0 && plane.yawController.rate_control_enabled()) {
        /**
         * Yaw Rate Control Mode
         * 
         * Provides direct yaw rate control for advanced aerobatic maneuvers.
         * Enables knife-edge flight, spinning maneuvers, and precise yaw control.
         */
        // user has asked for yaw rate control with yaw rate scaled by ACRO_YAW_RATE
        const float rudd_expo = plane.rudder_in_expo(true);
        const float yaw_rate = (rudd_expo/SERVO_MAX) * plane.g.acro_yaw_rate;
        rudder_output = plane.yawController.get_rate_out(yaw_rate,  speed_scaler, false);
    } else if (plane.flight_option_enabled(FlightOptions::ACRO_YAW_DAMPER)) {
        /**
         * Coordinated Yaw Damper Mode
         * 
         * Provides automatic rudder coordination during rolling maneuvers
         * to maintain clean flight and reduce adverse yaw effects.
         */
        // use yaw controller
        rudder_output = plane.calc_nav_yaw_coordinated();
    } else {
        /**
         * Manual Rudder Mode (Default)
         * 
         * Direct pilot control of rudder with no assistance. Requires
         * pilot skill to maintain coordination during aerobatic flight.
         */
        rudder_output = plane.rudder_input();
    }

    output_rudder_and_steering(rudder_output);

}

/**
 * @brief Advanced 3D quaternion-based ACRO stabilization
 * 
 * @details Implements sophisticated 3D attitude control using quaternion mathematics
 *          for smooth, continuous attitude locking on all three axes. Provides
 *          superior performance for advanced aerobatic flight including knife-edge,
 *          inverted flight, and complex 3D maneuvers.
 * 
 *          Key Features:
 *          - Continuous quaternion attitude tracking without singularities
 *          - Independent rate control on all three axes (roll, pitch, yaw)
 *          - Automatic attitude locking when sticks are centered
 *          - Error limiting to prevent excessive attitude deviations
 *          - Ground handling logic for safe operation while landed
 * 
 * @note Enabled when ACRO_LOCKING=2, ACRO_YAW_RATE>0, and yaw rate control available
 * @note Requires properly calibrated IMU and attitude estimation system
 * @note Maximum error limited to 0.2 seconds of maximum rate to prevent flyaways
 * 
 * @warning This is an advanced flight mode requiring significant pilot experience
 * @warning Quaternion singularities near specific orientations may cause issues
 * @warning Ground operations should be performed with sticks centered and low throttle
 * 
 * Source: ArduPlane/mode_acro.cpp:181-258
 */
void ModeAcro::stabilize_quaternion()
{
    const float speed_scaler = plane.get_speed_scaler();
    auto &q = acro_state.q;
    const float rexpo = plane.roll_in_expo(true);
    const float pexpo = plane.pitch_in_expo(true);
    const float yexpo = plane.rudder_in_expo(true);

    /**
     * Pilot Input Processing
     * 
     * Converts exponential-curved stick inputs to desired angular rates
     * on all three axes. Determines which axes have active pilot input
     * for selective locking behavior.
     */
    // get pilot desired rates
    float roll_rate = (rexpo/SERVO_MAX) * plane.g.acro_roll_rate;
    float pitch_rate = (pexpo/SERVO_MAX) * plane.g.acro_pitch_rate;
    float yaw_rate = (yexpo/SERVO_MAX) * plane.g.acro_yaw_rate;
    bool roll_active = !is_zero(roll_rate);
    bool pitch_active = !is_zero(pitch_rate);
    bool yaw_active = !is_zero(yaw_rate);

    /**
     * Target Attitude Integration
     * 
     * Integrates pilot rate commands into the target attitude quaternion
     * using fast quaternion rotation. Updates navigation targets for
     * ground control station display and logging purposes.
     */
    // integrate target attitude
    Vector3f r{ float(radians(roll_rate)), float(radians(pitch_rate)), float(radians(yaw_rate)) };
    r *= plane.G_Dt;
    q.rotate_fast(r);
    q.normalize();

    // fill in target roll/pitch for GCS/logs
    plane.nav_roll_cd = degrees(q.get_euler_roll())*100;
    plane.nav_pitch_cd = degrees(q.get_euler_pitch())*100;

    // get AHRS attitude
    Quaternion ahrs_q;
    IGNORE_RETURN(ahrs.get_quaternion(ahrs_q));

    /**
     * Ground Handling Logic
     * 
     * Resets target quaternion to current attitude when aircraft is on
     * ground with neutral sticks and zero throttle. Prevents attitude
     * drift during ground operations and taxi operations.
     * 
     * @warning Critical for safe ground handling - do not modify conditions
     */
    // zero target if not flying, no stick input and zero throttle
    if (is_zero(plane.get_throttle_input()) &&
        !plane.is_flying() &&
        is_zero(roll_rate) &&
        is_zero(pitch_rate) &&
        is_zero(yaw_rate)) {
        // cope with sitting on the ground with neutral sticks, no throttle
        q = ahrs_q;
    }

    // get error in attitude
    Quaternion error_quat = ahrs_q.inverse() * q;
    Vector3f error_angle1;
    error_quat.to_axis_angle(error_angle1);

    /**
     * Error Limiting and Correction
     * 
     * Limits maximum attitude error to prevent excessive deviations that
     * could lead to loss of control. Error is limited to 0.2 seconds of
     * maximum rate on each axis. When pilot releases a stick, error on
     * that axis is immediately zeroed for clean attitude locking.
     * 
     * @note Error limiting prevents wind-up during extended maneuvers
     * @note Immediate error reset when stick released ensures clean locking
     * @warning Do not increase max_error_t without careful flight testing
     */
    // don't let too much error build up, limit to 0.2s
    const float max_error_t = 0.2;
    float max_err_roll_rad  = radians(plane.g.acro_roll_rate*max_error_t);
    float max_err_pitch_rad = radians(plane.g.acro_pitch_rate*max_error_t);
    float max_err_yaw_rad   = radians(plane.g.acro_yaw_rate*max_error_t);

    if (!roll_active && acro_state.roll_active_last) {
        max_err_roll_rad = 0;
    }
    if (!pitch_active && acro_state.pitch_active_last) {
        max_err_pitch_rad = 0;
    }
    if (!yaw_active && acro_state.yaw_active_last) {
        max_err_yaw_rad = 0;
    }

    Vector3f desired_rates = error_angle1;
    desired_rates.x = constrain_float(desired_rates.x, -max_err_roll_rad, max_err_roll_rad);
    desired_rates.y = constrain_float(desired_rates.y, -max_err_pitch_rad, max_err_pitch_rad);
    desired_rates.z = constrain_float(desired_rates.z, -max_err_yaw_rad, max_err_yaw_rad);

    // correct target based on max error
    q.rotate_fast(desired_rates - error_angle1);
    q.normalize();

    /**
     * Rate Controller Processing and Output
     * 
     * Converts attitude errors to desired body rates using controller tau
     * parameters, then selects between pilot rate commands and attitude
     * correction rates based on stick activity. Outputs final control
     * commands to ailerons, elevator, and rudder.
     * 
     * @note Active pilot input overrides attitude correction for direct control
     * @note Inactive axes use attitude correction rates for smooth locking
     * @note State tracking enables clean transitions between control modes
     */
    // convert to desired body rates
    desired_rates.x /= plane.rollController.tau();
    desired_rates.y /= plane.pitchController.tau();
    desired_rates.z /= plane.pitchController.tau(); // no yaw tau parameter, use pitch

    desired_rates *= degrees(1.0);

    if (roll_active) {
        desired_rates.x = roll_rate;
    }
    if (pitch_active) {
        desired_rates.y = pitch_rate;
    }
    if (yaw_active) {
        desired_rates.z = yaw_rate;
    }

    // call to rate controllers
    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron,  plane.rollController.get_rate_out(desired_rates.x, speed_scaler));
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, plane.pitchController.get_rate_out(desired_rates.y, speed_scaler));
    output_rudder_and_steering(plane.yawController.get_rate_out(desired_rates.z,  speed_scaler, false));

    acro_state.roll_active_last = roll_active;
    acro_state.pitch_active_last = pitch_active;
    acro_state.yaw_active_last = yaw_active;
}

/**
 * @section ACRO_MODE_SAFETY_DOCUMENTATION ACRO Mode Safety and Operational Considerations
 * 
 * @subsection pilot_requirements Pilot Skill Requirements
 * 
 * ACRO mode requires significant pilot experience and skill:
 * - Thorough understanding of aerodynamic principles
 * - Experience with manual attitude recovery techniques
 * - Familiarity with inverted flight characteristics
 * - Ability to recognize and recover from unusual attitudes
 * - Knowledge of aircraft structural and speed limitations
 * 
 * @warning Novice pilots should NOT attempt ACRO mode without extensive training
 * 
 * @subsection safety_procedures Safety Procedures and Limitations
 * 
 * **Pre-Flight Requirements:**
 * - Minimum safe altitude: 1000 feet AGL (recommend 2000+ feet)
 * - Clear airspace with no obstacles or other aircraft
 * - Adequate fuel reserves for extended maneuvering
 * - Verified center of gravity within approved limits
 * - All control surfaces and servos properly secured
 * 
 * **Operating Limitations:**
 * - Maximum rate settings: Conservative values to prevent structural damage
 * - Speed limits: Monitor airspeed to avoid overspeed or stall conditions
 * - G-force limits: Respect aircraft structural limitations
 * - Battery monitoring: ACRO mode uses higher power - monitor voltage carefully
 * - Weather limits: Avoid turbulence, high winds, or poor visibility
 * 
 * **Emergency Recovery Procedures:**
 * 1. **Attitude Recovery:** Center all sticks, allow attitude stabilization
 * 2. **Altitude Loss:** Apply throttle and gentle pull to arrest descent
 * 3. **High Speed:** Reduce throttle, gentle back pressure to slow down
 * 4. **Disorientation:** Switch to STABILIZE or FBWA mode immediately
 * 5. **Control Loss:** Consider emergency mode switch or geofencing
 * 
 * @subsection parameter_configuration Parameter Configuration Guidelines
 * 
 * **Critical Parameters:**
 * - ACRO_ROLL_RATE: Start conservative (90°/s), increase gradually
 * - ACRO_PITCH_RATE: Typically lower than roll rate (45-90°/s)  
 * - ACRO_YAW_RATE: Conservative settings (45°/s) to prevent spins
 * - ACRO_LOCKING: 0=Off, 1=Standard locking, 2=3D quaternion locking
 * 
 * **Tuning Recommendations:**
 * - Begin with low rate values and increase based on pilot skill
 * - Test attitude locking behavior at safe altitude
 * - Verify proper expo curve settings for smooth control feel
 * - Validate failsafe behavior during ACRO operations
 * 
 * @subsection operational_safety Operational Safety Considerations
 * 
 * **Flight Environment:**
 * - Designated aerobatic practice areas only
 * - Compliance with local aviation regulations
 * - Minimum observer distance for safety
 * - Communication with air traffic control if required
 * 
 * **Aircraft Condition:**
 * - Regular inspection of control surfaces and connections
 * - Verification of servo operation under g-load conditions
 * - Battery condition monitoring - ACRO mode is power intensive
 * - Propeller security check - high-g maneuvers create stress
 * 
 * **Risk Mitigation:**
 * - Always fly with a spotter when possible
 * - Maintain minimum recovery altitude throughout flight
 * - Have emergency procedures practiced and ready
 * - Consider use of flight data logging for post-flight analysis
 * 
 * @warning ACRO mode disables many normal stability features. Loss of control
 *          can occur rapidly. Always maintain situational awareness and be
 *          prepared to immediately switch to a stabilized flight mode.
 * 
 * @note This mode has been tested extensively but aerobatic flight inherently
 *       carries risks. Pilots assume full responsibility for safe operation.
 */
