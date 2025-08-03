/**
 * @file VTOL_Assist.cpp
 * @brief VTOL assistance system for hybrid fixed-wing/multicopter aircraft
 * 
 * @details This module provides automatic VTOL motor assistance for fixed-wing aircraft
 *          equipped with quadplane capabilities. The system monitors flight conditions
 *          and automatically engages vertical lift motors to assist with:
 *          - Low airspeed situations where fixed-wing control may be inadequate
 *          - Excessive attitude errors beyond normal flight envelope
 *          - Low altitude conditions requiring additional lift assistance
 *          - Recovery from unusual attitudes including spin conditions
 * 
 *          The assist system uses hysteresis algorithms to prevent rapid switching
 *          and integrates seamlessly with the QuadPlane transition management system.
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * 
 * @note This code is safety-critical and affects aircraft flight characteristics.
 *       All modifications must be thoroughly tested in simulation before flight.
 * 
 * @warning VTOL assist can significantly alter aircraft handling. Pilots must
 *          understand assist behavior and maintain ability to override through
 *          manual control inputs or assist disable switches.
 */

#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

// ============================================================================
// ASSISTANCE HYSTERESIS HELPERS
// ============================================================================

/**
 * @brief Reset hysteresis state to inactive condition
 * 
 * @details Clears all timing state and deactivates the hysteresis output.
 *          Called when assist conditions are no longer met or system is reset.
 * 
 * @note This function ensures clean state transitions and prevents
 *       lingering activation states that could cause unexpected behavior.
 */
void VTOL_Assist::Assist_Hysteresis::reset()
{
    start_ms = 0;
    last_ms = 0;
    active = false;
}

/**
 * @brief Update hysteresis state with trigger condition and timing logic
 * 
 * @details Implements time-based hysteresis to prevent rapid switching between
 *          assist states. The algorithm requires the trigger condition to be
 *          continuously true for the trigger delay period before activation,
 *          and continuously false for the clear delay period before deactivation.
 * 
 * @param[in] trigger       Current trigger condition state
 * @param[in] now_ms        Current system time in milliseconds
 * @param[in] trigger_delay_ms Time trigger must be true before activation (ms)
 * @param[in] clear_delay_ms   Time trigger must be false before deactivation (ms)
 * 
 * @return true on first activation (rising edge), false otherwise
 * 
 * @note The clear delay is typically 2x the trigger delay to provide
 *       additional stability against oscillation
 * 
 * @warning Excessive trigger delays may cause delayed response to emergency
 *          conditions. Typical values are 0.5-2.0 seconds for most assist types.
 */
bool VTOL_Assist::Assist_Hysteresis::update(const bool trigger, const uint32_t &now_ms, const uint32_t &trigger_delay_ms, const uint32_t &clear_delay_ms)
{
    bool ret = false;

    if (trigger) {
        // Update last trigger time for clear delay calculation
        last_ms = now_ms;
        
        // Initialize start time on first trigger
        if (start_ms == 0) {
            start_ms = now_ms;
        }
        
        // Check if trigger delay has elapsed
        if ((now_ms - start_ms) > trigger_delay_ms) {
            // Trigger delay has elapsed - activate assist
            if (!active) {
                // Return true on first activation (rising edge detection)
                ret = true;
            }
            active = true;
        }

    } else if (active) {
        // Trigger condition false but assist still active
        // Check if sufficient time has passed since last trigger
        if ((last_ms == 0) || ((now_ms - last_ms) > clear_delay_ms)) {
            // Clear delay passed - deactivate assist
            reset();
        }

    } else {
        // Not triggered and not active - ensure clean state
        reset();
    }

    return ret;
}

// ============================================================================
// MAIN VTOL ASSIST FUNCTIONS
// ============================================================================

/**
 * @brief Reset all VTOL assist states to inactive condition
 * 
 * @details Disables all active assist modes and clears their associated state.
 *          Called when assist is no longer needed, aircraft is disarmed, or
 *          during mode transitions that should clear assist history.
 * 
 * @note This function provides a clean state reset for all assist types:
 *       - Force assist (manual override)
 *       - Speed assist (low airspeed protection)
 *       - Angle assist (attitude error recovery)
 *       - Altitude assist (low altitude protection)
 * 
 * @warning Calling this function will immediately disable all active assists.
 *          Ensure this is called only when safe to do so.
 */
void VTOL_Assist::reset()
{
    force_assist = false;           // Disable manual force assist
    speed_assist = false;           // Disable airspeed assist
    angle_error.reset();           // Clear attitude error hysteresis
    alt_error.reset();             // Clear altitude error hysteresis
}

/**
 * @brief Determine if VTOL assistance should be provided based on flight conditions
 * 
 * @details This is the main decision function for VTOL assist activation. It evaluates
 *          multiple flight parameters and safety conditions to determine if vertical
 *          lift motors should be engaged to assist fixed-wing flight. The function
 *          implements a comprehensive safety framework with multiple assist types:
 * 
 *          - Speed Assist: Activates when airspeed falls below threshold
 *          - Altitude Assist: Activates when aircraft is too close to ground
 *          - Angle Assist: Activates when attitude errors exceed limits
 *          - Force Assist: Manual pilot/GCS override of assist system
 * 
 * @param[in] aspeed        Current airspeed in m/s (from pitot tube or synthetic)
 * @param[in] have_airspeed True if airspeed sensor data is available and valid
 * 
 * @return true if VTOL assistance should be active, false otherwise
 * 
 * @note This function is called at main loop rate (typically 400Hz) and must
 *       execute efficiently. All assist decisions use hysteresis to prevent
 *       rapid switching that could destabilize the aircraft.
 * 
 * @warning Changes to this function can significantly affect flight safety.
 *          All modifications must be validated through extensive SITL testing
 *          and careful real-world flight testing with experienced pilots.
 * 
 * @warning Assist activation can override pilot control inputs in certain
 *          situations. Pilots must understand when assist is active and
 *          maintain the ability to disable it via RC switch or mode change.
 */
bool VTOL_Assist::should_assist(float aspeed, bool have_airspeed)
{
    // ========================================================================
    // SAFETY INTERLOCKS - Conditions that prevent any assist activation
    // ========================================================================
    
    if (!plane.arming.is_armed_and_safety_off() || (state == STATE::ASSIST_DISABLED) || quadplane.tailsitter.is_control_surface_tailsitter()) {
        // Safety interlock: Disarmed, disabled by aux switch, or control surface tailsitter
        // Control surface tailsitters use the same motors for forward flight and hover
        reset();
        return false;
    }

    if (!quadplane.tailsitter.enabled() && !( (plane.control_mode->does_auto_throttle() && !plane.throttle_suppressed)
                                                                      || is_positive(plane.get_throttle_input()) 
                                                                      || plane.is_flying() ) ) {
        // Safety interlock: Ensure safe conditions for VTOL motor activation
        // Not in a flight mode and condition where it would be safe to turn on vertical lift motors
        // This prevents assist activation during ground operations or when throttle is cut
        // Skip this check for tailsitters because forward and vertical motors are the same
        // and are controlled directly by throttle input unlike other quadplanes
        reset();
        return false;
    }

    if (plane.flare_mode != Plane::FlareMode::FLARE_DISABLED) {
        // Safety interlock: Never activate assist during fixed-wing landing flare
        // Flare mode requires precise fixed-wing control authority and VTOL assist
        // could interfere with the delicate landing sequence
        reset();
        return false;
    }

    // ========================================================================
    // FORCE ASSIST - Manual override by pilot or ground control station
    // ========================================================================
    
    force_assist = state == STATE::FORCE_ENABLED;

    if (speed <= 0) {
        // Speed threshold set to 0 disables all automatic assist checks
        // This allows force assist only mode where pilot/GCS has complete control
        // Used for testing or when automatic assists are not desired
        speed_assist = false;
        alt_error.reset();
        angle_error.reset();
        return force_assist;
    }

    // ========================================================================
    // SPEED ASSIST - Low airspeed protection
    // ========================================================================
    
    /**
     * Speed assist algorithm:
     * - Activates when airspeed falls below Q_ASSIST_SPEED parameter
     * - Provides additional lift to maintain controlled flight at low speeds
     * - Critical for preventing stalls during slow flight or high angle of attack
     * - Respects DISABLE_SYNTHETIC_AIRSPEED_ASSIST option for real sensor requirement
     */
    speed_assist = (have_airspeed && aspeed < speed) && 
       (!quadplane.option_is_set(QuadPlane::OPTION::DISABLE_SYNTHETIC_AIRSPEED_ASSIST) || plane.ahrs.using_airspeed_sensor());

    // ========================================================================
    // TIMING SETUP - Hysteresis delays for all assist types
    // ========================================================================
    
    const uint32_t now_ms = AP_HAL::millis();
    const uint32_t tigger_delay_ms = delay * 1000;      // Q_ASSIST_DELAY parameter in seconds -> ms
    const uint32_t clear_delay_ms = tigger_delay_ms * 2; // Clear delay is 2x trigger delay for stability

    // ========================================================================
    // ALTITUDE ASSIST - Low altitude protection 
    // ========================================================================
    
    /**
     * Altitude assist algorithm:
     * - Monitors height above ground using rangefinder or terrain database
     * - Activates when aircraft descends below Q_ASSIST_ALT parameter
     * - Provides additional lift to prevent ground contact
     * - Critical for terrain following and low-altitude operations
     * - Uses hysteresis to prevent oscillation near the threshold
     */
    if (alt <= 0) {
        // Altitude assist disabled (parameter set to 0)
        alt_error.reset();

    } else {
        // Get current height above ground for assist calculations
        const float height_above_ground = plane.relative_ground_altitude(RangeFinderUse::ASSIST);
        
        // Update altitude assist hysteresis and check for first activation
        if (alt_error.update(height_above_ground < alt, now_ms, tigger_delay_ms, clear_delay_ms)) {
            // Log altitude assist activation with current height
            gcs().send_text(MAV_SEVERITY_WARNING, "Alt assist %.1fm", height_above_ground);
        }
    }

    // ========================================================================
    // ANGLE ASSIST - Attitude error recovery assistance
    // ========================================================================
    
    if (angle <= 0) {
        // Angle assist disabled (parameter set to 0)
        angle_error.reset();

    } else {
        /**
         * Angle assist algorithm:
         * - Monitors aircraft attitude relative to commanded attitude and flight envelope
         * - Activates when attitude errors exceed Q_ASSIST_ANGLE parameter
         * - Provides additional control authority for attitude recovery
         * - Critical for preventing loss of control in turbulence or control surface failures
         * - Uses dual condition check: envelope limits AND tracking error
         * 
         * The assist triggers when BOTH conditions are met:
         * 1. Aircraft attitude is outside normal flight envelope limits
         * 2. Attitude error relative to commanded attitude exceeds threshold
         * 
         * This prevents false triggers during normal aggressive maneuvering
         * while ensuring assist activates for genuine control problems.
         */
        
        // Get current aircraft attitude from AHRS
        const auto ahrs_roll_deg = plane.ahrs.get_roll_deg();
        const auto ahrs_pitch_deg = plane.ahrs.get_pitch_deg();
        
        // Allow small margin beyond configured flight envelope limits
        constexpr float allowed_envelope_error_deg = 5.0;
        
        // Check if aircraft attitude is within normal flight envelope
        const bool inside_envelope =
            (fabsf(ahrs_roll_deg) <= (plane.aparm.roll_limit + allowed_envelope_error_deg)) &&
            (ahrs_pitch_deg < (plane.aparm.pitch_limit_max + allowed_envelope_error_deg)) &&
            (ahrs_pitch_deg > (plane.aparm.pitch_limit_min - allowed_envelope_error_deg));

        // Check if attitude error relative to commanded attitude is acceptable
        const bool inside_angle_error =
            (fabsf(ahrs_roll_deg - plane.nav_roll_cd*0.01) < angle) &&
            (fabsf(ahrs_pitch_deg - plane.nav_pitch_cd*0.01) < angle);

        // Trigger assist when outside envelope AND tracking error is excessive
        // This dual condition prevents false triggers during normal maneuvering
        if (angle_error.update(!inside_envelope && !inside_angle_error, now_ms, tigger_delay_ms, clear_delay_ms)) {
            // Log angle assist activation with current attitude values
            gcs().send_text(MAV_SEVERITY_WARNING, "Angle assist r=%d p=%d",
                            (int)ahrs_roll_deg,
                            (int)ahrs_pitch_deg);
        }
    }

    // ========================================================================
    // FINAL ASSIST DECISION
    // ========================================================================
    
    /**
     * Return true if any assist condition is active:
     * - force_assist: Manual override by pilot/GCS
     * - speed_assist: Airspeed below threshold (no hysteresis)
     * - alt_error.is_active(): Altitude below threshold (with hysteresis)
     * - angle_error.is_active(): Attitude error excessive (with hysteresis)
     * 
     * The logical OR ensures assist activates when any condition is met,
     * providing comprehensive protection across all monitored parameters.
     */
    return force_assist || speed_assist || alt_error.is_active() || angle_error.is_active();
}

// ============================================================================
// VTOL RECOVERY SYSTEM - Extreme attitude and spin recovery
// ============================================================================

/**
 * @brief Check and manage VTOL recovery from extreme attitude situations
 * 
 * @details This function monitors aircraft attitude for extreme conditions that
 *          require immediate VTOL motor intervention for recovery. It handles
 *          two primary scenarios:
 * 
 *          1. Fixed-Wing Recovery: When attitude exceeds 2x normal limits
 *          2. Spin Recovery: When aircraft enters a spin condition
 * 
 *          The recovery system is more aggressive than normal assist and is
 *          designed for emergency situations where normal flight controls
 *          may be insufficient to recover the aircraft.
 * 
 * @return true if VTOL recovery mode is active, false otherwise
 * 
 * @note This function implements safety-critical recovery algorithms.
 *       It should only activate in genuine emergency situations to avoid
 *       interfering with normal flight operations.
 * 
 * @warning Recovery mode overrides normal flight controls and may produce
 *          large control forces. Pilots should be prepared for significant
 *          changes in aircraft behavior during recovery operations.
 * 
 * @warning Recovery algorithms assume adequate VTOL motor power is available.
 *          Low battery conditions may prevent successful recovery.
 */
bool VTOL_Assist::check_VTOL_recovery(void)
{
    // ========================================================================
    // RECOVERY ELIGIBILITY CHECKS
    // ========================================================================
    
    const bool allow_fw_recovery =
        !option_is_set(OPTION::FW_FORCE_DISABLED) &&  // Recovery not disabled by option
        !quadplane.tailsitter.enabled() &&            // Not a tailsitter (different recovery)
        plane.control_mode != &plane.mode_qacro;      // Not in QACRO mode (pilot has direct control)
        
    if (!allow_fw_recovery) {
        // Recovery not allowed - clear any active recovery states
        quadplane.force_fw_control_recovery = false;
        quadplane.in_spin_recovery = false;
        return false;
    }

    // ========================================================================
    // EXTREME ATTITUDE DETECTION
    // ========================================================================
    
    /**
     * Fixed-wing recovery trigger algorithm:
     * - Calculates combined roll/pitch attitude magnitude
     * - Triggers when attitude exceeds 2x the normal Q_ANGLE_MAX limit
     * - Uses vector magnitude to account for combined roll/pitch errors
     * - Provides aggressive recovery for situations where normal assist is insufficient
     */
    const auto &ahrs = plane.ahrs;
    const int16_t angle_max_cd = quadplane.aparm.angle_max;  // Normal VTOL angle limit in centidegrees
    
    // Calculate absolute attitude magnitude using roll and pitch sensors
    const float abs_angle_cd = fabsf(Vector2f{float(ahrs.roll_sensor), float(ahrs.pitch_sensor)}.length());

    if (abs_angle_cd > 2*angle_max_cd) {
        // Attitude exceeds 2x normal limits - trigger aggressive recovery
        // This indicates a severe attitude upset requiring immediate intervention
        quadplane.force_fw_control_recovery = true;
    }

    // ========================================================================
    // RECOVERY DEACTIVATION AND CONTROLLER RESET
    // ========================================================================
    
    if (quadplane.force_fw_control_recovery) {
        /**
         * Recovery deactivation algorithm:
         * - Monitors attitude recovery progress
         * - Deactivates when attitude returns within normal Q_ANGLE_MAX limits
         * - Resets attitude controllers to prevent control jumps
         * - Optionally resets position controllers for high-speed recovery events
         */
        
        // Check if attitude has recovered to within normal limits
        if (abs_angle_cd <= angle_max_cd) {
            // Attitude recovered - deactivate recovery mode
            quadplane.force_fw_control_recovery = false;
            
            // Reset attitude controller targets to prevent control jumps
            // This ensures smooth transition back to normal flight control
            quadplane.attitude_control->reset_target_and_rate(false);

            // For high-speed recovery events, also reset position controllers
            if (ahrs.groundspeed() > quadplane.wp_nav->get_default_speed_NE_cms()*0.01) {
                /**
                 * High-speed recovery controller reset:
                 * - Prevents position controller from limiting pitch after strong acceleration
                 * - Initializes vertical (U) and horizontal (NE) position controllers
                 * - Critical for preventing secondary upsets after recovery
                 */
                quadplane.pos_control->init_U_controller();   // Vertical position controller
                quadplane.pos_control->init_NE_controller();  // Horizontal position controller
            }
        }
    }

    // ========================================================================
    // SPIN DETECTION AND RECOVERY
    // ========================================================================
    
    if (!option_is_set(OPTION::SPIN_DISABLED) &&
        quadplane.force_fw_control_recovery) {
        /**
         * Spin detection algorithm:
         * - Monitors gyroscope rates for characteristic spin signatures
         * - Requires multiple simultaneous conditions to prevent false triggers
         * - Only activates when already in fixed-wing recovery mode
         * 
         * Spin detection criteria (all must be met):
         * 1. Yaw rate > 10 degrees/second (significant rotation about vertical axis)
         * 2. Roll rate > 30 degrees/second (rapid roll rotation)
         * 3. Pitch rate > 30 degrees/second (rapid pitch changes)
         * 4. Roll and yaw rates have opposite signs (characteristic of spin motion)
         * 5. Pitch attitude < -45 degrees (steep nose-down attitude typical in spins)
         * 
         * This combination identifies the complex 3-axis rotation typical of
         * aircraft spin conditions while avoiding false triggers from other
         * flight conditions like steep turns or unusual attitudes.
         */
        const auto &gyro = plane.ahrs.get_gyro();  // Get current gyroscope rates (rad/s)
        
        quadplane.in_spin_recovery =
            fabsf(gyro.z) > radians(10) &&     // Yaw rate > 10 deg/s
            fabsf(gyro.x) > radians(30) &&     // Roll rate > 30 deg/s  
            fabsf(gyro.y) > radians(30) &&     // Pitch rate > 30 deg/s
            gyro.x * gyro.z < 0 &&             // Roll and yaw rates opposite sign
            plane.ahrs.get_pitch_deg() < -45;   // Steep nose-down attitude
            
    } else {
        // Spin recovery disabled by option or not in fixed-wing recovery
        quadplane.in_spin_recovery = false;
    }
    
    return quadplane.force_fw_control_recovery;
}


// ============================================================================
// SPIN RECOVERY OUTPUT - Active control surface manipulation for spin recovery
// ============================================================================

/**
 * @brief Output control surface commands for active spin recovery
 * 
 * @details This function implements active spin recovery using traditional
 *          fixed-wing control surfaces while VTOL motors provide additional
 *          control authority. The algorithm applies classical spin recovery
 *          techniques adapted for hybrid aircraft:
 * 
 *          1. Apply opposite rudder to counter yaw rotation
 *          2. Neutralize elevator to reduce angle of attack
 *          3. Allow VTOL motors to provide additional control authority
 * 
 * @note This function directly overrides servo outputs and should only be
 *       called when spin recovery is confirmed active. It implements the
 *       classical "opposite rudder, forward stick" spin recovery technique
 *       while VTOL motors assist with attitude control.
 * 
 * @warning This function bypasses normal control mixing and directly commands
 *          servo positions. It should only be active during confirmed spin
 *          conditions to avoid interfering with normal flight control.
 * 
 * @warning Spin recovery requires adequate airspeed and control authority.
 *          Recovery may not be possible at very low airspeeds or with
 *          insufficient VTOL motor power.
 */
void VTOL_Assist::output_spin_recovery(void)
{
    // ========================================================================
    // SPIN RECOVERY ACTIVATION CHECK
    // ========================================================================
    
    if (!quadplane.in_spin_recovery) {
        // Not in spin recovery mode - no action required
        return;
    }
    
    // Verify VTOL motors are available for recovery assistance
    if (quadplane.motors->get_desired_spool_state() !=
        AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED) {
        // VTOL motors not running at full power - cannot provide adequate assistance
        // Clear spin recovery flag as recovery may not be possible without motor assist
        quadplane.in_spin_recovery = false;
        return;
    }
    
    // ========================================================================
    // ACTIVE SPIN RECOVERY CONTROL OUTPUTS
    // ========================================================================
    
    /**
     * Classical spin recovery technique implementation:
     * - Counter the yaw rotation with opposite rudder input
     * - Neutralize elevator to reduce angle of attack and break the stall
     * - VTOL motors (controlled elsewhere) provide additional recovery authority
     */
    const Vector3f &gyro = plane.ahrs.get_gyro();

    // Apply full opposite rudder to counter yaw rotation
    // If yaw rate is positive (right spin), apply full left rudder and vice versa
    SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, gyro.z > 0 ? -SERVO_MAX : SERVO_MAX);
    
    // Set elevator to neutral to reduce angle of attack and help break the stall
    // This follows classical spin recovery technique of "forward stick"
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, 0);
}

// ============================================================================
// INTEGRATION NOTES AND SAFETY CONSIDERATIONS
// ============================================================================

/**
 * @section Integration_Overview VTOL Assist System Integration
 * 
 * The VTOL Assist system integrates with multiple ArduPlane subsystems:
 * 
 * @subsection Quadplane_Integration QuadPlane Integration
 * - Coordinates with transition management system for smooth mode changes
 * - Shares motor control authority with quadplane attitude controllers
 * - Respects quadplane operational limits and safety constraints
 * - Provides seamless handoff between fixed-wing and VTOL control modes
 * 
 * @subsection Parameter_System Parameter Configuration
 * - Q_ASSIST_SPEED: Airspeed threshold for speed assist (0 to disable)
 * - Q_ASSIST_ANGLE: Angle error threshold for attitude assist (0 to disable)  
 * - Q_ASSIST_ALT: Altitude threshold for low altitude assist (0 to disable)
 * - Q_ASSIST_DELAY: Hysteresis delay for assist activation (seconds)
 * - Q_OPTIONS: Bit flags for assist behavior modification
 * 
 * @subsection Safety_Interlocks Safety System Integration
 * - Respects arming state and safety switch conditions
 * - Coordinates with failsafe systems for emergency situations
 * - Provides manual override capabilities through RC switches
 * - Integrates with geofence and terrain following systems
 * 
 * @subsection Performance_Considerations Performance Impact
 * - Executes at main loop rate (400Hz) with minimal computational overhead
 * - Uses efficient hysteresis algorithms to prevent rapid switching
 * - Maintains real-time performance requirements for safety-critical operation
 * - Provides comprehensive logging for post-flight analysis
 * 
 * @section Safety_Warnings Critical Safety Information
 * 
 * @warning PILOT RESPONSIBILITY: Pilots must understand VTOL assist behavior
 *          and maintain proficiency in manual recovery techniques. Assist systems
 *          are aids to flight safety, not replacements for pilot skill.
 * 
 * @warning TESTING REQUIREMENTS: All assist parameter changes must be validated
 *          through comprehensive SITL testing before real-world flight operations.
 *          Incorrect parameters can cause unstable flight behavior.
 * 
 * @warning BATTERY MANAGEMENT: VTOL assist effectiveness depends on adequate
 *          battery power for vertical lift motors. Monitor battery status
 *          continuously during assist operations.
 * 
 * @warning ENVIRONMENTAL LIMITS: Assist effectiveness may be reduced in severe
 *          weather conditions including high winds, turbulence, or low visibility.
 *          Exercise additional caution in challenging conditions.
 * 
 * @section Maintenance_Requirements System Maintenance
 * 
 * Regular maintenance items for optimal assist system performance:
 * - Calibrate airspeed sensors according to manufacturer specifications
 * - Verify VTOL motor performance and balance before each flight
 * - Check control surface movement and response for spin recovery capability
 * - Review assist activation logs for unexpected behavior patterns
 * - Update firmware and parameters according to development recommendations
 */

#endif  // HAL_QUADPLANE_ENABLED
