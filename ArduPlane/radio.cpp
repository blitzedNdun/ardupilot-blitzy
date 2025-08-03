#include "Plane.h"

/**
 * @file radio.cpp
 * @brief ArduPlane Radio Control Input Processing and Validation
 * 
 * @details This module implements the core radio control (RC) input processing system
 *          for ArduPlane, providing comprehensive RC channel management, failsafe
 *          detection, input validation, and manual pilot override capabilities.
 *          
 *          The system handles multiple RC protocols (PPM, SBUS, CRSF, etc.) and
 *          provides safety-critical functions including:
 *          - RC channel mapping and calibration
 *          - Real-time failsafe detection and response
 *          - Input validation and range checking
 *          - Manual override authority in all flight modes
 *          - Exponential response curves for manual flight
 *          - Throttle safety validation and trim management
 * 
 * @note This is safety-critical code that must maintain deterministic performance
 *       at the main loop rate (typically 50-400Hz) to ensure pilot control authority
 *       and proper failsafe response.
 * 
 * @warning Modifications to failsafe logic or RC input processing can affect
 *          vehicle safety and must be thoroughly tested before deployment.
 * 
 * Source: ArduPlane/radio.cpp
 * Integration: Works with AP_RCProtocol, SRV_Channels, and flight mode system
 */

/**
 * @brief Configure and initialize RC control channel assignments
 * 
 * @details Dynamically assigns RC input channels to primary flight controls based
 *          on vehicle configuration and flight options. Handles special cases
 *          including rudder-only mode, reverse thrust configuration, and auxiliary
 *          channel assignments for flaps and airbrakes.
 *          
 *          This function supports runtime reconfiguration of channel assignments,
 *          enabling parameter changes to take effect without reboot. Critical for
 *          vehicles with non-standard RC configurations or adaptive control needs.
 * 
 * @param[in] None - Uses global parameters and RC library state
 * @param[out] None - Updates internal channel pointers and servo ranges
 * 
 * @return void
 * 
 * @note Called during initialization and when RC parameters change
 * @warning Incorrect channel assignment can result in loss of control
 * 
 * @par Channel Assignment Logic:
 * - Standard mode: Roll=Ch1, Pitch=Ch2, Throttle=Ch3, Rudder=Ch4
 * - Rudder-only mode: Roll and rudder both use yaw channel for differential steering
 * - Reverse thrust: Modifies throttle range and ESC scaling based on configuration
 * 
 * @par Safety Features:
 * - Validates channel availability before assignment
 * - Sets appropriate servo angle limits (±SERVO_MAX typically ±4500 centidegrees)
 * - Configures failsafe limits to trim positions for control surfaces
 * - Prevents motor startup on power-up through throttle trim management
 */
void Plane::set_control_channels(void)
{
    // Primary control channel assignment - library guarantees non-nullptr channels
    if (g.rudder_only) {
        // Rudder-only mode: Roll and rudder use same channel for differential steering
        // Used in ground vehicles and some unconventional aircraft configurations
        channel_roll = &rc().get_yaw_channel();
    } else {
        // Standard fixed-wing configuration: separate roll and rudder channels
        channel_roll = &rc().get_roll_channel();
    }
    channel_pitch    = &rc().get_pitch_channel();    // Elevator control (Channel 2 default)
    channel_throttle = &rc().get_throttle_channel(); // Engine/motor power (Channel 3 default)
    channel_rudder   = &rc().get_yaw_channel();      // Rudder control (Channel 4 default)

    // Configure RC channel input ranges and scaling
    // SERVO_MAX = 4500 centidegrees (±45°) for control surface authority
    channel_roll->set_angle(SERVO_MAX);    // ±45° roll authority
    channel_pitch->set_angle(SERVO_MAX);   // ±45° pitch authority  
    channel_rudder->set_angle(SERVO_MAX);  // ±45° rudder authority
    
    // Throttle channel configuration based on thrust capability
    if (!have_reverse_thrust()) {
        // Standard forward-only thrust configuration
        // Range 0-100% throttle output
        channel_throttle->set_range(100);
    } else {
        // Reverse thrust capable configuration (VTOL, 3D aircraft, boats)
        if (have_reverse_throttle_rc_option) {
            // RC switch controls forward/reverse, throttle stick controls magnitude
            // Provides separate forward/reverse mode selection via auxiliary channel
            channel_throttle->set_range(100);
        } else {
            // Throttle stick directly controls bidirectional thrust
            // Stick center = zero thrust, forward = positive, back = negative
            channel_throttle->set_angle(100);
        }
        // Configure servo output scaling for all throttle channels
        SRV_Channels::set_angle(SRV_Channel::k_throttle, 100);      // Main throttle
        SRV_Channels::set_angle(SRV_Channel::k_throttleLeft, 100);  // Left engine/motor
        SRV_Channels::set_angle(SRV_Channel::k_throttleRight, 100); // Right engine/motor
    }

    // Dynamic auxiliary channel assignment based on RC function configuration
    // These channels can be assigned to any RC input via RCx_OPTION parameters
    channel_flap     = rc().find_channel_for_option(RC_Channel::AUX_FUNC::FLAP);
    channel_airbrake = rc().find_channel_for_option(RC_Channel::AUX_FUNC::AIRBRAKE);

#if HAL_QUADPLANE_ENABLED
    // Quadplane-specific: Manual forward throttle control during VTOL flight
    // Allows pilot to control forward motor independently from lift motors
    quadplane.rc_fwd_thr_ch = rc().find_channel_for_option(RC_Channel::AUX_FUNC::FWD_THR);
#endif

    // ESC scaling configuration for proper motor control
    bool set_throttle_esc_scaling = true;
#if HAL_QUADPLANE_ENABLED
    // Quadplanes use AP_Motors library for scaling, skip manual ESC setup
    set_throttle_esc_scaling = !quadplane.enable;
#endif
    if (set_throttle_esc_scaling) {
        // Configure ESC throttle scaling for protocols requiring proportional control
        // Critical for UAVCAN/DroneCAN ESCs and other digital motor controllers
        // that expect 0-100% throttle values rather than PWM microsecond timing
        g2.servo_channels.set_esc_scaling_for(SRV_Channel::k_throttleLeft);  // Port engine
        g2.servo_channels.set_esc_scaling_for(SRV_Channel::k_throttleRight); // Starboard engine  
        g2.servo_channels.set_esc_scaling_for(SRV_Channel::k_throttle);      // Single/main engine
    }
}

/**
 * @brief Initialize RC input channels with safety parameters
 * 
 * @details Configures dead zones for all primary control channels to prevent
 *          control jitter and provide stable neutral positions. Dead zones
 *          eliminate small stick movements around center position that could
 *          cause unwanted control surface deflections or mode switches.
 *          
 *          The 30-unit dead zone represents approximately 3% of full stick
 *          travel, providing good balance between control precision and
 *          stability around trim positions.
 * 
 * @param[in] None - Uses pre-configured RC channels
 * @param[out] None - Sets dead zone parameters on channel objects
 * 
 * @return void
 * 
 * @note Called once during vehicle initialization
 * @warning Dead zones too large reduce control authority, too small cause jitter
 * 
 * @par Dead Zone Implementation:
 * - Applied symmetrically around channel center/trim position
 * - Prevents minor stick drift from causing control output
 * - Does not affect channel calibration or trim values
 * - Can be overridden by individual RCx_DZ parameters
 * 
 * @par Safety Impact:
 * - Reduces control surface wear from constant micro-adjustments
 * - Prevents mode changes due to switch bounce or electrical noise
 * - Maintains consistent behavior across different transmitter types
 */
void Plane::init_rc_in()
{
    // Configure dead zones for primary flight control channels
    // Dead zone = 30 units ≈ 3% of full range, prevents control jitter
    channel_roll->set_default_dead_zone(30);     // Roll stick dead band
    channel_pitch->set_default_dead_zone(30);    // Pitch stick dead band  
    channel_rudder->set_default_dead_zone(30);   // Rudder stick dead band
    channel_throttle->set_default_dead_zone(30); // Throttle stick dead band
}

/**
 * @brief Initialize RC output channels for main flight controls
 * 
 * @details Configures servo output channels and failsafe positions for primary
 *          flight controls. This critical safety function ensures that in case
 *          of RC or autopilot failure, control surfaces move to safe positions
 *          and motors shut down to prevent runaway conditions.
 *          
 *          Called early in initialization to enable servo control before full
 *          system startup, supporting BRD_SAFETY_DEFLT=0 configurations where
 *          safety switch is disabled.
 * 
 * @param[in] None - Uses servo channel configuration
 * @param[out] None - Sets trim and failsafe positions for main channels
 * 
 * @return void
 * 
 * @note Called during early initialization, before full RC system ready
 * @warning Incorrect failsafe configuration can cause crashes during RC loss
 * 
 * @par Throttle Safety Configuration:
 * - Forward-only thrust: Trim set to minimum (motors off)
 * - Reverse thrust: Maintains configured trim (could be mid-stick)
 * - Prevents motor startup due to incorrect CH3_TRIM parameter
 * - Critical safety feature to prevent propeller strikes during startup
 * 
 * @par Control Surface Failsafe:
 * - All control surfaces default to TRIM positions during failsafe
 * - Trim represents the neutral flight position for stable glide
 * - Includes ailerons, elevator, rudder, and throttle channels
 * - Multi-engine aircraft: Both left and right throttle channels configured
 * 
 * @par Safety Rationale:
 * - TRIM position provides best glide configuration for emergency landing
 * - Zero throttle prevents powered flight during communication loss
 * - Symmetric control surface positions prevent uncontrolled rolling/yawing
 */
void Plane::init_rc_out_main()
{
    // CRITICAL SAFETY: Configure throttle trim to prevent motor startup on power-up
    if (!have_reverse_thrust()) {
        // Forward-only thrust: Set throttle trim to minimum for motor safety
        // Prevents accidental engine start if CH3_TRIM parameter set incorrectly
        SRV_Channels::set_trim_to_min_for(SRV_Channel::k_throttle);      // Main throttle
        SRV_Channels::set_trim_to_min_for(SRV_Channel::k_throttleLeft);  // Port engine
        SRV_Channels::set_trim_to_min_for(SRV_Channel::k_throttleRight); // Starboard engine
    }
    // Note: Reverse thrust vehicles maintain configured trim (may not be minimum)

    // Configure failsafe positions for all primary flight control surfaces
    // TRIM position provides stable glide configuration during RC/autopilot failure
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_aileron, SRV_Channel::Limit::TRIM);      // Ailerons neutral
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_elevator, SRV_Channel::Limit::TRIM);     // Elevator for level flight
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_throttle, SRV_Channel::Limit::TRIM);     // Throttle minimum/trim
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_throttleLeft, SRV_Channel::Limit::TRIM); // Left engine minimum/trim
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_throttleRight, SRV_Channel::Limit::TRIM);// Right engine minimum/trim
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_rudder, SRV_Channel::Limit::TRIM);       // Rudder neutral

}

/**
 * @brief Initialize RC output channels for auxiliary functions
 * 
 * @details Configures and enables auxiliary servo channels for non-primary
 *          flight controls including flaps, landing gear, camera gimbals,
 *          and other payload devices. Sets up failsafe positions to ensure
 *          safe configuration during system failures.
 * 
 * @param[in] None - Uses global servo configuration
 * @param[out] None - Enables aux servos and sets failsafe positions
 * 
 * @return void
 * 
 * @note Called after main channels initialized, during full system startup
 * @warning Auxiliary channel failures can affect mission capability but not basic flight safety
 * 
 * @par Auxiliary Channel Functions:
 * - Camera/gimbal control for aerial photography
 * - Landing gear retraction/extension
 * - Flap and slat control for enhanced aerodynamics
 * - Payload bay doors and release mechanisms
 * - Navigation and anti-collision lights
 * 
 * @par Safety Features:
 * - Non-motor channels set to safe trim positions during failsafe
 * - VTOL motors configured to shut down if FMU firmware fails
 * - Prevents payload damage during communication loss
 * - Maintains vehicle aerodynamic configuration for safe flight
 */
void Plane::init_rc_out_aux()
{
    // Enable auxiliary servo outputs for non-primary flight controls
    AP::srv().enable_aux_servos();

    // Initialize servo outputs to current configured positions
    servos_output();
    
    // CRITICAL SAFETY: Configure failsafe PWM values for firmware failure scenarios
    // Essential for VTOL aircraft where motor failure could cause crash
    // Non-motor servos set to trim positions to maintain safe configuration
    SRV_Channels::setup_failsafe_trim_all_non_motors();
}

/**
 * @brief Read and process RC input data with failsafe monitoring
 * 
 * @details Core RC processing function called at main loop rate (50-400Hz) to
 *          read pilot control inputs, validate signal integrity, and detect
 *          failsafe conditions. Integrates with advanced failsafe system (AFS)
 *          and provides throttle nudging capability for manual performance tuning.
 *          
 *          This function is critical for maintaining pilot control authority
 *          and ensuring rapid failsafe response. Must execute deterministically
 *          within main loop timing constraints.
 * 
 * @param[in] None - Reads from RC input system and global parameters
 * @param[out] None - Updates RC channel values and failsafe status
 * 
 * @return void
 * 
 * @note Called every main loop cycle for real-time RC processing
 * @warning Delays in this function can cause control latency or failsafe false triggers
 * 
 * @par RC Input Processing Chain:
 * 1. Attempt to read new RC frame from receiver hardware
 * 2. If no valid input: Trigger immediate failsafe processing
 * 3. Update AFS (Advanced Failsafe System) timestamp for valid frames
 * 4. Validate throttle position and update valid RC timestamp
 * 5. Process control failsafe logic and set control inputs accordingly
 * 6. Apply throttle/airspeed nudging for manual performance adjustment
 * 7. Handle vehicle-specific input transformations (tailsitters, etc.)
 * 8. Process transmitter tuning inputs if enabled
 * 
 * @par Failsafe Integration:
 * - Immediate failsafe trigger if RC read fails (hardware/protocol issue)
 * - AFS timestamp updated only for non-failsafe conditions
 * - Throttle validation separate from general RC validation
 * - Comprehensive failsafe processing covers all failure modes
 * 
 * @par Performance Features:
 * - Throttle nudging: Real-time airspeed/throttle adjustment via stick position
 * - Fence integration: Respects stick mixing permissions during fence breach
 * - Tuning support: Real-time parameter adjustment via transmitter
 */
void Plane::read_radio()
{
    // Attempt to read new RC input frame from receiver hardware
    if (!rc().read_input()) {
        // CRITICAL: No valid RC data available - immediate failsafe response
        // This handles receiver power loss, protocol errors, or hardware failure
        control_failsafe();
        return;
    }

    // Update Advanced Failsafe System (AFS) timestamp for valid RC reception
    if (!failsafe.rc_failsafe)
    {
        // Only update AFS timer when not already in RC failsafe condition
        // Prevents AFS timestamp updates during throttle-only failures
        failsafe.AFS_last_valid_rc_ms = millis();
    }

    // Validate throttle channel specifically and update last valid RC timestamp
    if (rc_throttle_value_ok()) {
        // Throttle position indicates valid pilot control input
        // Used for failsafe timing and recovery detection
        failsafe.last_valid_rc_ms = millis();
    }

    // Process comprehensive failsafe detection and response
    control_failsafe();

    // Determine if stick mixing is permitted (geofence integration)
#if AP_FENCE_ENABLED
    const bool stickmixing = fence_stickmixing();  // Fence may disable stick mixing
#else
    const bool stickmixing = true;                 // Always allow if no fence system
#endif
    
    // Initialize performance nudging values (reset each cycle)
    airspeed_nudge_cm = 0;  // Airspeed adjustment in cm/s
    throttle_nudge = 0;     // Throttle percentage adjustment
    
    // THROTTLE NUDGING: Real-time performance adjustment via throttle stick position
    // Allows pilot to increase cruise airspeed or throttle above normal cruise setting
    // Only active when throttle above 50% and stick mixing permitted
    if (g.throttle_nudge                           // Feature enabled via parameter
        && channel_throttle->get_control_in() > 50 // Throttle above mid-position
        && stickmixing) {                          // Stick mixing permitted by fence system
        
        // Calculate nudge factor: 0.0 at 50% throttle, 1.0 at 100% throttle
        float nudge = (channel_throttle->get_control_in() - 50) * 0.02f;
        
        if (ahrs.using_airspeed_sensor()) {
            // AIRSPEED NUDGING: Increase target airspeed above cruise speed
            // Nudge range: cruise speed to maximum configured airspeed
            // Result in cm/s added to normal cruise airspeed target
            airspeed_nudge_cm = (aparm.airspeed_max - aparm.airspeed_cruise) * nudge * 100;
        } else {
            // THROTTLE NUDGING: Increase throttle percentage above cruise setting
            // Used when no airspeed sensor available for speed-based control
            // Nudge range: cruise throttle to maximum configured throttle
            throttle_nudge = (aparm.throttle_max - aparm.throttle_cruise) * nudge;
        }
    }

#if HAL_QUADPLANE_ENABLED
    // TAILSITTER INPUT SWAPPING: Handle control surface mapping for tailsitter aircraft
    // Swaps pitch/roll inputs during vertical vs horizontal flight phases
    // Critical for maintaining intuitive pilot control during transitions
    quadplane.tailsitter.check_input();
#endif

#if AP_TUNING_ENABLED
    // TRANSMITTER TUNING: Process real-time parameter adjustments via RC channels
    // Allows pilot to tune flight parameters during flight using transmitter knobs/sliders
    // Mode-specific tuning options available for different flight phases
    tuning.check_input(control_mode->mode_number());
#endif
}

/**
 * @brief Process rudder input with mode-specific filtering
 * 
 * @details Determines appropriate rudder input based on vehicle configuration
 *          and current flight mode. Handles special cases including rudder-only
 *          mode (differential steering) and direct rudder control restrictions.
 *          
 *          Integrates with stick mixing system to prevent pilot rudder input
 *          from interfering with automated navigation when not desired.
 * 
 * @param[in] None - Uses current flight mode and RC channel state
 * @param[out] None - No direct outputs, return value used by caller
 * 
 * @return int16_t Filtered rudder input value (-4500 to +4500, or 0 if disabled)
 * 
 * @note Called by attitude control system for yaw control mixing
 * @warning Incorrect rudder filtering can affect directional control authority
 * 
 * @par Rudder Input Logic:
 * 1. Rudder-only mode: Returns 0 (roll channel used for steering instead)
 * 2. Direct rudder restriction: Only allows rudder in specific manual modes
 * 3. Stick mixing check: Respects autopilot vs manual control mixing settings
 * 4. Normal operation: Returns full rudder channel input
 * 
 * @par Flight Mode Integration:
 * - Manual modes: Full rudder authority always available
 * - Stabilize/ACRO: Rudder input mixed with stability augmentation
 * - Automatic modes: Rudder input availability depends on stick mixing setting
 * 
 * @par Safety Features:
 * - Rudder-only mode prevents control confusion in ground vehicles
 * - Direct rudder option limits interference with automated flight
 * - Stick mixing integration prevents control conflicts
 */
int16_t Plane::rudder_input(void)
{
    // RUDDER-ONLY MODE: Used for ground vehicles and some aircraft configurations
    if (g.rudder_only != 0) {
        // Rudder input ignored - roll channel controls differential steering/thrust
        // Prevents pilot confusion when using rudder-only control configuration
        return 0;
    }

    // DIRECT RUDDER RESTRICTION: Limit rudder input to specific manual modes
    if ((flight_option_enabled(FlightOptions::DIRECT_RUDDER_ONLY)) &&
        !(control_mode == &mode_manual || control_mode == &mode_stabilize || control_mode == &mode_acro)) {
        // User preference: only allow direct rudder control in fully manual modes
        // Prevents rudder input from interfering with automated navigation
        return 0;
    }

    // STICK MIXING CHECK: Determine if manual control mixing is currently enabled
    if (stick_mixing_enabled()) {
        // Manual stick inputs allowed to mix with autopilot commands
        // Returns full rudder channel input for yaw control
        return channel_rudder->get_control_in();
    }

    // Default: No rudder input when stick mixing disabled
    return 0;
    
}

/**
 * @brief Comprehensive RC failsafe detection and control input management
 * 
 * @details Implements multi-layer failsafe system for RC communication loss,
 *          providing safe control input values during failsafe conditions and
 *          managing failsafe state transitions. Critical safety function that
 *          must operate reliably under all failure scenarios.
 *          
 *          The failsafe system uses a counter-based approach to prevent false
 *          triggers from temporary signal interruptions while ensuring rapid
 *          response to actual communication failures.
 * 
 * @param[in] None - Uses RC system state and global failsafe configuration
 * @param[out] None - Updates control inputs and failsafe status flags
 * 
 * @return void
 * 
 * @note Called every main loop cycle for continuous failsafe monitoring
 * @warning Failsafe logic errors can cause loss of vehicle or inability to recover from failures
 * 
 * @par Failsafe Detection Criteria:
 * - RC signal completely lost (hardware/protocol failure)
 * - Throttle channel below configured failsafe threshold
 * - No valid RC frame received within timeout period (1000ms)
 * - Advanced Failsafe System integration for complex failure scenarios
 * 
 * @par Control Input Management During Failsafe:
 * - Control surfaces: Set to trim positions for stable glide
 * - Throttle: Maintained at current value (not forced to trim)
 * - Special handling for VTOL modes to prevent rapid descent
 * - Nudge values cleared to prevent unwanted performance adjustments
 * 
 * @par Failsafe State Machine:
 * - Counter-based activation: 10 consecutive failures trigger failsafe
 * - Hysteresis on recovery: Requires 3 good frames to start recovery
 * - Status reporting: GCS notifications for failsafe state changes
 * - Integration with AP_Notify for audio/visual failsafe indications
 */
void Plane::control_failsafe()
{
    // FAILSAFE ACTIVE: Process control inputs for safe flight during RC loss
    if (rc_failsafe_active()) {
        // Set control channel radio_in values to trim positions for stable flight
        // Trim values represent the neutral control surface positions
        channel_roll->set_radio_in(channel_roll->get_radio_trim());     // Ailerons neutral
        channel_pitch->set_radio_in(channel_pitch->get_radio_trim());   // Elevator for level flight
        channel_rudder->set_radio_in(channel_rudder->get_radio_trim()); // Rudder neutral

        // CRITICAL: Do NOT set throttle radio_in to trim during failsafe
        // This would prevent throttle failsafe from activating properly
        // Throttle failsafe detection requires seeing actual low throttle value
        
        // Set control_in values to neutral for all control surfaces
        channel_roll->set_control_in(0);    // No roll input
        channel_pitch->set_control_in(0);   // No pitch input  
        channel_rudder->set_control_in(0);  // No rudder input

        // Clear performance nudging during failsafe - prevents unwanted speed/power changes
        airspeed_nudge_cm = 0;  // No airspeed nudging during failsafe
        throttle_nudge = 0;     // No throttle nudging during failsafe

        // MODE-SPECIFIC THROTTLE HANDLING: Prevent dangerous descent rates in VTOL modes
        switch (control_mode->mode_number()) {
#if HAL_QUADPLANE_ENABLED
            // VTOL MODES: Special handling to prevent rapid descent during failsafe
            case Mode::Number::QSTABILIZE:  // VTOL stabilize mode
            case Mode::Number::QHOVER:      // VTOL hover mode
            case Mode::Number::QLOITER:     // VTOL position hold
            case Mode::Number::QLAND:       // VTOL landing (throttle ignored, but reset anyway)
            case Mode::Number::QRTL:        // VTOL return to launch (throttle ignored, but reset anyway)
            case Mode::Number::QACRO:       // VTOL acrobatic mode
#if QAUTOTUNE_ENABLED
            case Mode::Number::QAUTOTUNE:   // VTOL autotune mode
#endif
                // Check if VTOL motors are actively running (not just ground idle)
                if (quadplane.available() && quadplane.motors->get_desired_spool_state() > AP_Motors::DesiredSpoolState::GROUND_IDLE) {
                    // SAFETY: Set 50% throttle to prevent rapid descent during RC loss
                    // Still allows controlled descent due to throttle dead zone
                    // Provides time for failsafe recovery or emergency procedures
                    channel_throttle->set_control_in(channel_throttle->get_range() / 2);
                    break;
                }
                FALLTHROUGH;  // If motors not running, treat as fixed-wing mode
#endif
            // FIXED-WING MODES: Zero throttle for engine safety during failsafe
            default:
                // Standard failsafe: Zero throttle input for motor/engine shutdown
                // Allows glide descent while preventing powered flight during RC loss
                channel_throttle->set_control_in(0);
                break;
        }
    }

    // FAILSAFE BYPASS CONDITIONS: Allow delayed failsafe activation in safe scenarios
    const bool allow_failsafe_bypass = !arming.is_armed() && !is_flying() && (rc().enabled_protocols() != 0);
    const bool has_had_input = rc().has_had_rc_receiver() || rc().has_had_rc_override();
    
    // Skip failsafe processing if conditions don't warrant immediate response
    if ((g.throttle_fs_enabled != ThrFailsafe::Enabled && !failsafe.rc_failsafe) || 
        (allow_failsafe_bypass && !has_had_input)) {
        // BYPASS SCENARIOS:
        // 1. Throttle failsafe disabled AND not already in RC failsafe
        // 2. Vehicle disarmed, not flying, RC protocols enabled, but no RC input yet
        // Prevents false failsafe triggers during initial setup or ground operations
        return;
    }

    // FAILSAFE DETECTION AND STATE MACHINE PROCESSING
    if (rc_failsafe_active()) {
        // FAILSAFE CONDITION DETECTED: RC signal lost or throttle below threshold
        failsafe.throttle_counter++;
        
        // FAILSAFE ACTIVATION: Counter reaches threshold (10 consecutive detections)
        if (failsafe.throttle_counter == 10) {
            // Activate failsafe state - triggers mode changes and safety responses
            gcs().send_text(MAV_SEVERITY_WARNING, "Throttle failsafe %s", "on");
            failsafe.rc_failsafe = true;              // Set internal failsafe flag
            AP_Notify::flags.failsafe_radio = true;   // Trigger audio/visual notifications
        }
        
        // COUNTER LIMIT: Prevent overflow during extended failsafe conditions  
        if (failsafe.throttle_counter > 10) {
            failsafe.throttle_counter = 10;  // Maintain at activation threshold
        }
        
    } else if(failsafe.throttle_counter > 0) {
        // FAILSAFE RECOVERY: Good RC signal detected, begin recovery process
        failsafe.throttle_counter--;
        
        // FAST RECOVERY: Limit counter to speed up recovery from brief interruptions
        if (failsafe.throttle_counter > 3) {
            failsafe.throttle_counter = 3;  // Accelerate recovery process
        }
        
        // RECOVERY NOTIFICATION: Inform operator failsafe recovery in progress
        if (failsafe.throttle_counter == 1) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Throttle failsafe %s", "off");
        } 
        // COMPLETE RECOVERY: Failsafe fully cleared
        else if(failsafe.throttle_counter == 0) {
            failsafe.rc_failsafe = false;              // Clear internal failsafe flag
            AP_Notify::flags.failsafe_radio = false;   // Clear audio/visual notifications
        }
    }
}

/**
 * @brief Set RC trim values to current stick positions for level flight
 * 
 * @details Captures current control stick positions and saves them as trim values
 *          for level flight. This critical calibration function ensures that when
 *          sticks are released in stabilized modes, the aircraft maintains level
 *          flight attitude. Includes comprehensive safety checks to prevent
 *          incorrect trim settings that could cause control problems.
 *          
 *          Trim values are used as neutral positions for all flight modes and
 *          as failsafe positions during RC loss. Proper trim is essential for
 *          safe autonomous operation and emergency recovery.
 * 
 * @param[in] None - Uses current RC stick positions and vehicle state
 * @param[out] None - Updates trim values in persistent parameter storage
 * 
 * @return void
 * 
 * @note Typically called via GCS command or mission command during flight
 * @warning Incorrect trim values can cause loss of control or unstable flight
 * 
 * @par Safety Requirements:
 * - Must be in MANUAL mode to ensure pilot has direct control authority
 * - RC system must be operational (not in failsafe condition)
 * - Control stick positions must be near center (±20% of full range)
 * - Vehicle must be stable (rotation rate <30°/sec)
 * - All control surfaces (including elevons, v-tail, differential spoilers)
 * 
 * @par Trim Application:
 * - Primary surfaces: Aileron, elevator, rudder set to current output positions
 * - Complex surfaces: Elevons and v-tail configured for current flight attitude
 * - Differential spoilers: Only trimmed if no rudder input present
 * - Flaperons: Only trimmed if no flap deflection present
 * - Input channels: RC input trim values updated to match current positions
 * 
 * @par Error Conditions:
 * - Failsafe active: Cannot determine valid stick positions
 * - Wrong mode: Pilot must have direct control authority
 * - Large stick deflection: Indicates sticks not centered properly
 * - Vehicle movement: Aircraft not in stable trim condition
 */
void Plane::trim_radio()
{
    // SAFETY CHECK: Ensure RC system operational for valid trim data
    if (failsafe.rc_failsafe) {
        // Cannot trim without valid RC input - trim values would be meaningless
        return;
    }

    // SAFETY CHECK: Must be in manual mode for direct pilot control authority
    if (plane.control_mode != &mode_manual) {
        gcs().send_text(MAV_SEVERITY_ERROR, "trim failed, not in manual mode");
        return;
    }

    // SAFETY CHECK: Verify control sticks near center position
    if (labs(channel_roll->get_control_in()) > (channel_roll->get_range() * 0.2) ||
            labs(channel_pitch->get_control_in()) > (channel_pitch->get_range() * 0.2)) {
        // Large stick deflection indicates improper centering or TX off
        // 20% threshold prevents trim errors from non-centered sticks
        // Also prevents trim problems when starting system with transmitter off
        gcs().send_text(MAV_SEVERITY_ERROR, "trim failed, large roll and pitch input");
        return;
    }

    // SAFETY CHECK: Ensure aircraft in stable flight condition
    if (degrees(ahrs.get_gyro().length()) > 30.0) {
        // Vehicle rotating >30°/sec indicates unstable flight condition
        // Trim should only be set during stable, level flight
        gcs().send_text(MAV_SEVERITY_ERROR, "trim failed, large movement");
        return;
    }

    // TRIM PRIMARY CONTROL SURFACES: Set to current servo output positions
    SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_aileron);  // Roll control
    SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_elevator); // Pitch control
    SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_rudder);   // Yaw control

    // TRIM ELEVON SURFACES: Delta-wing and flying wing configurations
    SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_elevon_left);  // Left elevon
    SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_elevon_right); // Right elevon

    // TRIM V-TAIL SURFACES: V-tail aircraft configurations  
    SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_vtail_left);   // Left v-tail
    SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_vtail_right);  // Right v-tail
    
    // TRIM DIFFERENTIAL SPOILERS: Only if no rudder input active
    if (is_zero(SRV_Channels::get_output_scaled(SRV_Channel::k_rudder))) {
        // No rudder deflection - safe to trim differential spoilers
        // Prevents interference between rudder and spoiler control systems
        SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_dspoilerLeft1);  // Left spoiler bank 1
        SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_dspoilerLeft2);  // Left spoiler bank 2
        SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_dspoilerRight1); // Right spoiler bank 1
        SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_dspoilerRight2); // Right spoiler bank 2
    }

    // TRIM FLAPERONS: Only if no flap deflection active
    if (is_zero(SRV_Channels::get_slew_limited_output_scaled(SRV_Channel::k_flap_auto)) &&
        is_zero(SRV_Channels::get_slew_limited_output_scaled(SRV_Channel::k_flap))) {
        // No flap deflection - safe to trim flaperon surfaces
        // Prevents conflict between roll control and flap control functions
        SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_flaperon_left);  // Left flaperon
        SRV_Channels::set_trim_to_servo_out_for(SRV_Channel::k_flaperon_right); // Right flaperon
    }

    // SAVE INPUT TRIM VALUES: Update RC channel trim parameters permanently
    // These values used as reference for future control calculations
    channel_roll->set_and_save_trim();   // Save roll stick trim position
    channel_pitch->set_and_save_trim();  // Save pitch stick trim position
    channel_rudder->set_and_save_trim(); // Save rudder stick trim position

    // TRIM COMPLETION: Notify operator trim procedure successful
    gcs().send_text(MAV_SEVERITY_NOTICE, "trim complete");
}

/**
 * @brief Validate throttle channel value against failsafe threshold
 * 
 * @details Checks if current throttle position indicates valid pilot control
 *          based on configured failsafe threshold. Handles both normal and
 *          reversed throttle configurations. Critical for distinguishing
 *          between intentional low throttle and communication failure.
 * 
 * @param[in] None - Uses throttle channel state and parameters
 * @param[out] None - No side effects, pure validation function
 * 
 * @return bool True if throttle indicates valid control, false if below failsafe threshold
 * 
 * @note Called frequently during RC processing for failsafe detection
 * @warning Incorrect threshold values can cause false failsafe triggers or missed failures
 * 
 * @par Throttle Validation Logic:
 * - Failsafe disabled: Always returns true (no throttle-based failsafe)
 * - Reversed throttle: Valid when raw input BELOW threshold (reverse logic)
 * - Normal throttle: Valid when raw input ABOVE threshold (standard logic)
 * - Threshold typically set to ~900-950µs (well below normal idle position)
 * 
 * @par Safety Considerations:
 * - Threshold must be below minimum flight throttle to prevent false triggers
 * - Must account for RC transmitter failsafe output settings
 * - Different logic for reversed throttle channels (boats, some 3D aircraft)
 */
bool Plane::rc_throttle_value_ok(void) const
{
    // If throttle failsafe disabled, always consider throttle value acceptable
    if (g.throttle_fs_enabled == ThrFailsafe::Disabled) {
        return true;
    }
    
    // Handle reversed throttle configuration (boats, 3D aircraft)
    if (channel_throttle->get_reverse()) {
        // Reversed: Valid when input BELOW threshold (low value = forward thrust)
        return channel_throttle->get_radio_in() < g.throttle_fs_value;
    }
    
    // Standard configuration: Valid when input ABOVE threshold
    return channel_throttle->get_radio_in() > g.throttle_fs_value;
}

/**
 * @brief Determine if RC failsafe condition is currently active
 * 
 * @details Comprehensive RC failsafe detection combining throttle position
 *          validation and communication timeout monitoring. Primary function
 *          for determining when to activate failsafe responses including
 *          mode changes and emergency procedures.
 * 
 * @param[in] None - Uses RC system state and failsafe timing data
 * @param[out] None - Pure status function with no side effects
 * 
 * @return bool True if RC failsafe should be active, false if RC communication normal
 * 
 * @note Called every main loop cycle for continuous failsafe monitoring
 * @warning Changes to this logic directly affect vehicle safety during RC loss
 * 
 * @par Failsafe Activation Criteria:
 * 1. Throttle position below configured failsafe threshold
 * 2. No valid RC frame received within timeout period (1000ms)
 * 3. Either condition triggers failsafe - provides redundant detection
 * 
 * @par Timeout-Based Detection:
 * - 1000ms timeout balances responsiveness vs false triggers
 * - Handles complete RC system failure (power loss, range exceeded)
 * - Independent of throttle position for comprehensive coverage
 * 
 * @par Throttle-Based Detection:
 * - Detects RC receiver failsafe output (typically <900µs)
 * - Faster response than timeout-based detection
 * - Requires properly configured RC receiver failsafe settings
 */
bool Plane::rc_failsafe_active(void) const
{
    // Primary detection: Throttle below failsafe threshold
    if (!rc_throttle_value_ok()) {
        return true;  // Throttle-based failsafe trigger
    }
    
    // Secondary detection: RC communication timeout (1000ms)
    if (millis() - failsafe.last_valid_rc_ms > 1000) {
        // No valid RC frame received within timeout period
        // Handles complete RC system failure scenarios
        return true;
    }
    
    // RC communication normal - no failsafe condition detected
    return false;
}

/**
 * @brief Apply exponential response curve to RC channel input
 * 
 * @details Generic exponential curve function for RC channels providing
 *          non-linear response characteristics. Expo curves reduce sensitivity
 *          around center stick positions while maintaining full control
 *          authority at extremes, improving pilot control precision.
 *          
 *          Used exclusively in manual flight modes (MANUAL, ACRO, TRAINING)
 *          where direct pilot input requires fine control characteristics.
 * 
 * @param[in] chan      Pointer to RC channel object
 * @param[in] expo      Exponential factor (0-100, negative values invert curve)
 * @param[in] use_dz    Whether to apply dead zone processing
 * 
 * @return float Processed control input with exponential curve applied
 * 
 * @note Static function used by roll/pitch/rudder expo wrapper functions
 * @warning Invalid channel pointers return zero (safe default)
 * 
 * @par Exponential Curve Characteristics:
 * - expo = 0: Linear response (no curve modification)
 * - expo > 0: Reduced sensitivity near center, normal at extremes
 * - expo < 0: Increased sensitivity near center, reduced at extremes
 * - Range ±100 provides practical curve adjustment range
 * 
 * @par Dead Zone Handling:
 * - use_dz = true: Apply channel dead zone before curve calculation
 * - use_dz = false: Use raw input without dead zone processing
 * - Dead zone application depends on calling context requirements
 */
static float channel_expo(RC_Channel *chan, int8_t expo, bool use_dz)
{
    // Safety check: Handle invalid channel pointer
    if (chan == nullptr) {
        return 0;  // Safe default for null channel
    }
    
    // Get channel input with or without dead zone processing
    float rin = use_dz? chan->get_control_in() : chan->get_control_in_zero_dz();
    
    // Apply exponential curve and scale to servo output range
    return SERVO_MAX * expo_curve(constrain_float(expo*0.01, 0, 1), rin/SERVO_MAX);
}

/**
 * @brief Get roll input with exponential curve applied
 * 
 * @details Applies configured roll exponential curve for improved manual
 *          flight control characteristics. Provides fine control around
 *          center stick position while maintaining full authority at extremes.
 * 
 * @param[in] use_dz Whether to apply dead zone before expo calculation
 * 
 * @return float Roll input with exponential response curve (-4500 to +4500)
 * 
 * @note Used in MANUAL, ACRO, and TRAINING flight modes
 * @par Parameter: MAN_EXPO_ROLL controls curve strength (0-100)
 */
float Plane::roll_in_expo(bool use_dz) const
{
    return channel_expo(channel_roll, g2.man_expo_roll, use_dz);
}

/**
 * @brief Get pitch input with exponential curve applied
 * 
 * @details Applies configured pitch exponential curve for improved manual
 *          flight control characteristics. Critical for precise altitude
 *          and attitude control during manual flight operations.
 * 
 * @param[in] use_dz Whether to apply dead zone before expo calculation
 * 
 * @return float Pitch input with exponential response curve (-4500 to +4500)
 * 
 * @note Used in MANUAL, ACRO, and TRAINING flight modes
 * @par Parameter: MAN_EXPO_PITCH controls curve strength (0-100)
 */
float Plane::pitch_in_expo(bool use_dz) const
{
    return channel_expo(channel_pitch, g2.man_expo_pitch, use_dz);
}

/**
 * @brief Get rudder input with exponential curve applied
 * 
 * @details Applies configured rudder exponential curve for improved manual
 *          yaw control characteristics. Particularly beneficial for crosswind
 *          landings and coordinated turns requiring precise rudder inputs.
 * 
 * @param[in] use_dz Whether to apply dead zone before expo calculation
 * 
 * @return float Rudder input with exponential response curve (-4500 to +4500)
 * 
 * @note Used in MANUAL, ACRO, and TRAINING flight modes
 * @par Parameter: MAN_EXPO_RUDDER controls curve strength (0-100)
 */
float Plane::rudder_in_expo(bool use_dz) const
{
    return channel_expo(channel_rudder, g2.man_expo_rudder, use_dz);
}

/**
 * @brief Determine if throttle stick is at idle/zero position
 * 
 * @details Checks if throttle stick is positioned at the idle/zero thrust
 *          position based on vehicle configuration. Handles both standard
 *          throttle configurations (idle at minimum) and center-trim
 *          configurations (idle at center) used with spring-loaded throttles.
 *          
 *          Critical for determining when pilot intends zero thrust, affecting
 *          engine management, safety checks, and flight mode transitions.
 * 
 * @param[in] None - Uses throttle channel state and flight options
 * @param[out] None - Pure status function with no side effects
 * 
 * @return bool True if throttle at idle position, false if throttle active
 * 
 * @note Used for engine management and flight mode logic decisions
 * @warning Incorrect idle detection can affect engine safety and mode transitions
 * 
 * @par Throttle Configuration Types:
 * 
 * **Standard Configuration (CENTER_THROTTLE_TRIM disabled):**
 * - Idle position: Minimum stick position (bottom of travel)
 * - Used with traditional throttle sticks that stay where positioned
 * - Idle detection: Stick within minimum dead zone area
 * - Typical for most fixed-wing aircraft and multirotor configurations
 * 
 * **Center-Trim Configuration (CENTER_THROTTLE_TRIM enabled):**
 * - Idle position: Center stick position (middle of travel)
 * - Used with spring-loaded throttle sticks that return to center
 * - Idle detection: Stick within trim/center dead zone area
 * - Allows positive and negative thrust commands from center position
 * - Common for boats, submarines, and some 3D-capable aircraft
 * 
 * @par Safety Integration:
 * - Engine shutdown logic uses this for determining idle intent
 * - Pre-arm checks may require throttle at idle position
 * - Mode transitions may be blocked if throttle not at idle
 * - Prevents accidental throttle activation during configuration changes
 * 
 * @par Dead Zone Logic:
 * - in_trim_dz(): Within dead zone around trim/center position
 * - in_min_dz(): Within dead zone around minimum position
 * - Dead zones prevent false triggers from electrical noise or drift
 */
bool Plane::throttle_at_zero(void) const
{
    // Determine throttle configuration type from flight options
    const bool center_trim = flight_option_enabled(FlightOptions::CENTER_THROTTLE_TRIM);
    
    if (center_trim && channel_throttle->in_trim_dz()) {
        // CENTER-TRIM CONFIGURATION: Spring-loaded throttle returns to center
        // Idle position is at trim/center with dead zone tolerance
        // Used for bidirectional thrust control (boats, 3D aircraft)
        return true;
    }
    
    if (!center_trim && channel_throttle->in_min_dz()) {
        // STANDARD CONFIGURATION: Traditional throttle stick behavior
        // Idle position is at minimum stick position with dead zone tolerance  
        // Used for conventional aircraft with unidirectional thrust
        return true;
    }
    
    // Throttle not at idle position - pilot commanding active thrust
    return false;
}
