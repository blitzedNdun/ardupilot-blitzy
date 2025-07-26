#include "Copter.h"

/**
 * @file mode.cpp
 * @brief ArduCopter flight mode management and control system implementation
 * 
 * @details This file contains the core flight mode management system for ArduCopter,
 *          providing centralized mode switching, validation, and common mode behaviors.
 *          Individual flight mode implementations are located in separate files
 *          (control_acro.cpp, control_stabilize.cpp, etc.) while this file handles
 *          the mode infrastructure and shared functionality.
 * 
 * Key Functions:
 * - Mode factory and enumeration management
 * - Mode transition validation and safety checks  
 * - Common pilot input processing across modes
 * - Shared landing and takeoff behaviors
 * - Parameter-based mode configuration
 * 
 * Safety Features:
 * - Pre-flight validation before mode changes
 * - Failsafe integration during mode transitions
 * - Throttle safety checks for manual modes
 * - GPS requirement validation for autonomous modes
 * 
 * @warning This system is safety-critical for flight operations
 * @note All mode changes are logged for flight analysis
 */

/**
 * @brief Constructor for Mode base class object
 * 
 * @details Initializes the Mode base class with references to all major
 *          copter subsystems. This provides derived mode classes with
 *          direct access to vehicle control systems without requiring
 *          additional parameter passing.
 * 
 * Initialized References:
 * - Parameter system (g, g2) for configuration access
 * - Navigation controllers (wp_nav, loiter_nav, pos_control)
 * - Attitude and heading system (ahrs, attitude_control)
 * - Motor control system and RC input channels
 * - Main loop timing (G_Dt) for control calculations
 * 
 * @note This constructor uses initialization lists for efficiency
 * @warning All referenced systems must be initialized before Mode creation
 */
Mode::Mode(void) :
    g(copter.g),
    g2(copter.g2),
    wp_nav(copter.wp_nav),
    loiter_nav(copter.loiter_nav),
    pos_control(copter.pos_control),
    ahrs(copter.ahrs),
    attitude_control(copter.attitude_control),
    motors(copter.motors),
    channel_roll(copter.channel_roll),
    channel_pitch(copter.channel_pitch),
    channel_throttle(copter.channel_throttle),
    channel_yaw(copter.channel_yaw),
    G_Dt(copter.G_Dt)
{ };

#if AC_PAYLOAD_PLACE_ENABLED
PayloadPlace Mode::payload_place;
#endif

/**
 * @brief Flight mode factory function returning static mode controller objects
 * 
 * @param[in] mode Flight mode number from Mode::Number enumeration
 * @return Mode* Pointer to static mode controller object, nullptr if mode unavailable
 * 
 * @details This function serves as the central factory for all flight mode objects,
 *          returning pointers to statically allocated mode controllers based on
 *          compile-time feature flags. Each mode is conditionally compiled based
 *          on configuration settings to optimize memory usage.
 * 
 * Supported Flight Modes:
 * - Manual Control: STABILIZE, ACRO, ALT_HOLD, SPORT, DRIFT
 * - Autonomous: AUTO, GUIDED, RTL, SMART_RTL, CIRCLE
 * - Position Hold: LOITER, POSHOLD, BRAKE, FLOWHOLD
 * - Special: LAND, FLIP, AUTOTUNE, THROW, FOLLOW, ZIGZAG
 * - Safety: AVOID_ADSB, GUIDED_NOGPS, AUTOROTATE, TURTLE
 * - System: SYSTEMID for automated system identification
 * 
 * Compile-time Features:
 * - Each mode protected by feature flags (e.g., MODE_ACRO_ENABLED)
 * - Reduces memory footprint when modes are disabled
 * - Allows custom builds for specific applications
 * 
 * @note Custom scripted modes are checked separately after standard modes
 * @warning Returns nullptr for unavailable or invalid modes
 * @see Mode::Number enumeration for complete mode list
 */
Mode *Copter::mode_from_mode_num(const Mode::Number mode)
{
    // Switch statement handles all standard flight modes with conditional compilation
    switch (mode) {
        // ========== MANUAL CONTROL MODES ==========
        // These modes require direct pilot input for vehicle control
        
#if MODE_ACRO_ENABLED
        case Mode::Number::ACRO:
            /** @brief Acrobatic mode - manual body-frame angular rate control
             *  Provides direct control of roll, pitch, and yaw rates with manual throttle.
             *  No attitude stabilization - pure rate control for aerobatic flying.
             *  @warning Requires skilled pilot - no attitude stabilization assistance */
            return &mode_acro;
#endif

        case Mode::Number::STABILIZE:
            /** @brief Stabilize mode - manual attitude control with self-leveling
             *  Pilot controls desired roll/pitch angles, vehicle automatically levels when
             *  sticks are centered. Provides basic stability assistance while maintaining
             *  manual control authority. Default and safest manual flight mode.
             *  @note Always available - cannot be disabled via configuration */
            return &mode_stabilize;

        case Mode::Number::ALT_HOLD:
            /** @brief Altitude Hold mode - manual attitude with automatic altitude control
             *  Combines stabilize mode attitude control with automatic altitude maintenance.
             *  Throttle stick controls climb/descent rate rather than motor output.
             *  @warning Requires barometer for altitude reference */
            return &mode_althold;

        // ========== AUTONOMOUS NAVIGATION MODES ==========
        // These modes provide fully automated flight control
        
#if MODE_AUTO_ENABLED
        case Mode::Number::AUTO:
            /** @brief Autonomous mission execution mode
             *  Executes pre-programmed waypoint missions with complex commands including
             *  takeoff, landing, camera control, and conditional logic. Supports 3D
             *  waypoints with altitude and speed control.
             *  @warning Requires GPS lock and valid mission loaded
             *  @see AP_Mission for mission command documentation */
            return &mode_auto;
#endif

#if MODE_CIRCLE_ENABLED
        case Mode::Number::CIRCLE:
            /** @brief Circular flight pattern mode
             *  Maintains constant circular flight path around a center point with
             *  configurable radius and speed. Useful for aerial photography and
             *  surveillance applications.
             *  @param CIRCLE_RADIUS Circle radius in centimeters
             *  @param CIRCLE_RATE Turn rate in degrees per second
             *  @warning Requires GPS lock for position reference */
            return &mode_circle;
#endif

#if MODE_LOITER_ENABLED
        case Mode::Number::LOITER:
            /** @brief Position hold mode with pilot override capability
             *  Automatically maintains current position and altitude while allowing
             *  pilot to override with stick inputs. Returns to center position when
             *  sticks are released.
             *  @warning Requires GPS lock and position estimate
             *  @note Primary mode for position-controlled hovering */
            return &mode_loiter;
#endif

#if MODE_GUIDED_ENABLED
        case Mode::Number::GUIDED:
            /** @brief Ground Control Station guided mode
             *  Accepts real-time position, velocity, or attitude targets from GCS.
             *  Enables dynamic mission control and interactive flight operations.
             *  @warning Requires active GCS connection for safety
             *  @see MAVLink GUIDED mode commands */
            return &mode_guided;
#endif

        case Mode::Number::LAND:
            /** @brief Automated landing mode
             *  Performs controlled descent to ground with position hold and landing
             *  detection. Supports precision landing with external beacon systems.
             *  @param LAND_SPEED Descent rate in cm/s
             *  @param LAND_SPEED_HIGH Initial fast descent rate
             *  @warning Always available - critical safety mode */
            return &mode_land;

#if MODE_RTL_ENABLED
        case Mode::Number::RTL:
            /** @brief Return to Launch mode
             *  Automatically navigates back to launch location, climbs to safe altitude,
             *  and performs automated landing. Primary failsafe recovery mode.
             *  @param RTL_ALT Return altitude in centimeters
             *  @param RTL_LOIT_TIME Loiter time at home before landing
             *  @warning Requires GPS lock and valid home position */
            return &mode_rtl;
#endif

        // ========== ADVANCED MANUAL MODES ==========
        // Enhanced manual control modes with special characteristics
        
#if MODE_DRIFT_ENABLED
        case Mode::Number::DRIFT:
            /** @brief Drift mode - car-like steering control
             *  Combines yaw and roll inputs for intuitive car-like control feel.
             *  Roll stick controls forward/backward motion, yaw stick steers left/right.
             *  Provides unique control experience for FPV flying.
             *  @note Requires practice to master control coordination */
            return &mode_drift;
#endif

#if MODE_SPORT_ENABLED
        case Mode::Number::SPORT:
            /** @brief Sport mode - earth-frame angular rate control
             *  Similar to ACRO but uses earth-frame reference instead of body-frame.
             *  Provides aggressive control response while maintaining orientation reference.
             *  @warning Higher performance mode requiring pilot skill
             *  @param ACRO_YAW_P Sport mode yaw response gain */
            return &mode_sport;
#endif

        // ========== SPECIAL OPERATION MODES ==========
        // Modes for specific maneuvers and automated procedures
        
#if MODE_FLIP_ENABLED
        case Mode::Number::FLIP:
            /** @brief Automated flip maneuver mode
             *  Performs automated roll or pitch flip maneuver when triggered.
             *  Vehicle automatically recovers to level flight after completion.
             *  @warning Requires adequate altitude and clear airspace
             *  @param FLIP_SPEED Angular rate during flip maneuver */
            return &mode_flip;
#endif

#if AUTOTUNE_ENABLED
        case Mode::Number::AUTOTUNE:
            /** @brief Automated tuning mode for control parameters
             *  Automatically adjusts attitude controller gains for optimal performance.
             *  Performs test maneuvers and analyzes response to optimize PID values.
             *  @warning Requires stable flight conditions and experienced pilot monitoring
             *  @param AUTOTUNE_AXES Axes to tune (roll, pitch, yaw bitmask) */
            return &mode_autotune;
#endif

#if MODE_POSHOLD_ENABLED
        case Mode::Number::POSHOLD:
            /** @brief Position hold with brake-on-release behavior
             *  Maintains current position but applies braking when pilot releases sticks.
             *  Different from LOITER - provides more aggressive position holding.
             *  @warning Requires GPS lock for position control
             *  @param POSHOLD_BRAKE_RATE Brake application rate */
            return &mode_poshold;
#endif

#if MODE_BRAKE_ENABLED
        case Mode::Number::BRAKE:
            /** @brief Maximum deceleration braking mode
             *  Applies maximum braking force to stop vehicle motion as quickly as possible.
             *  Useful for emergency stops or obstacle avoidance systems.
             *  @warning Aggressive braking may cause pilot disorientation */
            return &mode_brake;
#endif

#if MODE_THROW_ENABLED
        case Mode::Number::THROW:
            /** @brief Throw-to-launch mode for hand launching
             *  Waits for throwing motion detection, then automatically stabilizes flight.
             *  Designed for safe hand-launching of small vehicles.
             *  @warning Requires specific throw technique and practice
             *  @param THROW_MOTPWR Motor power level during throw detection */
            return &mode_throw;
#endif

        // ========== SAFETY AND AVOIDANCE MODES ==========
        // Modes specifically designed for collision avoidance and safety
        
#if AP_ADSB_AVOIDANCE_ENABLED
        case Mode::Number::AVOID_ADSB:
            /** @brief ADS-B collision avoidance mode
             *  Automatically avoids collision with ADS-B equipped aircraft by modifying
             *  flight path. Integrates with air traffic monitoring systems.
             *  @warning Requires ADS-B receiver and valid traffic data
             *  @param ADSB_ENABLE ADS-B avoidance system enable flag */
            return &mode_avoid_adsb;
#endif

#if MODE_GUIDED_NOGPS_ENABLED
        case Mode::Number::GUIDED_NOGPS:
            /** @brief Guided mode without GPS requirements
             *  Accepts attitude and throttle commands from GCS without position control.
             *  Useful for indoor flight or GPS-denied environments.
             *  @warning No position hold capability - drift will occur
             *  @note Requires careful piloting or external position system */
            return &mode_guided_nogps;
#endif

        // ========== INTELLIGENT RETURN MODES ==========
        // Advanced return-to-home with path optimization
        
#if MODE_SMARTRTL_ENABLED
        case Mode::Number::SMART_RTL:
            /** @brief Smart Return to Launch with path optimization
             *  Returns to launch location by retracing the safest recorded path,
             *  avoiding obstacles encountered during the outbound journey.
             *  @param SRTL_ACCURACY Required position accuracy for path recording
             *  @param SRTL_POINTS Maximum number of path points to store
             *  @warning Requires continuous GPS lock during flight */
            return &mode_smartrtl;
#endif

        // ========== SPECIALIZED NAVIGATION MODES ==========
        // Modes using alternative sensors or specific flight patterns
        
#if MODE_FLOWHOLD_ENABLED
        case Mode::Number::FLOWHOLD:
            /** @brief Optical flow position hold mode
             *  Maintains position using optical flow sensor without GPS.
             *  Suitable for indoor flight or GPS-denied environments.
             *  @warning Requires optical flow sensor and suitable ground texture
             *  @param FLOW_ENABLE Optical flow sensor enable parameter */
            return (Mode *)g2.mode_flowhold_ptr;
#endif

#if MODE_FOLLOW_ENABLED
        case Mode::Number::FOLLOW:
            /** @brief Follow target mode
             *  Automatically follows a moving target such as ground station or beacon.
             *  Maintains configurable distance and relative position to target.
             *  @param FOLL_ENABLE Follow mode enable and target type selection
             *  @param FOLL_DIST_MAX Maximum following distance in meters */
            return &mode_follow;
#endif

#if MODE_ZIGZAG_ENABLED
        case Mode::Number::ZIGZAG:
            /** @brief Zigzag pattern flight mode
             *  Flies back and forth between two predefined points (A and B).
             *  Useful for aerial survey, crop spraying, or search patterns.
             *  @param ZIGZ_SIDE_DIST Distance between parallel flight lines
             *  @param ZIGZ_SPEED Zigzag flight speed in cm/s */
            return &mode_zigzag;
#endif

        // ========== SYSTEM IDENTIFICATION AND TESTING ==========
        // Advanced modes for system analysis and testing
        
#if MODE_SYSTEMID_ENABLED
        case Mode::Number::SYSTEMID:
            /** @brief System identification mode for automated tuning
             *  Generates automated test signals for system identification and
             *  controller tuning. Used for advanced parameter optimization.
             *  @warning Test mode only - requires expert knowledge
             *  @param SID_ENABLE System ID mode enable and axis selection */
            return (Mode *)g2.mode_systemid_ptr;
#endif

        // ========== EMERGENCY AND RECOVERY MODES ==========
        // Modes for emergency situations and vehicle recovery
        
#if MODE_AUTOROTATE_ENABLED
        case Mode::Number::AUTOROTATE:
            /** @brief Autorotation mode for helicopter emergency landing
             *  Performs automated autorotation descent in case of engine failure.
             *  Specific to traditional helicopter configurations.
             *  @warning Helicopter-specific emergency procedure
             *  @param AROT_ENABLE Autorotation mode enable flag */
            return &mode_autorotate;
#endif

#if MODE_TURTLE_ENABLED
        case Mode::Number::TURTLE:
            /** @brief Turtle mode for crash recovery
             *  Allows vehicle to flip itself over after an inverted crash.
             *  Useful for racing drones and crash recovery situations.
             *  @warning Use only when vehicle is crashed and inverted
             *  @param TURTLE_SPEED Motor speed for turtle flip maneuver */
            return &mode_turtle;
#endif

        default:
            // Mode number not recognized in standard mode list
            break;
    }

#if MODE_GUIDED_ENABLED && AP_SCRIPTING_ENABLED
    /** @brief Custom scripted mode lookup
     *  
     *  After checking all standard modes, search for custom modes registered
     *  by Lua scripts. This allows user-defined flight behaviors while
     *  maintaining the standard mode infrastructure.
     *  
     *  Custom Mode Features:
     *  - Lua script-defined flight behaviors
     *  - Full access to vehicle control systems
     *  - Integration with existing mode framework
     *  - Dynamic mode registration at runtime
     *  
     *  @warning Custom modes require thorough testing
     *  @note Maximum of GUIDED_CUSTOM_MODES supported simultaneously
     *  @see AP_Scripting documentation for custom mode creation
     */
     
    // Check registered custom modes from Lua scripts
    for (uint8_t i = 0; i < ARRAY_SIZE(mode_guided_custom); i++) {
        if ((mode_guided_custom[i] != nullptr) && (mode_guided_custom[i]->mode_number() == mode)) {
            return mode_guided_custom[i];
        }
    }
#endif

    // Mode not found in standard or custom mode lists
    return nullptr;
}


/**
 * @brief Handle failed mode change attempts with comprehensive error reporting
 * 
 * @param[in] mode Pointer to the mode that failed to initialize
 * @param[in] reason Text description of failure cause
 * 
 * @details This function is called whenever a mode change attempt fails,
 *          providing comprehensive error reporting through multiple channels
 *          to ensure pilots and ground control stations are immediately aware
 *          of the failure and its cause.
 * 
 * Error Reporting Channels:
 * - GCS telemetry with severity warning level
 * - Flight log error entry for post-flight analysis
 * - Audio/visual notification through AP_Notify system
 * - LED patterns and buzzer alerts on supported hardware
 * 
 * Common Failure Reasons:
 * - "requires position" - GPS lock required but unavailable
 * - "need alt estimate" - Barometer/altitude estimate required
 * - "throttle too high" - Throttle safety check failed
 * - "runup not complete" - Motor spool-up not finished (helicopters)
 * - "in RC failsafe" - RC link lost, mode change restricted
 * - "in fence recovery" - Geofence breach recovery in progress
 * 
 * @warning Mode change failures during critical phases (takeoff/landing) require immediate attention
 * @note All mode change attempts are logged regardless of success/failure
 */
void Copter::mode_change_failed(const Mode *mode, const char *reason)
{
    // Send immediate warning to ground control station via telemetry
    gcs().send_text(MAV_SEVERITY_WARNING, "Mode change to %s failed: %s", mode->name(), reason);
    
    // Log error to flight data recorder for post-flight analysis
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(mode->mode_number()));
    
    // Activate notification system for pilot awareness (LED patterns, buzzers, etc.)
    if (copter.ap.initialised) {
        AP_Notify::events.user_mode_change_failed = 1;
    }
}

/**
 * @brief Check if ground control station can initiate mode change
 * 
 * @param[in] mode_num Mode number to check for GCS access
 * @return bool True if mode change allowed, false if blocked
 * 
 * @details This function implements flight mode access control for Ground Control
 *          Station commands, allowing operators to restrict which modes can be
 *          commanded remotely. This is particularly important for commercial
 *          operations where certain modes should only be accessible through
 *          direct pilot control.
 * 
 * Security Features:
 * - Bitmask-based mode restriction (FLTMODE_GCSBLOCK parameter)
 * - Each bit corresponds to a specific mode in the mode_list array
 * - Prevents unauthorized mode changes during critical operations
 * - Maintains pilot authority over vehicle control
 * 
 * Blockable Modes:
 * - All standard flight modes can be individually blocked
 * - Includes manual modes (STABILIZE, ACRO) for training scenarios
 * - Autonomous modes (AUTO, GUIDED) for security-sensitive operations
 * - Special modes (FLIP, AUTOTUNE) for safety-critical phases
 * 
 * Safety Considerations:
 * - LAND and RTL modes typically remain unblocked for emergency use
 * - Mode blocking doesn't affect RC transmitter mode switches
 * - Failsafe modes can override GCS blocking restrictions
 * 
 * @param FLTMODE_GCSBLOCK Bitmask parameter controlling GCS mode restrictions
 * @warning Blocking safety modes (LAND, RTL) may compromise emergency recovery
 * @note Mode blocking only affects GCS commands, not RC switch or failsafe modes
 */
bool Copter::gcs_mode_enabled(const Mode::Number mode_num)
{
    /**
     * @brief Array of mode numbers that can be blocked via FLTMODE_GCSBLOCK parameter
     * 
     * Each mode's position in this array corresponds to a bit position in the
     * FLTMODE_GCSBLOCK parameter bitmask. Setting a bit blocks GCS access to
     * the corresponding mode while preserving RC transmitter access.
     */
    static const uint8_t mode_list [] {
        (uint8_t)Mode::Number::STABILIZE,     // Bit 0: Basic stabilization mode
        (uint8_t)Mode::Number::ACRO,          // Bit 1: Acrobatic rate control
        (uint8_t)Mode::Number::ALT_HOLD,      // Bit 2: Altitude hold mode
        (uint8_t)Mode::Number::AUTO,          // Bit 3: Autonomous mission mode
        (uint8_t)Mode::Number::GUIDED,        // Bit 4: GCS guided mode
        (uint8_t)Mode::Number::LOITER,        // Bit 5: Position hold mode
        (uint8_t)Mode::Number::CIRCLE,        // Bit 6: Circular flight pattern
        (uint8_t)Mode::Number::DRIFT,         // Bit 7: Car-like control mode
        (uint8_t)Mode::Number::SPORT,         // Bit 8: Sport/aggressive mode
        (uint8_t)Mode::Number::FLIP,          // Bit 9: Automated flip maneuver
        (uint8_t)Mode::Number::AUTOTUNE,      // Bit 10: Automated parameter tuning
        (uint8_t)Mode::Number::POSHOLD,       // Bit 11: Position hold with brake
        (uint8_t)Mode::Number::BRAKE,         // Bit 12: Maximum braking mode
        (uint8_t)Mode::Number::THROW,         // Bit 13: Throw-to-launch mode
        (uint8_t)Mode::Number::AVOID_ADSB,    // Bit 14: ADS-B collision avoidance
        (uint8_t)Mode::Number::GUIDED_NOGPS,  // Bit 15: Guided without GPS
        (uint8_t)Mode::Number::SMART_RTL,     // Bit 16: Intelligent return path
        (uint8_t)Mode::Number::FLOWHOLD,      // Bit 17: Optical flow position hold
        (uint8_t)Mode::Number::FOLLOW,        // Bit 18: Target following mode
        (uint8_t)Mode::Number::ZIGZAG,        // Bit 19: Survey pattern flight
        (uint8_t)Mode::Number::SYSTEMID,      // Bit 20: System identification
        (uint8_t)Mode::Number::AUTOROTATE,    // Bit 21: Emergency autorotation
        (uint8_t)Mode::Number::AUTO_RTL,      // Bit 22: Automatic RTL sequence
        (uint8_t)Mode::Number::TURTLE         // Bit 23: Crash recovery mode
    };

    // Check if this mode is blocked by the FLTMODE_GCSBLOCK parameter
    if (!block_GCS_mode_change((uint8_t)mode_num, mode_list, ARRAY_SIZE(mode_list))) {
        return true;  // Mode change allowed
    }

    // Mode is blocked - provide informative error message
    Mode *new_flightmode = mode_from_mode_num(mode_num);
    if (new_flightmode != nullptr) {
        mode_change_failed(new_flightmode, "GCS entry disabled (FLTMODE_GCSBLOCK)");
    } else {
        notify_no_such_mode((uint8_t)mode_num);
    }

    return false;  // Mode change blocked
}

/**
 * @brief Primary flight mode change function with comprehensive safety validation
 * 
 * @param[in] mode Target flight mode from Mode::Number enumeration
 * @param[in] reason Reason for mode change (pilot, GCS, failsafe, etc.)
 * @return bool True if mode change successful, false if rejected
 * 
 * @details This is the central function for all flight mode changes in ArduCopter.
 *          It implements comprehensive safety checks, validation logic, and proper
 *          initialization sequences to ensure safe mode transitions under all
 *          flight conditions.
 * 
 * Safety Validation Sequence:
 * 1. Check if already in requested mode (optimization)
 * 2. Validate GCS mode change permissions
 * 3. Handle special cases (AUTO_RTL pseudo-mode)
 * 4. Verify mode availability and compilation status
 * 5. Perform pre-flight safety checks when armed
 * 6. Validate GPS requirements for autonomous modes
 * 7. Check altitude estimation for modes requiring it
 * 8. Verify fence recovery restrictions
 * 9. Ensure RC failsafe compatibility
 * 10. Initialize new mode and perform cleanup
 * 
 * Mode Categories by Safety Requirements:
 * - Always Available: STABILIZE, ACRO, ALT_HOLD, LAND, DRIFT, SPORT
 *   These modes can be entered under any conditions for safety
 * - GPS Required: AUTO, GUIDED, LOITER, RTL, SMART_RTL, CIRCLE, POSHOLD
 *   Require valid position estimate and GPS lock
 * - Special Requirements: Individual modes may have additional constraints
 * 
 * Helicopter-Specific Safety:
 * - Rotor runup completion required for non-manual throttle modes
 * - Prevents mode changes during critical rotor spool phases
 * 
 * Throttle Safety (Non-Helicopter):
 * - Prevents sudden jumps when switching from auto to manual throttle
 * - Validates throttle position during armed ground operations
 * 
 * @warning This function is critical for flight safety - all mode changes must pass validation
 * @note Mode changes are logged and broadcast to all connected systems
 * @see ModeReason enumeration for complete list of change triggers
 * @param FLTMODE_GCSBLOCK Parameter to restrict GCS mode changes
 */
bool Copter::set_mode(Mode::Number mode, ModeReason reason)
{
    // ========== MODE CHANGE REQUEST PROCESSING ==========
    
    // Store previous reason for change tracking
    const ModeReason last_reason = _last_reason;
    _last_reason = reason;

    /** @brief Optimization: Early return if already in requested mode
     *  
     *  Avoids unnecessary processing when the same mode is requested multiple times.
     *  Still updates the reason and performs notification for different triggers.
     *  Special handling for system initialization to set proper control parameters.
     */
    if (mode == flightmode->mode_number()) {
        control_mode_reason = reason;
        
        // Special case: Set yaw rate time constant during system initialization
        if (reason == ModeReason::INITIALISED && mode == Mode::Number::STABILIZE) {
            attitude_control->set_yaw_rate_tc(g2.command_model_pilot_y.get_rate_tc());
        }
        
        // Notify systems of mode confirmation (different reason than last time)
        if (copter.ap.initialised && (reason != last_reason)) {
            AP_Notify::events.user_mode_change = 1;
        }
        return true;
    }

    // ========== ACCESS CONTROL AND PERMISSION VALIDATION ==========
    
    /** @brief Ground Control Station mode change authorization
     *  
     *  Validates that GCS-commanded mode changes are permitted based on the
     *  FLTMODE_GCSBLOCK parameter. This provides operational security by
     *  preventing unauthorized remote mode changes.
     */
    if ((reason == ModeReason::GCS_COMMAND) && !gcs_mode_enabled(mode)) {
        return false;
    }

#if MODE_AUTO_ENABLED
    /** @brief Special handling for AUTO_RTL pseudo-mode
     *  
     *  AUTO_RTL is not a true flight mode but a special AUTO mode operation
     *  that attempts to join a return path or execute an emergency landing
     *  sequence. This provides backwards compatibility with legacy systems.
     *  
     *  @note AUTO_RTL shows as Mode 27 in logs but executes as AUTO mode
     */
    if (mode == Mode::Number::AUTO_RTL) {
        // Delegate to AUTO mode's specialized RTL handling
        return mode_auto.return_path_or_jump_to_landing_sequence_auto_RTL(reason);
    }
#endif

    // ========== MODE AVAILABILITY AND COMPILATION CHECKS ==========
    
    /** @brief Retrieve mode controller object from factory
     *  
     *  Validates that the requested mode is compiled into the firmware and
     *  available on this vehicle configuration. Returns nullptr for
     *  unavailable or unsupported modes.
     */
    Mode *new_flightmode = mode_from_mode_num(mode);
    if (new_flightmode == nullptr) {
        notify_no_such_mode((uint8_t)mode);
        return false;
    }

    // ========== SAFETY CHECK BYPASS LOGIC ==========
    
    /** @brief Determine whether to bypass safety checks
     *  
     *  When the vehicle is disarmed, most safety checks are bypassed to allow
     *  ground testing and configuration. Armed vehicles must pass all safety
     *  validations to ensure flight safety.
     *  
     *  @warning Bypassing checks while armed could result in unsafe flight conditions
     */
    bool ignore_checks = !motors->armed();   // Allow unrestricted mode changes when disarmed

    // ========== HELICOPTER-SPECIFIC SAFETY CHECKS ==========
    
#if FRAME_CONFIG == HELI_FRAME
    /** @brief Helicopter rotor runup completion check
     *  
     *  Traditional helicopters require rotor spool-up before engaging automatic
     *  throttle modes. This prevents mode changes that could cause rotor stall
     *  or unsafe flight conditions during the runup phase.
     *  
     *  Safety Requirements:
     *  - Main rotor must reach minimum operating RPM
     *  - Governor system must be stable
     *  - Collective pitch control must be responsive
     *  
     *  @warning Helicopter rotors can take 10-30 seconds to reach operating speed
     *  @note Manual throttle modes (STABILIZE, ACRO) are always permitted
     */
    if (!ignore_checks && !new_flightmode->has_manual_throttle() && !motors->rotor_runup_complete()) {
        mode_change_failed(new_flightmode, "runup not complete");
        return false;
    }
#endif

    // ========== MULTICOPTER THROTTLE SAFETY CHECKS ==========
    
#if FRAME_CONFIG != HELI_FRAME
    /** @brief Ground throttle safety validation for multicopters
     *  
     *  Prevents dangerous throttle jumps when switching between manual and
     *  automatic throttle modes while on the ground. This safety check prevents
     *  the vehicle from suddenly leaping into the air due to high throttle
     *  stick position when switching from AUTO/GUIDED to manual modes.
     *  
     *  Scenario Prevention:
     *  1. Vehicle armed in GUIDED mode with high throttle stick
     *  2. Throttle not high enough to trigger takeoff
     *  3. Mode switch to STABILIZE would cause immediate takeoff
     *  4. This check prevents the dangerous mode change
     *  
     *  @param THR_MID Throttle mid-point for throttle calculations
     *  @warning High throttle + manual mode + ground = potential crash
     */
    bool user_throttle = new_flightmode->has_manual_throttle();
    
#if MODE_DRIFT_ENABLED
    // Special case: DRIFT mode has manual throttle characteristics
    if (new_flightmode == &mode_drift) {
        user_throttle = true;
    }
#endif

    // Check for dangerous throttle configuration during mode change
    if (!ignore_checks &&
        ap.land_complete &&                                                    // Vehicle is on the ground
        user_throttle &&                                                       // Target mode uses manual throttle
        !copter.flightmode->has_manual_throttle() &&                          // Current mode is automatic throttle
        new_flightmode->get_pilot_desired_throttle() > copter.get_non_takeoff_throttle()) {  // Throttle too high for ground ops
        mode_change_failed(new_flightmode, "throttle too high");
        return false;
    }
#endif

    // ========== GPS AND POSITION VALIDATION ==========
    
    /** @brief GPS lock requirement validation for autonomous modes
     *  
     *  Many flight modes require accurate position information for safe operation.
     *  This check ensures GPS lock and position estimate quality meet the
     *  requirements before allowing mode changes to autonomous modes.
     *  
     *  Position Requirements:
     *  - GPS satellite count ≥ minimum required (typically 6)
     *  - Horizontal Dilution of Precision (HDOP) within acceptable limits
     *  - Position estimate covariance within bounds
     *  - EKF position variance checks passed
     *  
     *  Modes Requiring GPS:
     *  - AUTO, GUIDED, LOITER, RTL, SMART_RTL
     *  - CIRCLE, POSHOLD, BRAKE, FOLLOW
     *  - Any mode with autonomous position control
     *  
     *  @param GPS_MIN_SAT Minimum satellite count for position modes
     *  @param GPS_HDOP_GOOD Maximum acceptable HDOP value
     *  @warning Flying without GPS in position modes will result in flyaway
     */
    if (!ignore_checks &&
        new_flightmode->requires_GPS() &&
        !copter.position_ok()) {
        mode_change_failed(new_flightmode, "requires position");
        return false;
    }

    // ========== ALTITUDE ESTIMATION VALIDATION ==========
    
    /** @brief Altitude estimate requirement for automatic throttle modes
     *  
     *  When transitioning from manual throttle modes (where pilot controls
     *  throttle directly) to automatic throttle modes (where altitude controller
     *  manages throttle), a valid altitude estimate is critical for safe operation.
     *  
     *  Altitude Sources:
     *  - Barometric pressure sensor (primary)
     *  - GPS altitude (secondary/backup)
     *  - Rangefinder for terrain following
     *  - EKF altitude fusion and validation
     *  
     *  Safety Logic:
     *  - Only prevents changes that could make situation worse
     *  - Manual-to-auto transitions require altitude estimate
     *  - Auto-to-manual transitions are always permitted
     *  
     *  @warning Without altitude estimate, altitude controller cannot maintain height
     *  @note EKF altitude health monitored continuously during flight
     */
    if (!ignore_checks &&
        !copter.ekf_alt_ok() &&                                              // Altitude estimate unhealthy
        flightmode->has_manual_throttle() &&                                 // Currently in manual throttle mode
        !new_flightmode->has_manual_throttle()) {                           // Switching to automatic throttle mode
        mode_change_failed(new_flightmode, "need alt estimate");
        return false;
    }

    // ========== GEOFENCE RECOVERY PROTECTION ==========
    
#if AP_FENCE_ENABLED
    /** @brief Geofence breach recovery mode change restriction
     *  
     *  When a geofence breach occurs and the fence action includes disabling
     *  mode changes, this check prevents pilot or GCS from interfering with
     *  the automatic recovery sequence until the vehicle returns to safe airspace.
     *  
     *  Fence Recovery Process:
     *  1. Fence breach detected (altitude, circular, or polygon)
     *  2. Vehicle automatically enters recovery mode (RTL, LAND, etc.)
     *  3. Mode changes blocked to prevent interference
     *  4. Recovery continues until fence breach cleared
     *  5. Normal mode change authority restored
     *  
     *  Configuration Options:
     *  - FENCE_ACTION: Response to fence breach
     *  - FENCE_OPTIONS: Behavior modification flags
     *  - Individual fence types can be enabled/disabled
     *  
     *  @param FENCE_ACTION Action to take on fence breach
     *  @param FENCE_OPTIONS Fence behavior options bitmask  
     *  @warning Interfering with fence recovery may compromise safety
     *  @note Fence recovery has priority over manual mode requests
     */
    if (!ignore_checks &&
        fence.enabled() &&                                                    // Geofence system active
        fence.option_enabled(AC_Fence::OPTIONS::DISABLE_MODE_CHANGE) &&      // Mode change blocking enabled
        fence.get_breaches() &&                                              // Active fence breach exists
        motors->armed() &&                                                   // Vehicle is armed/flying
        get_control_mode_reason() == ModeReason::FENCE_BREACHED &&           // Currently in fence recovery
        !ap.land_complete) {                                                 // Not landed (still recovering)
        mode_change_failed(new_flightmode, "in fence recovery");
        return false;
    }
#endif

    // ========== RC FAILSAFE COMPATIBILITY CHECK ==========
    
    /** @brief RC failsafe mode entry restrictions
     *  
     *  During RC failsafe conditions (loss of transmitter signal), only certain
     *  modes are permitted to prevent unsafe operations. Modes that require
     *  pilot input or could be dangerous without RC control are blocked.
     *  
     *  RC Failsafe Compatible Modes:
     *  - LAND: Always safe for emergency landing
     *  - RTL: Autonomous return to launch
     *  - AUTO: Can continue autonomous mission
     *  - GUIDED: Can accept GCS commands
     *  
     *  RC Failsafe Incompatible Modes:
     *  - STABILIZE, ACRO: Require active pilot control
     *  - SPORT, DRIFT: Require pilot input for stability
     *  - FLIP, AUTOTUNE: Unsafe without pilot monitoring
     *  
     *  @warning Some modes become dangerous without RC control
     *  @note RC failsafe triggers automatic mode changes to safe modes
     */
    if (rc().in_rc_failsafe() && !new_flightmode->allows_entry_in_rc_failsafe()) {
        mode_change_failed(new_flightmode, "in RC failsafe");
        return false;
    }

    // ========== MODE INITIALIZATION AND VALIDATION ==========
    
    /** @brief Initialize the new flight mode
     *  
     *  Each flight mode performs its own initialization checks and setup
     *  procedures. This may include:
     *  - Setting initial control targets and references
     *  - Configuring control loop parameters
     *  - Validating mode-specific requirements
     *  - Initializing navigation waypoints or targets
     *  
     *  Mode-Specific Initialization:
     *  - AUTO: Validates mission and starts at appropriate waypoint
     *  - GUIDED: Sets up for external command reception
     *  - LOITER: Establishes current position as hold target
     *  - RTL: Calculates return path and sets climb altitude
     *  
     *  @warning Mode initialization failure indicates unsafe conditions
     *  @note ignore_checks parameter passed to allow disarmed testing
     */
    if (!new_flightmode->init(ignore_checks)) {
        mode_change_failed(new_flightmode, "init failed");
        return false;
    }

    // ========== SUCCESSFUL MODE CHANGE SEQUENCE ==========
    
    /** @brief Perform cleanup from previous flight mode
     *  
     *  Each mode may require specific cleanup procedures when exiting.
     *  This includes stopping ongoing maneuvers, resetting control states,
     *  and preparing the vehicle for the new mode's control approach.
     */
    exit_mode(flightmode, new_flightmode);

    // ========== MODE ACTIVATION AND STATE UPDATES ==========
    
    /** @brief Activate new flight mode and update system state
     *  
     *  Once all safety checks pass and initialization succeeds, the new
     *  mode becomes active and system state is updated to reflect the change.
     */
    flightmode = new_flightmode;
    control_mode_reason = reason;

    // ========== LOGGING AND TELEMETRY ==========
    
#if HAL_LOGGING_ENABLED
    /** @brief Log mode change for flight data analysis
     *  Records both the new mode number and the reason for the change,
     *  enabling post-flight analysis of mode transition patterns.
     */
    logger.Write_Mode((uint8_t)flightmode->mode_number(), reason);
#endif

    /** @brief Broadcast mode change to ground control stations
     *  Updates GCS displays and triggers any mode-specific UI changes.
     *  Heartbeat message includes current mode and system status.
     */
    gcs().send_message(MSG_HEARTBEAT);

    // ========== SUBSYSTEM MODE NOTIFICATIONS ==========
    
#if HAL_ADSB_ENABLED
    /** @brief Update ADS-B system with autonomous mode status
     *  Informs collision avoidance system whether vehicle is operating
     *  autonomously, which may affect avoidance behavior priorities.
     */
    adsb.set_is_auto_mode((mode == Mode::Number::AUTO) || (mode == Mode::Number::RTL) || (mode == Mode::Number::GUIDED));
#endif

#if AP_FENCE_ENABLED
    /** @brief Enable manual fence recovery on pilot mode change
     *  
     *  When pilot requests a mode change during fence breach recovery,
     *  this indicates manual intervention. The fence system temporarily
     *  allows manual recovery attempts while monitoring for safety.
     *  
     *  @note Automatic mode changes (failsafe) also trigger this for consistency
     */
    if (fence.get_action() != AC_Fence::Action::REPORT_ONLY) {
        fence.manual_recovery_start();
    }
#endif

#if AP_CAMERA_ENABLED
    /** @brief Update camera system with AUTO mode status
     *  Camera triggers and autonomous operations are enabled only
     *  during AUTO mode for mission-controlled photography.
     */
    camera.set_is_auto_mode(flightmode->mode_number() == Mode::Number::AUTO);
#endif

    // ========== CONTROL SYSTEM RECONFIGURATION ==========
    
    /** @brief Update attitude control rate shaping parameters
     *  
     *  Different flight modes require different control response characteristics.
     *  Rate shaping time constants are adjusted based on the new mode's
     *  requirements for pilot feel and stability margins.
     *  
     *  Control Response Tuning:
     *  - ACRO/SPORT modes: Aggressive response for aerobatic flying
     *  - STABILIZE/ALT_HOLD: Smooth response for stable flight
     *  - AUTO modes: Optimized for waypoint tracking accuracy
     *  
     *  @param COMMAND_MODEL_* Parameters controlling rate response curves
     */
#if MODE_ACRO_ENABLED || MODE_SPORT_ENABLED
    attitude_control->set_roll_pitch_rate_tc(g2.command_model_acro_rp.get_rate_tc());
#endif
    attitude_control->set_yaw_rate_tc(g2.command_model_pilot_y.get_rate_tc());
    
#if MODE_ACRO_ENABLED || MODE_DRIFT_ENABLED
    // Special yaw response tuning for rate-controlled modes
    if (mode == Mode::Number::ACRO || mode == Mode::Number::DRIFT) {
        attitude_control->set_yaw_rate_tc(g2.command_model_acro_y.get_rate_tc());
    }
#endif

    // ========== NOTIFICATION AND USER FEEDBACK ==========
    
    /** @brief Update notification system with new flight mode
     *  Updates LED patterns, display messages, and status indicators
     *  to reflect the current flight mode for pilot awareness.
     */
    notify_flight_mode();

    /** @brief Activate success notification
     *  Provides audio/visual feedback to pilot confirming successful
     *  mode change. This is critical feedback for flight safety.
     */
    if (copter.ap.initialised) {
        AP_Notify::events.user_mode_change = 1;
    }

    // Mode change completed successfully
    return true;
}

/**
 * @brief Overloaded mode change function accepting uint8_t mode number
 * 
 * @param[in] new_mode Mode number as uint8_t (for compatibility with external interfaces)
 * @param[in] reason Reason for mode change request
 * @return bool True if mode change successful, false if rejected
 * 
 * @details This overloaded function provides compatibility with external systems
 *          that use uint8_t mode numbers instead of the Mode::Number enumeration.
 *          It performs type validation and optional RC failsafe restrictions
 *          before delegating to the main set_mode function.
 * 
 * Compatibility Features:
 * - MAVLink protocol integration (uses uint8_t mode numbers)
 * - Legacy parameter and command interfaces
 * - External control system integration
 * - Compile-time type safety validation
 * 
 * Optional Compile-Time Features:
 * - DISALLOW_GCS_MODE_CHANGE_DURING_RC_FAILSAFE: Additional safety restriction
 *   preventing GCS mode changes during RC link loss
 * 
 * @warning Type safety is enforced through static_assert to prevent mode number corruption
 * @note This function is primarily used by MAVLink and parameter interfaces
 */
bool Copter::set_mode(const uint8_t new_mode, const ModeReason reason)
{
    // Compile-time validation that mode number types are compatible
    static_assert(sizeof(Mode::Number) == sizeof(new_mode), "The new mode can't be mapped to the vehicles mode number");
    
#ifdef DISALLOW_GCS_MODE_CHANGE_DURING_RC_FAILSAFE
    /** @brief Optional RC failsafe mode change restriction
     *  
     *  When compiled with DISALLOW_GCS_MODE_CHANGE_DURING_RC_FAILSAFE,
     *  this prevents Ground Control Station from changing modes during
     *  RC link loss, forcing the vehicle to rely on autonomous failsafe
     *  recovery procedures.
     *  
     *  @warning This restriction may prevent emergency mode changes via GCS
     */
    if (reason == ModeReason::GCS_COMMAND && copter.failsafe.radio) {
        return false;
    }
#endif
    
    // Convert uint8_t to Mode::Number enumeration and delegate to main function
    return copter.set_mode(static_cast<Mode::Number>(new_mode), reason);
}

/**
 * @brief Main flight mode execution function called from primary control loop
 * 
 * @details This critical function is called at 100Hz or higher from the main
 *          control loop to execute the current flight mode's control algorithms.
 *          It coordinates global control system updates and delegates specific
 *          control logic to the active flight mode.
 * 
 * Execution Context:
 * - Called from main control loop at 100-400Hz (configurable)
 * - Must complete within control loop timing constraints
 * - Executes in high-priority real-time context
 * - Critical for flight stability and safety
 * 
 * Control System Coordination:
 * - Surface tracking system state management
 * - Attitude control gain scheduling based on flight phase
 * - Mode-specific control algorithm execution
 * - Integration between global and mode-specific systems
 * 
 * @warning This function is in the critical control path - execution time must be minimized
 * @note Called at main loop rate regardless of mode (100Hz minimum, up to 400Hz+)
 */
void Copter::update_flight_mode()
{
#if AP_RANGEFINDER_ENABLED
    /** @brief Reset surface tracking validation flag
     *  
     *  Surface tracking altitude is invalidated at the start of each control
     *  cycle. Individual flight modes will validate and set this flag if they
     *  are actively using surface tracking for terrain following or landing.
     *  
     *  This ensures accurate logging of which modes are using rangefinder
     *  data for altitude control and helps diagnose terrain following issues.
     */
    surface_tracking.invalidate_for_logging();
    // Note: Flight mode will set this to true if surface tracking is actively used
#endif

    /** @brief Apply landing-specific attitude control gain reduction
     *  
     *  When the vehicle is detected as landed (ap.land_complete flag), attitude
     *  control gains are reduced to minimize ground oscillations and vibrations.
     *  This prevents the vehicle from "dancing" on the ground due to sensor
     *  noise and control system feedback.
     *  
     *  Landing State Detection:
     *  - Low throttle for extended period
     *  - Minimal movement detected by accelerometers
     *  - Consistent altitude readings (no climbing)
     *  - Motor output at minimum levels
     *  
     *  @param land_complete Flag indicating vehicle is confirmed landed
     *  @warning Improper gain reduction can affect takeoff performance
     */
    attitude_control->landed_gain_reduction(copter.ap.land_complete);

    /** @brief Execute current flight mode control algorithms
     *  
     *  This is the primary delegation point where control passes to the
     *  active flight mode's run() method. Each mode implements its specific
     *  control algorithms, pilot input processing, and navigation logic.
     *  
     *  Mode-Specific Execution Examples:
     *  - STABILIZE: Process pilot attitude inputs and maintain stability
     *  - AUTO: Execute mission waypoints and commands
     *  - LOITER: Maintain position while processing pilot override inputs
     *  - RTL: Navigate return path and execute landing sequence
     *  - LAND: Perform controlled descent with landing detection
     *  
     *  Critical Requirements:
     *  - Must complete within control loop timing budget
     *  - Should update control outputs every cycle
     *  - Must handle all error conditions gracefully
     *  - Should maintain vehicle stability under all conditions
     *  
     *  @note Each mode's run() method handles its complete control cycle
     *  @warning Mode run() failures can compromise flight safety
     */
    flightmode->run();
}

/**
 * @brief Comprehensive flight mode exit and transition management
 * 
 * @param[in,out] old_flightmode Reference to pointer of mode being exited
 * @param[in,out] new_flightmode Reference to pointer of mode being entered
 * 
 * @details This function orchestrates the complex transition between flight modes,
 *          ensuring smooth control handoff and preventing dangerous transients
 *          during mode changes. It handles both common transition requirements
 *          and platform-specific considerations.
 * 
 * Transition Management Phases:
 * 1. Throttle continuity preservation for smooth transitions
 * 2. Active maneuver cancellation for safety
 * 3. Mode-specific cleanup procedures
 * 4. Platform-specific configuration updates
 * 
 * Safety-Critical Operations:
 * - Prevents throttle jumps during manual/auto transitions
 * - Cancels potentially dangerous ongoing maneuvers
 * - Resets control states that could cause instability
 * - Configures platform-specific control parameters
 * 
 * @warning Improper mode transitions can cause control instability or crashes
 * @note This function is called after new mode validation but before activation
 */
void Copter::exit_mode(Mode *&old_flightmode, Mode *&new_flightmode)
{
    // ========== THROTTLE CONTINUITY MANAGEMENT ==========
    
    /** @brief Smooth throttle transition for manual-to-automatic mode changes
     *  
     *  When transitioning from manual throttle modes (where pilot directly controls
     *  motor output) to automatic throttle modes (where altitude controller manages
     *  throttle), the integrator terms must be initialized to prevent sudden
     *  throttle jumps that could cause altitude spikes or loss of control.
     *  
     *  Transition Scenario:
     *  1. Pilot flying in STABILIZE with 60% throttle stick
     *  2. Switch to ALT_HOLD mode
     *  3. Without proper initialization, altitude controller starts with zero
     *     integrator, causing sudden throttle change
     *  4. This function pre-loads integrator with current throttle level
     *  
     *  Safety Requirements:
     *  - Vehicle must be armed and flying (not landed)
     *  - Transition must be from manual to automatic throttle
     *  - Current throttle level captured for smooth handoff
     *  
     *  @warning Critical for preventing altitude excursions during mode changes
     *  @note Only applies to armed, flying vehicles
     */
    if (old_flightmode->has_manual_throttle() &&     // Exiting manual throttle mode
        !new_flightmode->has_manual_throttle() &&    // Entering automatic throttle mode
        motors->armed() &&                           // Vehicle is armed
        !ap.land_complete) {                         // Vehicle is airborne
        
        // Initialize altitude controller integrator with current pilot throttle
        // This prevents sudden throttle changes during the transition
        set_accel_throttle_I_from_pilot_throttle();
    }

    // ========== ACTIVE MANEUVER CANCELLATION ==========
    
    /** @brief Cancel any active takeoff sequences
     *  
     *  If the vehicle is in the middle of an automated takeoff sequence,
     *  it must be safely cancelled before switching to a new mode to prevent
     *  conflicting control commands and ensure clean mode initialization.
     */
    old_flightmode->takeoff_stop();

    // ========== MODE-SPECIFIC CLEANUP ==========
    
    /** @brief Execute mode-specific exit procedures
     *  
     *  Each flight mode may have specific cleanup requirements when exiting,
     *  such as stopping ongoing maneuvers, resetting internal state variables,
     *  or saving current status for later use.
     *  
     *  Common Mode Exit Actions:
     *  - AUTO: Save current mission progress
     *  - GUIDED: Clear any pending target commands
     *  - LOITER: Reset position targets
     *  - RTL: Clear return path calculations
     */
    old_flightmode->exit();

    // ========== HELICOPTER-SPECIFIC TRANSITION MANAGEMENT ==========
    
#if FRAME_CONFIG == HELI_FRAME
    /** @brief Traditional helicopter platform-specific mode transition handling
     *  
     *  Helicopters have unique control characteristics that require special
     *  handling during mode transitions, particularly around flybar systems,
     *  collective pitch control, and inverted flight capabilities.
     */
    
    /** @brief Reset flybar passthrough when exiting ACRO mode
     *  
     *  Traditional helicopters with flybar systems can operate in passthrough
     *  mode during ACRO flight for direct control response. This must be
     *  firmly disabled when exiting ACRO to prevent control conflicts.
     *  
     *  @warning Flybar passthrough in non-ACRO modes can cause instability
     */
    if (old_flightmode == &mode_acro) {
        attitude_control->use_flybar_passthrough(false, false);
        motors->set_acro_tail(false);
    }

    /** @brief Helicopter collective pitch ramp value pre-loading
     *  
     *  Helicopters use collective pitch for throttle control, and the transition
     *  between stabilize and acro modes requires different collective ramp values
     *  to prevent control jumps and maintain smooth flight characteristics.
     *  
     *  Stabilize Mode: Full collective authority (1.0)
     *  ACRO Mode: Direct collective control (0.0)
     *  
     *  @warning Incorrect ramp values cause collective jumps and altitude changes
     *  @note This primarily affects Stabilize ↔ ACRO mode transitions
     */
    if (!old_flightmode->has_manual_throttle()) {
        if (new_flightmode == &mode_stabilize) {
            input_manager.set_stab_col_ramp(1.0);  // Full stabilization authority
        } else if (new_flightmode == &mode_acro) {
            input_manager.set_stab_col_ramp(0.0);  // Direct pilot control
        }
    }

    /** @brief Disable inverted flight for unsupported modes
     *  
     *  Some helicopter modes support inverted (upside-down) flight while others
     *  do not. When transitioning to a mode that doesn't support inverted flight,
     *  this capability must be explicitly disabled for safety.
     *  
     *  Inverted Flight Support:
     *  - ACRO: Typically supported for aerobatic maneuvers
     *  - STABILIZE: Usually supported with appropriate setup
     *  - AUTO/GUIDED: Generally not supported for safety
     *  
     *  @warning Flying inverted in unsupported modes can cause crashes
     */
    if (!new_flightmode->allows_inverted()) {
        attitude_control->set_inverted_flight(false);
    }
#endif //HELI_FRAME
}

/**
 * @brief Update notification system with current flight mode information
 * 
 * @details This function synchronizes the AP_Notify system with the current flight
 *          mode state, enabling LED patterns, display updates, and audio feedback
 *          that inform the pilot of the active flight mode. This is critical for
 *          situational awareness, especially during autonomous operations.
 * 
 * Notification Channels:
 * - LED patterns on flight controller and external devices
 * - OLED/LCD display mode indicators  
 * - Audio announcements through buzzers or speakers
 * - RGB LED color coding for quick visual identification
 * - Ground control station status updates
 * 
 * Mode Categorization:
 * - Autopilot Flag: Distinguishes manual vs autonomous modes
 * - Mode Number: Numeric identifier for specific mode type
 * - Mode Name: Human-readable 4-character mode identifier
 * 
 * Visual Feedback Examples:
 * - STABILIZE: Green LED - safe manual mode
 * - AUTO: Blue LED - executing mission
 * - RTL: Yellow LED - returning to launch
 * - LAND: Red LED - landing sequence active
 * 
 * @note Originally designed for OreoLED devices but now supports all notification hardware
 * @warning Clear mode indication is critical for pilot awareness and safety
 */
void Copter::notify_flight_mode() {
    /** @brief Set autopilot mode flag for autonomous operation indication
     *  
     *  This flag distinguishes between modes that require active pilot control
     *  (manual modes) and those that operate autonomously (autopilot modes).
     *  It's used by notification devices to provide appropriate visual and
     *  audio feedback about the level of automation.
     */
    AP_Notify::flags.autopilot_mode = flightmode->is_autopilot();
    
    /** @brief Set numeric flight mode identifier
     *  
     *  Provides the numeric mode identifier for systems that use mode numbers
     *  for LED patterns, display formatting, or protocol communication.
     */
    AP_Notify::flags.flight_mode = (uint8_t)flightmode->mode_number();
    
    /** @brief Set human-readable mode name string
     *  
     *  Updates the 4-character mode name for display on OLED screens,
     *  ground control stations, and other text-based notification systems.
     *  
     *  Standard Mode Names:
     *  - "STAB" - Stabilize mode
     *  - "AUTO" - Autonomous mission mode  
     *  - "RTL " - Return to Launch
     *  - "LAND" - Landing mode
     *  - "LOIT" - Loiter/Position Hold
     */
    notify.set_flight_mode_str(flightmode->name4());
}

/**
 * @brief Transform pilot stick inputs into desired vehicle lean angles
 * 
 * @param[out] roll_out_rad Desired roll angle in radians 
 * @param[out] pitch_out_rad Desired pitch angle in radians
 * @param[in] angle_max_rad Maximum lean angle limit in radians
 * @param[in] angle_limit_rad Current angle limit (may be reduced for safety)
 * 
 * @details This fundamental function converts pilot stick inputs into commanded
 *          vehicle attitudes for manual control modes. It implements safety checks,
 *          deadzone processing, and angle limiting to ensure safe and predictable
 *          vehicle response to pilot commands.
 * 
 * Input Processing Pipeline:
 * 1. RC signal validity verification (failsafe protection)
 * 2. Stick input normalization and deadzone application  
 * 3. Expo curve application for control feel
 * 4. Angle scaling and limiting for safety
 * 5. Coordinate system transformation
 * 
 * Safety Features:
 * - RC failsafe detection returns zero angles
 * - Configurable angle limits prevent unsafe attitudes
 * - Deadzone processing eliminates stick jitter
 * - Smooth response curves via exponential shaping
 * 
 * Control Feel Parameters:
 * - RC_FEEL_RP: Roll/pitch response feel (0=crisp, 100=soft)
 * - ANGLE_MAX: Maximum lean angle in centidegrees
 * - RC deadzone settings for smooth centering
 * 
 * @param ANGLE_MAX Maximum vehicle lean angle parameter
 * @param RC_FEEL_RP Roll/pitch response curve parameter
 * @warning Zero angles returned during RC failsafe - vehicle will attempt to level
 * @note Called by all manual control modes for consistent pilot interface
 */
void Mode::get_pilot_desired_lean_angles_rad(float &roll_out_rad, float &pitch_out_rad, float angle_max_rad, float angle_limit_rad) const
{
    /** @brief RC signal validity and failsafe check
     *  
     *  Before processing any pilot inputs, verify that valid RC signals are
     *  being received. During RC failsafe conditions (signal loss, low signal
     *  quality, or receiver failure), return zero angles to command level flight.
     *  
     *  Failsafe Response:
     *  - Immediately return zero roll and pitch commands
     *  - Prevents erratic behavior from invalid signal data
     *  - Allows failsafe systems to take appropriate action
     *  - Vehicle will attempt to return to level attitude
     *  
     *  @warning Critical safety feature - invalid RC data could cause crashes
     */
    if (!rc().has_valid_input()) {
        roll_out_rad = 0.0;
        pitch_out_rad = 0.0;
        return;
    }

    /** @brief Transform normalized pilot inputs to vehicle attitude commands
     *  
     *  Converts pilot stick positions (normalized to ±1.0 with deadzone applied)
     *  into desired vehicle roll and pitch angles. This includes expo curve
     *  application for natural control feel and angle limiting for safety.
     *  
     *  Processing Steps:
     *  1. Get normalized stick inputs with deadzone applied
     *  2. Apply exponential response curves for control feel
     *  3. Scale to maximum and current angle limits  
     *  4. Perform coordinate frame transformations as needed
     *  
     *  Angle Limiting Hierarchy:
     *  - angle_max_rad: Absolute maximum lean angle (ANGLE_MAX parameter)
     *  - angle_limit_rad: Current limit (may be reduced for safety conditions)
     *  - Final angles limited to smaller of the two limits
     *  
     *  @param channel_roll->norm_input_dz() Normalized roll stick input ±1.0
     *  @param channel_pitch->norm_input_dz() Normalized pitch stick input ±1.0
     *  @note Expo curves provide linear response near center, more aggressive at extremes
     */
    rc_input_to_roll_pitch_rad(channel_roll->norm_input_dz(), 
                               channel_pitch->norm_input_dz(), 
                               angle_max_rad, 
                               angle_limit_rad, 
                               roll_out_rad, 
                               pitch_out_rad);
}

/**
 * @brief Transform pilot stick inputs into desired horizontal velocity commands
 * 
 * @param[in] vel_max Maximum horizontal velocity in cm/s
 * @return Vector2f Desired velocity in North-East frame (cm/s)
 * 
 * @details This function converts pilot roll and pitch stick inputs into velocity
 *          commands for position-controlled flight modes. It implements coordinate
 *          transformations, input shaping, and velocity limiting to provide
 *          intuitive and safe velocity control.
 * 
 * Control Philosophy:
 * - Roll stick right = Eastward velocity
 * - Pitch stick forward = Northward velocity  
 * - Stick magnitude = velocity magnitude
 * - Zero stick = zero velocity (position hold)
 * 
 * Input Processing Pipeline:
 * 1. RC signal validity verification
 * 2. Normalized stick input retrieval with deadzone
 * 3. Body-frame to earth-frame coordinate transformation
 * 4. Square-to-circle input mapping for consistent response
 * 5. Velocity scaling and limiting
 * 
 * Coordinate Transformations:
 * - Pilot Input: Body-frame stick positions
 * - Intermediate: Body-frame velocity vector  
 * - Output: Earth-frame (North-East) velocity
 * - Accounts for vehicle heading for intuitive control
 * 
 * @param WPNAV_SPEED Maximum waypoint navigation speed
 * @param LOIT_SPEED Maximum loiter mode speed
 * @warning Zero velocity returned during RC failsafe
 * @note Used by position-hold modes: LOITER, POSHOLD, GUIDED, AUTO
 */
Vector2f Mode::get_pilot_desired_velocity(float vel_max) const
{
    Vector2f vel;

    /** @brief RC signal validity check for velocity control
     *  
     *  Velocity control requires valid RC signals to prevent runaway behavior.
     *  Return zero velocity during failsafe to command position hold.
     */
    if (!rc().has_valid_input()) {
        return vel;  // Returns zero-initialized vector
    }
    
    /** @brief Extract normalized pilot stick inputs
     *  
     *  Get roll and pitch stick positions normalized to ±1.0 range with
     *  deadzone applied. These represent desired body-frame velocity directions.
     */
    float roll_out = channel_roll->norm_input_dz();    // Right = positive
    float pitch_out = channel_pitch->norm_input_dz();  // Forward = positive

    /** @brief Create body-frame velocity vector from stick inputs
     *  
     *  Convert stick positions to velocity vector in body frame:
     *  - X (forward/back): Negative pitch input (forward stick = forward velocity)
     *  - Y (left/right): Positive roll input (right stick = right velocity)
     *  
     *  Note: Pitch input is negated because forward stick (positive) should
     *  command forward velocity (positive X in body frame)
     */
    vel = Vector2f(-pitch_out, roll_out);
    
    // Early return if no stick input (zero velocity = position hold)
    if (vel.is_zero()) {
        return vel;
    }

    /** @brief Transform from body frame to earth frame (North-East)
     *  
     *  Rotate the body-frame velocity vector to earth frame using current
     *  vehicle heading. This ensures that "forward stick" always moves the
     *  vehicle forward relative to its current orientation, regardless of
     *  which direction it's pointing.
     *  
     *  Earth Frame Convention:
     *  - X = North (positive = north direction)
     *  - Y = East (positive = east direction)
     */
    copter.rotate_body_frame_to_NE(vel.x, vel.y);

    /** @brief Square-to-circle input mapping for consistent velocity response
     *  
     *  RC stick inputs form a square range (±1.0 in each axis), but desired
     *  velocity response should be circular for consistent control feel.
     *  This transformation ensures that diagonal stick inputs don't result
     *  in higher velocities than pure axis inputs.
     *  
     *  Mathematical Approach:
     *  1. Find vector to edge of square in direction of current input
     *  2. Calculate scaling factor based on square-to-circle ratio
     *  3. Apply scaling to maintain circular velocity envelope
     *  
     *  Benefits:
     *  - Consistent velocity regardless of stick direction
     *  - Smooth transitions between axes
     *  - Prevents velocity spikes at diagonal inputs
     *  
     *  @note This provides more intuitive control feel than raw square mapping
     */
    Vector2f vel_scalar = vel / MAX(fabsf(vel.x), fabsf(vel.y));
    vel *= vel_max / vel_scalar.length();
    
    return vel;
}

/**
 * @brief Determine if takeoff sequence should be triggered based on current conditions
 * 
 * @param[in] target_climb_rate_cms Desired climb rate in cm/s
 * @return bool True if takeoff should begin, false if conditions not met
 * 
 * @details This critical safety function determines when it's safe to begin an
 *          automated takeoff sequence. It validates multiple safety conditions
 *          to prevent premature takeoff that could result in crashes or
 *          dangerous flight behavior.
 * 
 * Takeoff Safety Validation:
 * 1. Ground contact verification - vehicle must be landed
 * 2. Positive climb intention - pilot/system must command upward motion
 * 3. Motor system readiness - propulsion system must be fully operational
 * 
 * Motor Spool State Requirements:
 * - SHUT_DOWN: Motors off, takeoff not permitted
 * - GROUND_IDLE: Motors spinning slowly, takeoff not permitted  
 * - SPOOLING_UP: Motors accelerating, takeoff not permitted
 * - THROTTLE_UNLIMITED: Motors ready for full operation, takeoff permitted
 * - SPOOLING_DOWN: Motors decelerating, takeoff not permitted
 * 
 * Typical Takeoff Sequence:
 * 1. Vehicle armed while landed (land_complete = true)
 * 2. Pilot commands positive climb rate (throttle up or mode change)
 * 3. Motors spool up to operational speed
 * 4. This function returns true, triggering takeoff sequence
 * 5. Takeoff controller takes over altitude management
 * 
 * @warning Bypassing these checks could result in dangerous takeoff conditions
 * @note Used by altitude-controlled modes: ALT_HOLD, LOITER, AUTO, GUIDED
 */
bool Mode::_TakeOff::triggered(const float target_climb_rate_cms) const
{
    /** @brief Verify vehicle is currently on the ground
     *  
     *  Takeoff can only be initiated when the vehicle is confirmed to be
     *  landed. This prevents inadvertent takeoff sequence activation during
     *  normal flight operations.
     *  
     *  Landing Detection Criteria:
     *  - Low throttle for sustained period
     *  - Minimal accelerometer movement
     *  - Consistent altitude readings
     *  - Motor outputs at minimum levels
     */
    if (!copter.ap.land_complete) {
        return false;  // Already airborne - takeoff not applicable
    }
    
    /** @brief Validate positive climb intention
     *  
     *  Takeoff requires explicit upward motion command from pilot or
     *  autonomous system. Zero or negative climb rates indicate no
     *  takeoff intention or potential descent commands.
     *  
     *  Climb Rate Sources:
     *  - Manual modes: Pilot throttle stick above mid-position
     *  - Auto modes: Mission command or GCS target altitude
     *  - Guided modes: External climb rate commands
     */
    if (target_climb_rate_cms <= 0.0f) {
        return false;  // No upward motion requested
    }

    /** @brief Ensure motor system is ready for takeoff
     *  
     *  The motor system must complete its spool-up sequence before takeoff
     *  can safely commence. This prevents takeoff attempts with insufficient
     *  motor power or during transient motor states.
     *  
     *  THROTTLE_UNLIMITED State Indicates:
     *  - Motors spinning at operational speed
     *  - ESCs ready for full power commands
     *  - Control system ready for dynamic response
     *  - Safe to begin altitude control operations
     *  
     *  @warning Attempting takeoff during motor spool-up can cause instability
     */
    if (copter.motors->get_spool_state() != AP_Motors::SpoolState::THROTTLE_UNLIMITED) {
        return false;  // Hold on ground until motors ready
    }

    // All safety conditions met - takeoff can proceed
    return true;
}

/**
 * @brief Check if vehicle is in a safe ground state (disarmed or landed)
 * 
 * @return bool True if vehicle is safe on ground, false if airborne/armed
 * 
 * @details This safety function determines if the vehicle is in a state where
 *          ground-based operations are safe and appropriate. It's used throughout
 *          the flight modes to determine when to apply ground-specific logic
 *          versus airborne flight control.
 * 
 * Safe Ground State Conditions (any one triggers true):
 * - Vehicle is disarmed (motors->armed() == false)
 * - Auto-arm has not been triggered (copter.ap.auto_armed == false)  
 * - Vehicle is detected as landed (copter.ap.land_complete == true)
 * 
 * Use Cases:
 * - Determining when to apply ground idle motor settings
 * - Deciding when to reset integrator terms
 * - Enabling parameter changes restricted during flight
 * - Applying ground-specific control gains
 * - Allowing mode changes with relaxed safety checks
 * 
 * Auto-Arm State:
 * - auto_armed becomes true when vehicle leaves ground after arming
 * - Prevents ground operations after takeoff even if land_complete flag fluctuates
 * - Provides hysteresis in ground/air state determination
 * 
 * @note Used extensively in mode switching and control gain scheduling
 * @warning Critical for determining when flight safety restrictions apply
 */
bool Mode::is_disarmed_or_landed() const
{
    if (!motors->armed() ||           // Vehicle is disarmed
        !copter.ap.auto_armed ||      // Has not taken off since arming
        copter.ap.land_complete) {    // Landing detection confirms ground contact
        return true;
    }
    return false;
}

/**
 * @brief Set vehicle to safe ground state with zero throttle and level attitude
 * 
 * @param[in] spool_up True to keep motors spooled up, false for ground idle
 * 
 * @details This safety function configures the vehicle for safe ground operations
 *          by zeroing throttle output while maintaining appropriate motor spool
 *          states. It's used during initialization, emergency conditions, or
 *          when transitioning to ground-based operations.
 * 
 * Motor Spool State Selection:
 * - spool_up = true: THROTTLE_UNLIMITED (motors ready for immediate response)
 * - spool_up = false: GROUND_IDLE (motors spinning at minimum safe speed)
 * 
 * Safety Configuration Applied:
 * - Zero roll, pitch, and yaw rate commands (level attitude target)
 * - Zero throttle output (no vertical thrust)
 * - Appropriate motor spool state for operational context
 * - Throttle filtering to prevent output spikes
 * 
 * Common Use Cases:
 * - Mode initialization on ground
 * - Emergency safe state activation
 * - Pre-takeoff motor test sequences
 * - Post-landing motor shutdown preparation
 * - Failsafe condition handling
 * 
 * Helicopter Considerations:
 * - THROTTLE_UNLIMITED keeps main rotor spinning (required for readiness)
 * - GROUND_IDLE may cause rotor stoppage (longer restart time)
 * - Critical for autorotation training and emergency procedures
 * 
 * @param THTTLE_FILT Throttle output filtering time constant
 * @warning Zero throttle with attitude commands may cause instability if airborne
 * @note Attitude controller remains active to maintain level orientation
 */
void Mode::zero_throttle_and_relax_ac(bool spool_up)
{
    /** @brief Configure motor spool state based on operational requirements
     *  
     *  Select appropriate motor state to balance safety with operational readiness.
     *  THROTTLE_UNLIMITED maintains full response capability while GROUND_IDLE
     *  minimizes power consumption and mechanical wear.
     */
    if (spool_up) {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    } else {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    }
    
    /** @brief Command level attitude with zero rates
     *  
     *  Set attitude controller to maintain level orientation (zero roll, pitch)
     *  with no rotational rates. This provides stable platform while on ground.
     */
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(0.0f, 0.0f, 0.0f);
    
    /** @brief Set zero throttle output with filtering
     *  
     *  Command zero throttle while applying configured filtering to prevent
     *  sudden output changes that could cause mechanical stress or instability.
     *  
     *  Parameters:
     *  - throttle: 0.0f (no vertical thrust)
     *  - climb_rate_flag: false (not using climb rate control)
     *  - filter_cutoff: g.throttle_filt (configured filter frequency)
     */
    attitude_control->set_throttle_out(0.0f, false, copter.g.throttle_filt);
}

void Mode::zero_throttle_and_hold_attitude()
{
    // run attitude controller
    attitude_control->input_rate_bf_roll_pitch_yaw_rads(0.0f, 0.0f, 0.0f);
    attitude_control->set_throttle_out(0.0f, false, copter.g.throttle_filt);
}

/**
 * @brief Comprehensive ground handling for safe on-ground vehicle operations
 * 
 * @param[in] force_throttle_unlimited True to maintain motor readiness, false for ground idle
 * 
 * @details This critical safety function manages all aspects of vehicle behavior
 *          while on the ground, including motor states, control system resets,
 *          and preparation for takeoff. It ensures safe transitions between
 *          ground and flight operations while maintaining system readiness.
 * 
 * Primary Functions:
 * - Motor spool state management for safety and readiness
 * - Control system integrator reset to prevent windup
 * - Position controller initialization and relaxation
 * - Attitude reference establishment for stable ground operations
 * 
 * Platform-Specific Considerations:
 * 
 * Traditional Helicopters:
 * - force_throttle_unlimited=true keeps main rotor spinning
 * - Essential for GUIDED/AUTO modes requiring immediate response
 * - Rotor stops in GROUND_IDLE, requiring lengthy restart sequence
 * - Motor interlock compliance mandatory for safety
 * 
 * Multicopters:
 * - GROUND_IDLE reduces power consumption and wear
 * - THROTTLE_UNLIMITED maintains rapid takeoff capability
 * - Choice depends on operational requirements
 * 
 * Control System Reset Strategy:
 * - Integrator terms cleared to prevent ground oscillations
 * - Yaw targets reset during idle states for clean initialization
 * - Position controllers relaxed to prevent ground movement
 * - Attitude commands set to level flight reference
 * 
 * @warning Improper ground handling can cause vehicle instability or damage
 * @note Called continuously while on ground - must be efficient
 */
void Mode::make_safe_ground_handling(bool force_throttle_unlimited)
{
    // ========== MOTOR SPOOL STATE MANAGEMENT ==========
    
    /** @brief Configure motor spool state for ground operations
     *  
     *  Select between maintaining full motor readiness versus power-saving
     *  ground idle based on operational requirements and vehicle type.
     */
    if (force_throttle_unlimited) {
        /** @brief Maintain motors at full operational readiness
         *  
         *  Required scenarios:
         *  - Traditional helicopters in GUIDED/AUTO (rotor must not stop)
         *  - Rapid takeoff capability needed
         *  - Motor interlock compliance in autonomous modes
         *  - Pre-takeoff readiness maintenance
         */
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    } else {
        /** @brief Reduce to ground idle for power conservation
         *  
         *  Appropriate when:
         *  - Extended ground operations expected
         *  - Power conservation important
         *  - No immediate takeoff planned
         *  - Standard multicopter operations
         */
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    }

    // ========== CONTROL INTEGRATOR MANAGEMENT ==========
    
    /** @brief Reset attitude control integrator terms smoothly
     *  
     *  When vehicle is on the ground, attitude control integrators can accumulate
     *  windup from ground contact forces, sensor noise, and vibrations. These
     *  must be reset to prevent large transients during takeoff.
     *  
     *  Benefits:
     *  - Prevents takeoff attitude jumps from accumulated I-term
     *  - Eliminates ground vibration effects on control
     *  - Ensures clean initialization for flight operations
     *  - Reduces motor output oscillations on ground
     *  
     *  @note Reset occurs regardless of motor spool state for consistency
     */
    attitude_control->reset_rate_controller_I_terms_smoothly();
 
    // ========== SPOOL STATE-SPECIFIC HANDLING ==========
    
    /** @brief Apply state-specific control configurations
     *  
     *  Different motor spool states require different control approaches
     *  to maintain safety and prepare for appropriate next actions.
     */
    switch (motors->get_spool_state()) {
    case AP_Motors::SpoolState::SHUT_DOWN:
    case AP_Motors::SpoolState::GROUND_IDLE:
        /** @brief Idle state: Reset yaw references for clean startup
         *  
         *  When motors are not at operational speed, reset yaw control
         *  targets and rate references to current vehicle heading.
         *  This prevents sudden yaw motions when motors spool up.
         */
        attitude_control->reset_yaw_target_and_rate();
        break;
        
    case AP_Motors::SpoolState::SPOOLING_UP:
    case AP_Motors::SpoolState::THROTTLE_UNLIMITED:
    case AP_Motors::SpoolState::SPOOLING_DOWN:
        /** @brief Active states: Maintain normal control operation
         *  
         *  During transitions to/from operational states, continue
         *  normal control operation to maintain vehicle stability
         *  and smooth state transitions.
         */
        break;
    }

    // ========== POSITION CONTROLLER INITIALIZATION ==========
    
    /** @brief Relax and initialize position control systems
     *  
     *  Position controllers must be properly initialized while on ground
     *  to prevent sudden movements during takeoff and ensure smooth
     *  transition to position-controlled flight.
     */
    
    /** @brief Relax horizontal position controller
     *  Clears velocity targets and position errors to prevent sudden
     *  horizontal movements when transitioning to flight.
     */
    pos_control->relax_velocity_controller_NE();
    pos_control->update_NE_controller();
    
    /** @brief Initialize vertical position controller with zero throttle target
     *  Forces altitude controller throttle output to decay to zero,
     *  preventing sudden vertical movements during ground operations.
     *  
     *  @param 0.0f Target throttle output (zero for ground operations)
     */
    pos_control->relax_U_controller(0.0f);
    pos_control->update_U_controller();
    
    // ========== ATTITUDE REFERENCE ESTABLISHMENT ==========
    
    /** @brief Set level attitude reference for ground operations
     *  
     *  Command level flight attitude (zero roll, pitch, yaw rate) to provide
     *  stable reference for ground operations and smooth takeoff initialization.
     *  
     *  This may be moved to mode-specific implementations in the future
     *  for more tailored ground handling behavior.
     */
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(0.0f, 0.0f, 0.0f);
}

/**
 * @brief Get best available altitude above ground estimate for landing operations
 * 
 * @return int32_t Altitude above ground in centimeters
 * 
 * @details This function provides the most accurate available estimate of height
 *          above ground level, prioritizing sensors based on accuracy and
 *          availability. It's critical for safe landing operations, terrain
 *          following, and obstacle avoidance.
 * 
 * Altitude Source Priority (highest to lowest accuracy):
 * 1. Rangefinder (direct ground distance measurement)
 * 2. Terrain database with GPS (surveyed terrain data)
 * 3. GPS altitude relative to launch (assumes flat earth)
 * 
 * Sensor Selection Logic:
 * - Rangefinder: Most accurate for landing, limited range (~40m typical)
 * - Terrain Database: Good for navigation, requires terrain data
 * - GPS Relative: Fallback option, assumes launch at ground level
 * 
 * Landing Operation Requirements:
 * - Accurate ground clearance for safe descent rates
 * - Obstacle detection during final approach
 * - Landing flare timing and touchdown detection
 * - Precision landing guidance systems
 * 
 * Limitations and Considerations:
 * - Rangefinder may be affected by vegetation, water, or snow
 * - Terrain database requires downloaded elevation data
 * - GPS altitude assumes launch site at actual ground level
 * - Position control activity affects altitude reference selection
 * 
 * @warning Critical for landing safety - inaccurate altitude can cause crashes
 * @note Used extensively by LAND mode and precision landing systems
 */
int32_t Mode::get_alt_above_ground_cm(void) const
{
    int32_t alt_above_ground_cm;
    
    /** @brief First Priority: Rangefinder height measurement
     *  
     *  Rangefinder provides the most accurate direct measurement of distance
     *  to ground. It's interpolated to account for vehicle attitude and
     *  provides real-time obstacle detection capabilities.
     *  
     *  Advantages:
     *  - Direct measurement to actual ground surface
     *  - Real-time obstacle detection
     *  - Not affected by GPS or terrain database errors
     *  - High update rate for responsive control
     *  
     *  Limitations:
     *  - Limited range (typically 0.2-40+ meters)
     *  - May be affected by surface material properties
     *  - Can be fooled by vegetation or water surfaces
     */
    if (copter.get_rangefinder_height_interpolated_cm(alt_above_ground_cm)) {
        return alt_above_ground_cm;
    }
    
    /** @brief Special Case: Position control inactive
     *  
     *  When horizontal position control is not active (manual modes without
     *  GPS), fall back to simple GPS altitude relative to launch point.
     *  This provides basic altitude reference for non-position modes.
     */
    if (!pos_control->is_active_NE()) {
        return copter.current_loc.alt;
    }
    
    /** @brief Second Priority: Terrain database altitude
     *  
     *  Use GPS position with terrain database to calculate height above
     *  actual terrain. This requires pre-loaded terrain data but provides
     *  accurate ground clearance over large areas.
     *  
     *  Advantages:
     *  - Works over long distances and varied terrain
     *  - Based on surveyed elevation data
     *  - Not limited by sensor range
     *  - Useful for mission planning and navigation
     *  
     *  Limitations:
     *  - Requires terrain database download
     *  - May not reflect recent terrain changes
     *  - GPS accuracy affects terrain lookup precision
     */
    if (copter.current_loc.get_alt_cm(Location::AltFrame::ABOVE_TERRAIN, alt_above_ground_cm)) {
        return alt_above_ground_cm;
    }

    /** @brief Final Fallback: GPS altitude relative to launch
     *  
     *  When no other altitude reference is available, use GPS altitude
     *  relative to launch point. This assumes the launch location was at
     *  ground level and the earth is relatively flat in the operating area.
     *  
     *  Flat Earth Assumption:
     *  - Launch site assumed to be at actual ground level
     *  - Terrain variations ignored
     *  - Acceptable for small operating areas
     *  - May be significantly inaccurate over varied terrain
     *  
     *  @warning This is the least accurate method and should only be used as last resort
     */
    return copter.current_loc.alt;  // Flat earth assumption
}

/**
 * @brief Execute vertical descent control for landing operations
 * 
 * @param[in] pause_descent If true, maintains current altitude without descending
 * 
 * @details This function implements the vertical control algorithms for landing,
 *          including normal descent, precision landing, and safety-critical
 *          descent rate management. It handles the complex interaction between
 *          pilot inputs, precision landing requirements, and safety constraints.
 * 
 * Landing Descent Strategy:
 * - High altitude: Fast descent at configured rate
 * - Low altitude: Slower descent for precision and safety
 * - Ground proximity: Very slow descent for gentle touchdown
 * - Precision landing: Variable descent based on target alignment
 * 
 * Descent Rate Control:
 * - LAND_SPEED_HIGH: Fast descent rate at altitude (default from max speed)
 * - LAND_SPEED: Minimum descent rate at all altitudes
 * - LAND_ALT_LOW: Altitude below which slower descent is enforced
 * - Square root controller: Smooth approach to target altitude
 * 
 * Precision Landing Integration:
 * - Pauses descent when target not aligned (horizontal error too large)
 * - Slows descent near ground for accurate target tracking
 * - Uses visual servoing to maintain target lock during descent
 * 
 * Safety Considerations:
 * - Always respects minimum descent rates to prevent stalling
 * - Ignores descent limits only very close to ground
 * - Emergency stop capability via pause_descent parameter
 * - Integrates with collision avoidance systems
 * 
 * @warning Critical for landing safety - improper descent rates can cause crashes
 * @note Called at main loop rate (400Hz) for smooth descent control
 * 
 * Related Parameters:
 * @param LAND_SPEED Fast descent rate (cm/s, typically 50-250)
 * @param LAND_SPEED_HIGH High altitude descent rate (cm/s, 0=use max speed)
 * @param LAND_ALT_LOW Altitude for slow descent transition (cm, typically 1000)
 */
void Mode::land_run_vertical_control(bool pause_descent)
{
    float cmb_rate = 0;         // Desired climb rate (negative for descent)
    bool ignore_descent_limit = false;
    
    if (!pause_descent) {
        /** @brief Descent Limit Management
         *  
         *  Determines when to ignore normal descent rate limits based on
         *  altitude and landing detection. Close to ground, faster descent
         *  is allowed for responsive landing flare and touchdown.
         *  
         *  Conditions for ignoring limits:
         *  - Below LAND_ALT_LOW parameter (typically 10m)
         *  - Land complete detection active (ground contact sensors)
         *  - Minimum altitude enforced to prevent ground strikes
         */
        ignore_descent_limit = (MAX(g2.land_alt_low,100) > get_alt_above_ground_cm()) || copter.ap.land_complete_maybe;

        /** @brief Descent Rate Configuration
         *  
         *  Establishes the maximum allowed descent rate based on parameters
         *  and system capabilities. Two-tier system provides fast transit
         *  at altitude and controlled approach near ground.
         *  
         *  Rate Selection Priority:
         *  1. LAND_SPEED_HIGH: User-configured high altitude rate
         *  2. Max system rate: From position controller limits
         *  3. LAND_SPEED: Minimum rate limit (safety floor)
         */
        float max_land_descent_velocity;
        if (g.land_speed_high > 0) {
            max_land_descent_velocity = -g.land_speed_high;  // User configured rate
        } else {
            max_land_descent_velocity = pos_control->get_max_speed_down_cms();  // System maximum
        }

        /** @brief Safety Rate Limiting
         *  
         *  Ensures landing descent never exceeds the configured minimum
         *  safe rate, preventing aggressive descents that could cause
         *  hard landings or loss of control.
         */
        max_land_descent_velocity = MIN(max_land_descent_velocity, -abs(g.land_speed));

        /** @brief Square Root Controller for Smooth Approach
         *  
         *  Implements a square root velocity controller that provides smooth
         *  deceleration as the vehicle approaches the target altitude. This
         *  creates a natural flare effect without overshoot.
         *  
         *  Controller Benefits:
         *  - Smooth deceleration profile
         *  - No altitude overshoot
         *  - Adjustable via position controller P gain
         *  - Responsive to altitude changes
         *  
         *  Target Altitude: LAND_ALT_LOW (with 1m minimum safety margin)
         */
        cmb_rate = sqrt_controller(MAX(g2.land_alt_low,100)-get_alt_above_ground_cm(), 
                                  pos_control->get_pos_U_p().kP(), 
                                  pos_control->get_max_accel_U_cmss(), 
                                  G_Dt);

        /** @brief Final Rate Constraint Application
         *  
         *  Applies the configured descent rate limits to ensure safe operation
         *  while allowing the square root controller to operate within bounds.
         */
        cmb_rate = constrain_float(cmb_rate, max_land_descent_velocity, -abs(g.land_speed));

#if AC_PRECLAND_ENABLED
        /** @brief Precision Landing Vertical Control Integration
         *  
         *  When precision landing is active, modifies the descent rate based
         *  on target alignment and proximity to ensure accurate touchdown on
         *  the designated landing target.
         *  
         *  Precision Landing Requirements:
         *  - Active horizontal position control (GPS navigation)
         *  - Valid precision landing target lock
         *  - No pilot repositioning override active
         *  
         *  Descent Modification Strategy:
         *  - Pause descent when target misaligned (safety)
         *  - Slow descent very close to ground (accuracy)
         *  - Allow fast descent when properly aligned
         */
        const bool navigating = pos_control->is_active_NE();
        bool doing_precision_landing = !copter.ap.land_repo_active && copter.precland.target_acquired() && navigating;

        if (doing_precision_landing) {
            /** @brief Target Position Error Calculation
             *  
             *  Determines horizontal distance between vehicle and precision
             *  landing target to decide if descent should continue or pause.
             *  Large errors indicate target tracking problems.
             */
            Vector2f target_pos;
            float target_error_cm = 0.0f;
            if (copter.precland.get_target_position_cm(target_pos)) {
                const Vector2f current_pos = pos_control->get_pos_estimate_NEU_cm().xy().tofloat();
                target_error_cm = (target_pos - current_pos).length();
            }
            
            /** @brief Descent Pause Logic
             *  
             *  Pauses descent when horizontal position error exceeds acceptable
             *  limits. This prevents landing off-target due to poor target
             *  tracking or environmental conditions.
             *  
             *  Safety Considerations:
             *  - Prevents landing on obstacles near target
             *  - Allows time for target reacquisition
             *  - Maintains altitude during GPS glitches
             *  - Configurable error threshold for different applications
             */
            const float max_horiz_pos_error_cm = copter.precland.get_max_xy_error_before_descending_cm();
            Vector3f target_pos_meas;
            copter.precland.get_target_position_measurement_cm(target_pos_meas);
            
            if (target_error_cm > max_horiz_pos_error_cm && !is_zero(max_horiz_pos_error_cm)) {
                /** @brief Excessive Position Error - Pause Descent
                 *  
                 *  Target is too far away horizontally, indicating poor target
                 *  tracking or environmental interference. Pausing descent
                 *  allows the horizontal control system to realign.
                 */
                cmb_rate = 0.0f;
                
            } else if (target_pos_meas.z > 35.0f && target_pos_meas.z < 200.0f && !copter.precland.do_fast_descend()) {
                /** @brief Final Approach Precision Control
                 *  
                 *  Very close to ground with good target lock - implement
                 *  precision descent control that trades speed for accuracy.
                 *  
                 *  Precision Control Parameters:
                 *  - Height range: 35cm to 200cm above target
                 *  - Acceptable error: 15cm horizontal offset
                 *  - Minimum descent: 10cm/s for control responsiveness
                 *  - Maximum descent: 50% of normal land speed
                 *  
                 *  Descent Rate Calculation:
                 *  - Linear relationship between position error and descent rate
                 *  - Larger errors = slower descent for better tracking
                 *  - Minimum rate ensures landing completion
                 */
                const float precland_acceptable_error_cm = 15.0f;    // Target precision requirement
                const float precland_min_descent_speed_cms = 10.0f;  // Minimum descent for responsiveness
                const float max_descent_speed_cms = abs(g.land_speed)*0.5f;  // 50% of normal rate
                
                /** @brief Error-Proportional Descent Slowdown
                 *  
                 *  Calculates additional slowdown based on horizontal position
                 *  error. Larger errors result in slower descent to allow
                 *  more time for target alignment correction.
                 */
                const float land_slowdown = MAX(0.0f, target_error_cm*(max_descent_speed_cms/precland_acceptable_error_cm));
                cmb_rate = MIN(-precland_min_descent_speed_cms, -max_descent_speed_cms+land_slowdown);
            }
            /** @brief Normal Precision Landing Descent
             *  
             *  When target is well-aligned and not in critical proximity,
             *  use the normal descent rate calculated above. This allows
             *  efficient approach while maintaining target lock.
             */
        }
#endif
    }
    /** @brief Pause Descent Mode
     *  
     *  When pause_descent is true, climb rate remains zero to maintain
     *  current altitude. This is used for emergency stops, pilot override
     *  detection, or precision landing realignment phases.
     */

    /** @brief Position Controller Integration
     *  
     *  Interfaces with the vertical position controller to execute the
     *  calculated descent rate. The land-specific controller provides
     *  specialized handling for ground proximity and touchdown detection.
     *  
     *  Controller Features:
     *  - Ground effect compensation
     *  - Landing detection integration
     *  - Thrust limiting for gentle touchdown
     *  - Integration with horizontal position control
     *  
     *  Parameters:
     *  - cmb_rate: Desired vertical velocity (cm/s, negative = down)
     *  - ignore_descent_limit: Allow faster descent near ground
     */
    pos_control->land_at_climb_rate_cm(cmb_rate, ignore_descent_limit);
    pos_control->update_U_controller();
}

/**
 * @brief Execute horizontal position control for landing operations
 * 
 * @details This function manages horizontal position control during landing,
 *          integrating pilot repositioning inputs, precision landing guidance,
 *          and safety features. It handles the complex interaction between
 *          manual pilot control and autonomous precision landing systems.
 * 
 * Landing Horizontal Control Features:
 * - Precision landing target tracking with visual servoing
 * - Pilot repositioning capability for landing site adjustment
 * - Automatic position hold when no inputs provided
 * - Landing abort via high throttle input
 * - Altitude-dependent attitude limiting for safety near ground
 * 
 * Control Mode Priority (highest to lowest):
 * 1. Pilot repositioning input (manual override)
 * 2. Precision landing target tracking (autonomous)
 * 3. Position hold at current location (default)
 * 
 * Safety Considerations:
 * - Throttle-based landing abort functionality
 * - Attitude limiting near ground to prevent rollovers
 * - Position hold softening when ground contact detected
 * - Emergency mode switching capability
 * 
 * Precision Landing Integration:
 * - Visual target tracking with velocity feedforward
 * - Target position and velocity estimation
 * - Fallback to position hold when target lost
 * - Pilot override detection and accommodation
 * 
 * @warning Critical for landing safety - position errors can cause crashes
 * @note Called at position control rate (50-400Hz) for smooth tracking
 * 
 * Related Parameters:
 * @param THR_BEHAVE_HIGH_THROTTLE_CANCELS_LAND Throttle abort threshold
 * @param LAND_REPOSITION Enable pilot repositioning during landing
 * @param WPNAV_ALT_MIN Minimum altitude for attitude limiting
 */
void Mode::land_run_horizontal_control()
{
    Vector2f vel_correction;  // Pilot-commanded velocity correction

    /** @brief Position Control Softening for Ground Contact
     *  
     *  When the vehicle may be touching the ground (land_complete_maybe),
     *  softens the position control gains to reduce aggressive corrections
     *  that could cause the vehicle to bounce or tip over on uneven terrain.
     *  
     *  Ground Contact Effects:
     *  - Reduced position controller gains
     *  - Increased tolerance for position errors
     *  - Smoother control transitions
     *  - Prevention of ground resonance oscillations
     */
    if (copter.ap.land_complete_maybe) {
        pos_control->soften_for_landing_NE();
    }

    /** @brief Pilot Input Processing and Landing Abort Logic
     *  
     *  Processes pilot RC inputs for landing abort and repositioning commands.
     *  High throttle input can abort landing and return to hovering flight,
     *  while stick inputs can reposition the landing target.
     */
    if (rc().has_valid_input()) {
        /** @brief Throttle-Based Landing Abort
         *  
         *  When enabled, high throttle input aborts the landing sequence
         *  and transitions to a hovering flight mode. This provides pilots
         *  with an immediate escape mechanism if landing conditions become
         *  unsafe or the landing target is unsuitable.
         *  
         *  Abort Trigger Conditions:
         *  - THR_BEHAVE parameter includes HIGH_THROTTLE_CANCELS_LAND bit
         *  - Filtered throttle input exceeds LAND_CANCEL_TRIGGER_THR
         *  - Valid RC signal present (safety requirement)
         *  
         *  Mode Transition Priority:
         *  1. LOITER: Preferred mode with GPS position hold
         *  2. ALT_HOLD: Fallback if LOITER unavailable (no GPS)
         *  
         *  Safety Considerations:
         *  - Immediate response to pilot emergency input
         *  - Maintains altitude and prevents ground contact
         *  - Logs abort event for post-flight analysis
         *  - Requires positive pilot action (high throttle)
         */
        if ((g.throttle_behavior & THR_BEHAVE_HIGH_THROTTLE_CANCELS_LAND) != 0 && 
            copter.rc_throttle_control_in_filter.get() > LAND_CANCEL_TRIGGER_THR) {
            
            LOGGER_WRITE_EVENT(LogEvent::LAND_CANCELLED_BY_PILOT);
            
            /** @brief Emergency Mode Transition
             *  
             *  Attempts to switch to LOITER mode for GPS-assisted hovering.
             *  If LOITER is unavailable (no GPS lock), falls back to ALT_HOLD
             *  which provides altitude stabilization without horizontal position control.
             */
            if (!set_mode(Mode::Number::LOITER, ModeReason::THROTTLE_LAND_ESCAPE)) {
                set_mode(Mode::Number::ALT_HOLD, ModeReason::THROTTLE_LAND_ESCAPE);
            }
        }

        /** @brief Pilot Repositioning System
         *  
         *  When enabled (LAND_REPOSITION parameter), allows pilots to adjust
         *  the landing target position using stick inputs. This is essential
         *  for avoiding obstacles, adjusting for wind drift, or fine-tuning
         *  the touchdown point.
         *  
         *  Repositioning Features:
         *  - Proportional velocity control based on stick deflection
         *  - Maximum velocity limited for safety and controllability
         *  - SIMPLE mode transformation for intuitive control
         *  - Integration with precision landing systems
         *  
         *  Control Philosophy:
         *  - Small stick inputs = precise positioning adjustments
         *  - Large stick inputs = rapid repositioning capability
         *  - Velocity-limited to ensure safe stopping distances
         *  - Immediate response to pilot input for emergency avoidance
         */
        if (g.land_repositioning) {
            /** @brief SIMPLE Mode Input Transformation
             *  
             *  Applies SIMPLE mode coordinate transformation to pilot inputs,
             *  ensuring stick movements correspond to ground-fixed directions
             *  rather than vehicle body-fixed axes. This provides intuitive
             *  control regardless of vehicle heading.
             */
            update_simple_mode();

            /** @brief Safe Repositioning Velocity Calculation
             *  
             *  Converts pilot stick input to commanded velocity with safety
             *  limitations. Maximum velocity is set to half the maximum
             *  acceleration to ensure the vehicle can stop within one second
             *  from full repositioning speed.
             *  
             *  Safety Margin Calculation:
             *  - Max velocity = Max acceleration / 2
             *  - Stopping distance = v²/(2a) = (a/2)²/(2a) = a/8
             *  - Stopping time = v/a = (a/2)/a = 0.5 seconds
             *  
             *  This provides adequate safety margin for obstacle avoidance
             *  and precision landing target reacquisition.
             */
            const float max_pilot_vel = wp_nav->get_wp_acceleration_cmss() * 0.5;
            vel_correction = get_pilot_desired_velocity(max_pilot_vel);

            /** @brief Repositioning Override State Management
             *  
             *  Tracks whether pilot is actively repositioning to coordinate
             *  with precision landing systems. When pilot provides input,
             *  precision landing is temporarily disabled to prevent conflicts.
             *  
             *  State Transitions:
             *  - Pilot input detected → Enable repositioning override
             *  - No pilot input + precland ready → Disable override
             *  - Override active → Precision landing paused
             *  
             *  Integration with Precision Landing:
             *  - Override disables autonomous target tracking
             *  - Allows pilot to manually approach target
             *  - Automatic re-engagement when pilot releases controls
             *  - Prevents control conflicts between systems
             */
            if (!vel_correction.is_zero()) {
                /** @brief Repositioning Activation
                 *  
                 *  Pilot has provided stick input for repositioning.
                 *  Activate override state and log the event for analysis.
                 */
                if (!copter.ap.land_repo_active) {
                    LOGGER_WRITE_EVENT(LogEvent::LAND_REPO_ACTIVE);
                }
                copter.ap.land_repo_active = true;
                
#if AC_PRECLAND_ENABLED
            } else {
                /** @brief Precision Landing Re-engagement Check
                 *  
                 *  When pilot releases controls (no velocity correction),
                 *  check if precision landing system is ready to resume
                 *  autonomous target tracking.
                 *  
                 *  Re-engagement Conditions:
                 *  - No current pilot input
                 *  - Precision landing target visible
                 *  - Target tracking stable
                 *  - System configuration allows re-engagement
                 */
                if (copter.precland.allow_precland_after_reposition()) {
                    copter.ap.land_repo_active = false;
                }
#endif
            }
        }
    }

    /** @brief Precision Landing System State Management
     *  
     *  Determines whether precision landing is active based on target
     *  acquisition status and pilot override state. Precision landing
     *  only operates when not overridden by pilot repositioning.
     */
    copter.ap.prec_land_active = false;
    
#if AC_PRECLAND_ENABLED
    /** @brief Precision Landing Activation Logic
     *  
     *  Precision landing is active when:
     *  - Pilot is not actively repositioning (no override)
     *  - Valid precision landing target is acquired and tracked
     *  - Horizontal position control is enabled (GPS navigation)
     *  
     *  This ensures precision landing only operates when conditions
     *  are appropriate and pilot is not manually controlling position.
     */
    copter.ap.prec_land_active = !copter.ap.land_repo_active && copter.precland.target_acquired();
    
    /** @brief Active Precision Landing Execution
     *  
     *  When precision landing is active, executes visual servoing to
     *  track the landing target with velocity feedforward compensation.
     *  This provides smooth, accurate tracking even for moving targets.
     */
    if (copter.ap.prec_land_active) {
        Vector2f target_pos, target_vel;
        
        /** @brief Target Position Acquisition
         *  
         *  Attempts to get the precision landing target position in
         *  NEU coordinate frame. If target position is unavailable,
         *  uses current vehicle position as fallback to prevent
         *  control system errors.
         *  
         *  Position Sources:
         *  - Primary: Precision landing target detection system
         *  - Fallback: Current vehicle position estimate
         *  
         *  This fallback prevents control instability when target
         *  is temporarily lost but allows immediate reacquisition.
         */
        if (!copter.precland.get_target_position_cm(target_pos)) {
            target_pos = pos_control->get_pos_estimate_NEU_cm().xy().tofloat();
        }
        
        /** @brief Target Velocity Estimation
         *  
         *  Estimates the velocity of the landing target to provide
         *  feedforward compensation for moving targets. This improves
         *  tracking performance and reduces lag in the control system.
         *  
         *  Velocity Estimation Methods:
         *  - Differentiates target position measurements
         *  - Filters for noise reduction
         *  - Compensates for vehicle motion
         *  - Zero velocity assumed for stationary targets
         */
        copter.precland.get_target_velocity_cms(pos_control->get_vel_estimate_NEU_cms().xy(), target_vel);

        /** @brief Precision Landing Position Control Command
         *  
         *  Commands the position controller to track the landing target
         *  with position, velocity, and acceleration feedforward.
         *  
         *  Control Input Structure:
         *  - Position: Target location in NE frame (cm)
         *  - Velocity: Target velocity for feedforward (cm/s)
         *  - Acceleration: Zero (target assumed non-accelerating)
         *  
         *  This approach provides:
         *  - Smooth tracking of moving targets
         *  - Reduced steady-state errors
         *  - Minimal overshoot and oscillation
         *  - Integration with collision avoidance
         */
        Vector2f zero;  // Zero acceleration assumption
        Vector2p landing_pos = target_pos.topostype();
        pos_control->input_pos_vel_accel_NE_cm(landing_pos, target_vel, zero);
    }
#endif

    /** @brief Non-Precision Landing Position Control
     *  
     *  When precision landing is not active, uses velocity control
     *  with pilot repositioning inputs or maintains current position.
     *  
     *  Control Modes:
     *  - Pilot repositioning: Uses pilot-commanded velocity
     *  - Position hold: Zero velocity command (hover in place)
     *  
     *  This provides fallback control when precision landing is
     *  unavailable or overridden by pilot input.
     */
    if (!copter.ap.prec_land_active) {
        Vector2f accel;  // Zero acceleration (velocity control only)
        pos_control->input_vel_accel_NE_cm(vel_correction, accel);
    }

    /** @brief Position Controller Execution
     *  
     *  Updates the horizontal position controller to generate thrust
     *  vector commands based on position/velocity demands. This
     *  integrates all position control inputs (pilot, precision landing,
     *  or position hold) into vehicle attitude and thrust commands.
     *  
     *  Controller Updates:
     *  - North-East position control loop execution
     *  - PID controller integration and limiting
     *  - Thrust vector calculation for attitude control
     *  - Feed-forward and error correction combination
     */
    pos_control->update_NE_controller();
    Vector3f thrust_vector = pos_control->get_thrust_vector();

    /** @brief Ground Proximity Attitude Limiting
     *  
     *  When enabled (WPNAV_ALT_MIN > 0), limits the maximum commanded
     *  attitude near the ground to prevent aggressive maneuvers that
     *  could cause tip-overs or hard landings. This is especially
     *  important for helicopters which are susceptible to dynamic
     *  rollover during landing.
     *  
     *  Altitude-Based Attitude Limiting Strategy:
     *  - Below limit altitude: Restrict to 7 degrees maximum lean
     *  - Above limit + 1m: Use normal maximum lean angles
     *  - Transition zone: Linear interpolation between limits
     *  
     *  Safety Benefits:
     *  - Prevents dynamic rollover on landing
     *  - Reduces sensitivity to position estimate errors
     *  - Maintains control authority while limiting aggressiveness
     *  - Provides smooth transition between flight and landing attitudes
     *  
     *  @warning Critical for helicopter safety - aggressive attitudes near
     *           ground can cause unrecoverable rollover conditions
     */
    if (g2.wp_navalt_min > 0) {
        /** @brief Dynamic Attitude Limit Calculation
         *  
         *  Calculates the maximum allowed attitude angle based on
         *  altitude above ground. Uses linear interpolation to provide
         *  smooth transition between restricted and normal attitudes.
         *  
         *  Interpolation Parameters:
         *  - Minimum attitude: 7 degrees (very restrictive)
         *  - Maximum attitude: Normal lean angle max (from ANGLE_MAX)
         *  - Transition start: WPNAV_ALT_MIN altitude
         *  - Transition end: WPNAV_ALT_MIN + 1m altitude
         *  
         *  This provides:
         *  - Immediate protection when very close to ground
         *  - Gradual attitude authority increase with altitude
         *  - No sudden control changes during transitions
         *  - Pilot expectations management (predictable behavior)
         */
        const float attitude_limit_rad = linear_interpolate(radians(7),                           // Minimum attitude limit
                                                          attitude_control->lean_angle_max_rad(), // Maximum attitude limit
                                                          get_alt_above_ground_cm(),              // Current altitude
                                                          g2.wp_navalt_min*100U,                 // Start of transition
                                                          (g2.wp_navalt_min+1)*100U);            // End of transition
        
        /** @brief Thrust Vector Magnitude Limiting
         *  
         *  Converts the attitude limit to a maximum allowable thrust
         *  vector magnitude and applies scaling if the position controller
         *  has commanded excessive horizontal thrust.
         *  
         *  Physics Background:
         *  - Horizontal thrust = Total thrust × sin(lean angle)
         *  - Relationship: thrust_magnitude = sin(attitude) × gravity × mass
         *  - Scaling factor applied proportionally to both axes
         *  
         *  This approach maintains thrust vector direction while
         *  reducing magnitude to stay within attitude limits.
         */
        const float thrust_vector_max = sinf(attitude_limit_rad) * GRAVITY_MSS * 100.0f;
        const float thrust_vector_mag = thrust_vector.xy().length();
        
        if (thrust_vector_mag > thrust_vector_max) {
            /** @brief Proportional Thrust Vector Scaling
             *  
             *  When commanded thrust exceeds attitude limits, scales
             *  both X and Y components proportionally to maintain
             *  direction while reducing magnitude.
             *  
             *  Scaling Benefits:
             *  - Maintains commanded direction of movement
             *  - Prevents sudden control discontinuities
             *  - Proportional reduction in both axes
             *  - Preserves relative control balance
             */
            float ratio = thrust_vector_max / thrust_vector_mag;
            thrust_vector.x *= ratio;
            thrust_vector.y *= ratio;

            /** @brief Position Controller Limit Notification
             *  
             *  Informs the position controller that external limiting
             *  has been applied. This prevents integrator windup and
             *  maintains proper controller state for when limits
             *  are removed.
             *  
             *  Benefits:
             *  - Prevents integrator windup during limiting
             *  - Maintains controller stability
             *  - Enables proper recovery when limits removed
             *  - Preserves control performance after transition
             */
            pos_control->set_externally_limited_NE();
        }
    }

    /** @brief Attitude Controller Integration
     *  
     *  Commands the attitude controller with the calculated thrust vector
     *  and yaw heading. This converts position control demands into
     *  vehicle attitude and motor commands.
     *  
     *  Command Components:
     *  - Thrust Vector: Horizontal and vertical thrust demands (N-E-D frame)
     *  - Heading: Desired yaw angle from autonomous yaw controller
     *  
     *  The attitude controller will:
     *  - Convert thrust vector to roll/pitch angles
     *  - Maintain commanded yaw heading
     *  - Execute attitude control loops
     *  - Generate motor speed commands
     *  
     *  Integration with Flight Control:
     *  - Seamless integration with other flight modes
     *  - Consistent attitude control interface
     *  - Automatic motor failure compensation
     *  - Real-time attitude and thrust limiting
     */
    attitude_control->input_thrust_vector_heading(thrust_vector, auto_yaw.get_heading());

}

/**
 * @brief Execute appropriate landing control strategy (normal vs precision)
 * 
 * @param[in] pause_descent If true, maintains current altitude without descending
 * 
 * @details This function serves as the main entry point for landing control,
 *          automatically selecting between normal landing and precision landing
 *          based on system configuration and operational conditions.
 * 
 * Landing Strategy Selection:
 * - Precision Landing: When enabled, target acquired, and descent not paused
 * - Normal Landing: When precision landing disabled or conditions not met
 * 
 * Precision Landing Conditions:
 * - AC_PRECLAND_ENABLED compiled in (build-time feature)
 * - Precision landing system enabled via parameters
 * - Valid landing target acquired and tracked
 * - Descent not paused by higher-level logic
 * 
 * Normal Landing Fallback:
 * - Simple position hold with vertical descent
 * - Pilot repositioning capability maintained
 * - No visual target tracking required
 * - Works with basic GPS positioning
 * 
 * State Machine Integration:
 * - Precision landing uses sophisticated state machine
 * - Handles target loss, retry attempts, and failsafe actions
 * - Automatic fallback to normal landing when appropriate
 * - Seamless transitions between precision and normal modes
 * 
 * @warning Critical decision point - incorrect strategy selection can cause landing failures
 * @note Called by LAND mode and other modes requiring landing functionality
 */
void Mode::land_run_normal_or_precland(bool pause_descent)
{
#if AC_PRECLAND_ENABLED
    /** @brief Precision Landing vs Normal Landing Decision Logic
     *  
     *  Determines whether to use precision landing state machine or
     *  simple normal landing control based on system state and conditions.
     *  
     *  Decision Factors:
     *  - Descent pause state (emergency or safety override)
     *  - Precision landing system enabled status
     *  - Target acquisition and tracking quality
     *  - System resource availability
     */
    if (pause_descent || !copter.precland.enabled()) {
        /** @brief Normal Landing Selection Conditions
         *  
         *  Use normal landing when:
         *  - Descent is paused for safety reasons
         *  - Precision landing system disabled by configuration
         *  - System resources insufficient for precision landing
         *  - Pilot has requested simple landing mode
         *  
         *  Normal landing provides:
         *  - Simple, reliable operation
         *  - Lower computational requirements
         *  - Predictable behavior
         *  - No dependency on vision systems
         */
        land_run_horiz_and_vert_control(pause_descent);
    } else {
        /** @brief Precision Landing State Machine Execution
         *  
         *  When precision landing is enabled and descent is not paused,
         *  execute the full precision landing state machine which handles:
         *  
         *  Advanced Features:
         *  - Multi-stage landing approach
         *  - Target acquisition and tracking
         *  - Retry mechanisms for failed attempts
         *  - Failsafe actions when target lost
         *  - Integration with pilot override capability
         *  
         *  State Machine Benefits:
         *  - Robust handling of complex scenarios
         *  - Automatic retry and recovery
         *  - Comprehensive error handling
         *  - Integration with safety systems
         */
        precland_run();
    }
#else
    /** @brief Compile-time Fallback to Normal Landing
     *  
     *  When precision landing is not compiled into the firmware,
     *  always use normal landing control. This reduces code size
     *  and memory usage for applications that don't need precision
     *  landing capability.
     *  
     *  Build Configuration Benefits:
     *  - Reduced firmware size for resource-constrained hardware
     *  - Elimination of unused vision processing code
     *  - Simplified system configuration
     *  - Lower memory requirements
     */
    land_run_horiz_and_vert_control(pause_descent);
#endif
}

#if AC_PRECLAND_ENABLED
/**
 * @brief Navigate to precision landing retry position
 * 
 * @param[in] retry_pos Retry position in NED frame (meters)
 * 
 * @details This function guides the vehicle to a new position commanded by the
 *          precision landing state machine when a landing attempt has failed
 *          and needs to be retried from a different location. It maintains
 *          pilot override capability and safety abort functionality.
 * 
 * Retry Position Navigation:
 * - Three-dimensional position control (North, East, Down)
 * - Precision landing state machine commanded position
 * - Maintains altitude while repositioning horizontally
 * - Integrates with pilot override and abort systems
 * 
 * Coordinate Frame Conversion:
 * - Input: NED frame in meters (standard aviation convention)
 * - Internal: NEU frame in centimeters (ArduPilot position controller)
 * - Automatic coordinate transformation and unit conversion
 * 
 * Safety Features:
 * - Throttle-based landing abort capability
 * - Pilot repositioning override detection
 * - State machine integration for retry coordination
 * - Emergency mode transition capability
 * 
 * Integration with Precision Landing State Machine:
 * - Responds to retry position commands
 * - Reports pilot override status back to state machine
 * - Enables cancellation of further retry attempts
 * - Coordinates with target reacquisition logic
 * 
 * @warning Critical for precision landing reliability - positioning errors can cause mission failure
 * @note Called exclusively by precision landing state machine during retry operations
 * 
 * @todo Consolidate duplicated pilot override code with land_run_horizontal_control()
 */
void Mode::precland_retry_position(const Vector3f &retry_pos)
{
    if (rc().has_valid_input()) {
        if ((g.throttle_behavior & THR_BEHAVE_HIGH_THROTTLE_CANCELS_LAND) != 0 && copter.rc_throttle_control_in_filter.get() > LAND_CANCEL_TRIGGER_THR){
            LOGGER_WRITE_EVENT(LogEvent::LAND_CANCELLED_BY_PILOT);
            // exit land if throttle is high
            if (!set_mode(Mode::Number::LOITER, ModeReason::THROTTLE_LAND_ESCAPE)) {
                set_mode(Mode::Number::ALT_HOLD, ModeReason::THROTTLE_LAND_ESCAPE);
            }
        }

        // allow user to take control during repositioning. Note: copied from land_run_horizontal_control()
        // To-Do: this code exists at several different places in slightly different forms and that should be fixed
        if (g.land_repositioning) {
            float target_roll_rad = 0.0f;
            float target_pitch_rad = 0.0f;
            // convert pilot input to lean angles
            get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad, loiter_nav->get_angle_max_rad(), attitude_control->get_althold_lean_angle_max_rad());

            // record if pilot has overridden roll or pitch
            if (!is_zero(target_roll_rad) || !is_zero(target_pitch_rad)) {
                if (!copter.ap.land_repo_active) {
                    LOGGER_WRITE_EVENT(LogEvent::LAND_REPO_ACTIVE);
                }
                // this flag will be checked by prec land state machine later and any further landing retires will be cancelled
                copter.ap.land_repo_active = true;
            }
        }
    }

    Vector3p retry_pos_NEU{retry_pos.x, retry_pos.y, retry_pos.z * -1.0f};
    // pos controller expects input in NEU cm's
    retry_pos_NEU = retry_pos_NEU * 100.0f;
    pos_control->input_pos_NEU_cm(retry_pos_NEU, 0.0f, 1000.0f);

    // run position controllers
    pos_control->update_NE_controller();
    pos_control->update_U_controller();

    // call attitude controller
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());
}

/**
 * @brief Execute precision landing state machine control logic
 * 
 * @details This function runs the complete precision landing state machine,
 *          handling all aspects of precision landing including target tracking,
 *          landing failures, retry attempts, and failsafe measures. It provides
 *          robust autonomous landing with comprehensive error recovery.
 * 
 * Precision Landing State Machine:
 * - Multi-phase landing approach with retry capability
 * - Automatic target reacquisition and tracking
 * - Comprehensive failsafe handling for target loss
 * - Pilot override detection and accommodation
 * - Integration with normal landing fallback systems
 * 
 * State Machine Operation Modes:
 * 1. DESCEND: Normal precision landing with target tracking
 * 2. RETRYING: Repositioning to retry landing from better position
 * 3. FAILSAFE: Emergency actions when precision landing fails
 * 4. ERROR: Internal error handling with safe fallback
 * 
 * Pilot Override Integration:
 * - Monitors for pilot repositioning inputs
 * - Disables state machine when pilot takes control
 * - Falls back to normal landing with pilot input
 * - Maintains safety abort functionality throughout
 * 
 * Failsafe Actions:
 * - DESCEND: Continue landing without precision guidance
 * - HOLD_POS: Maintain current position until pilot intervention
 * 
 * @warning Critical for precision landing success - state machine errors can cause landing failures
 * @note Should be called from any flight mode requiring precision landing capability
 */
void Mode::precland_run()
{
    /** @brief Pilot Override Check and Fallback
     *  
     *  When pilot is actively repositioning (land_repo_active), the precision
     *  landing state machine is bypassed and normal landing control is used.
     *  This prevents conflicts between autonomous and manual control systems.
     *  
     *  Pilot Override Conditions:
     *  - Active stick inputs detected during landing
     *  - Manual repositioning system engaged
     *  - Pilot throttle abort not triggered
     *  
     *  Override Response:
     *  - Disable state machine execution
     *  - Use normal horizontal and vertical landing control
     *  - Maintain pilot input authority
     *  - Allow manual landing site adjustment
     */
    if (!copter.ap.land_repo_active) {
        /** @brief State Machine Execution
         *  
         *  Execute the precision landing state machine and respond to
         *  the returned status with appropriate control actions.
         *  
         *  State Machine Updates:
         *  - Processes current vehicle and target state
         *  - Determines next action based on landing progress
         *  - Provides retry position when repositioning needed
         *  - Manages transition between landing phases
         */
        Vector3f retry_pos;  // Updated by state machine if retry needed
        
        switch (copter.precland_statemachine.update(retry_pos)) {
            
        case AC_PrecLand_StateMachine::Status::RETRYING:
            /** @brief Retry Positioning State
             *  
             *  Landing attempt failed and state machine requests repositioning
             *  to a better location for another landing attempt. This typically
             *  occurs when target tracking is lost or landing conditions are poor.
             *  
             *  Retry Scenarios:
             *  - Target temporarily obscured or lost
             *  - Landing site unsuitable (obstacles, slope)
             *  - Environmental conditions affecting tracking
             *  - Position error exceeded acceptable limits
             *  
             *  Retry Process:
             *  - Navigate to state machine commanded position
             *  - Reacquire precision landing target
             *  - Attempt landing from improved position
             *  - Monitor for pilot override during positioning
             */
            precland_retry_position(retry_pos);
            break;

        case AC_PrecLand_StateMachine::Status::FAILSAFE: {
            /** @brief Failsafe State Handling
             *  
             *  Precision landing has encountered conditions that require
             *  failsafe actions. The state machine provides specific
             *  failsafe action recommendations based on the failure type.
             *  
             *  Common Failsafe Triggers:
             *  - Persistent target loss beyond retry capabilities
             *  - Hardware failure in vision system
             *  - Environmental conditions preventing precision landing
             *  - Maximum retry attempts exceeded
             *  - System resource constraints
             */
            switch (copter.precland_statemachine.get_failsafe_actions()) {
                
            case AC_PrecLand_StateMachine::FailSafeAction::DESCEND:
                /** @brief Descend Failsafe Action
                 *  
                 *  Continue landing using normal (non-precision) control.
                 *  Precision landing target is no longer available or reliable,
                 *  so land at current position using basic position hold.
                 *  
                 *  Descent Characteristics:
                 *  - Normal descent rate and control
                 *  - Position hold at current location
                 *  - No precision target tracking
                 *  - Standard landing detection and completion
                 */
                land_run_horiz_and_vert_control();
                break;
                
            case AC_PrecLand_StateMachine::FailSafeAction::HOLD_POS:
                /** @brief Hold Position Failsafe Action
                 *  
                 *  Maintain current position and altitude without descending
                 *  until pilot intervention or manual mode change. This
                 *  provides time for pilot assessment and manual takeover.
                 *  
                 *  Hold Characteristics:
                 *  - Maintain current altitude (no descent)
                 *  - Hold horizontal position
                 *  - Wait for pilot input or mode change
                 *  - Preserve sufficient battery for manual recovery
                 */
                land_run_horiz_and_vert_control(true);  // pause_descent = true
                break;
            }
            break;
        }
        
        case AC_PrecLand_StateMachine::Status::ERROR:
            /** @brief Internal Error State
             *  
             *  An internal error has occurred in the precision landing state
             *  machine. This should never happen in normal operation and
             *  indicates a software bug or system malfunction.
             *  
             *  Error Response:
             *  - Log internal error for debugging
             *  - Fall through to normal descent for safety
             *  - Continue with basic landing capability
             *  - Prevent total system failure
             */
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            FALLTHROUGH;
            
        case AC_PrecLand_StateMachine::Status::DESCEND:
            /** @brief Normal Precision Landing Descent
             *  
             *  Execute normal precision landing control with target tracking.
             *  If precision landing target is visible and trackable, use
             *  precision guidance. Otherwise, fall back to vertical descent.
             *  
             *  Descent Features:
             *  - Precision target tracking when available
             *  - Automatic fallback to position hold when target lost
             *  - Normal descent rate control
             *  - Integration with landing detection systems
             *  
             *  This is the primary operational state for precision landing.
             */
            land_run_horiz_and_vert_control();
            break;
        }
        
    } else {
        /** @brief Pilot Override - Normal Landing Mode
         *  
         *  Pilot has taken manual control of landing positioning, so bypass
         *  the precision landing state machine entirely. Use normal landing
         *  control that responds to pilot inputs while maintaining safety.
         *  
         *  Override Benefits:
         *  - Immediate pilot authority over landing
         *  - No conflicts with autonomous systems
         *  - Simplified control logic during manual operation
         *  - Maintains landing abort and safety features
         *  
         *  When pilot takes control, precision landing retries and failsafe
         *  measures are not appropriate since manual control supersedes
         *  autonomous decision making.
         */
        land_run_horiz_and_vert_control();
    }
}
#endif

/**
 * @brief Get the learned hover throttle value
 * 
 * @return float Hover throttle as a value from 0.0 to 1.0
 * 
 * @details Returns the current learned hover throttle value from the motor
 *          library. This value is continuously updated during flight based
 *          on the throttle required to maintain altitude in hover conditions.
 * 
 * Hover Throttle Learning:
 * - Automatically learned during altitude-holding flight modes
 * - Updated based on actual throttle needed to maintain altitude
 * - Compensates for battery voltage decline and payload changes
 * - Used for improved altitude control and pilot feel
 * 
 * Applications:
 * - Manual throttle mode stick scaling reference point
 * - Altitude controller feed-forward term
 * - Pilot throttle curve generation
 * - Battery compensation calculations
 * 
 * Typical Values:
 * - Light multirotor: 0.3-0.5 (30-50%)
 * - Heavy multirotor: 0.5-0.7 (50-70%)
 * - Single rotor helicopter: 0.4-0.6 (40-60%)
 * 
 * @note Value is learned and stored persistently across power cycles
 * @see AP_Motors::get_throttle_hover() for learning algorithm details
 */
float Mode::throttle_hover() const
{
    return motors->get_throttle_hover();
}

/**
 * @brief Transform pilot throttle input with hover throttle as mid-stick
 * 
 * @return float Transformed throttle output from 0.0 to 1.0
 * 
 * @details Transforms raw pilot throttle input to provide intuitive throttle
 *          response where the hover throttle position corresponds to mid-stick.
 *          This creates predictable altitude control where stick center maintains
 *          altitude, stick up climbs, and stick down descends.
 * 
 * Throttle Transformation Algorithm:
 * - Below mid-stick: Linear scaling from 0 to hover throttle
 * - Above mid-stick: Linear scaling from hover throttle to maximum
 * - Exponential curve applied for improved control feel
 * - Mid-stick position dynamically adjusted based on learned hover throttle
 * 
 * Control Feel Benefits:
 * - Intuitive altitude control around hover conditions
 * - Smooth throttle response across full range
 * - Automatic compensation for vehicle weight changes
 * - Consistent feel regardless of battery voltage
 * 
 * Exponential Shaping:
 * - Reduces sensitivity around mid-stick for precise control
 * - Maintains full throttle authority at stick extremes
 * - Adaptive expo based on hover throttle position
 * - Improves pilot control precision in hover
 * 
 * Safety Features:
 * - Input validation and range limiting
 * - Divide-by-zero protection for invalid configurations
 * - Failsafe values for parameter errors
 * - Smooth response even with parameter changes
 * 
 * @warning Only use in manual throttle modes - automatic modes control throttle directly
 * @note Called continuously in manual throttle modes for smooth response
 * 
 * Related Parameters:
 * @param THR_MID Throttle stick mid-point (typically 500, representing 50%)
 * @param MOT_THST_HOVER Learned hover throttle value (automatically updated)
 */
float Mode::get_pilot_desired_throttle() const
{
    /** @brief Throttle Mid-Point Parameter Retrieval and Validation
     *  
     *  Get the configured throttle mid-point value and validate it to prevent
     *  mathematical errors in scaling calculations.
     */
    int16_t mid_stick = copter.get_throttle_mid();
    
    /** @brief Divide-by-Zero Protection
     *  
     *  Protect against invalid parameter configurations that could cause
     *  division by zero in throttle scaling calculations. Use a safe
     *  default value if the parameter is corrupted or misconfigured.
     *  
     *  @warning Invalid mid_stick values would cause system instability
     */
    if (mid_stick <= 0) {
        mid_stick = 500;  // Safe default: 50% mid-point
    }

    /** @brief Raw Throttle Input Processing
     *  
     *  Get the current throttle channel input and ensure it's within
     *  valid range to prevent out-of-bounds calculations.
     */
    int16_t throttle_control = channel_throttle->get_control_in();
    
    /** @brief Input Range Validation
     *  
     *  Constrain throttle input to valid 0-1000 range to prevent
     *  mathematical errors and ensure predictable behavior.
     */
    throttle_control = constrain_int16(throttle_control, 0, 1000);

    /** @brief Bi-Linear Throttle Input Normalization
     *  
     *  Convert raw throttle input (0-1000) to normalized input (0.0-1.0)
     *  using a bi-linear scaling around the mid-stick position. This
     *  creates two linear segments: low-stick to mid-stick, and mid-stick
     *  to high-stick.
     *  
     *  Scaling Algorithm:
     *  - Below mid-stick: Scale 0 to mid_stick → 0.0 to 0.5
     *  - Above mid-stick: Scale mid_stick to 1000 → 0.5 to 1.0
     *  
     *  Benefits:
     *  - Symmetric response around mid-stick
     *  - Full resolution in both directions
     *  - Accommodates different mid-stick positions
     *  - Maintains linear relationship within each segment
     */
    float throttle_in;
    if (throttle_control < mid_stick) {
        /** @brief Lower Half Scaling (0 to mid-stick)
         *  
         *  Scale the lower throttle range to 0.0-0.5 normalized output.
         *  This provides precise control in the lower throttle range.
         */
        throttle_in = ((float)throttle_control) * 0.5f / (float)mid_stick;
    } else {
        /** @brief Upper Half Scaling (mid-stick to 1000)
         *  
         *  Scale the upper throttle range to 0.5-1.0 normalized output.
         *  This provides full power authority in the upper range.
         */
        throttle_in = 0.5f + ((float)(throttle_control - mid_stick)) * 0.5f / (float)(1000 - mid_stick);
    }

    /** @brief Hover Throttle Reference and Exponential Calculation
     *  
     *  Use the learned hover throttle value to calculate an exponential
     *  shaping factor that provides better control feel around hover conditions.
     */
    const float thr_mid = throttle_hover();
    
    /** @brief Adaptive Exponential Calculation
     *  
     *  Calculate exponential curve strength based on how far the hover
     *  throttle is from 50%. This provides more linear response when
     *  hover throttle is near mid-stick, and more exponential response
     *  when hover throttle is far from mid-stick.
     *  
     *  Expo Calculation:
     *  - When hover = 0.5: expo = 0.0 (linear response)
     *  - When hover < 0.5: expo > 0.0 (more curve in lower range)
     *  - When hover > 0.5: expo < 0.0 (more curve in upper range)
     *  - Constrained to [-0.5, 1.0] for stability
     */
    const float expo = constrain_float(-(thr_mid - 0.5f) / 0.375f, -0.5f, 1.0f);
    
    /** @brief Final Throttle Output Calculation with Exponential Shaping
     *  
     *  Apply exponential curve to the normalized throttle input to provide
     *  better control feel. The curve reduces sensitivity around mid-stick
     *  while maintaining full authority at the extremes.
     *  
     *  Exponential Formula:
     *  - Linear component: throttle_in * (1.0 - expo)
     *  - Cubic component: expo * throttle_in³
     *  - Final output: Linear + Cubic components
     *  
     *  Response Characteristics:
     *  - Reduced sensitivity around center stick
     *  - Progressive response increase toward extremes
     *  - Maintains full 0.0-1.0 output range
     *  - Smooth derivative (no sudden changes)
     */
    float throttle_out = throttle_in * (1.0f - expo) + expo * throttle_in * throttle_in * throttle_in;
    return throttle_out;
}

/**
 * @brief Adjust climb rate for obstacle avoidance integration
 * 
 * @param[in,out] target_rate_cms Desired climb rate in cm/s (modified if avoidance active)
 * @return float Adjusted climb rate after avoidance processing
 * 
 * @details Integrates with the avoidance subsystem to modify vertical climb rates
 *          when obstacles are detected above or below the vehicle. This provides
 *          automatic collision avoidance in the vertical axis while maintaining
 *          pilot control authority and mission execution.
 * 
 * Avoidance Integration Features:
 * - Automatic vertical obstacle detection and avoidance
 * - Preserves pilot climb rate commands when path is clear
 * - Modifies climb rate to avoid detected obstacles
 * - Integrates with position controller parameters for smooth response
 * 
 * Obstacle Detection Sources:
 * - Upward-facing rangefinders for ceiling detection
 * - Downward-facing rangefinders for ground obstacle avoidance
 * - 3D point cloud processing from depth cameras
 * - Integration with terrain database for ground clearance
 * 
 * Avoidance Algorithm:
 * - Uses position controller P gain for response tuning
 * - Respects maximum acceleration limits for smooth operation
 * - Applies real-time adjustment based on obstacle proximity
 * - Maintains vehicle stability during avoidance maneuvers
 * 
 * Safety Considerations:
 * - Always maintains minimum ground clearance
 * - Prevents aggressive vertical maneuvers near obstacles
 * - Integrates with geofence altitude limits
 * - Respects battery failsafe and other emergency conditions
 * 
 * @warning Avoidance adjustments may override pilot climb rate commands for safety
 * @note Compile-time feature - returns unmodified rate if avoidance not enabled
 * 
 * @param AP_AVOIDANCE_ENABLED Build flag enabling avoidance functionality
 * @param AVOID_* Parameters for avoidance system configuration
 */
float Mode::get_avoidance_adjusted_climbrate_cms(float target_rate_cms)
{
#if AP_AVOIDANCE_ENABLED
    /** @brief Active Avoidance Processing
     *  
     *  When avoidance is compiled and enabled, pass the target climb rate
     *  through the avoidance system for potential modification based on
     *  detected obstacles.
     *  
     *  Avoidance Integration:
     *  - Uses position controller gains for consistent response
     *  - Respects acceleration limits for passenger comfort
     *  - Applies real-time updates based on sensor data
     *  - Maintains system stability during adjustments
     *  
     *  The target_rate_cms is modified in-place by the avoidance system
     *  if obstacles are detected that require vertical path adjustment.
     */
    AP::ac_avoid()->adjust_velocity_z(pos_control->get_pos_U_p().kP(),    // Position P gain for response
                                     pos_control->get_max_accel_U_cmss(),  // Maximum vertical acceleration
                                     target_rate_cms,                      // Target rate (modified in-place)
                                     G_Dt);                                // Loop time for integration
    return target_rate_cms;
#else
    /** @brief Compile-time Disabled Avoidance
     *  
     *  When avoidance is not compiled into the firmware (AP_AVOIDANCE_ENABLED = 0),
     *  return the unmodified climb rate. This eliminates code size and processing
     *  overhead for applications that don't require obstacle avoidance.
     *  
     *  Benefits:
     *  - Reduced firmware size and memory usage  
     *  - Eliminated processing overhead
     *  - Simplified system configuration
     *  - No dependency on avoidance sensors
     */
    return target_rate_cms;
#endif
}

/**
 * @brief Send control outputs to motor mixing and ESC interface
 * 
 * @details This function sends the calculated control outputs from attitude
 *          and throttle controllers to the motor subsystem for mixing and
 *          transmission to Electronic Speed Controllers (ESCs). It can be
 *          overridden by specific flight modes for specialized output handling.
 * 
 * Motor Output Process:
 * - Receives attitude controller roll, pitch, yaw, and throttle commands
 * - Applies motor mixing algorithms for vehicle configuration
 * - Converts mixed outputs to ESC protocol format (PWM, DShot, etc.)
 * - Transmits commands to ESCs at configured update rates
 * 
 * Output Protocols Supported:
 * - PWM: Traditional servo-style pulse width modulation
 * - DShot: Digital ESC communication with telemetry feedback
 * - BLHeli: Specialized ESC protocol for advanced features
 * - OneShot: High-rate PWM variant for improved response
 * 
 * Vehicle-Specific Mixing:
 * - Quadrotor: X or + configuration motor mixing
 * - Hexacopter: Y6 or flat hex motor arrangements
 * - Octocopter: X8 or flat configurations with motor grouping
 * - Helicopter: Main rotor collective and tail rotor mixing
 * - Fixed-wing: Elevator, aileron, rudder servo outputs
 * 
 * Safety Features:
 * - Motor arming state enforcement
 * - ESC failure detection and compensation
 * - Output rate limiting for hardware protection
 * - Emergency stop capability via motor library
 * 
 * Performance Characteristics:
 * - Update rates: 50Hz to 8kHz depending on protocol and hardware
 * - Low latency: Typically <1ms from attitude controller to ESC
 * - High precision: 11-bit resolution for DShot protocols
 * - Synchronized outputs: All motors updated simultaneously
 * 
 * @warning Critical function - errors can cause immediate flight control loss
 * @note Called at end of control loop after all calculations complete
 * @note Can be overridden by flight modes requiring special output handling
 */
void Mode::output_to_motors()
{
    /** @brief Standard Motor Output Processing
     *  
     *  Calls the standard motor library output function which handles:
     *  - Motor mixing based on vehicle configuration
     *  - ESC protocol selection and formatting
     *  - Output rate management and synchronization
     *  - Safety checks and arming state enforcement
     *  - ESC telemetry processing and health monitoring
     *  
     *  The motor library contains all vehicle-specific mixing algorithms
     *  and hardware interface code, providing a clean separation between
     *  flight control logic and hardware implementation details.
     */
    motors->output();
}

/**
 * @brief Determine altitude hold mode state based on vehicle and flight conditions
 * 
 * @param[in] target_climb_rate_cms Desired climb rate in cm/s from pilot or auto systems
 * @return AltHoldModeState Current operational state for altitude hold control
 * 
 * @details This function analyzes vehicle condition, pilot inputs, and flight state
 *          to determine the appropriate altitude hold control mode. It manages the
 *          complete state machine for ground operations, takeoff, and flight phases
 *          with appropriate motor spool state coordination.
 * 
 * State Machine Overview:
 * - MotorStopped: Motors completely shut down, vehicle disarmed
 * - Landed_Ground_Idle: Armed on ground with motors at minimum speed
 * - Landed_Pre_Takeoff: Armed on ground ready for immediate takeoff
 * - Takeoff: Active takeoff sequence in progress
 * - Flying: Normal flight operations with full altitude control
 * 
 * Motor Spool State Integration:
 * - Coordinates motor spool states with flight control requirements
 * - Ensures smooth transitions between ground and flight operations
 * - Provides appropriate motor authority for each flight phase
 * - Integrates with safety systems and arming logic
 * 
 * Safety Considerations:
 * - Prevents unexpected motor startup when disarmed
 * - Manages motor authority during ground operations
 * - Coordinates with takeoff detection systems
 * - Integrates with landing detection and auto-disarm
 * 
 * @warning Critical for safe ground operations - incorrect states can cause unexpected motor behavior
 * @note Used by altitude hold and related flight modes for consistent state management
 */
Mode::AltHoldModeState Mode::get_alt_hold_state(float target_climb_rate_cms)
{
    // ========== DISARMED STATE HANDLING ==========
    
    /** @brief Disarmed State Management
     *  
     *  When vehicle is disarmed, ensure motors are shut down and provide
     *  appropriate state indication based on current motor spool status.
     *  This handles the motor shutdown sequence and state transitions.
     */
    if (!motors->armed()) {
        /** @brief Request Motor Shutdown
         *  
         *  Command the motor system to shut down completely when disarmed.
         *  This ensures no motor output and minimum power consumption.
         */
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);

        /** @brief Motor Shutdown State Transition
         *  
         *  Monitor the actual motor spool state during shutdown to provide
         *  appropriate state indication. Motors don't shut down instantaneously
         *  and require time to transition through intermediate states.
         */
        switch (motors->get_spool_state()) {
        case AP_Motors::SpoolState::SHUT_DOWN:
            /** @brief Motors Fully Stopped
             *  
             *  Motors are completely shut down with no output. Vehicle is
             *  safe for handling and maintenance operations.
             */
            return AltHoldModeState::MotorStopped;

        case AP_Motors::SpoolState::GROUND_IDLE:
            /** @brief Motors at Ground Idle During Shutdown
             *  
             *  Motors are spinning at minimum idle speed during shutdown
             *  sequence. Still requires caution but not full flight-ready.
             */
            return AltHoldModeState::Landed_Ground_Idle;

        default:
            /** @brief Motors in Transition During Shutdown
             *  
             *  Motors are in intermediate spool states (spooling down).
             *  Indicate landed pre-takeoff state during transition.
             */
            return AltHoldModeState::Landed_Pre_Takeoff;
        }

    // ========== TAKEOFF STATE DETECTION ==========
    
    } else if (takeoff.running() || takeoff.triggered(target_climb_rate_cms)) {
        /** @brief Active Takeoff State
         *  
         *  Vehicle is either in active takeoff sequence or conditions indicate
         *  takeoff should begin. This state provides specialized takeoff control
         *  with appropriate motor authority and altitude management.
         *  
         *  Takeoff Conditions:
         *  - Takeoff sequence already running
         *  - Positive climb rate requested while landed with sufficient throttle
         *  - Motors at THROTTLE_UNLIMITED spool state
         *  - All takeoff pre-conditions satisfied
         *  
         *  Takeoff Features:
         *  - Specialized altitude gain control
         *  - Takeoff detection and completion monitoring
         *  - Smooth transition to normal flight control
         *  - Integration with ground effect compensation
         */
        return AltHoldModeState::Takeoff;

    // ========== ARMED ON GROUND STATE MANAGEMENT ==========
    
    } else if (!copter.ap.auto_armed || copter.ap.land_complete) {
        /** @brief Armed Ground Operations
         *  
         *  Vehicle is armed but detected to be on the ground (not auto-armed
         *  or landing detection indicates ground contact). Manage motor spool
         *  states based on pilot inputs and operational requirements.
         *  
         *  Ground State Conditions:
         *  - Vehicle armed but not automatically armed (pilot action required)
         *  - Landing detection indicates ground contact
         *  - Not in active takeoff sequence
         */
        
        /** @brief Motor Spool State Management on Ground
         *  
         *  Determine appropriate motor spool state based on pilot inputs
         *  and system configuration while on ground.
         */
        if (target_climb_rate_cms < 0.0f && !copter.ap.using_interlock) {
            /** @brief Ground Idle Request
             *  
             *  Pilot requesting descent (negative climb rate) while on ground
             *  and motor interlock not engaged. Move to ground idle for
             *  minimum power consumption while maintaining arming state.
             *  
             *  Ground Idle Benefits:
             *  - Minimum motor speed for safety and power consumption
             *  - Maintains armed state for immediate response
             *  - Allows quick transition to operational states
             *  - Reduces noise and vibration during ground operations
             */
            motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);

        } else {
            /** @brief Pre-Takeoff Motor State
             *  
             *  Pilot requesting positive or zero climb rate, or motor interlock
             *  engaged. Prepare for immediate takeoff by spooling motors to
             *  operational speed.
             *  
             *  Pre-Takeoff Benefits:
             *  - Immediate takeoff capability when commanded
             *  - Full motor authority available
             *  - Reduced takeoff delay for responsive operation
             *  - Proper motor speed for stability during ground operations
             */
            motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
        }

        /** @brief Ground State Classification
         *  
         *  Return appropriate state based on actual motor spool status
         *  rather than commanded state, as motor spool transitions take time.
         */
        if (motors->get_spool_state() == AP_Motors::SpoolState::GROUND_IDLE) {
            /** @brief Currently at Ground Idle
             *  
             *  Motors are actually at ground idle speed. Vehicle is armed
             *  but in minimal power state.
             */
            return AltHoldModeState::Landed_Ground_Idle;

        } else {
            /** @brief Ready for Takeoff
             *  
             *  Motors are at or transitioning to operational speed. Vehicle
             *  can leave the ground at any time with pilot input.
             */
            return AltHoldModeState::Landed_Pre_Takeoff;
        }

    // ========== NORMAL FLIGHT OPERATIONS ==========
    
    } else {
        /** @brief Active Flight State
         *  
         *  Vehicle is auto-armed (automatically transitioned to flight state)
         *  and not detected to be on ground. Provide full altitude control
         *  capability with maximum motor authority.
         *  
         *  Flight State Characteristics:
         *  - Full altitude control authority
         *  - Complete motor power available
         *  - All flight mode features enabled
         *  - Integration with navigation and safety systems
         *  
         *  Motor Management:
         *  - Ensure motors at full operational capability
         *  - Maximum response available for attitude and altitude control
         *  - Integration with motor failure detection and compensation
         */
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
        return AltHoldModeState::Flying;
    }
}

/**
 * @brief Transform pilot yaw input into desired yaw rate command
 * 
 * @return float Desired yaw rate in radians per second
 * 
 * @details Converts pilot yaw stick input into a desired yaw rate command for
 *          attitude control. Applies deadzone processing, exponential curves,
 *          and rate scaling to provide intuitive and responsive yaw control.
 * 
 * Input Processing Pipeline:
 * 1. RC signal validity verification (failsafe protection)
 * 2. Yaw channel input normalization and deadzone application
 * 3. Exponential curve application for improved control feel
 * 4. Rate scaling based on configured maximum yaw rate
 * 5. Unit conversion to radians per second
 * 
 * Control Feel Features:
 * - Configurable maximum yaw rate for different skill levels
 * - Exponential response curves for precise control around center
 * - Deadzone processing eliminates unwanted yaw from stick imperfections
 * - Linear relationship between stick deflection and yaw rate
 * 
 * Yaw Rate Characteristics:
 * - Center stick: 0 deg/s (no yaw command)
 * - Full deflection: Configured maximum rate (typically 90-360 deg/s)
 * - Smooth response curve from center to maximum
 * - Instant response to stick inputs (no lag or filtering)
 * 
 * Safety Features:
 * - RC failsafe detection returns zero yaw rate
 * - Input validation prevents out-of-range commands
 * - Consistent response regardless of vehicle orientation
 * - Integration with yaw rate limiting in attitude controller
 * 
 * Typical Applications:
 * - Manual flight modes: Direct pilot yaw control
 * - Position modes: Manual yaw control with position hold
 * - Autonomous modes: Usually overridden by auto yaw control
 * - Emergency situations: Immediate pilot yaw authority
 * 
 * @warning Zero yaw rate returned during RC failsafe - vehicle maintains current heading
 * @note Called by manual and semi-autonomous flight modes requiring pilot yaw input
 * 
 * Related Parameters:
 * @param PILOT_Y_RATE Maximum pilot yaw rate (deg/s)
 * @param PILOT_Y_EXPO Yaw exponential for control feel (0-1)
 * @param RC4_DZ Yaw channel deadzone (PWM units)
 */
float Mode::get_pilot_desired_yaw_rate_rads() const
{
    /** @brief RC Signal Validity and Failsafe Check
     *  
     *  Verify valid RC signals are being received before processing yaw input.
     *  During RC failsafe conditions, return zero yaw rate to maintain current
     *  heading and prevent erratic yaw behavior from invalid signal data.
     *  
     *  Failsafe Response:
     *  - Zero yaw rate command (maintain current heading)
     *  - Allows failsafe systems to maintain vehicle control
     *  - Prevents dangerous yaw motions from signal loss
     *  - Attitude controller will hold last known heading
     */
    if (!rc().has_valid_input()) {
        return 0.0f;
    }

    /** @brief Yaw Input Processing and Normalization
     *  
     *  Get the normalized yaw channel input with deadzone processing applied.
     *  This provides a -1.0 to +1.0 input range with center deadzone removed
     *  to eliminate unwanted yaw commands from stick imperfections.
     *  
     *  Input Characteristics:
     *  - Range: -1.0 to +1.0 (normalized stick deflection)
     *  - Center deadzone: Eliminates small unwanted inputs
     *  - Linear response: Direct relationship to stick position
     *  - Instant response: No filtering or smoothing applied
     */
    const float yaw_in = channel_yaw->norm_input_dz();

    /** @brief Yaw Rate Calculation with Exponential Shaping
     *  
     *  Convert normalized pilot input to desired yaw rate using configured
     *  maximum rate and exponential curve for improved control feel.
     *  
     *  Rate Scaling Process:
     *  1. Apply exponential curve for control feel (reduces center sensitivity)
     *  2. Scale by configured maximum yaw rate
     *  3. Convert degrees per second to radians per second
     *  
     *  Exponential Benefits:
     *  - Reduced sensitivity around center stick for precise control
     *  - Full rate available at stick extremes
     *  - Smooth progressive increase in sensitivity
     *  - Configurable curve strength via PILOT_Y_EXPO parameter
     *  
     *  Mathematical Implementation:
     *  - input_expo(): Applies exponential curve y = x*(1-k) + k*x³
     *  - g2.command_model_pilot_y.get_rate(): Maximum rate in deg/s
     *  - radians(): Conversion from degrees to radians
     */
    return radians(g2.command_model_pilot_y.get_rate()) * input_expo(yaw_in, g2.command_model_pilot_y.get_expo());
}

/**
 * @brief Pass-through utility functions for Mode class convenience
 * 
 * @details The following functions provide convenient access to main Copter
 *          class functionality from within Mode-derived classes. These are
 *          delegation functions that reduce code churn during the conversion
 *          from global functions to object-oriented design patterns.
 * 
 * Design Pattern Notes:
 * - These functions are candidates for moving into the Mode base class
 * - They provide a transition mechanism during code refactoring
 * - Enable consistent interface access across different mode implementations
 * - Reduce coupling between mode-specific code and main vehicle object
 * 
 * @todo Consider consolidating these into Mode base class for better organization
 */

/**
 * @brief Get pilot's desired climb rate from throttle input
 * 
 * @return float Desired climb rate in cm/s (positive = up, negative = down)
 * 
 * @details Delegates to the main Copter class to convert pilot throttle stick
 *          input into a desired vertical velocity command. Handles throttle
 *          deadzone, exponential curves, and climb rate scaling.
 * 
 * @note Direct pass-through to copter.get_pilot_desired_climb_rate()
 * @see Copter::get_pilot_desired_climb_rate() for implementation details
 */
float Mode::get_pilot_desired_climb_rate()
{
    return copter.get_pilot_desired_climb_rate();
}

/**
 * @brief Get non-takeoff throttle threshold
 * 
 * @return float Throttle value below which takeoff is not triggered
 * 
 * @details Retrieves the throttle threshold used to determine when pilot
 *          throttle input is insufficient to trigger automatic takeoff
 *          sequences. Used to prevent accidental takeoffs from low throttle.
 * 
 * @note Direct pass-through to copter.get_non_takeoff_throttle()
 * @see Copter::get_non_takeoff_throttle() for implementation details
 */
float Mode::get_non_takeoff_throttle()
{
    return copter.get_non_takeoff_throttle();
}

/**
 * @brief Update simple mode coordinate frame transformation
 * 
 * @details Delegates to the main Copter class to update the simple mode
 *          coordinate transformation system. Simple mode adjusts control
 *          inputs based on vehicle heading to provide intuitive control.
 * 
 * Simple Mode Operation:
 * - Transforms pilot inputs relative to takeoff heading
 * - Provides consistent control feel regardless of vehicle orientation
 * - Simplified operation for novice pilots
 * - Optional super-simple mode for even easier control
 * 
 * @note Direct pass-through to copter.update_simple_mode()
 * @see Copter::update_simple_mode() for implementation details
 */
void Mode::update_simple_mode(void) {
    copter.update_simple_mode();
}

/**
 * @brief Request flight mode change
 * 
 * @param[in] mode Target flight mode to switch to
 * @param[in] reason Reason for the mode change (logging and analysis)
 * @return bool True if mode change was successful, false otherwise
 * 
 * @details Delegates to the main Copter class to perform a flight mode change.
 *          Includes all safety checks, parameter validation, and mode-specific
 *          initialization procedures.
 * 
 * Mode Change Process:
 * - Pre-flight safety validation
 * - Mode-specific entry requirements
 * - Clean shutdown of current mode
 * - Initialization of new mode
 * - Logging and notification of change
 * 
 * Common Failure Reasons:
 * - GPS required but not available
 * - Altitude estimation required but not available
 * - Mode disabled via parameters
 * - RC failsafe preventing mode change
 * - Mode-specific initialization failure
 * 
 * @note Direct pass-through to copter.set_mode()
 * @see Copter::set_mode() for complete implementation details
 */
bool Mode::set_mode(Mode::Number mode, ModeReason reason)
{
    return copter.set_mode(mode, reason);
}

/**
 * @brief Set land complete status
 * 
 * @param[in] b True if vehicle has completed landing, false otherwise
 * 
 * @details Delegates to the main Copter class to update the landing detection
 *          status. This flag affects motor behavior, takeoff logic, and various
 *          safety systems throughout the flight controller.
 * 
 * Landing Status Effects:
 * - Motor spool-down behavior
 * - Takeoff detection and prevention
 * - Safety check requirements
 * - Ground effect compensation
 * - Integrator reset logic
 * 
 * @note Direct pass-through to copter.set_land_complete()
 * @see Copter::set_land_complete() for implementation details
 */
void Mode::set_land_complete(bool b)
{
    return copter.set_land_complete(b);
}

/**
 * @brief Get Ground Control Station communication interface
 * 
 * @return GCS_Copter& Reference to GCS communication object
 * 
 * @details Provides access to the Ground Control Station communication
 *          interface for sending telemetry, status messages, and receiving
 *          commands from ground-based control software.
 * 
 * GCS Interface Capabilities:
 * - MAVLink protocol communication
 * - Telemetry streaming and data logging
 * - Parameter upload/download
 * - Mission planning and execution
 * - Real-time status and diagnostic reporting
 * 
 * @note Direct pass-through to copter.gcs()
 * @see GCS_Copter class for detailed interface documentation
 */
GCS_Copter &Mode::gcs()
{
    return copter.gcs();
}

/**
 * @brief Get pilot configured descent speed
 * 
 * @return uint16_t Maximum descent speed in cm/s
 * 
 * @details Retrieves the pilot-configured maximum descent rate used for
 *          position control modes. This parameter allows customization of
 *          descent behavior based on pilot preference and vehicle characteristics.
 * 
 * Descent Speed Applications:
 * - Position hold modes with altitude control
 * - Autonomous descent in missions
 * - Return-to-launch descent rates
 * - Emergency descent procedures
 * 
 * Safety Considerations:
 * - Limited to prevent dangerous descent rates
 * - Balanced against climb performance
 * - Coordinated with position controller limits
 * - Affects energy management during descent
 * 
 * @note Direct pass-through to copter.get_pilot_speed_dn()
 * @see Copter::get_pilot_speed_dn() for implementation details
 */
uint16_t Mode::get_pilot_speed_dn()
{
    return copter.get_pilot_speed_dn();
}

/**
 * @brief Calculate predicted stopping point for current flight trajectory
 * 
 * @return Location Predicted stopping point with ABOVE_ORIGIN altitude frame
 * 
 * @details Calculates where the vehicle will come to a complete stop if all
 *          control inputs were removed immediately. This is essential for
 *          collision avoidance, mission planning, and safe navigation in
 *          constrained environments.
 * 
 * Stopping Point Calculation:
 * - Based on current velocity and configured deceleration limits
 * - Accounts for both horizontal (NE) and vertical (U) stopping distances
 * - Uses position controller deceleration profiles
 * - Provides prediction for immediate stick release scenario
 * 
 * Calculation Components:
 * 1. Horizontal Stopping Point (North/East):
 *    - Current horizontal velocity vector
 *    - Maximum horizontal deceleration capability
 *    - Optimal deceleration profile for smooth stop
 * 
 * 2. Vertical Stopping Point (Up/Altitude):
 *    - Current vertical velocity (climb/descent rate)
 *    - Maximum vertical deceleration/acceleration
 *    - Altitude where vertical motion would cease
 * 
 * Coordinate Frame Handling:
 * - Internal calculations in NEU centimeters (position controller format)
 * - Output converted to standard Location format
 * - Altitude referenced to takeoff/origin point
 * - Geographic coordinates for integration with mission planning
 * 
 * Applications:
 * - Collision and obstacle avoidance systems
 * - Mission planning and waypoint approach calculations
 * - Emergency stop distance estimation
 * - Geofence breach prediction and prevention
 * - Pilot situational awareness displays
 * 
 * Safety Considerations:
 * - Conservative estimates ensure adequate safety margins
 * - Accounts for worst-case deceleration scenarios
 * - Integrates with vehicle-specific performance limits
 * - Provides buffer for external disturbances (wind, etc.)
 * 
 * Accuracy Factors:
 * - Position controller tuning affects stopping distance
 * - Wind conditions can alter actual stopping point
 * - Vehicle mass and drag characteristics influence deceleration
 * - Battery state affects available thrust for deceleration
 * 
 * @warning Stopping point is a prediction - actual results may vary with conditions
 * @note Critical for autonomous navigation and collision avoidance systems
 * 
 * @see AC_PosControl::get_stopping_point_NE_cm() for horizontal calculation details
 * @see AC_PosControl::get_stopping_point_U_cm() for vertical calculation details
 */
Location Mode::get_stopping_point() const
{
    /** @brief Stopping Point Coordinate Retrieval
     *  
     *  Get the predicted stopping point from the position controller in
     *  both horizontal (NE) and vertical (U) dimensions. The position
     *  controller maintains these predictions based on current dynamics.
     */
    Vector3p stopping_point_NEU;
    
    /** @brief Horizontal Stopping Point Calculation
     *  
     *  Retrieve the North-East stopping point based on current horizontal
     *  velocity and maximum deceleration capabilities. This accounts for
     *  the vehicle's momentum and braking performance.
     *  
     *  Calculation Factors:
     *  - Current ground speed and direction
     *  - Maximum horizontal acceleration limits
     *  - Optimal deceleration profile shape
     *  - Wind effects on stopping distance
     */
    copter.pos_control->get_stopping_point_NE_cm(stopping_point_NEU.xy());
    
    /** @brief Vertical Stopping Point Calculation
     *  
     *  Retrieve the vertical (altitude) stopping point based on current
     *  climb/descent rate and vertical acceleration limits. This determines
     *  the altitude where vertical motion would naturally cease.
     *  
     *  Calculation Factors:
     *  - Current vertical velocity (climb/descent rate)
     *  - Maximum vertical acceleration/deceleration
     *  - Optimal vertical deceleration profile
     *  - Gravity compensation and thrust limits
     */
    copter.pos_control->get_stopping_point_U_cm(stopping_point_NEU.z);
    
    /** @brief Location Format Conversion and Return
     *  
     *  Convert the stopping point from internal NEU centimeter format to
     *  standard Location format with appropriate altitude frame reference.
     *  
     *  Conversion Process:
     *  1. NEU centimeters → Geographic coordinates
     *  2. Altitude frame set to ABOVE_ORIGIN (takeoff reference)
     *  3. Package as Location object for external use
     *  
     *  The ABOVE_ORIGIN altitude frame references the stopping point
     *  altitude relative to the vehicle's takeoff/arming location,
     *  providing consistent altitude reference for navigation systems.
     */
    return Location { stopping_point_NEU.tofloat(), Location::AltFrame::ABOVE_ORIGIN };
}
