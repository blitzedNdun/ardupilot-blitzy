/**
 * @file mode.cpp
 * @brief Blimp flight mode management and base mode implementation
 * 
 * @details This file implements the core flight mode system for ArduPilot Blimp vehicles,
 *          providing the base Mode class functionality and vehicle-level mode management.
 *          The mode system is responsible for managing flight behavior transitions,
 *          validating mode changes, and coordinating between different control algorithms.
 * 
 * The mode architecture follows a polymorphic design pattern where:
 * - Mode base class defines common interfaces and shared functionality
 * - Individual mode classes (ModeManual, ModeVelocity, etc.) inherit and implement specific behaviors
 * - The Blimp class coordinates mode transitions and maintains system state
 * 
 * @warning This is safety-critical code that directly affects vehicle control behavior.
 *          Any modifications must be thoroughly tested and validated to prevent flight failures.
 * 
 * Source: /Blimp/mode.cpp
 */

#include "Blimp.h"

/*
 * High level calls to set and update flight modes logic for individual
 * flight modes is in control_acro.cpp, control_stabilize.cpp, etc
 */

#include <AP_Vehicle/AP_MultiCopter.h>

/**
 * @brief Mode base class constructor - initializes shared references to vehicle systems
 * 
 * @details Establishes reference connections to all critical vehicle subsystems that modes
 *          need to access. This reference-based approach provides efficient access to
 *          vehicle state and control systems while maintaining encapsulation.
 * 
 * The constructor initializes references to:
 * - Parameter systems (g, g2) for configuration access
 * - Navigation systems (inertial_nav, ahrs) for position and attitude data
 * - Control systems (motors, loiter) for actuator and high-level control
 * - RC input channels for pilot commands
 * - Timing system (G_Dt) for control loop integration
 * 
 * @note These references are established once during vehicle initialization and remain
 *       valid throughout the mode's lifecycle. All derived mode classes inherit these
 *       references automatically.
 * 
 * @warning Reference initialization must complete successfully before any mode can operate.
 *          Failure to properly initialize these references will result in undefined behavior.
 * 
 * Source: /Blimp/mode.cpp:Constructor implementation
 */
Mode::Mode(void) :
    g(blimp.g),                    // Primary parameter group reference
    g2(blimp.g2),                  // Secondary parameter group reference  
    inertial_nav(blimp.inertial_nav),  // Inertial navigation system for position/velocity estimation
    ahrs(blimp.ahrs),              // Attitude and heading reference system
    motors(blimp.motors),          // Fin motor control system for thrust vectoring
    loiter(blimp.loiter),          // Position hold controller for autonomous positioning
    channel_right(blimp.channel_right),  // RC channel for lateral (right/left) movement
    channel_front(blimp.channel_front),  // RC channel for longitudinal (front/back) movement  
    channel_up(blimp.channel_up),        // RC channel for vertical (up/down) movement
    channel_yaw(blimp.channel_yaw),      // RC channel for yaw rotation control
    G_Dt(blimp.G_Dt)               // Global delta time for numerical integration
{ };

/**
 * @brief Returns the static mode controller object for the specified mode number
 * 
 * @details This function implements the mode lookup mechanism that maps mode enumeration
 *          values to their corresponding static mode controller objects. Each mode controller
 *          is instantiated once during vehicle initialization and reused throughout operation
 *          to minimize memory allocation and provide consistent behavior.
 * 
 * The function supports all implemented blimp flight modes:
 * - LAND: Emergency landing mode that stops all movement
 * - MANUAL: Direct pilot control mode with no automation  
 * - VELOCITY: Velocity-controlled flight with GPS stabilization
 * - LOITER: Position hold mode maintaining current location
 * - RTL: Return-to-Launch autonomous navigation mode
 * 
 * @param[in] mode The mode number enumeration to look up
 * 
 * @return Pointer to the static mode controller object, or nullptr if mode is invalid
 * 
 * @note This function is used internally by the mode transition system and should not
 *       be called directly by external code. Use set_mode() instead.
 * 
 * @warning Invalid mode numbers return nullptr, which must be checked by the caller
 *          to prevent null pointer dereference crashes.
 * 
 * Source: /Blimp/mode.cpp:mode_from_mode_num
 */
Mode *Blimp::mode_from_mode_num(const Mode::Number mode)
{
    Mode *ret = nullptr;

    // Map mode enumeration to static mode controller instances
    switch (mode) {
    case Mode::Number::LAND:
        ret = &mode_land;        // Emergency landing mode controller
        break;
    case Mode::Number::MANUAL:
        ret = &mode_manual;      // Manual control mode controller
        break;
    case Mode::Number::VELOCITY:
        ret = &mode_velocity;    // Velocity control mode controller
        break;
    case Mode::Number::LOITER:
        ret = &mode_loiter;      // Position hold mode controller
        break;
    case Mode::Number::RTL:
        ret = &mode_rtl;         // Return-to-launch mode controller
        break;
    default:
        // Invalid mode number - return nullptr to indicate failure
        break;
    }

    return ret;
}


/**
 * @brief Core flight mode transition function with comprehensive safety validation
 * 
 * @details This is the primary mode state machine implementation that manages all flight mode
 *          transitions for the blimp vehicle. It performs extensive safety checks, validates
 *          system prerequisites, and ensures safe transitions between different control modes.
 * 
 * The mode transition process follows these critical steps:
 * 1. Check if already in requested mode (optimization)
 * 2. Validate that the requested mode exists and is implemented
 * 3. Determine if safety checks should be bypassed (disarmed state)
 * 4. Verify GPS availability for GPS-dependent modes
 * 5. Validate altitude estimation for modes requiring it
 * 6. Initialize the new mode with appropriate safety checks
 * 7. Clean up the previous mode state
 * 8. Commit the mode change and notify all systems
 * 
 * @param[in] mode The target flight mode to transition to
 * @param[in] reason The reason for the mode change (pilot, GCS, failsafe, etc.)
 * 
 * @return true if mode change was successful, false if validation failed
 * 
 * @warning This function controls vehicle flight behavior and must maintain safety at all times.
 *          Failed mode transitions can result in loss of control or vehicle crashes.
 * 
 * @warning GPS-dependent modes (VELOCITY, LOITER, RTL) require valid position estimates.
 *          Attempting to enter these modes without GPS will fail and maintain current mode.
 * 
 * @warning Altitude-dependent mode transitions require valid EKF altitude estimates.
 *          Transitions from manual to automatic altitude control are particularly critical.
 * 
 * @note Mode changes are logged for post-flight analysis and debugging purposes.
 *       All failed transitions generate appropriate error messages and log entries.
 * 
 * Source: /Blimp/mode.cpp:set_mode - Core mode state machine
 */
bool Blimp::set_mode(Mode::Number mode, ModeReason reason)
{
    // Optimization: Early return if already in the requested mode
    // Update the reason even if mode is unchanged for logging consistency
    if (mode == control_mode) {
        control_mode_reason = reason;
        return true;
    }

    // Mode validation: Ensure the requested mode is implemented and available
    Mode *new_flightmode = mode_from_mode_num((Mode::Number)mode);
    if (new_flightmode == nullptr) {
        notify_no_such_mode((uint8_t)mode);  // Notify ground station of invalid mode
        return false;
    }

    // Safety check bypass logic: Allow any mode change when disarmed
    // The arming system performs comprehensive safety checks before enabling motors
    bool ignore_checks = !motors->armed();

    // GPS Dependency Validation: Prevent GPS-dependent modes without position fix
    // This is a critical safety check to prevent flyaways and loss of control
    if (!ignore_checks &&
        new_flightmode->requires_GPS() &&
        !blimp.position_ok()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change failed: %s requires position", new_flightmode->name());
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(mode));
        return false;
    }

    // Altitude Estimation Validation: Critical for safe automatic altitude control
    // Prevents dangerous transitions from manual to automatic altitude control without valid estimates
    // Only blocks transitions that could make the situation worse (manual -> automatic)
    if (!ignore_checks &&
        !blimp.ekf_alt_ok() &&
        flightmode->has_manual_throttle() &&
        !new_flightmode->has_manual_throttle()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change failed: %s need alt estimate", new_flightmode->name());
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(mode));
        return false;
    }

    // Mode Initialization: Allow the new mode to perform its specific setup and validation
    // Each mode can perform additional safety checks and initialization during this phase
    if (!new_flightmode->init(ignore_checks)) {
        gcs().send_text(MAV_SEVERITY_WARNING,"Flight mode change failed %s", new_flightmode->name());
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(mode));
        return false;
    }

    // Previous Mode Cleanup: Allow clean exit from the current mode
    // This ensures proper state cleanup and prevents mode interference
    exit_mode(flightmode, new_flightmode);

    // Atomic Mode Transition: Update all mode-related state variables
    // This must be done atomically to prevent inconsistent state
    flightmode = new_flightmode;        // Update active mode controller
    control_mode = mode;                // Update mode enumeration
    control_mode_reason = reason;       // Update transition reason

    // System Logging: Record mode change for analysis and debugging
#if HAL_LOGGING_ENABLED
    logger.Write_Mode((uint8_t)control_mode, reason);
#endif

    // External Notifications: Inform ground control systems of mode change
    gcs().send_message(MSG_HEARTBEAT);

    // Visual/Audio Notifications: Update LED indicators and audio alerts
    notify_flight_mode();

    return true;  // Mode transition completed successfully
}

/**
 * @brief Mode change wrapper function for external protocol compatibility
 * 
 * @details This overloaded version of set_mode() provides compatibility with external
 *          communication protocols (MAVLink, GCS) that use uint8_t mode numbers instead
 *          of the strongly-typed Mode::Number enumeration. It performs type safety
 *          validation and optional failsafe-related restrictions before delegating
 *          to the main mode transition function.
 * 
 * Key Safety Features:
 * - Compile-time size validation ensures mode number compatibility
 * - Optional RC failsafe protection prevents GCS mode changes during radio loss
 * - Type casting with validation maintains type safety
 * 
 * @param[in] new_mode Mode number as uint8_t (typically from MAVLink protocol)
 * @param[in] reason Reason for the mode change request
 * 
 * @return true if mode change was successful, false if blocked or failed
 * 
 * @warning RC failsafe protection (if enabled) will block GCS mode changes during
 *          radio communication loss to prevent conflicts with pilot recovery actions.
 * 
 * @note This function primarily serves as a protocol adaptation layer and should
 *       not be used for internal mode changes - use the type-safe version instead.
 * 
 * Source: /Blimp/mode.cpp:set_mode overload for external protocols
 */
bool Blimp::set_mode(const uint8_t new_mode, const ModeReason reason)
{
    // Compile-time validation: Ensure mode number types are compatible
    static_assert(sizeof(Mode::Number) == sizeof(new_mode), "The new mode can't be mapped to the vehicles mode number");

#ifdef DISALLOW_GCS_MODE_CHANGE_DURING_RC_FAILSAFE
    // Failsafe Protection: Prevent GCS mode changes during RC communication loss
    // This protects against conflicting commands during pilot recovery procedures
    if (reason == ModeReason::GCS_COMMAND && blimp.failsafe.radio) {
        // Block GCS mode changes when radio failsafe is active
        // Pilot control takes precedence during communication failures
        return false;
    }
#endif

    // Delegate to the main mode transition function with type conversion
    return blimp.set_mode(static_cast<Mode::Number>(new_mode), reason);
}

/**
 * @brief High-frequency mode execution function called from main control loop
 * 
 * @details This function serves as the primary execution entry point for the active flight mode,
 *          called at 100Hz or higher from the vehicle's main control loop. It delegates execution
 *          to the current mode's run() method, which implements the specific control algorithms
 *          and behaviors for that mode.
 * 
 * The execution flow integrates with the vehicle's real-time control architecture:
 * - Called from main loop at consistent high frequency (typically 100-400Hz)
 * - Maintains deterministic timing for stable control performance  
 * - Each mode implements its specific control logic in the run() method
 * - Mode execution includes pilot input processing, navigation updates, and motor output
 * 
 * Control Loop Integration:
 * - Attitude control loops operate at the highest frequencies
 * - Position/velocity control runs at medium frequency  
 * - Navigation and mission logic at lower frequencies
 * - All coordinated through the mode's run() implementation
 * 
 * @note This function must execute quickly and deterministically to maintain real-time
 *       control performance. Heavy computations should be distributed across multiple cycles.
 * 
 * @warning Any delays or blocking operations in this function will directly impact
 *          vehicle stability and control responsiveness. Keep execution time minimal.
 * 
 * @note The flightmode pointer is guaranteed to be valid as it's set during successful
 *       mode transitions and never cleared during normal operation.
 * 
 * Source: /Blimp/mode.cpp:update_flight_mode - High-frequency mode execution
 */
void Blimp::update_flight_mode()
{
    // Delegate execution to the active mode's run() method
    // Each mode implements its specific control algorithms and pilot input processing
    flightmode->run();
}

/**
 * @brief Mode exit cleanup handler for safe mode transitions
 * 
 * @details This function provides a centralized location for mode-specific cleanup
 *          operations when transitioning between flight modes. Currently implemented
 *          as a placeholder for future cleanup requirements, but provides the
 *          framework for safe mode state management.
 * 
 * Potential cleanup operations include:
 * - Clearing mode-specific target positions or velocities
 * - Resetting integrator states in PID controllers
 * - Releasing mode-specific hardware resources
 * - Logging mode exit events for analysis
 * 
 * @param[in,out] old_flightmode Reference to the mode being exited
 * @param[in,out] new_flightmode Reference to the mode being entered
 * 
 * @note Currently empty but provides extension point for future mode cleanup needs.
 *       The function signature allows access to both old and new modes for context-aware cleanup.
 * 
 * @warning This function is called during the critical mode transition sequence.
 *          Any future implementations must execute quickly to prevent control delays.
 * 
 * Source: /Blimp/mode.cpp:exit_mode - Mode cleanup framework
 */
void Blimp::exit_mode(Mode *&old_flightmode,
                      Mode *&new_flightmode) 
{
    // Currently no mode-specific cleanup required
    // Framework available for future cleanup implementations
}

/**
 * @brief Updates visual and notification systems with current flight mode status
 * 
 * @details This function synchronizes the vehicle's notification systems (LEDs, audio alerts,
 *          ground station displays) with the current flight mode state. It ensures that
 *          operators have clear visual and status feedback about the vehicle's control mode,
 *          which is critical for flight safety and situational awareness.
 * 
 * Notification Updates Include:
 * - Autopilot mode flag for LED color/pattern selection
 * - Numeric flight mode code for ground station display
 * - Human-readable mode name string for user interfaces
 * 
 * The notification system provides:
 * - Visual feedback through colored LEDs and patterns
 * - Audio alerts for mode changes (if configured)
 * - Ground station status updates
 * - Integration with external notification devices
 * 
 * @note This function is called automatically after successful mode transitions
 *       and should not need to be called directly by user code.
 * 
 * @note The notification system operates independently of the control loops
 *       and does not affect vehicle flight behavior.
 * 
 * Source: /Blimp/mode.cpp:notify_flight_mode - Status notification updates
 */
void Blimp::notify_flight_mode()
{
    // Update autopilot mode flag for LED color/pattern control
    // Distinguishes between manual pilot control and autonomous operation
    AP_Notify::flags.autopilot_mode = flightmode->is_autopilot();
    
    // Set numeric flight mode code for ground station protocol
    AP_Notify::flags.flight_mode = (uint8_t)control_mode;
    
    // Set human-readable mode name string for user display
    // Uses 4-character abbreviated name for compact displays
    notify.set_flight_mode_str(flightmode->name4());
}

/**
 * @brief Base navigation update function for autonomous flight modes
 * 
 * @details This function provides the base implementation for navigation updates in
 *          autonomous flight modes. It serves as the entry point for high-level
 *          navigation decisions and waypoint management, coordinating between
 *          mission planning and real-time control execution.
 * 
 * The navigation update process typically includes:
 * - Waypoint progression and target updates
 * - Navigation algorithm execution (loiter, RTL, mission)
 * - High-level flight path planning
 * - Integration with obstacle avoidance systems
 * 
 * @note This base implementation calls run_autopilot() which is overridden by
 *       autonomous modes to implement their specific navigation behavior.
 * 
 * @note Manual modes typically do not need navigation updates as they rely
 *       on direct pilot control rather than autonomous navigation.
 * 
 * @warning Navigation updates must execute within the control loop timing constraints.
 *          Complex navigation calculations should be distributed across multiple cycles.
 * 
 * Source: /Blimp/mode.cpp:Mode::update_navigation - Base navigation framework
 */
void Mode::update_navigation()
{
    // Delegate to mode-specific autopilot implementation
    // Each autonomous mode overrides run_autopilot() to implement its navigation logic
    run_autopilot();
}

/**
 * @brief Processes pilot RC input commands with integrated failsafe protection
 * 
 * @details This critical function converts raw RC channel inputs into normalized pilot
 *          command vectors for vehicle control. It implements comprehensive failsafe
 *          protection to ensure safe vehicle behavior when radio communication is lost
 *          or compromised. The function handles both normal operation and emergency scenarios.
 * 
 * Input Processing:
 * - Right channel (Y-axis): Lateral movement commands (left/right)
 * - Front channel (X-axis): Longitudinal movement commands (forward/backward)  
 * - Up channel (Z-axis): Vertical movement commands (up/down)
 * - Yaw channel: Rotational commands around vertical axis
 * 
 * Coordinate System:
 * - X-axis: Forward positive (body frame)
 * - Y-axis: Right positive (body frame)
 * - Z-axis: Up positive (NED frame, note sign inversion)
 * - Yaw: Right rotation positive
 * 
 * @param[out] pilot 3D vector of normalized pilot movement commands (-1.0 to +1.0)
 * @param[out] yaw Normalized pilot yaw command (-1.0 to +1.0)
 * 
 * @warning Radio failsafe conditions zero all pilot inputs to prevent uncontrolled flight.
 *          This is a critical safety feature that prevents crashes during communication loss.
 * 
 * @warning The Z-axis input is inverted because RC throttle channels use "higher = up"
 *          convention while the control system expects positive Z = up in NED coordinates.
 * 
 * @note Input values are normalized by RC_SCALE to provide consistent [-1.0, +1.0] range
 *       regardless of RC transmitter configuration or channel trim settings.
 * 
 * @note TODO: Channel assignment needs review - current implementation uses throttle
 *       channel for vertical control but may need dedicated elevator/collective channel.
 * 
 * Source: /Blimp/mode.cpp:Mode::get_pilot_input - RC command processing with failsafe
 */
void Mode::get_pilot_input(Vector3f &pilot, float &yaw)
{
    // Critical Failsafe Check: Zero all inputs during radio communication failure
    // This prevents runaway behavior when pilot loses control authority
    if (blimp.failsafe.radio || !rc().has_ever_seen_rc_input()) {
        pilot.y = 0;  // Zero lateral movement command
        pilot.x = 0;  // Zero longitudinal movement command  
        pilot.z = 0;  // Zero vertical movement command
        yaw = 0;      // Zero yaw rotation command
        return;
    }
    
    // Normal Operation: Process and normalize RC channel inputs
    
    // Lateral movement (right/left) - positive right in body frame
    pilot.y = channel_right->get_control_in() / float(RC_SCALE);
    
    // Longitudinal movement (forward/back) - positive forward in body frame
    pilot.x = channel_front->get_control_in() / float(RC_SCALE);
    
    // Vertical movement (up/down) - sign inversion for NED coordinate system
    // RC throttle convention: higher stick = up movement
    // Control system convention: positive Z = up in NED frame
    //TODO: Channel assignment review needed - should use dedicated vertical control channel
    pilot.z = -channel_up->get_control_in() / float(RC_SCALE);
    
    // Yaw rotation (left/right turn) - positive for right rotation
    yaw = channel_yaw->get_control_in() / float(RC_SCALE);
}

/**
 * @brief Comprehensive vehicle state check for safe operation conditions
 * 
 * @details This function determines whether the vehicle is in a safe state where
 *          certain operations can be performed or restrictions should be applied.
 *          It combines multiple safety indicators to provide a single boolean
 *          status that modes can use for decision making.
 * 
 * The function checks three critical safety states:
 * 1. Motor arming status - whether motors are enabled for movement
 * 2. Auto-arm status - whether autonomous control is active  
 * 3. Landing completion - whether vehicle has completed landing sequence
 * 
 * Use Cases:
 * - Restricting certain mode behaviors when vehicle is not flight-ready
 * - Enabling ground-only operations during pre-flight or post-landing
 * - Safety interlocks for parameter changes or calibration procedures
 * - Determining when to bypass certain flight restrictions
 * 
 * @return true if vehicle is disarmed, not auto-armed, or has completed landing
 * @return false if vehicle is armed, auto-armed, and flight-active
 * 
 * @note This function is commonly used by modes to determine if normal flight
 *       restrictions should be relaxed or if special ground-based behaviors should activate.
 * 
 * @note The auto_armed flag distinguishes between manual arming and autonomous
 *       operation - some operations may be restricted even when motors are armed.
 * 
 * Source: /Blimp/mode.cpp:Mode::is_disarmed_or_landed - Multi-state safety check
 */
bool Mode::is_disarmed_or_landed() const
{
    // Check all conditions that indicate vehicle is in a safe/inactive state
    if (!motors->armed() ||         // Motors are disarmed - no thrust possible
        !blimp.ap.auto_armed ||     // Autonomous control not active
        blimp.ap.land_complete) {   // Landing sequence completed successfully
        return true;    // Vehicle is in safe state
    }
    return false;      // Vehicle is active and flight-ready
}

/**
 * @brief Mode-level interface to vehicle mode transition system
 * 
 * @details This pass-through function allows individual modes to request mode changes
 *          without requiring direct access to the vehicle object. It provides a clean
 *          interface for modes that need to trigger transitions to other modes based
 *          on their internal logic or error conditions.
 * 
 * Common use cases include:
 * - Automatic transition to RTL mode on GPS loss
 * - Switch to LAND mode on critical battery levels
 * - Failsafe transitions when mode-specific conditions fail
 * - Recovery transitions after error conditions resolve
 * 
 * @param[in] mode Target mode to transition to
 * @param[in] reason Reason code for the mode change request
 * 
 * @return true if mode change was successful, false if validation failed
 * 
 * @note This function delegates to the main vehicle mode transition system
 *       and follows all the same safety checks and validation procedures.
 * 
 * @warning Modes should use this function carefully to avoid creating mode
 *          transition loops or conflicts with pilot/GCS commands.
 * 
 * Source: /Blimp/mode.cpp:Mode::set_mode - Mode-initiated transition interface
 */
bool Mode::set_mode(Mode::Number mode, ModeReason reason)
{
    // Delegate to vehicle-level mode transition system
    // All safety checks and validation performed at vehicle level
    return blimp.set_mode(mode, reason);
}

/**
 * @brief Provides mode-level access to ground control system interface
 * 
 * @details This convenience function gives modes direct access to the vehicle's
 *          ground control system (GCS) interface without requiring knowledge of
 *          the vehicle object structure. Modes can use this to send status messages,
 *          warnings, and telemetry data to connected ground stations.
 * 
 * Common GCS interactions include:
 * - Sending mode-specific status messages
 * - Reporting error conditions and warnings
 * - Transmitting mode-specific telemetry data
 * - Responding to mode-specific GCS commands
 * 
 * @return Reference to the vehicle's GCS interface object
 * 
 * @note This function provides const-correct access to GCS functionality
 *       and maintains proper encapsulation of the vehicle object.
 * 
 * @note The GCS interface handles multiple simultaneous ground station
 *       connections and protocol translation automatically.
 * 
 * Source: /Blimp/mode.cpp:Mode::gcs - GCS interface accessor
 */
GCS_Blimp &Mode::gcs()
{
    // Return reference to vehicle's ground control system interface
    return blimp.gcs();
}
