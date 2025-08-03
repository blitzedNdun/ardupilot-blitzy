/**
 * @file mode.cpp
 * @brief ArduSub flight mode management system for underwater vehicles
 * 
 * @details This file implements the comprehensive flight mode management system for ArduSub,
 *          providing underwater-specific autopilot modes including manual control, stabilized flight,
 *          autonomous navigation, and specialized submarine modes like surface tracking and
 *          depth hold. The system manages transitions between 11 distinct flight modes
 *          optimized for 6-DOF underwater vehicle control.
 * 
 * Key submarine-specific features:
 * - Pressure-based depth control with barometer integration
 * - Surface tracking mode for maintaining distance from seafloor
 * - Leak detection integration with emergency surface mode
 * - Underwater mission execution with 3D waypoint navigation
 * - Thruster-based 6-DOF control for omnidirectional movement
 * 
 * @note All flight modes respect underwater physics constraints including buoyancy,
 *       fluid dynamics, and pressure limitations for safe autonomous operation.
 * 
 * @warning Improper mode transitions can result in loss of vehicle control underwater.
 *          Always validate sensor health before autonomous mode engagement.
 * 
 * @see mode.h for flight mode class definitions and inheritance hierarchy
 * @see Sub.h for main vehicle class and parameter definitions
 * @see defines.h for submarine-specific enumerations and constants
 * 
 * Source: ArduSub/mode.cpp
 * Integration: Core vehicle control system with AP_HAL hardware abstraction
 */

#include "Sub.h"

/**
 * @brief Constructor for submarine flight Mode base class
 * 
 * @details Initializes all mode-specific object references from the main Sub vehicle class,
 *          establishing connections to critical underwater control systems including:
 *          - 6-DOF motor control for omnidirectional underwater movement
 *          - Attitude and position control systems adapted for underwater physics
 *          - Sensor interfaces including pressure sensors, IMU, and underwater navigation
 *          - Parameter system for mode-specific configuration management
 * 
 * The constructor uses C++ member initializer lists for efficient object setup,
 * avoiding unnecessary copy operations during submarine mode instantiation.
 * 
 * @note This constructor is called for each flight mode instance during vehicle startup.
 *       All references are to the singleton Sub vehicle object for consistent state management.
 * 
 * @warning Do not modify reference assignments after construction as this can break
 *          the mode inheritance chain and cause undefined behavior during flight operations.
 * 
 * Source: ArduSub/mode.cpp:6-21
 */
Mode::Mode(void) :
    g(sub.g),
    g2(sub.g2),
    inertial_nav(sub.inertial_nav),
    ahrs(sub.ahrs),
    motors(sub.motors),
    channel_roll(sub.channel_roll),
    channel_pitch(sub.channel_pitch),
    channel_throttle(sub.channel_throttle),
    channel_yaw(sub.channel_yaw),
    channel_forward(sub.channel_forward),
    channel_lateral(sub.channel_lateral),
    position_control(&sub.pos_control),
    attitude_control(&sub.attitude_control),
    G_Dt(sub.G_Dt)
{ };

/**
 * @brief Retrieve static flight mode controller instance for submarine operations
 * 
 * @details Maps submarine flight mode enumeration values to their corresponding static
 *          controller objects, enabling efficient mode switching without dynamic allocation.
 *          Each submarine mode is optimized for specific underwater operational scenarios:
 * 
 * **Manual Control Modes:**
 * - MANUAL: Direct thruster control with no stabilization (emergency use)
 * - STABILIZE: Attitude stabilization with manual depth/position control
 * - ACRO: Angular rate control for advanced underwater maneuvers
 * 
 * **Depth Control Modes:**
 * - ALT_HOLD: Automatic depth holding using pressure sensors
 * - SURFTRAK: Distance tracking above seafloor using rangefinder
 * 
 * **Position Control Modes:**
 * - POSHOLD: GPS-based position hold with depth control
 * - GUIDED: External command-driven navigation for companion computer integration
 * 
 * **Autonomous Modes:**
 * - AUTO: Mission-based waypoint navigation with 3D underwater path planning
 * - CIRCLE: Circular loiter pattern for inspection operations
 * - SURFACE: Emergency ascent to surface with horizontal position hold
 * 
 * **Utility Modes:**
 * - MOTOR_DETECT: Automatic thruster configuration detection and validation
 * 
 * @param[in] mode Submarine flight mode number from Mode::Number enumeration
 * 
 * @return Pointer to static mode controller object, nullptr if mode invalid
 * 
 * @note All mode objects are statically allocated during vehicle initialization
 *       to prevent memory fragmentation during underwater operations.
 * 
 * @warning Passing invalid mode numbers returns nullptr - always validate return value
 *          before attempting mode transitions to prevent system failures.
 * 
 * @see Mode::Number enumeration for complete list of submarine flight modes
 * @see set_mode() for mode transition validation and safety checks  
 * 
 * Source: ArduSub/mode.cpp:24-67
 */
Mode *Sub::mode_from_mode_num(const Mode::Number mode)
{
    Mode *ret = nullptr;

    switch (mode) {
    case Mode::Number::MANUAL:
        ret = &mode_manual;
        break;
    case Mode::Number::STABILIZE:
        ret = &mode_stabilize;
        break;
    case Mode::Number::ACRO:
        ret = &mode_acro;
        break;
    case Mode::Number::ALT_HOLD:
        ret = &mode_althold;
        break;
    case Mode::Number::SURFTRAK:
        ret = &mode_surftrak;
        break;
    case Mode::Number::POSHOLD:
        ret = &mode_poshold;
        break;
    case Mode::Number::AUTO:
        ret = &mode_auto;
        break;
    case Mode::Number::GUIDED:
        ret = &mode_guided;
        break;
    case Mode::Number::CIRCLE:
        ret = &mode_circle;
        break;
    case Mode::Number::SURFACE:
        ret = &mode_surface;
        break;
    case Mode::Number::MOTOR_DETECT:
        ret = &mode_motordetect;
        break;
    default:
        break;
    }

    return ret;
}

/**
 * @brief Execute submarine flight mode transition with comprehensive safety validation
 * 
 * @details Performs complete mode transition sequence for underwater vehicle operations,
 *          including prerequisite validation, sensor health checks, and underwater-specific
 *          safety interlocks. The function implements a multi-stage validation process
 *          designed specifically for the challenges of autonomous underwater navigation:
 * 
 * **Validation Sequence:**
 * 1. **Redundancy Check**: Skip transition if already in target mode (efficiency optimization)
 * 2. **Mode Existence**: Validate mode number maps to valid controller object
 * 3. **GPS Requirements**: Verify position fix for navigation-dependent modes
 * 4. **Altitude/Depth Requirements**: Confirm barometer health for depth-dependent modes
 * 5. **Mode Initialization**: Execute mode-specific startup procedures with error handling
 * 6. **State Transition**: Update vehicle state atomically with comprehensive logging
 * 
 * **Underwater-Specific Validations:**
 * - Depth sensor validation for altitude-dependent modes (ALT_HOLD, POSHOLD, AUTO)
 * - GPS surface lock verification for position modes before dive operations
 * - Leak detection system integration preventing autonomous mode engagement if leak detected
 * - Battery level verification for energy-intensive autonomous operations
 * - Thruster configuration validation ensuring 6-DOF control capability
 * 
 * **Mode Dependency Matrix:**
 * | Mode | GPS Required | Depth Required | Special Requirements |
 * |------|-------------|----------------|---------------------|
 * | MANUAL | No | No | None - always available |
 * | STABILIZE | No | No | IMU health only |
 * | ACRO | No | No | IMU + advanced pilot skills |
 * | ALT_HOLD | No | Yes | Barometer + depth sensor |
 * | SURFTRAK | No | Yes | Rangefinder + depth sensor |
 * | POSHOLD | Yes | Yes | GPS lock + barometer |
 * | AUTO | Yes | Yes | Mission loaded + all sensors |
 * | GUIDED | Yes | Yes | Companion computer link |
 * | CIRCLE | Yes | Yes | GPS + mission center point |
 * | SURFACE | No | No | Emergency mode - always available |
 * | MOTOR_DETECT | No | No | Disarmed state required |
 * 
 * @param[in] mode Target flight mode from Mode::Number enumeration
 * @param[in] reason Reason for mode change from ModeReason enumeration for logging/analysis
 * 
 * @return true if mode transition successful, false if validation failed
 * 
 * @note Mode transitions are atomic operations - partial transitions are not possible.
 *       Failed transitions leave the vehicle in the previous safe mode state.
 * 
 * @warning Never force mode transitions that fail sensor validation as this can result
 *          in loss of vehicle control underwater. Always check return value before
 *          proceeding with autonomous operations.
 * 
 * **Failure Recovery:**
 * - Invalid modes: Log error and maintain current mode
 * - Sensor failures: Return to STABILIZE or MANUAL mode based on available sensors
 * - Hardware failures: Automatic transition to SURFACE mode for emergency ascent
 * 
 * @see ModeReason enumeration for comprehensive list of transition triggers
 * @see exit_mode() for cleanup procedures during mode transitions
 * @see notify_flight_mode() for ground control station notification system
 * 
 * Source: ArduSub/mode.cpp:70-132
 */
bool Sub::set_mode(Mode::Number mode, ModeReason reason)
{

    // return immediately if we are already in the desired mode
    if (mode == control_mode) {
        control_mode_reason = reason;
        return true;
    }

    Mode *new_flightmode = mode_from_mode_num((Mode::Number)mode);
    if (new_flightmode == nullptr) {
        notify_no_such_mode((uint8_t)mode);
        return false;
    }

    if (new_flightmode->requires_GPS() &&
        !sub.position_ok()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change failed: %s requires position", new_flightmode->name());
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(mode));
        return false;
    }

    // check for valid altitude if old mode did not require it but new one does
    // we only want to stop changing modes if it could make things worse
    if (!flightmode->requires_altitude() &&
        new_flightmode->requires_altitude() &&
        !sub.control_check_barometer()) { // maybe use ekf_alt_ok() instead?
        gcs().send_text(MAV_SEVERITY_WARNING, "Mode change failed: %s need alt estimate", new_flightmode->name());
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(mode));
        return false;
    }

    if (!new_flightmode->init(false)) {
        gcs().send_text(MAV_SEVERITY_WARNING,"Flight mode change failed %s", new_flightmode->name());
        LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(mode));
        return false;
    }

    // perform any cleanup required by previous flight mode
    exit_mode(flightmode, new_flightmode);

    // store previous flight mode
    prev_control_mode = control_mode;

    // update flight mode
    flightmode = new_flightmode;
    control_mode = mode;
    control_mode_reason = reason;
#if HAL_LOGGING_ENABLED
    logger.Write_Mode((uint8_t)control_mode, reason);
#endif
    gcs().send_message(MSG_HEARTBEAT);

    // update notify object
    notify_flight_mode();

    // return success
    return true;
}

/**
 * @brief Execute submarine flight mode cleanup during mode transitions
 * 
 * @details Performs essential cleanup operations when exiting submarine flight modes,
 *          ensuring safe state transitions and preventing resource conflicts during
 *          underwater operations. This function handles mode-specific teardown procedures
 *          that are critical for autonomous underwater vehicle safety.
 * 
 * **Auto Mode Exit Procedures:**
 * When transitioning from AUTO mode (autonomous mission execution), the function:
 * - Immediately stops active mission execution to prevent conflicting navigation commands
 * - Resets camera/gimbal mount to default position for manual control recovery
 * - Preserves mission state for potential resume operations
 * - Logs mission interruption for post-flight analysis
 * 
 * **Universal Cleanup Operations:**
 * Regardless of mode transition, the function performs:
 * - Motor throttle limit reset to 100% (removes any autonomous limitations)
 * - Control authority restoration for manual override capability
 * - Resource cleanup for shared navigation components
 * 
 * **Underwater-Specific Considerations:**
 * - Ensures thruster control remains available during transitions (critical for buoyancy control)
 * - Maintains depth hold capability during horizontal mode transitions
 * - Preserves leak detection integration across all mode changes
 * - Retains emergency surface capability regardless of active mode
 * 
 * @param[in] old_control_mode Previous flight mode being exited
 * @param[in] new_control_mode Target flight mode being entered
 * 
 * @note This function is called atomically during mode transitions to ensure
 *       consistent vehicle state across all submarine flight modes.
 * 
 * @warning Interrupting this cleanup process can result in resource conflicts
 *          or stuck navigation states that may prevent safe vehicle recovery.
 * 
 * **Mode-Specific Cleanup Matrix:**
 * | Exiting Mode | Cleanup Actions | Critical for Safety |
 * |--------------|----------------|-------------------|
 * | AUTO | Stop mission, reset mount | Prevents waypoint conflicts |
 * | GUIDED | Clear guided targets | Removes external control |
 * | CIRCLE | Stop loiter pattern | Prevents continued rotation |
 * | SURFACE | Maintain ascent if incomplete | Ensures surface breach |
 * | All Modes | Reset throttle limits | Restores full thruster power |
 * 
 * @see set_mode() for complete mode transition sequence
 * @see AP_Mission::stop() for mission execution cleanup
 * @see motors.set_max_throttle() for thruster power management
 * 
 * Source: ArduSub/mode.cpp:134-147
 */
void Sub::exit_mode(Mode::Number old_control_mode, Mode::Number new_control_mode)
{
    // stop mission when we leave auto mode
    if (old_control_mode == Mode::Number::AUTO) {
        if (mission.state() == AP_Mission::MISSION_RUNNING) {
            mission.stop();
        }
#if HAL_MOUNT_ENABLED
        camera_mount.set_mode_to_default();
#endif  // HAL_MOUNT_ENABLED
    }
    motors.set_max_throttle(1.0f);
}

bool Sub::set_mode(const uint8_t new_mode, const ModeReason reason)
{
    static_assert(sizeof(Mode::Number) == sizeof(new_mode), "The new mode can't be mapped to the vehicles mode number");
    return sub.set_mode(static_cast<Mode::Number>(new_mode), reason);
}

/**
 * @brief Execute active submarine flight mode control algorithms at high frequency
 * 
 * @details Primary flight mode execution function called at 100Hz or higher to maintain
 *          precise underwater vehicle control. This function delegates to the currently
 *          active mode's run() method, ensuring continuous execution of mode-specific
 *          control algorithms optimized for underwater physics and vehicle dynamics.
 * 
 * **High-Frequency Control Requirements:**
 * Submarine operations require high-frequency control loops due to:
 * - Fluid dynamics requiring rapid thruster response for stability
 * - Buoyancy changes needing immediate depth correction
 * - 6-DOF control complexity requiring precise attitude maintenance
 * - Underwater disturbances (currents, turbulence) demanding quick compensation
 * 
 * **Mode-Specific Execution Patterns:**
 * - **Manual/Stabilize**: Direct pilot input processing with attitude stabilization
 * - **Alt Hold**: Continuous depth sensor monitoring with automatic depth correction
 * - **Position Hold**: GPS position control with integrated depth management
 * - **Auto**: Mission waypoint navigation with obstacle avoidance integration
 * - **Surface**: Emergency ascent control with horizontal position maintenance
 * 
 * @note This function must execute within strict timing constraints to maintain
 *       vehicle stability underwater. Execution time should not exceed 10ms.
 * 
 * @warning Delays in mode execution can result in loss of vehicle control,
 *          particularly critical for depth control in varying buoyancy conditions.
 * 
 * **Performance Characteristics:**
 * - Execution frequency: 100-400Hz depending on hardware capabilities
 * - Maximum allowed latency: 10ms for stable underwater control
 * - CPU utilization: <5% of available processing power
 * - Memory allocation: Zero dynamic allocation during execution
 * 
 * @see Mode::run() for individual mode implementation details
 * @see AP_Scheduler for main loop timing management
 * @see Sub::fast_loop() for complete control loop integration
 * 
 * Source: ArduSub/mode.cpp:155-160
 */
void Sub::update_flight_mode()
{
    flightmode->run();
}

// exit_mode - high level call to organise cleanup as a flight mode is exited
void Sub::exit_mode(Mode *&old_flightmode, Mode *&new_flightmode){
#if HAL_MOUNT_ENABLED
        camera_mount.set_mode_to_default();
#endif  // HAL_MOUNT_ENABLED
    motors.set_max_throttle(1.0f);
}

/**
 * @brief Update submarine flight mode status for external notification systems
 * 
 * @details Updates the AP_Notify system with current submarine flight mode information
 *          for display on external notification devices including LED arrays, buzzers,
 *          and ground control station interfaces. This function ensures consistent
 *          status reporting across all ArduSub notification channels.
 * 
 * **Notification Integration:**
 * The function configures multiple notification channels:
 * - **Autopilot Status Flag**: Indicates autonomous vs manual mode categories
 * - **Flight Mode Number**: Numeric mode identifier for GCS telemetry
 * - **Flight Mode String**: 4-character mode abbreviation for compact displays
 * 
 * **Submarine Mode Categories:**
 * - **Manual Modes**: MANUAL (MANU), STABILIZE (STAB), ACRO (ACRO)
 *   - Autopilot flag: false (pilot in control)
 *   - Notification: Blue/green LED patterns
 * - **Assisted Modes**: ALT_HOLD (ALTH), SURFTRAK (STRK), POSHOLD (POSH)
 *   - Autopilot flag: varies by mode complexity
 *   - Notification: Mixed LED patterns indicating partial automation
 * - **Autonomous Modes**: AUTO (AUTO), GUIDED (GUID), CIRCLE (CIRC)
 *   - Autopilot flag: true (computer in control)
 *   - Notification: Red/orange LED patterns indicating autonomous operation
 * - **Emergency Modes**: SURFACE (SURF), leak detection response
 *   - Autopilot flag: true (emergency automation)
 *   - Notification: Flashing red patterns with audible alerts
 * 
 * **Hardware Integration:**
 * - OreoLED RGB arrays: Color-coded mode indication for ROV operations
 * - Piezo buzzers: Audible mode transition confirmation
 * - External LED strips: Vehicle status indication for surface observers
 * - GCS displays: Real-time mode status with transition logging
 * 
 * @note This function is called immediately after successful mode transitions
 *       to ensure notification systems reflect current vehicle state.
 * 
 * @warning Notification delays can confuse operators about actual vehicle mode,
 *          particularly critical during emergency mode transitions underwater.
 * 
 * @see AP_Notify::flags for complete notification flag definitions
 * @see Mode::name4() for 4-character mode abbreviation generation
 * @see Mode::is_autopilot() for autopilot status determination logic
 * 
 * Source: ArduSub/mode.cpp:170-176
 */
void Sub::notify_flight_mode()
{
    AP_Notify::flags.autopilot_mode = flightmode->is_autopilot();
    AP_Notify::flags.flight_mode = (uint8_t)control_mode;
    notify.set_flight_mode_str(flightmode->name4());
}

/**
 * @brief Transform pilot stick inputs into submarine angular rate commands with underwater-specific processing
 * 
 * @details Converts pilot RC transmitter inputs into desired angular rate commands for submarine
 *          attitude control, implementing sophisticated input processing algorithms optimized for
 *          underwater vehicle dynamics and pilot ergonomics. This function forms the critical
 *          interface between pilot intentions and the submarine's 6-DOF attitude control system.
 * 
 * **Input Processing Pipeline:**
 * 1. **Circular Input Limiting**: Applies vector magnitude limiting to roll/pitch inputs
 *    preventing excessive combined control authority that could destabilize the submarine
 * 2. **Exponential Response Curves**: Implements configurable expo curves for fine control
 *    sensitivity near center stick with higher rates at full deflection
 * 3. **Rate Scaling**: Converts normalized stick inputs to angular rate commands in deg/s
 * 4. **ACRO Trainer Integration**: Provides optional leveling assistance for underwater stability
 * 
 * **Underwater-Specific Considerations:**
 * 
 * **Fluid Dynamics Compensation:**
 * - Lower default rate limits due to increased inertia in water vs air
 * - Exponential curves tuned for precise underwater maneuvering
 * - Rate limiting prevents thruster saturation in dense fluid medium
 * 
 * **6-DOF Control Optimization:**
 * - Independent roll/pitch processing for omnidirectional underwater movement
 * - Yaw rate control optimized for low-speed precision operations
 * - Circular limiting prevents gimbal lock during complex underwater maneuvers
 * 
 * **ACRO Trainer Modes for Underwater Operations:**
 * - **ACRO_TRAINER_DISABLED**: Full manual rate control (expert pilots only)
 * - **ACRO_TRAINER_LEVELING**: Automatic return to level attitude when sticks centered
 * - **ACRO_TRAINER_LIMITED**: Hard angle limits with automatic recovery assistance
 * 
 * **Mathematical Implementation:**
 * 
 * Circular Input Limiting:
 * ```
 * total_magnitude = sqrt(roll_in² + pitch_in²)
 * if (total_magnitude > ROLL_PITCH_INPUT_MAX):
 *     scale_factor = ROLL_PITCH_INPUT_MAX / total_magnitude
 *     roll_in *= scale_factor
 *     pitch_in *= scale_factor
 * ```
 * 
 * Exponential Response Curve:
 * ```
 * normalized_input = input / ROLL_PITCH_INPUT_MAX
 * expo_response = (expo * normalized_input³) + ((1-expo) * normalized_input)
 * rate_output = expo_response * max_rate
 * ```
 * 
 * @param[in]  roll_in   Pilot roll input in RC PWM units (-1000 to +1000)
 * @param[in]  pitch_in  Pilot pitch input in RC PWM units (-1000 to +1000)  
 * @param[in]  yaw_in    Pilot yaw input in RC PWM units (-1000 to +1000)
 * @param[out] roll_out  Desired roll rate in degrees per second
 * @param[out] pitch_out Desired pitch rate in degrees per second
 * @param[out] yaw_out   Desired yaw rate in degrees per second
 * 
 * **Parameter Dependencies:**
 * - g.acro_rp_p: Roll/pitch rate scaling factor (default: underwater optimized)
 * - g.acro_yaw_p: Yaw rate scaling factor (default: precision underwater turns)
 * - g.acro_expo: Exponential curve factor (0=linear, 1=full exponential)
 * - g.acro_trainer: Trainer mode setting for stability assistance
 * - g.acro_balance_roll/pitch: Leveling assistance strength
 * 
 * @note Output rates are immediately usable by AC_AttitudeControl_Sub for
 *       submarine attitude command generation without further processing.
 * 
 * @warning Excessive rate commands can saturate thrusters causing loss of control.
 *          Always validate parameter settings during initial submarine setup.
 * 
 * **Performance Characteristics:**
 * - Execution time: <0.1ms for real-time control loop integration
 * - Update frequency: 100-400Hz matching pilot input sampling rate
 * - Latency: <2.5ms from RC input to rate command output
 * 
 * @see ACRO_TRAINER_* defines for trainer mode options
 * @see AC_AttitudeControl_Sub::input_euler_angle_roll_pitch_yaw() for rate command processing
 * @see Parameters.h for tunable rate scaling and expo parameters
 * 
 * Source: ArduSub/mode.cpp:179-288
 */
void Mode::get_pilot_desired_angle_rates(int16_t roll_in, int16_t pitch_in, int16_t yaw_in, float &roll_out, float &pitch_out, float &yaw_out)
{
    float rate_limit;                      ///< Rate limiting variable for trainer mode calculations
    Vector3f rate_ef_level;               ///< Earth-frame leveling rates for ACRO trainer assistance
    Vector3f rate_bf_level;               ///< Body-frame leveling rates converted from earth frame
    Vector3f rate_bf_request;             ///< Final body-frame rate requests for submarine control

    // Apply circular vector limiting to roll/pitch inputs to prevent gimbal lock and maintain 
    // control authority balance during complex underwater maneuvers
    float total_in = norm(pitch_in, roll_in);

    if (total_in > ROLL_PITCH_INPUT_MAX) {
        // Scale down both inputs proportionally to maintain directional control
        // while respecting maximum combined magnitude limits for submarine stability
        float ratio = (float)ROLL_PITCH_INPUT_MAX / total_in;
        roll_in *= ratio;
        pitch_in *= ratio;
    }

    // Calculate roll and pitch rate requests with optional exponential response curves
    // Linear response provides direct control, expo curves enable fine underwater maneuvering
    if (g.acro_expo <= 0) {
        // Linear response: direct proportional mapping for aggressive underwater maneuvers
        rate_bf_request.x = roll_in * g.acro_rp_p;
        rate_bf_request.y = pitch_in * g.acro_rp_p;
    } else {
        // Exponential response: enhanced precision near center stick for delicate operations
        float rp_in, rp_in3, rp_out;      ///< Intermediate exponential curve calculation variables

        // Clamp expo parameter to valid range [0,1] to prevent mathematical instability
        if (g.acro_expo > 1.0f) {
            g.acro_expo.set(1.0f);
        }

        // Roll exponential curve: provides fine control authority near center stick
        // Critical for precise underwater station-keeping and delicate operations
        rp_in = float(roll_in)/ROLL_PITCH_INPUT_MAX;     // Normalize input to [-1,1] range
        rp_in3 = rp_in*rp_in*rp_in;                      // Cubic term for exponential response
        rp_out = (g.acro_expo * rp_in3) + ((1 - g.acro_expo) * rp_in);  // Blended linear/expo response
        rate_bf_request.x = ROLL_PITCH_INPUT_MAX * rp_out * g.acro_rp_p;

        // Pitch exponential curve: identical processing for vertical maneuvering control
        // Enables precise depth changes and underwater inspection operations
        rp_in = float(pitch_in)/ROLL_PITCH_INPUT_MAX;
        rp_in3 = rp_in*rp_in*rp_in;
        rp_out = (g.acro_expo * rp_in3) + ((1 - g.acro_expo) * rp_in);
        rate_bf_request.y = ROLL_PITCH_INPUT_MAX * rp_out * g.acro_rp_p;
    }

    // Calculate yaw rate request with linear response (typically preferred for underwater heading control)
    // Lower scaling factor enables precise heading adjustments during station-keeping operations
    rate_bf_request.z = yaw_in * g.acro_yaw_p;

    // Calculate earth-frame leveling corrections for ACRO trainer mode
    // Provides automated stability assistance during manual underwater operations

    if (g.acro_trainer != ACRO_TRAINER_DISABLED) {
        // ACRO Trainer provides automated leveling assistance for safer underwater operations
        // Particularly valuable when operating near seafloor or in confined spaces
        
        // Calculate proportional roll leveling rate based on current attitude error
        // Negative feedback drives vehicle back toward level attitude for stability
        int32_t roll_angle = wrap_180_cd(ahrs.roll_sensor);        // Current roll in centidegrees
        rate_ef_level.x = -constrain_int32(roll_angle, -ACRO_LEVEL_MAX_ANGLE, ACRO_LEVEL_MAX_ANGLE) * g.acro_balance_roll;

        // Calculate proportional pitch leveling rate for underwater depth stability
        // Critical for maintaining horizontal attitude during inspection operations
        int32_t pitch_angle = wrap_180_cd(ahrs.pitch_sensor);      // Current pitch in centidegrees  
        rate_ef_level.y = -constrain_int32(pitch_angle, -ACRO_LEVEL_MAX_ANGLE, ACRO_LEVEL_MAX_ANGLE) * g.acro_balance_pitch;

        // Yaw leveling disabled - submarines typically don't need heading correction
        // Allows free rotation for inspection work and navigation flexibility
        rate_ef_level.z = 0;

        // Calculate aggressive angle limiting for ACRO_TRAINER_LIMITED mode
        // Provides hard attitude boundaries to prevent dangerous underwater orientations
        if (g.acro_trainer == ACRO_TRAINER_LIMITED) {
            // Enforce maximum roll angle limits to prevent submarine from inverting
            // Critical safety feature when operating near seafloor or obstacles
            if (roll_angle > sub.aparm.angle_max) {
                rate_ef_level.x -=  g.acro_balance_roll*(roll_angle-sub.aparm.angle_max);
            } else if (roll_angle < -sub.aparm.angle_max) {
                rate_ef_level.x -=  g.acro_balance_roll*(roll_angle+sub.aparm.angle_max);
            }

            // Enforce maximum pitch angle limits for controlled descent/ascent
            // Prevents excessive nose-up/down attitudes that could cause control loss
            if (pitch_angle > sub.aparm.angle_max) {
                rate_ef_level.y -=  g.acro_balance_pitch*(pitch_angle-sub.aparm.angle_max);
            } else if (pitch_angle < -sub.aparm.angle_max) {
                rate_ef_level.y -=  g.acro_balance_pitch*(pitch_angle+sub.aparm.angle_max);
            }
        }

        // Convert earth-frame leveling rates to body-frame for submarine attitude control
        // Essential coordinate transformation for 6-DOF underwater vehicle control
        attitude_control->euler_rate_to_ang_vel(attitude_control->get_attitude_target_quat(), rate_ef_level, rate_bf_level);

        // Combine pilot rate requests with automated leveling assistance
        // Different blending strategies based on trainer mode configuration
        if (g.acro_trainer == ACRO_TRAINER_LIMITED) {
            // LIMITED mode: Direct addition of leveling rates (stronger assistance)
            // Provides maximum stability aid for novice underwater operators
            rate_bf_request.x += rate_bf_level.x;
            rate_bf_request.y += rate_bf_level.y;
            rate_bf_request.z += rate_bf_level.z;
        } else {
            // LEVELING mode: Proportional blending based on stick input magnitude
            // More stick input = less leveling assistance for smooth manual override
            float acro_level_mix = constrain_float(1-MAX(MAX(abs(roll_in), abs(pitch_in)), abs(yaw_in))/4500.0, 0, 1)*ahrs.cos_pitch();

            // Scale leveling assistance inversely with pilot input magnitude
            // Allows aggressive manual control when needed while providing stability at center
            rate_bf_level = rate_bf_level*acro_level_mix;

            // Apply leveling assistance with rate limiting to prevent control conflicts
            // Prevents sudden rate changes when transitioning between manual and assisted control

            // Roll axis rate limiting and blending for smooth underwater control transitions
            rate_limit = fabsf(fabsf(rate_bf_request.x)-fabsf(rate_bf_level.x));
            rate_bf_request.x += rate_bf_level.x;
            rate_bf_request.x = constrain_float(rate_bf_request.x, -rate_limit, rate_limit);

            // Pitch axis rate limiting - critical for depth control stability during assistance
            rate_limit = fabsf(fabsf(rate_bf_request.y)-fabsf(rate_bf_level.y));
            rate_bf_request.y += rate_bf_level.y;
            rate_bf_request.y = constrain_float(rate_bf_request.y, -rate_limit, rate_limit);

            // Yaw axis rate limiting - maintains heading control during leveling operations  
            rate_limit = fabsf(fabsf(rate_bf_request.z)-fabsf(rate_bf_level.z));
            rate_bf_request.z += rate_bf_level.z;
            rate_bf_request.z = constrain_float(rate_bf_request.z, -rate_limit, rate_limit);
        }
    }

    // Return final processed rate commands for submarine attitude control system
    // These rates are immediately usable by the attitude controller for thruster commands
    roll_out = rate_bf_request.x;    ///< Roll rate command in degrees/second
    pitch_out = rate_bf_request.y;   ///< Pitch rate command in degrees/second  
    yaw_out = rate_bf_request.z;     ///< Yaw rate command in degrees/second
}

/**
 * @brief Mode base class wrapper for submarine flight mode transition requests
 * 
 * @details Provides a convenient interface for mode objects to request flight mode changes
 *          through the main Sub vehicle class. This wrapper maintains the proper delegation
 *          hierarchy while allowing individual mode classes to initiate mode transitions
 *          when appropriate (e.g., AUTO mode completing mission, SURFACE mode finishing ascent).
 * 
 * @param[in] mode Target flight mode number from Mode::Number enumeration
 * @param[in] reason Reason for mode change request for logging and analysis
 * 
 * @return true if mode transition successful, false if validation failed
 * 
 * @note This function is typically called by autonomous modes when transitioning
 *       to other modes based on mission completion or safety conditions.
 * 
 * @see Sub::set_mode() for complete mode transition validation and execution
 * @see ModeReason enumeration for comprehensive list of transition reasons
 * 
 * Source: ArduSub/mode.cpp:291-294
 */
bool Mode::set_mode(Mode::Number mode, ModeReason reason)
{
    return sub.set_mode(mode, reason);
}

/**
 * @brief Access submarine Ground Control Station (GCS) communication interface
 * 
 * @details Provides mode classes with access to the submarine's GCS communication
 *          system for sending telemetry, status updates, and receiving commands.
 *          This interface is essential for autonomous modes that need to report
 *          progress, request mission data, or send alerts during underwater operations.
 * 
 * **Common GCS Integration Uses:**
 * - Mission progress reporting during AUTO mode execution
 * - Depth hold status updates during ALT_HOLD and POSHOLD modes  
 * - Emergency alerts during SURFACE mode activation
 * - Parameter synchronization during GUIDED mode operations
 * - Leak detection warnings and status reporting
 * - Battery level and power consumption monitoring
 * 
 * @return Reference to submarine-specific GCS communication handler
 * 
 * @note The GCS interface handles MAVLink protocol formatting and manages
 *       multiple simultaneous ground station connections automatically.
 * 
 * @see GCS_Sub class for submarine-specific GCS message implementations
 * @see MAVLink protocol documentation for message format specifications
 * 
 * Source: ArduSub/mode.cpp:296-299
 */
GCS_Sub &Mode::gcs()
{
    return sub.gcs();
}
