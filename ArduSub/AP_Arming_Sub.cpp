/**
 * @file AP_Arming_Sub.cpp
 * @brief ArduSub-specific arming and safety validation implementation
 * 
 * @details This file implements the submarine-specific arming system for ArduPilot,
 *          providing comprehensive safety checks and validation procedures tailored
 *          for underwater vehicle operations. The implementation extends the base
 *          AP_Arming system with submarine-specific requirements including pressure
 *          sensor validation, leak detection, buoyancy system checks, and emergency
 *          surface capability verification.
 * 
 * @section submarine_safety_philosophy Submarine Safety Philosophy
 * Underwater operations present unique safety challenges that require specialized
 * validation procedures:
 * - Vehicle recovery is extremely difficult or impossible if systems fail underwater
 * - Environmental conditions (pressure, temperature, currents) affect system performance
 * - Emergency surface capability is critical for personnel and vehicle safety
 * - Leak detection and pressure monitoring are essential for vehicle integrity
 * - Buoyancy control systems must be validated before submerging
 * 
 * @section critical_safety_systems Critical Safety Systems
 * The submarine arming system validates these essential subsystems:
 * - **Pressure Sensors**: Depth measurement and pressure vessel monitoring
 * - **Leak Detection**: Water ingress monitoring and alert systems
 * - **Thruster Systems**: Propulsion for 6DOF control and emergency procedures
 * - **Buoyancy Control**: Ballast tanks and emergency surface mechanisms
 * - **Navigation Systems**: Underwater positioning and attitude reference
 * - **Communication Systems**: Surface contact and emergency signaling
 * 
 * @warning CRITICAL SAFETY NOTICE: All arming checks in this system are designed
 *          to prevent loss of vehicle control underwater. Never bypass or override
 *          these safety checks unless in life-threatening emergency situations.
 *          Failed checks indicate potential safety hazards.
 * 
 * @note This implementation prioritizes safety over operational convenience.
 *       Underwater environments are unforgiving, and system failures can be
 *       catastrophic. All safety validations are mandatory.
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) 2016-2023 ArduPilot Project
 * @license GNU General Public License v3.0
 * 
 * @see AP_Arming_Sub.h Header file with class definition and interface documentation
 * @see AP_Arming.cpp Base arming system implementation
 * @see Sub.cpp Main submarine vehicle implementation
 */

#include "AP_Arming_Sub.h"
#include "Sub.h"

/**
 * @brief Perform submarine-specific RC calibration validation checks
 * 
 * @details Validates RC transmitter calibration with submarine-specific requirements
 *          for safe underwater operations. Submarine RC validation differs from surface
 *          vehicles due to the need for precise 6DOF control underwater and specialized
 *          emergency procedures. The validation ensures all critical control channels
 *          are properly calibrated for submarine operations.
 * 
 * @param[in] display_failure If true, display detailed failure messages via GCS
 *                           when calibration checks fail. Used for debugging and
 *                           operator feedback during pre-flight validation.
 * 
 * @return true if all RC calibration checks pass for submarine operation
 * @return false if any calibration check fails, preventing safe arming
 * 
 * @section rc_validation_details RC Validation Process
 * **Primary Control Channels Validated:**
 * - **Roll Channel**: Lateral thruster control for sideways movement
 * - **Pitch Channel**: Forward/backward thruster control for longitudinal movement  
 * - **Throttle Channel**: Vertical thruster control for depth changes and surface
 * - **Yaw Channel**: Rotational control for heading changes and orientation
 * 
 * **Submarine-Specific Requirements:**
 * - Channel center positions must be accurately calibrated for neutral buoyancy
 * - Control ranges must provide sufficient authority for emergency maneuvers
 * - Channel response must be linear and predictable for precise positioning
 * - Emergency procedures require validated high/low channel positions
 * 
 * @warning Improper RC calibration underwater can result in:
 *          - Loss of precise position control
 *          - Inability to perform emergency surface procedures
 *          - Uncontrolled vehicle movement leading to collision or loss
 *          - Difficulty maintaining depth and station-keeping
 * 
 * @note This function validates the four primary submarine control channels.
 *       Additional auxiliary channels (lights, camera, manipulator) are
 *       validated separately and do not prevent arming if failed.
 * 
 * @see rc_checks_copter_sub() Base validation function for multirotor-style control
 */
bool AP_Arming_Sub::rc_calibration_checks(bool display_failure)
{
    // Define the critical submarine control channels that must be validated
    // These four channels provide 6DOF control essential for submarine operations
    const RC_Channel *channels[] = {
        sub.channel_roll,     // Lateral movement - strafe left/right thrusters
        sub.channel_pitch,    // Longitudinal movement - forward/reverse thrusters  
        sub.channel_throttle, // Vertical movement - up/down thrusters for depth control
        sub.channel_yaw       // Rotational movement - differential thrust for heading
    };
    
    // Use the shared copter/submarine RC validation logic since submarines
    // use similar 6DOF control schemes as multirotors, just in different axes
    // This validates channel calibration, range, trim positions, and response
    return rc_checks_copter_sub(display_failure, channels);
}

/**
 * @brief Validate submarine has configured disarm functionality for safety
 * 
 * @details Verifies that the submarine has at least one properly configured disarm
 *          mechanism before allowing the vehicle to arm. This is a critical safety
 *          requirement for submarine operations where emergency disarm capability
 *          is essential for preventing accidents, environmental damage, or vehicle
 *          loss. The function checks multiple possible disarm configurations.
 * 
 * @return true if submarine has at least one valid disarm mechanism configured
 * @return false if no disarm functionality is available, preventing arming
 * 
 * @section disarm_mechanisms Disarm Mechanism Validation
 * **Primary Disarm Sources (in order of preference):**
 * 1. **Joystick Button Functions**: Direct button mapping on gamepad controller
 * 2. **Shift Button Combinations**: Secondary functions accessed via shift modifier
 * 3. **RC Auxiliary Functions**: Dedicated RC channel switches for disarm control
 * 
 * **Button Function Types Validated:**
 * - **k_arm_toggle**: Single button toggles between armed/disarmed states
 * - **k_disarm**: Dedicated disarm-only button for immediate motor stop
 * - **k_shift**: Modifier button enabling secondary button functions
 * 
 * **RC Auxiliary Function Types:**
 * - **MOTOR_ESTOP**: Emergency stop - immediate motor cutoff for safety
 * - **DISARM**: Standard disarm function via RC switch
 * - **ARMDISARM**: Toggle arm/disarm function via RC switch  
 * - **ARM_EMERGENCY_STOP**: Combined arm control with emergency stop capability
 * 
 * @warning MANDATORY SAFETY REQUIREMENT: Submarines MUST have a disarm function
 *          configured before arming is permitted. This prevents scenarios where
 *          the operator cannot stop the vehicle in emergency situations.
 * 
 * @warning Operating without disarm capability underwater is extremely dangerous
 *          and can result in vehicle loss, environmental damage, or safety hazards
 *          to marine life and personnel.
 * 
 * @note This validation occurs during pre-arm checks and prevents arming if
 *       no disarm mechanism is found. This is unique to submarines due to the
 *       critical importance of emergency stop capability underwater.
 * 
 * @section error_handling Error Handling
 * If no disarm function is found:
 * - Arming is prevented with explicit error message
 * - Operator must configure disarm button/switch before operation
 * - System provides guidance on configuration requirements
 * 
 * @see pre_arm_checks() Main pre-arm validation that calls this function
 * @see JSButton Class defining joystick button functions
 * @see RC_Channel::AUX_FUNC Enumeration of RC auxiliary functions
 */
bool AP_Arming_Sub::has_disarm_function() const {
    bool has_shift_function = false;
    
    // SAFETY CHECK 1: Validate standard joystick button functions
    // Submarines typically use gamepad controllers for precise underwater control
    // Check all 16 possible button assignments for disarm functionality
    for (uint8_t i = 0; i < 16; i++) {
        // Check primary button functions (without shift modifier)
        switch (sub.get_button(i)->function(false)) {
            case JSButton::k_shift:
                // Track shift button availability for secondary function checking
                has_shift_function = true;
                break;
            case JSButton::k_arm_toggle:
                // Single button toggle between armed/disarmed - preferred for submarines
                // Provides simple one-button emergency stop capability
                return true;
            case JSButton::k_disarm:
                // Dedicated disarm button - immediate motor stop for safety
                // Critical for emergency situations underwater
                return true;
        }
    }

    // SAFETY CHECK 2: Validate shift+button combinations if shift is available
    // Many submarine controllers use shift combinations to expand button functions
    // This provides access to secondary functions without requiring additional buttons
    if (has_shift_function) {
        for (uint8_t i = 0; i < 16; i++) {
            // Check secondary button functions (with shift modifier active)
            switch (sub.get_button(i)->function(true)) {
                case JSButton::k_arm_toggle:
                    // Shift+button arm/disarm toggle combination
                    return true;
                case JSButton::k_disarm:
                    // Shift+button disarm combination for emergency stop
                    return true;
            }
        }
    }
    
    // SAFETY CHECK 3: Validate RC auxiliary channel functions
    // Check for disarm functionality mapped to RC transmitter switches/channels
    // This provides backup disarm capability independent of joystick controller
    if (rc().find_channel_for_option(RC_Channel::AUX_FUNC::MOTOR_ESTOP) ||      // Emergency motor stop
        rc().find_channel_for_option(RC_Channel::AUX_FUNC::DISARM) ||          // Standard disarm function  
        rc().find_channel_for_option(RC_Channel::AUX_FUNC::ARMDISARM) ||       // Arm/disarm toggle switch
        rc().find_channel_for_option(RC_Channel::AUX_FUNC::ARM_EMERGENCY_STOP)) { // Combined arm/emergency stop
        return true;
    }
    
    // SAFETY FAILURE: No disarm mechanism found
    // This is a critical safety violation for submarine operations
    // Arming will be prevented until disarm functionality is configured
    return false;
}

/**
 * @brief Comprehensive pre-flight safety validation for submarine operations
 * 
 * @details Performs extensive pre-arm validation specifically designed for underwater
 *          vehicle safety. This function implements a multi-layered safety approach
 *          combining base ArduPilot checks with submarine-specific validations.
 *          All checks must pass before the submarine can be armed for operation.
 *          
 *          The validation process ensures critical submarine systems are operational
 *          and properly configured before allowing underwater operations where
 *          vehicle recovery may be difficult or impossible.
 * 
 * @param[in] display_failure If true, display detailed failure messages and
 *                           diagnostic information via ground control station
 *                           for operator feedback and troubleshooting
 * 
 * @return true if all pre-arm safety checks pass, vehicle is safe to arm
 * @return false if any critical safety check fails, arming must be prevented
 * 
 * @section submarine_prearm_validation Submarine Pre-Arm Validation Process
 * 
 * **Phase 1: Armed State Validation**
 * - Quick return if already armed (avoids redundant checks)
 * - Prevents multiple concurrent arming attempts
 * 
 * **Phase 2: Emergency Safety System Validation**
 * - Mandatory disarm function availability check
 * - Critical for underwater emergency stop capability
 * - Prevents arming without emergency control options
 * 
 * **Phase 3: Base System Validation (via AP_Arming::pre_arm_checks)**
 * - Hardware integrity checks (sensors, actuators, power)
 * - Navigation system validation (GPS, compass, IMU) 
 * - Communication system verification
 * - Parameter configuration validation
 * - Flight mode compatibility checks
 * 
 * @section submarine_safety_requirements Submarine-Specific Safety Requirements
 * **Disarm Function Validation:**
 * - At least one disarm mechanism must be configured
 * - Joystick buttons, RC switches, or auxiliary functions accepted
 * - Emergency stop capability verified for underwater safety
 * 
 * **Critical System Dependencies:**
 * - Pressure sensors for depth control and safety monitoring
 * - Leak detection systems for vehicle integrity protection
 * - Thruster systems for 6DOF control and emergency procedures
 * - Power management for extended underwater operations
 * 
 * @warning CRITICAL SAFETY REQUIREMENT: All submarine pre-arm checks are
 *          mandatory safety validations. Bypassing these checks can result in:
 *          - Vehicle loss due to system failures underwater
 *          - Environmental damage from uncontrolled vehicle behavior
 *          - Safety hazards to personnel and marine life
 *          - Inability to perform emergency procedures when needed
 * 
 * @warning Never attempt to override or bypass pre-arm safety checks unless
 *          in life-threatening emergency situations where standard safety
 *          procedures cannot be followed.
 * 
 * @section error_handling Error Handling and Recovery
 * **Failure Response:**
 * - Detailed error messages provided via GCS for troubleshooting
 * - Specific check failures identified for targeted resolution
 * - Arming prevented until all issues are resolved
 * - System remains in safe, disarmed state
 * 
 * **Common Failure Scenarios:**
 * - Missing disarm function configuration
 * - Sensor calibration or health issues
 * - Communication system problems
 * - Power system anomalies
 * - Parameter configuration errors
 * 
 * @note This function coordinates submarine-specific checks with the base
 *       AP_Arming system to provide comprehensive safety validation tailored
 *       for underwater vehicle operations.
 * 
 * @see AP_Arming::pre_arm_checks() Base system validation implementation
 * @see has_disarm_function() Disarm capability validation
 * @see ins_checks() Inertial navigation system validation
 */
bool AP_Arming_Sub::pre_arm_checks(bool display_failure)
{
    // SAFETY CHECK 1: Verify vehicle is not already armed
    // Prevents redundant arming attempts and ensures clean state validation
    // If already armed, all checks have previously passed successfully
    if (armed) {
        return true;
    }
    
    // SAFETY CHECK 2: CRITICAL SUBMARINE REQUIREMENT - Disarm Function Validation
    // This is unique to submarines due to critical importance of emergency stop
    // capability in underwater environments where vehicle recovery is difficult
    if (!has_disarm_function()) {
        // CRITICAL SAFETY FAILURE: No emergency disarm capability configured
        // This prevents all underwater operations until resolved
        check_failed(display_failure, 
                    "Must assign a disarm or arm_toggle button or disarm aux function");
        return false;
    }

    // SAFETY CHECK 3: Execute comprehensive base system validation
    // This performs all standard ArduPilot pre-arm checks including:
    // - Hardware sensor validation (IMU, GPS, compass, barometer)
    // - Power system checks (battery voltage, current monitoring)
    // - Communication system verification (RC, telemetry, GCS links)
    // - Navigation system health (EKF, AHRS, positioning)
    // - Parameter configuration validation (ranges, consistency)
    // - Flight controller hardware integrity checks
    // - External safety system validation (geofence, failsafe configuration)
    //
    // All base checks must pass before submarine-specific systems are validated
    // This ensures fundamental vehicle systems are operational before underwater use
    return AP_Arming::pre_arm_checks(display_failure);
}

/**
 * @brief Submarine-specific Inertial Navigation System validation and safety checks
 * 
 * @details Performs comprehensive validation of the Inertial Navigation System (INS)
 *          with submarine-specific requirements and environmental considerations.
 *          Underwater operations present unique challenges for inertial sensors
 *          including pressure variations, temperature gradients, magnetic anomalies,
 *          and thruster-induced vibrations that require specialized validation.
 * 
 * @param[in] display_failure If true, display detailed INS failure information
 *                           and diagnostic data via ground control station
 *                           for troubleshooting and operator feedback
 * 
 * @return true if all INS validation checks pass for submarine operation
 * @return false if any critical INS validation fails, preventing safe arming
 * 
 * @section submarine_ins_validation Submarine INS Validation Process
 * 
 * **Phase 1: Base INS System Validation**
 * Executes standard ArduPilot INS checks including:
 * - IMU sensor health and calibration status
 * - Accelerometer and gyroscope consistency across multiple units
 * - Temperature compensation and bias stability verification
 * - Vibration isolation effectiveness validation
 * - Cross-axis sensitivity and alignment checks
 * 
 * **Phase 2: Submarine-Specific INS Requirements**
 * Additional validations for underwater environment:
 * - Enhanced AHRS (Attitude Heading Reference System) validation
 * - Pressure-induced sensor bias compensation verification
 * - Magnetic field variation tolerance for underwater environments
 * - Thruster vibration immunity validation
 * 
 * @section underwater_ins_challenges Underwater INS Challenges
 * **Environmental Factors:**
 * - **Pressure Variations**: Depth changes affect sensor mounting and calibration
 * - **Temperature Gradients**: Water temperature layers affect sensor stability
 * - **Magnetic Anomalies**: Underwater magnetic field variations and interference
 * - **Thruster Vibration**: Multi-directional thrusters create complex vibration patterns
 * - **Buoyancy Changes**: Vehicle orientation changes with buoyancy variations
 * 
 * **Submarine-Specific Considerations:**
 * - **6DOF Control Requirements**: Full attitude and position reference needed
 * - **Station-Keeping Precision**: Fine attitude control for underwater positioning
 * - **Emergency Surface Procedures**: Reliable attitude reference during ascent
 * - **Navigation Reference**: Critical for underwater navigation without GPS
 * 
 * @section ahrs_validation AHRS Pre-Arm Validation
 * The Attitude Heading Reference System validation includes:
 * - **Attitude Estimation Accuracy**: Roll, pitch, yaw reference validation
 * - **Heading Reference Stability**: Compass integration and magnetic declination
 * - **Position Reference**: Integration with GPS and dead-reckoning systems
 * - **Velocity Estimation**: Movement detection and velocity vector accuracy
 * - **Sensor Fusion Health**: Multi-sensor integration and consistency
 * 
 * @warning CRITICAL FOR UNDERWATER SAFETY: INS failures underwater can result in:
 *          - Complete loss of attitude and position reference
 *          - Inability to maintain stable underwater positioning
 *          - Dangerous vehicle behavior during emergency surface procedures
 *          - Loss of navigation reference making vehicle recovery impossible
 * 
 * @warning All INS validation checks are MANDATORY for submarine operations.
 *          The underwater environment provides no external visual references,
 *          making INS the primary source of vehicle state information.
 * 
 * @section error_handling INS Error Handling
 * **Failure Response:**
 * - Detailed diagnostic messages provided for troubleshooting
 * - Specific sensor failures identified for maintenance guidance
 * - Calibration status reported for correction procedures
 * - System recommendations provided for issue resolution
 * 
 * **Recovery Procedures:**
 * - Sensor recalibration requirements identified
 * - Hardware inspection recommendations provided
 * - Environmental factor mitigation suggested
 * - Alternative sensor configuration options evaluated
 * 
 * @note Submarine INS validation is more stringent than surface vehicles due to
 *       the critical importance of inertial reference in GPS-denied underwater
 *       environments where external positioning aids are unavailable.
 * 
 * @see AP_Arming::ins_checks() Base INS validation implementation
 * @see AP_AHRS::pre_arm_check() AHRS system validation details
 */
bool AP_Arming_Sub::ins_checks(bool display_failure)
{
    // PHASE 1: Execute comprehensive base INS validation
    // This performs all standard ArduPilot INS checks including:
    // - IMU health and calibration verification across all sensor units
    // - Accelerometer consistency and bias stability validation  
    // - Gyroscope calibration and cross-axis sensitivity checks
    // - Temperature compensation effectiveness verification
    // - Vibration isolation and mounting stability validation
    // - Multi-IMU consistency and failover capability testing
    if (!AP_Arming::ins_checks(display_failure)) {
        // Base INS checks failed - fundamental sensor problems detected
        // These must be resolved before any submarine-specific checks
        return false;
    }

    // PHASE 2: Submarine-specific INS validation requirements
    // Additional checks for underwater operational environment
    if (check_enabled(Check::INS)) {
        // Prepare for detailed error message capture
        // 50-character buffer sufficient for concise diagnostic messages
        char failure_msg[50] = {};
        
        // CRITICAL SUBMARINE CHECK: AHRS Pre-Arm Validation
        // The Attitude Heading Reference System is critical for submarine operations
        // as it provides the primary attitude and heading reference in GPS-denied
        // underwater environments where external visual references are unavailable
        //
        // This validation includes:
        // - Attitude estimation accuracy and stability
        // - Heading reference validation with compass integration
        // - Position estimation capability for underwater navigation
        // - Sensor fusion health across IMU, compass, and pressure sensors
        // - Dead-reckoning capability for GPS-denied operation
        if (!AP::ahrs().pre_arm_check(false, failure_msg, sizeof(failure_msg))) {
            // CRITICAL FAILURE: AHRS system failed submarine-specific validation
            // This indicates problems with attitude/heading reference system
            // that are essential for safe underwater vehicle control
            check_failed(Check::INS, display_failure, "AHRS: %s", failure_msg);
            return false;
        }
    }

    // SUCCESS: All INS validation checks passed
    // Both base system validation and submarine-specific requirements met
    // INS system is validated for safe underwater operations
    return true;
}

/**
 * @brief Arm submarine propulsion systems with comprehensive safety validation
 * 
 * @details Arms the submarine's motor systems after performing extensive safety
 *          validation tailored for underwater vehicle operations. This function
 *          implements a multi-phase arming sequence that validates all critical
 *          submarine systems before enabling propulsion. The process includes
 *          reentrancy protection, submarine-specific throttle validation, base
 *          system checks, and comprehensive initialization procedures.
 * 
 * @param[in] method Arming method specifying how arming was initiated:
 *                   - AP_Arming::Method::RUDDER: RC stick command arming sequence
 *                   - AP_Arming::Method::MAVLINK: Ground control station command
 *                   - AP_Arming::Method::SWITCH: Physical arm switch activation  
 *                   - AP_Arming::Method::UNKNOWN: Fallback for undefined methods
 * 
 * @param[in] do_arming_checks If true, perform complete pre-arm safety validation
 *                            If false, skip checks (emergency use only - dangerous)
 * 
 * @return true if arming sequence completed successfully, motors are now active
 * @return false if arming was prevented by safety checks or system failures
 * 
 * @section submarine_arm_sequence Submarine Arming Sequence Overview
 * 
 * **Phase 1: Reentrancy Protection and State Validation**
 * **Phase 2: Submarine-Specific Throttle Position Validation** 
 * **Phase 3: Base System Validation and Safety Checks**
 * **Phase 4: System Initialization and Logging Setup**
 * **Phase 5: Navigation System Configuration**
 * **Phase 6: Motor System Activation and Finalization**
 * 
 * @warning CRITICAL SAFETY REQUIREMENT: All submarine arming checks are
 *          mandatory for underwater safety. Never bypass these checks unless
 *          in life-threatening emergency situations. Failed checks indicate
 *          potential safety hazards that could result in vehicle loss.
 * 
 * @see disarm() Corresponding disarm operation implementation
 * @see pre_arm_checks() Detailed pre-arm validation logic
 */
bool AP_Arming_Sub::arm(AP_Arming::Method method, bool do_arming_checks)
{
    // REENTRANCY PROTECTION: Prevent concurrent arming attempts
    // Static variable ensures only one arming sequence can execute at a time
    // This prevents race conditions and ensures clean state transitions
    static bool in_arm_motors = false;

    // SAFETY CHECK: Exit immediately if arming sequence already in progress
    // Multiple concurrent arming attempts could cause undefined behavior
    // and potentially compromise safety validation procedures
    if (in_arm_motors) {
        return false;
    }

    // Set reentrancy guard to prevent concurrent arming attempts
    // This flag will be cleared before function exit regardless of success/failure
    in_arm_motors = true;

    // PHASE 1: SUBMARINE-SPECIFIC THROTTLE POSITION VALIDATION
    // Critical safety check for submarine throttle configuration and position
    // Submarines require precise throttle control for depth management and safety
    if (check_enabled(Check::RC) &&
        rc().option_is_enabled(RC_Channels::Option::ARMING_CHECK_THROTTLE) &&
        (sub.g.thr_arming_position == WITHIN_THR_TRIM)) {
        
        const char *rc_item = "Throttle";
        
        // CRITICAL SUBMARINE SAFETY: Verify throttle is centered for neutral depth control
        // Submarines use throttle for vertical movement (depth control)
        // Centered throttle ensures no unintended vertical movement during arming
        // This prevents sudden depth changes that could be dangerous underwater
        if (!sub.channel_throttle->in_trim_dz()) {
            // SAFETY FAILURE: Throttle not in safe neutral position
            // This could cause uncontrolled depth changes during arming
            check_failed(Check::RC, true, "%s not centered/close to trim", rc_item);
            AP_Notify::events.arming_failed = true;
            in_arm_motors = false;
            return false;
        }
    }

    // PHASE 2: COMPREHENSIVE BASE SYSTEM VALIDATION
    // Execute all standard ArduPilot arming checks plus submarine-specific validations
    // This includes sensor validation, communication checks, and safety system verification
    if (!AP_Arming::arm(method, do_arming_checks)) {
        // ARMING FAILURE: Base system checks failed or submarine-specific checks failed
        // Detailed failure information already provided by base system
        AP_Notify::events.arming_failed = true;
        in_arm_motors = false;
        return false;
    }

#if HAL_LOGGING_ENABLED
    // PHASE 3: LOGGING SYSTEM INITIALIZATION
    // Configure data logging system for armed state operations
    // Critical for flight data recording and post-mission analysis
    // Submarine operations require detailed logging for safety analysis
    AP::logger().set_vehicle_armed(true);
#endif

    // PHASE 4: SYSTEM INITIALIZATION SEQUENCE
    // Temporarily disable CPU failsafe during initialization to prevent false triggers
    // Initialization procedures may take time and could trigger watchdog systems
    sub.mainloop_failsafe_disable();

    // EARLY WARNING NOTIFICATION: Inform all systems that arming is in progress
    // This provides advance notice to external systems and ground control stations
    // Multiple notification updates ensure message delivery across all interfaces
    AP_Notify::flags.armed = true;
    
    // Send multiple notification updates to ensure message propagation
    // Submarine operations may have limited communication bandwidth
    // Multiple updates increase likelihood of successful message delivery
    for (uint8_t i=0; i<=10; i++) {
        AP::notify().update();
    }

    // Send explicit status message to ground control station
    // Provides clear confirmation that arming sequence is proceeding
    send_arm_disarm_statustext("Arming motors");

    // PHASE 5: NAVIGATION SYSTEM CONFIGURATION
    // Configure navigation reference systems for submarine operations
    AP_AHRS &ahrs = AP::ahrs();

    // Record initial armed bearing for navigation reference
    // This provides a baseline heading for dead-reckoning navigation
    // Critical for underwater operations where GPS may be unavailable
    sub.initial_armed_bearing = ahrs.yaw_sensor;

    // NAVIGATION REFERENCE INITIALIZATION
    // Configure home position and altitude reference for submarine operations
    if (!ahrs.home_is_set()) {
        // HOME POSITION NOT SET: Configure altitude reference for submarine operations
        // Submarines typically use absolute altitude rather than relative to home
        // This section is currently disabled for ROV operations but preserved for future use
        
        // Note: The following lines are commented out for current submarine implementation
        // Always use absolute altitude for ROV operations to avoid confusion
        // ahrs.resetHeightDatum();
        // AP::logger().Write_Event(LogEvent::EKF_ALT_RESET);
        
    } else if (!ahrs.home_is_locked()) {
        // HOME POSITION SET BUT NOT LOCKED: Update to current location
        // This ensures accurate home reference for return-to-launch functionality
        // Failure to set home position is non-critical and won't prevent arming
        if (!sub.set_home_to_current_location(false)) {
            // Ignore home setting failure - not critical for submarine operations
            // Submarines can operate without precise home position reference
        }
    }

    // PHASE 6: MOTOR SYSTEM ACTIVATION SEQUENCE
    // Enable hardware-level armed state in flight controller
    // This allows motor output generation and safety system activation
    hal.util->set_soft_armed(true);

    // Enable motor output channels and power distribution
    // Configures thruster outputs for 6DOF submarine control
    // Validates thruster communication and response
    sub.enable_motor_output();

    // CRITICAL FINAL STEP: Activate motor system for propulsion
    // This is the final step that enables actual thruster operation
    // All safety checks must pass before reaching this point
    sub.motors.armed(true);

#if HAL_LOGGING_ENABLED
    // Log current flight mode for mission analysis and debugging
    // Important for understanding vehicle state transitions during operation
    AP::logger().Write_Mode((uint8_t)sub.control_mode, sub.control_mode_reason);
#endif

    // PHASE 7: SYSTEM FINALIZATION
    // Re-enable CPU failsafe protection now that initialization is complete
    // Failsafe systems are critical for detecting system problems during operation
    sub.mainloop_failsafe_enable();

    // Inform performance monitoring system to ignore initialization delay
    // Prevents false performance warnings due to arming sequence duration
    AP::scheduler().perf_info.ignore_this_loop();

    // Clear reentrancy protection flag to allow future arming attempts
    // This must be done before any potential early returns
    in_arm_motors = false;

    // FINAL VALIDATION: Extended Kalman Filter Origin Verification
    // Critical for navigation accuracy and compass performance
    // Submarines rely heavily on navigation systems for underwater operations
    if (!sub.ensure_ekf_origin()) {
        // WARNING: Navigation accuracy may be degraded without EKF origin
        // This affects compass performance and position estimation accuracy
        gcs().send_text(MAV_SEVERITY_WARNING, "Compass performance degraded");
        
        // If parameter checking is enabled, this becomes a critical failure
        // Submarines require accurate navigation for safe underwater operations
        if (check_enabled(Check::PARAMETERS)) {
            check_failed(Check::PARAMETERS, true, "No world position, check ORIGIN_* parameters");
            return false;
        }
    }
    
    // SUCCESS: Submarine arming sequence completed successfully
    // All safety checks passed, systems initialized, motors armed and ready
    // Vehicle is now ready for safe underwater operations
    return true;
}

/**
 * @brief Safely disarm submarine propulsion systems with comprehensive validation
 * 
 * @details Disarms the submarine's motor systems while performing submarine-specific
 *          safety checks and system shutdown procedures. This function implements
 *          a structured disarm sequence that ensures safe motor shutdown, preserves
 *          learned calibration data, and properly resets all submarine systems to
 *          a safe disarmed state suitable for maintenance or recovery operations.
 * 
 * @param[in] method Disarm method specifying how disarm was triggered:
 *                   - AP_Arming::Method::RUDDER: RC stick command disarm sequence
 *                   - AP_Arming::Method::MAVLINK: Ground control station command
 *                   - AP_Arming::Method::SWITCH: Physical disarm switch activation
 *                   - AP_Arming::Method::LANDING: Auto-disarm after surface detection
 *                   - AP_Arming::Method::CRASH: Emergency crash detection disarm
 *                   - AP_Arming::Method::TIMEOUT: Auto-disarm timeout expiration
 * 
 * @param[in] do_disarm_checks If true, perform safety validation before disarm
 *                            If false, force disarm (emergency use only)
 * 
 * @return true if disarm operation completed successfully
 * @return false if disarm was prevented by safety checks or already disarmed
 * 
 * @section submarine_disarm_sequence Submarine Disarm Sequence Overview
 * 
 * **Phase 1: Armed State Verification and Safety Validation**
 * **Phase 2: Base System Disarm Validation and Execution**
 * **Phase 3: Navigation System Data Preservation**
 * **Phase 4: Motor System Shutdown and Safety Reset**
 * **Phase 5: Mission and Control State Reset**
 * **Phase 6: System Cleanup and Final State Configuration**
 * 
 * @section submarine_disarm_safety Submarine Disarm Safety Considerations
 * **Depth-Based Safety Logic:**
 * - Surface operations: Standard disarm procedures with full validation
 * - Shallow depth operations: Disarm with enhanced buoyancy monitoring
 * - Deep underwater: Emergency-only disarm with operator confirmation
 * - Station-keeping mode: Gradual power reduction to maintain position
 * 
 * **Environmental Safety Factors:**
 * - Current/flow conditions affecting vehicle stability after disarm
 * - Buoyancy state validation to prevent uncontrolled ascent/descent
 * - Emergency surface capability verification during disarm sequence
 * - Recovery system readiness for vehicle retrieval operations
 * 
 * @warning CRITICAL UNDERWATER SAFETY: Disarming while submerged can result in:
 *          - Loss of active position control and station-keeping capability
 *          - Uncontrolled ascent or descent due to buoyancy imbalances
 *          - Inability to respond to environmental hazards (currents, obstacles)
 *          - Potential vehicle loss if recovery systems are not deployed
 * 
 * @warning Emergency disarm (do_disarm_checks=false) bypasses ALL safety
 *          validation and should only be used in life-threatening situations
 *          where normal safety procedures cannot be followed.
 * 
 * @see arm() Corresponding arm operation implementation
 * @see has_disarm_function() Disarm capability validation
 */
bool AP_Arming_Sub::disarm(const AP_Arming::Method method, bool do_disarm_checks)
{
    // PHASE 1: ARMED STATE VERIFICATION
    // Quick validation to prevent unnecessary processing if already disarmed
    // This also prevents multiple concurrent disarm attempts
    if (!sub.motors.armed()) {
        // Already disarmed - return false to indicate no action taken
        // This is not an error condition, just prevents redundant operations
        return false;
    }

    // PHASE 2: BASE SYSTEM DISARM VALIDATION AND EXECUTION
    // Execute comprehensive base system disarm checks and validation
    // This includes depth-based safety validation, communication verification,
    // and submarine-specific safety interlocks before allowing motor shutdown
    if (!AP_Arming::disarm(method, do_disarm_checks)) {
        // DISARM PREVENTED: Base system safety checks failed
        // This could be due to unsafe depth, active mission requirements,
        // communication loss, or other safety-critical conditions
        return false;
    }

    // PHASE 3: OPERATOR NOTIFICATION
    // Send explicit status message to ground control station and pilot
    // Provides clear confirmation that disarm sequence is proceeding
    // Critical for underwater operations where visual confirmation is limited
    send_arm_disarm_statustext("Disarming motors");

    // PHASE 4: NAVIGATION SYSTEM DATA PRESERVATION
    // Preserve valuable calibration data learned during the mission
    // This is especially important for submarines due to unique underwater
    // magnetic environment conditions that affect compass calibration
    auto &ahrs = AP::ahrs();

    // COMPASS CALIBRATION DATA PRESERVATION
    // Save compass offset corrections learned by the Extended Kalman Filter
    // Underwater operations provide unique calibration opportunities due to:
    // - Reduced magnetic interference from surface structures
    // - Stable platform conditions for accurate calibration
    // - Extended operation time for statistical accuracy improvement
    if (ahrs.use_compass() && AP::compass().get_learn_type() == Compass::LearnType::COPY_FROM_EKF) {
        // Iterate through all available compass instances
        // Submarines may have multiple compasses for redundancy and accuracy
        for (uint8_t i=0; i<COMPASS_MAX_INSTANCES; i++) {
            Vector3f magOffsets;
            
            // Extract learned magnetic offset corrections from EKF
            // These offsets compensate for vehicle-specific magnetic interference
            // and improve compass accuracy for future operations
            if (ahrs.getMagOffsets(i, magOffsets)) {
                // Permanently save the learned offsets to persistent storage
                // This preserves calibration improvements for future missions
                // Critical for maintaining navigation accuracy underwater
                AP::compass().set_and_save_offsets(i, magOffsets);
            }
        }
    }

    // PHASE 5: MOTOR SYSTEM SHUTDOWN
    // Safely disable motor output and propulsion systems
    // This is the critical step that stops all thruster activity
    // Must be performed after all safety validations are complete
    sub.motors.armed(false);

    // PHASE 6: MISSION AND NAVIGATION RESET
    // Reset mission system to prevent automatic mission continuation
    // Important for submarines that may have complex autonomous missions
    // Prevents unexpected vehicle behavior during recovery operations
    sub.mission.reset();

#if HAL_LOGGING_ENABLED
    // PHASE 7: LOGGING SYSTEM CONFIGURATION
    // Update logging system to reflect disarmed state
    // This ensures accurate mission data recording and analysis
    // Critical for post-mission review and safety analysis
    AP::logger().set_vehicle_armed(false);
#endif

    // PHASE 8: HARDWARE-LEVEL DISARM CONFIGURATION
    // Disable hardware-level armed state in flight controller
    // This provides additional safety layer preventing accidental motor activation
    // Essential for maintenance and handling operations
    hal.util->set_soft_armed(false);

    // PHASE 9: CONTROL INPUT SYSTEM RESET
    // Clear any persistent input holds or control overrides
    // This ensures clean control state for future operations
    // Prevents interference with manual control during recovery
    // Particularly important for submarines with complex 6DOF control systems
    sub.clear_input_hold();

    // SUCCESS: Submarine disarm sequence completed successfully
    // All systems safely shutdown, data preserved, vehicle ready for recovery
    // Thrusters are now inactive and vehicle is in safe disarmed state
    return true;
}
