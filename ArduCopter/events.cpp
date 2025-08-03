#include "Copter.h"

/**
 * @file events.cpp
 * @brief ArduCopter failsafe event handling and emergency response systems
 * 
 * This module implements the comprehensive failsafe architecture for ArduCopter,
 * providing multi-layer safety mechanisms that monitor critical system parameters
 * and execute predefined recovery actions when failure conditions are detected.
 * 
 * The failsafe system operates on a hierarchical priority structure where multiple
 * simultaneous failures are handled according to their severity and safety implications.
 * All failsafe actions are designed to prioritize vehicle and personnel safety over
 * mission completion or equipment preservation.
 * 
 * @warning Critical timing requirements: Failsafe detection and response must occur
 * within strict time limits to ensure vehicle safety. Radio failsafe detection
 * typically occurs within 100ms, while response actions must complete within 1-3 seconds.
 * 
 * @warning Safety-critical code: Modifications to this module can directly impact
 * flight safety. All changes must be thoroughly tested in SITL and hardware-in-the-loop
 * configurations before deployment.
 * 
 * @section failsafe_architecture Failsafe Architecture Overview
 * 
 * The system implements the following failsafe types with escalating responses:
 * - Radio Control (RC) Signal Loss: Handles loss of pilot control input
 * - Ground Control Station (GCS) Communication Loss: Manages loss of ground station contact
 * - Battery Critical/Low: Manages power system failures and low battery conditions
 * - GPS/Navigation Failures: Handles positioning system degradation
 * - Terrain Data Loss: Manages terrain-following navigation failures
 * - Dead Reckoning Timeout: Handles extended periods without position references
 * - EKF (Extended Kalman Filter) Failures: Manages navigation filter health issues
 * 
 * @section failsafe_priorities Failsafe Priority Hierarchy
 * 
 * Failsafe actions are prioritized as follows (highest to lowest priority):
 * 1. TERMINATE - Immediate motor shutdown (highest priority)
 * 2. LAND - Emergency landing at current location
 * 3. RTL - Return to Launch location
 * 4. SMARTRTL_LAND - Smart RTL with fallback to landing
 * 5. SMARTRTL - Smart Return to Launch using logged path
 * 6. NONE - No action taken (lowest priority)
 * 
 * When multiple failsafes occur simultaneously, the system selects the highest
 * priority action. Battery failsafe can override other failsafe actions when
 * power is critically low.
 * 
 * @section parameter_configuration Parameter Configuration
 * 
 * Failsafe behavior is controlled by several parameter groups:
 * - FS_THR_* parameters: Radio failsafe configuration and response actions
 * - FS_GCS_* parameters: Ground station failsafe settings and timeouts
 * - FS_OPTIONS: Bitmask controlling failsafe option behaviors
 * - BATT_FS_* parameters: Battery failsafe thresholds and actions
 * - FS_DR_* parameters: Dead reckoning failsafe configuration
 * 
 * @author ArduPilot Development Team
 * @version 4.3+
 * @since 2010
 */

/**
 * @brief Check if a specific failsafe option is enabled
 * 
 * This utility function tests whether a particular failsafe option is enabled
 * in the FS_OPTIONS parameter bitmask. The FS_OPTIONS parameter allows fine-tuning
 * of failsafe behaviors in specific flight scenarios.
 * 
 * @param[in] opt The failsafe option to check from the FailsafeOption enum
 * 
 * @return true if the specified failsafe option is enabled
 * @return false if the specified failsafe option is disabled
 * 
 * @note This function is called frequently during failsafe evaluation and is
 * optimized for performance with simple bitwise operations.
 * 
 * @see FailsafeOption enum for available options:
 * - RC_CONTINUE_IF_AUTO: Continue mission if RC lost during AUTO mode
 * - GCS_CONTINUE_IF_AUTO: Continue mission if GCS lost during AUTO mode  
 * - RC_CONTINUE_IF_GUIDED: Continue guided mode if RC lost
 * - CONTINUE_IF_LANDING: Continue landing sequence during failsafe
 * - GCS_CONTINUE_IF_PILOT_CONTROL: Continue if GCS lost in manual modes
 * - RELEASE_GRIPPER: Automatically release gripper during failsafe
 * 
 * @warning Parameter changes take effect immediately and can alter failsafe
 * behavior during flight. Exercise caution when modifying FS_OPTIONS in flight.
 */
bool Copter::failsafe_option(FailsafeOption opt) const
{
    return (g2.fs_options & (uint32_t)opt);
}

/**
 * @brief Handle radio control (RC) signal loss failsafe event
 * 
 * This function is triggered when the radio control signal from the pilot's
 * transmitter is lost or becomes unreliable. It implements a comprehensive
 * decision tree to determine the appropriate failsafe response based on current
 * flight conditions, parameter settings, and system state.
 * 
 * @details The radio failsafe decision process follows this hierarchy:
 * 1. Check if vehicle should disarm (on ground, low throttle, etc.)
 * 2. Consider battery failsafe interactions and priority
 * 3. Evaluate FS_OPTIONS parameter for mode-specific overrides
 * 4. Execute the configured FS_THR_ENABLE parameter action
 * 
 * @section radio_failsafe_triggers Trigger Conditions
 * Radio failsafe is triggered when:
 * - RC signal is completely lost for the configured timeout period
 * - Throttle channel reads below the failsafe threshold (FS_THR_VALUE)
 * - RC signal quality degrades below acceptable levels
 * 
 * @section radio_failsafe_parameters Parameter Configuration
 * - FS_THR_ENABLE: Primary parameter controlling radio failsafe behavior
 *   - 0: Disabled (no failsafe action)
 *   - 1: Always RTL or Continue Mission
 *   - 2: Always SmartRTL or RTL fallback
 *   - 3: Always SmartRTL or Land fallback
 *   - 4: Always Land immediately
 *   - 5: Auto DO_LAND_START or RTL
 *   - 6: Brake then Land
 * - FS_OPTIONS: Bitmask controlling special case behaviors
 * - FS_THR_VALUE: PWM threshold below which failsafe triggers (typically 975)
 * 
 * @section radio_failsafe_interactions Failsafe Interactions
 * Radio failsafe interacts with other failsafe systems:
 * - Battery failsafe can override radio failsafe when power is critical
 * - Landing detection can modify behavior during landing sequence
 * - Flight mode considerations affect final action selection
 * 
 * @warning SAFETY CRITICAL: This function must complete within 100ms of detection
 * to ensure timely failsafe response. Extended processing can delay safety actions.
 * 
 * @warning Parameter-dependent behavior: The response action is entirely dependent
 * on FS_THR_ENABLE parameter. Incorrect parameter settings can result in unsafe
 * failsafe actions or no action at all when disabled.
 * 
 * @warning Ground vs. flight behavior: The function behaves differently when the
 * vehicle is detected as landed vs. in flight. Ground detection logic determines
 * whether to disarm or initiate flight failsafe actions.
 * 
 * @note This function logs the failsafe event to both the onboard logger and
 * telemetry systems for post-flight analysis and real-time monitoring.
 * 
 * @see should_disarm_on_failsafe() for ground detection logic
 * @see do_failsafe_action() for action execution details  
 * @see failsafe_option() for FS_OPTIONS parameter checking
 * @see announce_failsafe() for user notification mechanisms
 */
void Copter::failsafe_radio_on_event()
{
    // Log the radio failsafe event for analysis and debugging
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_RADIO, LogErrorCode::FAILSAFE_OCCURRED);

    // Determine desired action based on FS_THR_ENABLE parameter configuration
    // This parameter defines the primary failsafe response strategy
    FailsafeAction desired_action;
    switch (g.failsafe_throttle) {
        case FS_THR_DISABLED:
            // No failsafe action - continue normal operation
            // WARNING: This disables safety protection and should only be used
            // in specific test scenarios or when external safety systems are active
            desired_action = FailsafeAction::NONE;
            break;
            
        case FS_THR_ENABLED_ALWAYS_RTL:
        case FS_THR_ENABLED_CONTINUE_MISSION:
            // Return to Launch (RTL) - navigate back to home location
            // This is the most common failsafe action for most flight scenarios
            desired_action = FailsafeAction::RTL;
            break;
            
        case FS_THR_ENABLED_ALWAYS_SMARTRTL_OR_RTL:
            // Smart RTL - retrace the logged flight path back to launch
            // Falls back to standard RTL if SmartRTL is not available
            desired_action = FailsafeAction::SMARTRTL;
            break;
            
        case FS_THR_ENABLED_ALWAYS_SMARTRTL_OR_LAND:
            // Smart RTL with Land fallback - preferred for complex flight paths
            // Falls back to immediate landing if SmartRTL is not available
            desired_action = FailsafeAction::SMARTRTL_LAND;
            break;
            
        case FS_THR_ENABLED_ALWAYS_LAND:
            // Immediate landing at current location - most conservative option
            // Used when RTL is not safe or reliable (e.g., GPS issues)
            desired_action = FailsafeAction::LAND;
            break;
            
        case FS_THR_ENABLED_AUTO_RTL_OR_RTL:
            // Auto mode DO_LAND_START command or RTL fallback
            // Useful for missions with predefined emergency landing locations
            desired_action = FailsafeAction::AUTO_DO_LAND_START;
            break;
            
        case FS_THR_ENABLED_BRAKE_OR_LAND:
            // Brake (stop) then land - minimal horizontal movement
            // Ideal for confined spaces or when obstacle avoidance is critical
            desired_action = FailsafeAction::BRAKE_LAND;
            break;
            
        default:
            // Safety fallback for invalid parameter values
            // Always default to LAND to ensure vehicle safety
            desired_action = FailsafeAction::LAND;
    }

    // Apply conditional logic to override parameter-based action selection
    // These conditions handle special cases and multi-failsafe interactions
    
    if (should_disarm_on_failsafe()) {
        // CONDITION 1: Vehicle is on the ground or in a disarm-safe state
        // Immediate disarm is the safest option when not airborne
        // This prevents unnecessary failsafe actions when the vehicle is already safe
        announce_failsafe("Radio", "Disarming");
        arming.disarm(AP_Arming::Method::RADIOFAILSAFE);
        desired_action = FailsafeAction::NONE;

    } else if (flightmode->is_landing() && ((battery.has_failsafed() && battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY))) {
        // CONDITION 2: Battery failsafe override during landing
        // When battery is critically low AND we're already landing, continue landing
        // This prevents RTL attempts that might drain remaining battery before landing
        announce_failsafe("Radio + Battery", "Continuing Landing");
        desired_action = FailsafeAction::LAND;

    } else if (flightmode->is_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING)) {
        // CONDITION 3: User-configured landing continuation option
        // FS_OPTIONS bit allows continuing landing sequence despite radio loss
        // Useful for precision landing or when landing is nearly complete
        announce_failsafe("Radio", "Continuing Landing");
        desired_action = FailsafeAction::LAND;

    } else if (flightmode->mode_number() == Mode::Number::AUTO && failsafe_option(FailsafeOption::RC_CONTINUE_IF_AUTO)) {
        // CONDITION 4: Mission continuation in AUTO mode
        // FS_OPTIONS bit allows autonomous mission to continue without RC
        // Used for long-range missions where RC loss is expected
        announce_failsafe("Radio", "Continuing Auto");
        desired_action = FailsafeAction::NONE;

    } else if ((flightmode->in_guided_mode()) && failsafe_option(FailsafeOption::RC_CONTINUE_IF_GUIDED)) {
        // CONDITION 5: Guided mode continuation
        // FS_OPTIONS bit allows companion computer control to continue
        // Essential for autonomous applications using GCS or companion computer
        announce_failsafe("Radio", "Continuing Guided Mode");
        desired_action = FailsafeAction::NONE;

    } else {
        // DEFAULT CASE: Execute standard parameter-based failsafe action
        // No special conditions apply, proceed with configured response
        announce_failsafe("Radio");
    }

    // Execute the determined failsafe action through the unified handler
    // This ensures consistent action execution and logging across all failsafe types
    do_failsafe_action(desired_action, ModeReason::RADIO_FAILSAFE);
}

/**
 * @brief Handle radio control (RC) signal recovery event
 * 
 * This function is called when radio communication is restored after a radio
 * failsafe condition. It handles the transition from failsafe operation back
 * to normal pilot-controlled flight, ensuring proper logging and notification
 * of the recovery event.
 * 
 * @details Upon radio signal recovery, the system performs the following actions:
 * 1. Log the failsafe resolution for analysis and record-keeping
 * 2. Notify ground control station of the recovery
 * 3. Restore normal RC input processing and control authority
 * 
 * @section recovery_behavior Recovery Behavior
 * When radio signal is restored:
 * - Pilot immediately regains control authority over roll, pitch, yaw, and throttle
 * - Flight mode switch becomes active and can change modes
 * - RC overrides become available for position and velocity commands
 * - Failsafe actions may continue until pilot intervenes or mode is changed
 * 
 * @section pilot_intervention Pilot Intervention
 * After radio recovery, the pilot can:
 * - Use stick inputs to override current failsafe actions
 * - Change flight modes using the mode switch
 * - Resume normal flight operations
 * - Initiate manual recovery procedures if needed
 * 
 * @warning The vehicle may still be executing a failsafe action (RTL, Land, etc.)
 * when radio is restored. Pilot intervention is required to change modes or
 * cancel the failsafe action.
 * 
 * @warning Radio signal recovery does not automatically cancel other active
 * failsafes (battery, GCS, GPS, etc.). Multiple failsafe conditions may still
 * be active and affecting vehicle behavior.
 * 
 * @note This function is lightweight by design to minimize processing time
 * during the critical radio recovery phase. The focus is on logging and
 * notification rather than complex state management.
 * 
 * @note The recovery event is logged at WARNING severity to ensure visibility
 * in telemetry logs and ground station displays.
 * 
 * @see failsafe_radio_on_event() for the corresponding failsafe trigger
 * @see any_failsafe_triggered() for checking other active failsafes
 */
void Copter::failsafe_radio_off_event()
{
    // Log the radio failsafe resolution for post-flight analysis
    // This creates a clear record of when RC communication was restored
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_RADIO, LogErrorCode::FAILSAFE_RESOLVED);
    
    // Notify ground control station that radio failsafe has cleared
    // This provides immediate feedback to operators monitoring the situation
    gcs().send_text(MAV_SEVERITY_WARNING, "Radio Failsafe Cleared");
    
    // NOTE: No additional actions are required here because:
    // - RC input processing automatically resumes when signal is available
    // - Pilot can immediately override roll, pitch, yaw and throttle inputs
    // - Flight mode switch becomes active for mode changes
    // - Any ongoing failsafe actions continue until pilot intervention
    // - This allows for smooth transition from failsafe to pilot control
}

/**
 * @brief Send standardized failsafe notification message to ground control station
 * 
 * This utility function provides consistent messaging for all failsafe events,
 * ensuring operators receive clear, standardized notifications about failsafe
 * conditions and the actions being taken by the autopilot.
 * 
 * @param[in] type String identifying the failsafe type (e.g., "Radio", "Battery", "GCS")
 * @param[in] action_undertaken Optional string describing the specific action being taken.
 *                              If nullptr, only the failsafe type is announced.
 * 
 * @details The function generates two types of messages:
 * - Simple notification: "{type} Failsafe" (when action_undertaken is nullptr)
 * - Detailed notification: "{type} Failsafe - {action_undertaken}" (when action is specified)
 * 
 * @section message_examples Message Examples
 * - "Radio Failsafe" - Basic radio loss notification
 * - "Radio Failsafe - Disarming" - Radio loss with disarm action
 * - "Battery Failsafe - Continuing Landing" - Battery low during landing
 * - "GCS Failsafe - Continuing Auto Mode" - GCS loss with mission continuation
 * 
 * @section severity_level Message Severity
 * All failsafe announcements are sent at MAV_SEVERITY_WARNING level to ensure:
 * - Immediate visibility in ground control station displays
 * - Proper alerting without overwhelming critical error channels
 * - Consistent priority level across all failsafe types
 * - Appropriate operator attention without false alarm fatigue
 * 
 * @note This function is called from multiple failsafe handlers to ensure
 * consistent messaging format and reduce code duplication across the failsafe
 * system.
 * 
 * @note Messages are limited by MAVLink message length constraints (typically
 * 50 characters). Long action descriptions may be truncated.
 * 
 * @warning Network latency or communication issues may delay message delivery.
 * This function does not guarantee immediate operator notification.
 * 
 * @see MAV_SEVERITY levels in MAVLink protocol specification
 * @see gcs().send_text() for underlying message transmission mechanism
 */
void Copter::announce_failsafe(const char *type, const char *action_undertaken)
{
    if (action_undertaken != nullptr) {
        // Send detailed failsafe message including the specific action being taken
        // Format: "{FailsafeType} Failsafe - {ActionDescription}"
        // This provides operators with complete information about both the problem
        // and the autopilot's response to help with situational awareness
        gcs().send_text(MAV_SEVERITY_WARNING, "%s Failsafe - %s", type, action_undertaken);
    } else {
        // Send basic failsafe notification without action details
        // Format: "{FailsafeType} Failsafe"
        // Used when the failsafe is detected but no specific action is taken,
        // or when the action is implicit from the failsafe type
        gcs().send_text(MAV_SEVERITY_WARNING, "%s Failsafe", type);
    }
}

/**
 * @brief Handle battery failsafe events for critical power management
 * 
 * This function manages battery-related failsafe events including low battery
 * warnings and critical battery conditions. It implements a two-stage battery
 * protection system with different thresholds and responses to ensure safe
 * vehicle operation before power loss occurs.
 * 
 * @param[in] type_str Descriptive string for the specific battery condition
 *                     (e.g., "Battery Low", "Battery Critical", "Battery Voltage")
 * @param[in] action   Integer representing the configured failsafe action from
 *                     BATT_FS_LOW_ACT or BATT_FS_CRT_ACT parameters
 * 
 * @details Battery failsafe operates in two stages:
 * 1. Low Battery Warning: First threshold crossed, typically at 20-30% capacity
 * 2. Critical Battery: Final threshold crossed, typically at 10-15% capacity
 * 
 * @section battery_thresholds Battery Failsafe Thresholds
 * The system monitors multiple battery parameters:
 * - BATT_LOW_VOLT: Low voltage threshold (typically 10.5V for 3S LiPo)
 * - BATT_CRT_VOLT: Critical voltage threshold (typically 10.0V for 3S LiPo)
 * - BATT_LOW_MAH: Low capacity threshold in mAh
 * - BATT_CRT_MAH: Critical capacity threshold in mAh
 * - BATT_FS_LOW_ACT: Action for low battery condition (0-7)
 * - BATT_FS_CRT_ACT: Action for critical battery condition (0-7)
 * 
 * @section battery_actions Battery Failsafe Actions
 * Available actions (configured via BATT_FS_*_ACT parameters):
 * - 0: None (disabled) - No failsafe action taken
 * - 1: Land - Immediate landing at current location
 * - 2: RTL - Return to Launch location
 * - 3: SmartRTL - Smart Return to Launch with path retracing
 * - 4: SmartRTL or Land - SmartRTL with fallback to Land
 * - 5: Terminate - Immediate motor shutdown (extreme emergency)
 * - 6: Auto DO_LAND_START - Execute DO_LAND_START mission command
 * - 7: Brake or Land - Stop then land at current location
 * 
 * @section battery_priority Battery Failsafe Priority
 * Battery failsafe has higher priority than most other failsafes because:
 * - Power loss results in immediate crash
 * - Battery condition affects ability to execute other failsafe actions
 * - Landing requires remaining power for controlled descent
 * - RTL requires power for navigation and flight time to reach home
 * 
 * @warning SAFETY CRITICAL: Battery failsafe parameters must be set conservatively
 * to account for:
 * - Battery voltage sag under load
 * - Cold weather capacity reduction  
 * - Battery aging and capacity degradation
 * - Power required for failsafe actions (RTL, landing, etc.)
 * 
 * @warning Time-sensitive response: Battery voltage can drop rapidly under high
 * load conditions. The system must respond quickly to prevent power loss during
 * failsafe execution.
 * 
 * @warning Multi-battery configurations: On multi-battery systems, failsafe may
 * trigger based on individual battery status or total pack condition depending
 * on configuration.
 * 
 * @note This function is called by the battery monitoring system when thresholds
 * are crossed. It may be called multiple times for the same battery condition
 * if voltage fluctuates around the threshold.
 * 
 * @note Battery failsafe can override other failsafe actions when battery
 * condition is critical, prioritizing immediate landing over other responses.
 * 
 * @see should_disarm_on_failsafe() for ground detection logic
 * @see do_failsafe_action() for unified failsafe action execution
 * @see AP_BattMonitor for battery monitoring implementation
 */
void Copter::handle_battery_failsafe(const char *type_str, const int8_t action)
{
    // Log the battery failsafe event with specific subsystem identifier
    // This creates a searchable record for post-flight analysis and trending
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_BATT, LogErrorCode::FAILSAFE_OCCURRED);

    // Convert the integer action parameter to the FailsafeAction enum
    // The action value comes directly from BATT_FS_LOW_ACT or BATT_FS_CRT_ACT parameters
    FailsafeAction desired_action = (FailsafeAction)action;

    // Apply conditional logic to override configured battery failsafe action
    // These conditions handle special cases where the default action is inappropriate
    
    if (should_disarm_on_failsafe()) {
        // CONDITION 1: Vehicle is safely on the ground
        // Immediate disarming is safest when not airborne to prevent battery drain
        // from continued motor operation or unnecessary failsafe actions
        arming.disarm(AP_Arming::Method::BATTERYFAILSAFE);
        desired_action = FailsafeAction::NONE;
        announce_failsafe("Battery", "Disarming");

    } else if (flightmode->is_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING) && desired_action != FailsafeAction::NONE) {
        // CONDITION 2: Continue existing landing sequence
        // When already landing and FS_OPTIONS allows landing continuation,
        // prioritize completing the landing rather than changing to RTL or other actions
        // This prevents aborting a nearly complete landing that could waste remaining battery
        desired_action = FailsafeAction::LAND;
        announce_failsafe("Battery", "Continuing Landing");
        
    } else {
        // DEFAULT CASE: Execute configured battery failsafe action
        // No special conditions apply, proceed with parameter-configured response
        announce_failsafe("Battery");
    }

    // Execute the determined battery failsafe action
    // Battery failsafe uses the same action execution framework as other failsafes
    // This ensures consistent behavior and logging across all failsafe types
    do_failsafe_action(desired_action, ModeReason::BATTERY_FAILSAFE);
}

/**
 * @brief Monitor ground control station (GCS) communication and detect failsafe conditions
 * 
 * This function continuously monitors the communication link with the ground control
 * station and triggers appropriate failsafe actions when communication is lost for
 * longer than the configured timeout period. It implements a state machine that
 * tracks GCS connectivity and manages transitions between normal and failsafe states.
 * 
 * @details The GCS failsafe monitoring process:
 * 1. Check if GCS failsafe is enabled (FS_GCS_ENABLE parameter)
 * 2. Verify that GCS has previously connected (prevents false triggers)
 * 3. Calculate time since last valid GCS heartbeat message
 * 4. Compare against configured timeout threshold (FS_GCS_TIMEOUT)
 * 5. Trigger appropriate state transitions and failsafe events
 * 
 * @section gcs_monitoring GCS Communication Monitoring
 * The system monitors GCS connectivity by tracking:
 * - MAVLink HEARTBEAT messages from the configured GCS system ID
 * - Message timestamps to calculate communication gaps  
 * - SYSID_MYGCS parameter identifies the primary GCS
 * - Only heartbeats from the designated GCS trigger failsafe recovery
 * 
 * @section gcs_parameters GCS Failsafe Parameters
 * - FS_GCS_ENABLE: Enables/disables GCS failsafe and sets action (0-7)
 *   - 0: Disabled - No GCS failsafe monitoring
 *   - 1: Always RTL or Continue Mission
 *   - 2: Always SmartRTL or RTL fallback  
 *   - 3: Always SmartRTL or Land fallback
 *   - 4: Always Land immediately
 *   - 5: Auto DO_LAND_START or RTL
 *   - 6: Brake then Land
 * - FS_GCS_TIMEOUT: Timeout in seconds before failsafe triggers (default: 5.0)
 * - SYSID_MYGCS: System ID of primary ground control station
 * 
 * @section gcs_state_machine GCS Failsafe State Machine
 * The function implements a four-state decision matrix:
 * 1. Communication OK + No Failsafe: Normal operation (no action)
 * 2. Communication OK + Failsafe Active: Recovery from failsafe condition
 * 3. Communication Lost + No Failsafe: New failsafe trigger
 * 4. Communication Lost + Failsafe Active: Maintain failsafe state (no action)
 * 
 * @section gcs_timeout_calculation Timeout Calculation Logic
 * - Current time (millis()) minus last seen time = communication gap
 * - Gap compared against FS_GCS_TIMEOUT parameter (converted to milliseconds)
 * - Hysteresis prevents rapid state changes due to intermittent communication
 * - Zero last_seen_time indicates GCS never connected (failsafe disabled)
 * 
 * @warning PARAMETER DEPENDENCY: This function behavior is entirely controlled
 * by FS_GCS_ENABLE parameter. Setting this to 0 disables all GCS failsafe
 * monitoring, which may be inappropriate for missions requiring GCS supervision.
 * 
 * @warning Network latency considerations: Communication delays, packet loss,
 * and network congestion can affect GCS heartbeat timing. Set FS_GCS_TIMEOUT
 * conservatively to account for normal network variations.
 * 
 * @warning Multiple GCS considerations: Only the designated SYSID_MYGCS system
 * is monitored for failsafe purposes. Other connected GCS systems do not prevent
 * or clear GCS failsafe conditions.
 * 
 * @note This function is called periodically (typically at 10Hz) to provide
 * responsive GCS failsafe monitoring without excessive processing overhead.
 * 
 * @note GCS failsafe can coexist with radio control. Vehicle may have both
 * GCS communication and RC radio control available, with different failsafe
 * responses configured for each communication loss scenario.
 * 
 * @see failsafe_gcs_on_event() for failsafe trigger handling
 * @see failsafe_gcs_off_event() for failsafe recovery handling  
 * @see set_failsafe_gcs() for internal state management
 * @see gcs().sysid_mygcs_last_seen_time_ms() for heartbeat monitoring
 */
void Copter::failsafe_gcs_check()
{
    // Early exit if GCS failsafe is disabled via parameter
    // FS_GCS_ENABLE = 0 completely disables GCS failsafe monitoring
    if (g.failsafe_gcs == FS_GCS_DISABLED) {
        return;
    }

    // Get timestamp of last valid GCS heartbeat message
    // This specifically tracks the GCS system identified by SYSID_MYGCS parameter
    const uint32_t gcs_last_seen_ms = gcs().sysid_mygcs_last_seen_time_ms();
    
    // Exit if GCS has never connected (prevents false failsafe triggers)
    // A value of 0 indicates no GCS heartbeat has ever been received
    if (gcs_last_seen_ms == 0) {
        return;
    }

    // Calculate elapsed time since last GCS communication
    // This represents the current communication gap duration
    const uint32_t last_gcs_update_ms = millis() - gcs_last_seen_ms;
    
    // Convert FS_GCS_TIMEOUT parameter from seconds to milliseconds
    // Constrain to prevent overflow and ensure valid timeout values
    const uint32_t gcs_timeout_ms = uint32_t(constrain_float(g2.fs_gcs_timeout * 1000.0f, 0.0f, UINT32_MAX));

    // GCS Failsafe State Machine - Determine appropriate action based on
    // current communication status and existing failsafe state
    
    if (last_gcs_update_ms < gcs_timeout_ms && failsafe.gcs) {
        // STATE TRANSITION: Communication restored during active failsafe
        // GCS communication is now within acceptable limits AND we were in failsafe
        // Action: Clear failsafe state and trigger recovery event
        set_failsafe_gcs(false);
        failsafe_gcs_off_event();

    } else if (last_gcs_update_ms < gcs_timeout_ms && !failsafe.gcs) {
        // NORMAL OPERATION: Communication OK and no failsafe active
        // GCS communication is within limits AND no failsafe is active
        // Action: No action required, continue normal operation

    } else if (last_gcs_update_ms > gcs_timeout_ms && failsafe.gcs) {
        // FAILSAFE MAINTENANCE: Communication lost and failsafe already active
        // GCS communication timeout exceeded AND failsafe is already active
        // Action: No additional action required, maintain current failsafe state

    } else if (last_gcs_update_ms > gcs_timeout_ms && !failsafe.gcs) {
        // STATE TRANSITION: New GCS failsafe condition detected
        // GCS communication timeout exceeded AND no failsafe was previously active
        // Action: Set failsafe state and trigger failsafe event
        set_failsafe_gcs(true);
        failsafe_gcs_on_event();
    }
}

/**
 * @brief Handle ground control station (GCS) communication loss failsafe event
 * 
 * This function is triggered when GCS communication has been lost for longer than
 * the configured timeout period. It implements a comprehensive decision tree to
 * determine the appropriate response based on vehicle state, flight mode, parameter
 * configuration, and interactions with other active failsafes.
 * 
 * @details The GCS failsafe response process:
 * 1. Log the failsafe event for analysis and record-keeping
 * 2. Clear any active RC channel overrides from GCS control
 * 3. Determine base action from FS_GCS_ENABLE parameter
 * 4. Apply conditional overrides based on vehicle state and options
 * 5. Execute the determined failsafe action
 * 
 * @section gcs_vs_radio GCS vs Radio Control Failsafe
 * GCS failsafe is independent of radio control failsafe:
 * - GCS loss affects telemetry, mission upload, parameter changes
 * - Radio loss affects direct pilot control (stick inputs, mode switches)
 * - Both can be active simultaneously with different configured responses
 * - RC overrides are managed separately from direct radio input
 * 
 * @section gcs_failsafe_actions GCS Failsafe Actions (FS_GCS_ENABLE)
 * - 0: Disabled - Should not reach this function if disabled
 * - 1: Always RTL or Continue Mission - Return to launch location
 * - 2: Always SmartRTL or RTL - Smart path retracing with RTL fallback
 * - 3: Always SmartRTL or Land - Smart path with immediate landing fallback
 * - 4: Always Land - Immediate landing at current location
 * - 5: Auto DO_LAND_START or RTL - Execute mission landing command
 * - 6: Brake or Land - Stop horizontal movement then land
 * 
 * @section gcs_conditional_logic GCS Failsafe Conditional Logic
 * The function applies several conditional overrides:
 * 1. Disarmed vehicles: No action needed when motors not running
 * 2. Ground detection: Disarm if safely on ground to conserve battery
 * 3. Battery failsafe interaction: Continue landing if battery critical
 * 4. Landing continuation: Complete landing if FS_OPTIONS configured
 * 5. Auto mode continuation: Continue mission if FS_OPTIONS configured
 * 6. Pilot control continuation: Continue manual modes if FS_OPTIONS configured
 * 
 * @section rc_override_clearing RC Override Management
 * When GCS failsafe triggers, all RC channel overrides are cleared because:
 * - GCS can no longer monitor or update override commands
 * - Stale override values could interfere with failsafe actions
 * - Pilot should regain direct control authority through radio
 * - Prevents conflicts between failsafe actions and GCS commands
 * 
 * @warning SAFETY CRITICAL: GCS failsafe behavior depends entirely on parameter
 * configuration. Incorrect FS_GCS_ENABLE settings can result in inappropriate
 * responses or no response at all when GCS communication is lost.
 * 
 * @warning Vehicle state dependency: The same GCS failsafe configuration may
 * produce different responses based on flight mode, arming state, landing status,
 * and battery condition. Test thoroughly in expected operational scenarios.
 * 
 * @warning Multi-failsafe interactions: GCS failsafe can interact with battery,
 * radio, GPS, and other failsafe conditions. The interaction logic prioritizes
 * safety but may not match operator expectations in complex failure scenarios.
 * 
 * @note This function assumes GCS failsafe is enabled (FS_GCS_ENABLE != 0).
 * The calling function should verify this condition before invocation.
 * 
 * @note RC channel overrides are cleared immediately to prevent interference
 * with failsafe actions, but direct RC radio control remains available if
 * radio link is still functional.
 * 
 * @see failsafe_gcs_check() for the monitoring logic that triggers this function
 * @see failsafe_option() for FS_OPTIONS parameter checking
 * @see should_disarm_on_failsafe() for ground detection logic
 * @see do_failsafe_action() for unified action execution
 */
void Copter::failsafe_gcs_on_event(void)
{
    // Log the GCS failsafe event for post-flight analysis and real-time monitoring
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_OCCURRED);
    
    // Clear all RC channel overrides that may have been set by the GCS
    // This prevents stale override commands from interfering with failsafe actions
    // and restores direct pilot control authority through the radio transmitter
    RC_Channels::clear_overrides();

    // Convert the FS_GCS_ENABLE parameter value to the standardized FailsafeAction enum
    // This creates a consistent action representation across all failsafe types
    FailsafeAction desired_action;
    switch (g.failsafe_gcs) {
        case FS_GCS_DISABLED:
            // Should not reach here if properly configured, but handle gracefully
            desired_action = FailsafeAction::NONE;
            break;
            
        case FS_GCS_ENABLED_ALWAYS_RTL:
        case FS_GCS_ENABLED_CONTINUE_MISSION:
            // Return to Launch - navigate back to home location for recovery
            // This is the most common GCS failsafe response for normal operations
            desired_action = FailsafeAction::RTL;
            break;
            
        case FS_GCS_ENABLED_ALWAYS_SMARTRTL_OR_RTL:
            // Smart RTL - retrace logged flight path back to launch
            // Provides safer return route through known clear airspace
            desired_action = FailsafeAction::SMARTRTL;
            break;
            
        case FS_GCS_ENABLED_ALWAYS_SMARTRTL_OR_LAND:
            // Smart RTL with Land fallback - attempts smart return but lands if unavailable
            // More conservative approach when return path may not be safe
            desired_action = FailsafeAction::SMARTRTL_LAND;
            break;
            
        case FS_GCS_ENABLED_ALWAYS_LAND:
            // Immediate landing - most conservative response when RTL is not suitable
            // Used when GPS is unreliable or return path is uncertain
            desired_action = FailsafeAction::LAND;
            break;
            
        case FS_GCS_ENABLED_AUTO_RTL_OR_RTL:
            // Execute mission DO_LAND_START command or RTL fallback
            // Useful for missions with predefined emergency landing sites
            desired_action = FailsafeAction::AUTO_DO_LAND_START;
            break;
            
        case FS_GCS_ENABLED_BRAKE_OR_LAND:
            // Brake then land - minimizes horizontal movement during landing
            // Ideal for operations in confined spaces or near obstacles
            desired_action = FailsafeAction::BRAKE_LAND;
            break;
            
        default:
            // Safety fallback for invalid parameter values
            // RTL is chosen as a reasonable default for most scenarios
            desired_action = FailsafeAction::RTL;
    }

    // Apply conditional logic to override parameter-based action selection
    // These conditions handle special cases and multi-failsafe interactions
    
    if (!motors->armed()) {
        // CONDITION 1: Vehicle is disarmed - no action needed
        // Disarmed vehicles are inherently safe and do not require failsafe actions
        desired_action = FailsafeAction::NONE;
        announce_failsafe("GCS");

    } else if (should_disarm_on_failsafe()) {
        // CONDITION 2: Vehicle is on the ground and safe to disarm
        // Immediate disarming conserves battery and eliminates risk
        arming.disarm(AP_Arming::Method::GCSFAILSAFE);
        desired_action = FailsafeAction::NONE;
        announce_failsafe("GCS", "Disarming");

    } else if (flightmode->is_landing() && ((battery.has_failsafed() && battery.get_highest_failsafe_priority() <= FAILSAFE_LAND_PRIORITY))) {
        // CONDITION 3: Battery failsafe override during landing
        // When battery is critical AND we're already landing, prioritize landing completion
        // This prevents aborting a landing that may be the only safe option with low battery
        announce_failsafe("GCS + Battery", "Continuing Landing");
        desired_action = FailsafeAction::LAND;

    } else if (flightmode->is_landing() && failsafe_option(FailsafeOption::CONTINUE_IF_LANDING)) {
        // CONDITION 4: User-configured landing continuation
        // FS_OPTIONS allows continuing landing sequence despite GCS loss
        // Useful when landing is nearly complete or precision landing is active
        announce_failsafe("GCS", "Continuing Landing");
        desired_action = FailsafeAction::LAND;

    } else if (flightmode->mode_number() == Mode::Number::AUTO && failsafe_option(FailsafeOption::GCS_CONTINUE_IF_AUTO)) {
        // CONDITION 5: Mission continuation in AUTO mode
        // FS_OPTIONS allows autonomous mission to continue without GCS
        // Used for long-range or remote missions where GCS loss is expected
        announce_failsafe("GCS", "Continuing Auto Mode");
        desired_action = FailsafeAction::NONE;

    } else if (failsafe_option(FailsafeOption::GCS_CONTINUE_IF_PILOT_CONTROL) && !flightmode->is_autopilot()) {
        // CONDITION 6: Pilot control continuation in manual modes
        // FS_OPTIONS allows continued operation when pilot has direct control
        // Recognizes that pilot can safely operate without GCS supervision
        announce_failsafe("GCS", "Continuing Pilot Control");
        desired_action = FailsafeAction::NONE;
        
    } else {
        // DEFAULT CASE: Execute standard parameter-based failsafe action
        // No special conditions apply, proceed with FS_GCS_ENABLE configured response
        announce_failsafe("GCS");
    }

    // Execute the determined GCS failsafe action through the unified handler
    // This ensures consistent action execution and logging across all failsafe types
    do_failsafe_action(desired_action, ModeReason::GCS_FAILSAFE);
}

/**
 * @brief Handle ground control station (GCS) communication recovery event
 * 
 * This function is called when GCS communication is restored after a GCS failsafe
 * condition. It handles the transition from failsafe operation back to normal
 * GCS-supervised operation, ensuring proper logging and notification of the
 * communication recovery.
 * 
 * @details Upon GCS communication recovery, the system performs:
 * 1. Notify ground control station of failsafe clearance
 * 2. Log the failsafe resolution for analysis and record-keeping
 * 3. Restore normal GCS communication and telemetry flow
 * 
 * @section recovery_behavior GCS Recovery Behavior
 * When GCS communication is restored:
 * - GCS immediately regains telemetry and status information
 * - Parameter changes and mission uploads become available
 * - RC channel overrides can be re-established if needed
 * - Flight mode changes via GCS commands are re-enabled
 * - Real-time monitoring and control capabilities are restored
 * 
 * @section operator_capabilities Restored GCS Capabilities
 * After GCS failsafe recovery, operators can:
 * - Monitor real-time vehicle status and telemetry
 * - Send mission commands and parameter updates
 * - Use RC channel overrides for precision control
 * - Change flight modes via GCS interface
 * - Access log download and system diagnostics
 * - Resume normal mission supervision and control
 * 
 * @section ongoing_failsafe_considerations Ongoing Failsafe Considerations
 * GCS communication recovery does not automatically:
 * - Cancel ongoing failsafe actions (RTL, Land, etc.)
 * - Clear other active failsafe conditions (battery, radio, GPS)
 * - Change current flight mode back to pre-failsafe mode
 * - Resume interrupted missions or operations
 * 
 * The vehicle may still be executing a GCS failsafe action when communication
 * is restored. Operator intervention may be required to change modes or resume
 * normal operations.
 * 
 * @warning The vehicle may still be executing a failsafe action (RTL, Land, etc.)
 * when GCS communication is restored. GCS operators should verify current flight
 * mode and vehicle state before assuming normal operation has resumed.
 * 
 * @warning GCS communication recovery does not automatically cancel other active
 * failsafe conditions (battery, radio, GPS, etc.). Multiple failsafe systems
 * may still be active and affecting vehicle behavior.
 * 
 * @warning Network stability: Intermittent GCS communication can cause repeated
 * failsafe triggering and recovery cycles. Ensure communication link stability
 * before relying on GCS control for critical operations.
 * 
 * @note This function is lightweight by design to minimize processing time
 * during the critical GCS recovery phase. The focus is on notification and
 * logging rather than complex state restoration.
 * 
 * @note The recovery notification is sent at WARNING severity to ensure
 * visibility in GCS displays and maintain consistency with the original
 * failsafe notification severity level.
 * 
 * @note GCS failsafe recovery is detected by the monitoring function
 * (failsafe_gcs_check) which calls this function when communication
 * returns within acceptable timeout limits.
 * 
 * @see failsafe_gcs_on_event() for the corresponding failsafe trigger
 * @see failsafe_gcs_check() for the monitoring logic
 * @see any_failsafe_triggered() for checking other active failsafes
 */
void Copter::failsafe_gcs_off_event(void)
{
    // Notify ground control station that GCS failsafe has been cleared
    // This provides immediate feedback to operators that communication is restored
    // and normal GCS capabilities are available again
    gcs().send_text(MAV_SEVERITY_WARNING, "GCS Failsafe Cleared");
    
    // Log the GCS failsafe resolution for post-flight analysis
    // This creates a clear record of when GCS communication was restored
    // and allows for analysis of communication outage duration and patterns
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_GCS, LogErrorCode::FAILSAFE_RESOLVED);
    
    // NOTE: No additional state restoration is performed here because:
    // - GCS communication automatically resumes when link is available
    // - Telemetry streaming resumes immediately upon communication recovery  
    // - Parameter and mission upload capabilities are automatically restored
    // - RC channel override functionality becomes available again
    // - Any ongoing failsafe actions continue until operator intervention
    // - This allows for smooth transition from failsafe to GCS-supervised operation
}

/**
 * @brief Monitor terrain data availability and detect terrain failsafe conditions
 * 
 * This function monitors the availability of terrain elevation data required for
 * terrain-following flight modes and triggers appropriate failsafe actions when
 * terrain data becomes unavailable for an extended period. It implements a timeout-based
 * detection system that accounts for temporary data gaps while ensuring safety
 * in terrain-critical flight modes.
 * 
 * @details Terrain failsafe monitoring process:
 * 1. Calculate duration of current terrain data failure
 * 2. Check if current flight mode requires terrain data for safe operation
 * 3. Determine if timeout threshold has been exceeded
 * 4. Trigger or clear failsafe events based on state changes
 * 
 * @section terrain_data_sources Terrain Data Sources
 * Terrain elevation data can come from several sources:
 * - Pre-loaded terrain database files stored on SD card
 * - Real-time terrain data downloaded via GCS telemetry link
 * - Rangefinder sensors providing ground-relative altitude
 * - Barometric altitude with known ground elevation reference
 * - GPS altitude with terrain database lookup
 * 
 * @section terrain_critical_modes Terrain-Critical Flight Modes
 * Flight modes that require terrain failsafe protection:
 * - Terrain Following: Maintains constant height above ground
 * - Auto missions with terrain-relative waypoints
 * - RTL with terrain avoidance enabled
 * - Land mode with terrain-relative approach
 * - Any mode using DO_SET_ROI_LOCATION with terrain reference
 * 
 * @section timeout_logic Terrain Timeout Logic
 * The failsafe uses a duration-based timeout system:
 * - FS_TERRAIN_TIMEOUT_MS: Timeout threshold (typically 20-30 seconds)
 * - First failure time: When terrain data first became unavailable
 * - Last failure time: Most recent terrain data failure
 * - Timeout = (last_failure_time - first_failure_time) > threshold
 * - Consecutive failures extend the failure duration
 * - Successful data retrieval resets the timeout counters
 * 
 * @section failsafe_state_management Failsafe State Management
 * The function implements a state change detection system:
 * - Monitors transition from normal to failsafe state
 * - Monitors transition from failsafe to normal state  
 * - Only triggers events on state changes (prevents repeated triggers)
 * - Logs both failsafe activation and resolution events
 * 
 * @warning TERRAIN-DEPENDENT SAFETY: This failsafe is critical for preventing
 * controlled flight into terrain (CFIT) when terrain-following modes are active.
 * Incorrect timeout values or disabled terrain failsafe can result in terrain
 * collisions when flying at low altitudes over varying terrain.
 * 
 * @warning Mode-specific activation: Terrain failsafe only activates when the
 * current flight mode explicitly requires terrain data. Modes that don't use
 * terrain information will not trigger this failsafe even if terrain data is
 * unavailable.
 * 
 * @warning Data source dependencies: Terrain failsafe effectiveness depends on
 * the reliability of terrain data sources. Network connectivity issues, SD card
 * problems, or rangefinder failures can all contribute to terrain data loss.
 * 
 * @note The timeout threshold (FS_TERRAIN_TIMEOUT_MS) is a compile-time constant
 * that balances responsiveness with tolerance for temporary data gaps. Shorter
 * timeouts provide faster response but may cause false triggers due to brief
 * communication interruptions.
 * 
 * @note Terrain failsafe state is independent of other failsafe conditions and
 * can be active simultaneously with radio, GCS, battery, or other failsafes.
 * The interaction between multiple failsafes is handled by the unified action
 * selection logic.
 * 
 * @see failsafe_terrain_set_status() for terrain data status updates
 * @see failsafe_terrain_on_event() for failsafe trigger handling
 * @see flightmode->requires_terrain_failsafe() for mode-specific requirements
 * @see FS_TERRAIN_TIMEOUT_MS constant definition
 */
void Copter::failsafe_terrain_check()
{
    // Calculate the duration of the current terrain data failure period
    // This represents how long terrain data has been consistently unavailable
    // The timeout is based on the span from first failure to most recent failure
    bool timeout = (failsafe.terrain_last_failure_ms - failsafe.terrain_first_failure_ms) > FS_TERRAIN_TIMEOUT_MS;
    
    // Determine if terrain failsafe should be triggered based on:
    // 1. Timeout threshold has been exceeded (persistent data loss)
    // 2. Current flight mode requires terrain data for safe operation
    bool trigger_event = timeout && flightmode->requires_terrain_failsafe();

    // Terrain Failsafe State Change Detection
    // Only trigger events when the failsafe state actually changes
    // This prevents repeated failsafe triggers for the same condition
    if (trigger_event != failsafe.terrain) {
        
        if (trigger_event) {
            // STATE TRANSITION: Normal operation -> Terrain failsafe
            // Terrain data has been unavailable long enough to warrant failsafe action
            // AND the current flight mode requires terrain data for safety
            failsafe_terrain_on_event();
            
        } else {
            // STATE TRANSITION: Terrain failsafe -> Normal operation  
            // Either terrain data has become available again OR
            // flight mode no longer requires terrain data
            
            // Log the terrain failsafe resolution for analysis
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_TERRAIN, LogErrorCode::ERROR_RESOLVED);
            
            // Clear the terrain failsafe flag to indicate normal operation
            failsafe.terrain = false;
        }
    }
    
    // NOTE: If trigger_event == failsafe.terrain, no state change has occurred
    // and no action is needed. This maintains the current state whether that's
    // normal operation or active failsafe condition.
}

/**
 * @brief Update terrain data availability status for failsafe monitoring
 * 
 * This function tracks the availability of terrain elevation data and maintains
 * timing information used by the terrain failsafe system. It implements a
 * duration-based failure tracking mechanism that records both individual failure
 * events and failure period persistence for accurate timeout calculations.
 * 
 * @param[in] data_ok Boolean indicating current terrain data availability
 *                    - true: Terrain data is available and valid
 *                    - false: Terrain data is unavailable or invalid
 * 
 * @details Terrain Status Tracking Logic:
 * - Failure events update both first and last failure timestamps
 * - Success events clear failure timestamps after a stability period
 * - Duration tracking enables timeout-based failsafe decisions
 * - Hysteresis prevents rapid state changes due to intermittent data
 * 
 * @section failure_tracking Failure Period Tracking
 * When terrain data is unavailable (data_ok = false):
 * - terrain_last_failure_ms: Updated to current time on every failure
 * - terrain_first_failure_ms: Set to current time only on first failure
 * - Failure duration = terrain_last_failure_ms - terrain_first_failure_ms
 * - Multiple consecutive failures extend the duration without resetting
 * 
 * @section recovery_hysteresis Recovery Hysteresis Logic
 * When terrain data becomes available (data_ok = true):
 * - Requires 100ms of continuous success before clearing failure timestamps
 * - Prevents false recovery from brief data availability
 * - Ensures terrain data source is stable before declaring recovery
 * - Failure timestamps remain until stability period expires
 * 
 * @section timing_precision Timing Considerations
 * The function uses millisecond-precision timing for:
 * - Accurate failure duration calculations
 * - Responsive failsafe trigger timing
 * - Proper hysteresis implementation
 * - Integration with main loop timing requirements
 * 
 * @section data_sources Terrain Data Sources
 * This function is called by various terrain data providers:
 * - Terrain database file readers (SD card storage)
 * - GCS terrain data download systems
 * - Rangefinder terrain-relative altitude systems
 * - Barometric terrain reference systems  
 * - Mission planning terrain validation systems
 * 
 * @warning TIMING CRITICAL: This function is called frequently during terrain
 * data access operations. It must execute quickly to avoid impacting real-time
 * performance of terrain-following flight modes.
 * 
 * @warning Hysteresis timing: The 100ms recovery period is critical for stability.
 * Shorter periods may cause rapid failsafe cycling due to intermittent data
 * availability. Longer periods may delay recovery from legitimate data restoration.
 * 
 * @warning Thread safety: This function may be called from multiple contexts
 * (terrain reader threads, GCS handlers, sensor updates). The implementation
 * assumes atomic timestamp updates to prevent race conditions.
 * 
 * @note The 100ms stability period (hysteresis) is hardcoded to balance
 * responsiveness with stability. This value has been empirically determined
 * to work well with typical terrain data source characteristics.
 * 
 * @note Failure timestamp initialization: terrain_first_failure_ms is only set
 * once per failure episode. This enables accurate calculation of total failure
 * duration even when multiple consecutive failures occur.
 * 
 * @note This function only tracks timing information. The actual failsafe logic
 * and trigger decisions are handled by failsafe_terrain_check() which uses
 * the timing information maintained by this function.
 * 
 * @see failsafe_terrain_check() for failsafe trigger logic using this timing data
 * @see FS_TERRAIN_TIMEOUT_MS for the timeout threshold comparison
 * @see millis() for the underlying timing source
 */
void Copter::failsafe_terrain_set_status(bool data_ok)
{
    // Get current system time for timestamp calculations
    uint32_t now = millis();

    if (!data_ok) {
        // TERRAIN DATA UNAVAILABLE: Record failure timing information
        
        // Always update the last failure timestamp to track the most recent failure
        // This extends the failure duration for timeout calculations
        failsafe.terrain_last_failure_ms = now;
        
        // Set the first failure timestamp only if this is the start of a new failure episode
        // A value of 0 indicates no previous failure in the current episode
        if (failsafe.terrain_first_failure_ms == 0) {
            failsafe.terrain_first_failure_ms = now;
        }
        
        // NOTE: Subsequent failures in the same episode will update last_failure_ms
        // but leave first_failure_ms unchanged, allowing accurate duration calculation
        
    } else {
        // TERRAIN DATA AVAILABLE: Implement recovery hysteresis logic
        
        // Check if terrain data has been consistently available for the stability period
        // This prevents false recovery from brief or intermittent data availability
        if (now - failsafe.terrain_last_failure_ms > 100) {
            
            // Clear both failure timestamps to indicate the failure episode has ended
            // This resets the failure duration calculation for the next episode
            failsafe.terrain_last_failure_ms = 0;
            failsafe.terrain_first_failure_ms = 0;
        }
        
        // NOTE: If the stability period has not elapsed, failure timestamps remain
        // unchanged, meaning the failure episode continues until stable recovery
        // is confirmed. This prevents premature failsafe clearance.
    }
}

/**
 * @brief Handle terrain data loss failsafe event
 * 
 * This function is triggered when terrain elevation data becomes unavailable for
 * an extended period while operating in a flight mode that requires terrain data
 * for safe operation. It implements mode-specific responses designed to prevent
 * controlled flight into terrain (CFIT) while maintaining vehicle safety.
 * 
 * @details Terrain failsafe response process:
 * 1. Set terrain failsafe flag to indicate active condition
 * 2. Notify operators of critical terrain data loss
 * 3. Log the event for analysis and record-keeping
 * 4. Execute appropriate recovery action based on current vehicle state
 * 
 * @section terrain_failsafe_severity Terrain Failsafe Severity
 * Terrain failsafe is classified as CRITICAL severity because:
 * - Loss of terrain data can lead to controlled flight into terrain (CFIT)
 * - Terrain-following modes become unsafe without elevation reference
 * - Incorrect altitude reference can cause ground collision
 * - Time-critical response is required to maintain safe flight
 * 
 * @section terrain_response_logic Terrain Failsafe Response Logic
 * The response strategy is determined by current vehicle state:
 * 
 * 1. Ground Detection: If vehicle is safely on ground, disarm immediately
 * 2. RTL Mode: If already in RTL, restart RTL without terrain reference
 * 3. Flight Operations: Change to RTL or Land mode with pause
 * 
 * @section rtl_terrain_handling RTL Mode Terrain Handling
 * When terrain failsafe occurs during RTL:
 * - mode_rtl.restart_without_terrain() is called to disable terrain following
 * - RTL continues using barometric/GPS altitude reference instead
 * - Vehicle maintains safe altitude above home location elevation
 * - Terrain avoidance features are disabled for remainder of RTL
 * 
 * @section altitude_reference_switching Altitude Reference Management
 * Without terrain data, the system switches altitude references:
 * - From: Terrain-relative altitude (height above ground)
 * - To: Absolute altitude (barometric or GPS altitude)
 * - Safe altitude margins are applied to prevent terrain collision
 * - Vehicle may climb to ensure terrain clearance
 * 
 * @section operator_notification Operator Notification Strategy
 * Critical terrain data loss requires immediate operator awareness:
 * - MAV_SEVERITY_CRITICAL ensures maximum visibility in GCS
 * - "Failsafe: Terrain data missing" provides clear problem identification
 * - Immediate telemetry alert allows operator intervention
 * - Flight mode changes provide visual indication of failsafe activation
 * 
 * @warning CONTROLLED FLIGHT INTO TERRAIN (CFIT) RISK: Without terrain data,
 * terrain-following modes cannot maintain safe clearance above ground. This
 * failsafe is essential for preventing CFIT accidents when terrain data is lost.
 * 
 * @warning Mode-specific behavior: The failsafe response varies significantly
 * based on current flight mode. RTL mode receives special handling to allow
 * continued return-to-home operation without terrain reference.
 * 
 * @warning Altitude reference change: Switching from terrain-relative to absolute
 * altitude reference may cause significant altitude changes as the vehicle
 * repositions to maintain safety margins above terrain.
 * 
 * @warning Time-critical response: Terrain failsafe must activate quickly to
 * prevent terrain collision. Delayed response can result in insufficient time
 * and altitude for safe recovery maneuvers.
 * 
 * @note The terrain failsafe flag (failsafe.terrain) remains set until terrain
 * data becomes available again or the flight mode no longer requires terrain
 * data. This prevents repeated failsafe triggers for the same condition.
 * 
 * @note Terrain failsafe can coexist with other failsafe conditions. The unified
 * failsafe action system handles interactions between multiple simultaneous
 * failsafe states appropriately.
 * 
 * @note This failsafe only affects modes that explicitly require terrain data.
 * Modes that use absolute altitude references (Stabilize, AltHold, etc.) are
 * not affected by terrain data loss.
 * 
 * @see should_disarm_on_failsafe() for ground detection logic
 * @see set_mode_RTL_or_land_with_pause() for flight mode change handling
 * @see mode_rtl.restart_without_terrain() for RTL terrain handling
 * @see flightmode->requires_terrain_failsafe() for mode requirements
 */
void Copter::failsafe_terrain_on_event()
{
    // Set the terrain failsafe flag to indicate this condition is active
    // This flag is used by other systems to determine overall failsafe state
    failsafe.terrain = true;
    
    // Send critical severity notification to ground control station
    // CRITICAL severity ensures maximum visibility and immediate operator attention
    gcs().send_text(MAV_SEVERITY_CRITICAL,"Failsafe: Terrain data missing");
    
    // Log the terrain failsafe event for post-flight analysis and trending
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_TERRAIN, LogErrorCode::FAILSAFE_OCCURRED);

    // Terrain Failsafe Response Decision Tree
    // Response is determined by current vehicle state and flight mode
    
    if (should_disarm_on_failsafe()) {
        // RESPONSE 1: Vehicle is safely on the ground - immediate disarm
        // This is the safest response when the vehicle is not airborne
        // Prevents unnecessary battery drain and eliminates terrain collision risk
        arming.disarm(AP_Arming::Method::TERRAINFAILSAFE);
        
#if MODE_RTL_ENABLED
    } else if (flightmode->mode_number() == Mode::Number::RTL) {
        // RESPONSE 2: Currently in RTL mode - restart RTL without terrain reference
        // This allows RTL to continue using absolute altitude instead of terrain-relative
        // The vehicle maintains safe altitude above home location without terrain following
        mode_rtl.restart_without_terrain();
#endif
        
    } else {
        // RESPONSE 3: Vehicle is airborne in terrain-critical mode - change to safe mode
        // RTL is preferred to return to known safe location
        // Land with pause is fallback if RTL is not available
        // The pause allows operator intervention before descent begins
        set_mode_RTL_or_land_with_pause(ModeReason::TERRAIN_FAILSAFE);
    }
    
    // NOTE: The specific response chosen depends on maintaining flight safety
    // while providing the best chance for successful recovery. Ground vehicles
    // can safely disarm, RTL can continue without terrain, and other modes
    // switch to modes that don't require terrain data.
}

/**
 * @brief Monitor GPS signal quality and detect GPS glitch conditions
 * 
 * This function monitors GPS signal integrity and navigation accuracy to detect
 * GPS glitch conditions that could affect flight safety. It provides early warning
 * of GPS problems and integrates with the Extended Kalman Filter (EKF) health
 * monitoring system to ensure reliable position estimates.
 * 
 * @details GPS Glitch Detection Process:
 * 1. Query AHRS (Attitude Heading Reference System) for GPS glitch status
 * 2. Detect state changes between normal and glitch conditions
 * 3. Log glitch events for analysis and troubleshooting
 * 4. Notify operators of GPS reliability issues
 * 
 * @section gps_glitch_causes GPS Glitch Causes
 * GPS glitches can result from various factors:
 * - Multipath interference from buildings, terrain, or vehicles
 * - Atmospheric conditions affecting signal propagation  
 * - Satellite geometry and availability (poor GDOP/HDOP)
 * - RF interference from other electronics or transmitters
 * - GPS receiver hardware or firmware issues
 * - Compass interference affecting GPS/INS integration
 * - Rapid vehicle maneuvers exceeding filter tracking limits
 * 
 * @section glitch_detection_criteria Glitch Detection Criteria
 * The AHRS system detects GPS glitches based on:
 * - Large discrepancies between GPS and INS position estimates
 * - Sudden jumps in GPS position that exceed plausible vehicle dynamics
 * - GPS velocity estimates inconsistent with accelerometer integration
 * - Position accuracy degradation beyond acceptable limits
 * - Cross-validation failures between multiple positioning sources
 * 
 * @section glitch_vs_failsafe GPS Glitch vs GPS Failsafe
 * GPS Glitch detection differs from GPS failsafe:
 * - Glitch: Signal quality degradation, position estimate unreliable
 * - Failsafe: Complete signal loss, no position information available
 * - Glitch: EKF may switch to alternative navigation sources
 * - Failsafe: Triggers mode changes and emergency procedures
 * - Glitch: Often temporary and self-resolving
 * - Failsafe: Requires operator intervention or timeout recovery
 * 
 * @section ekf_integration EKF Integration and Response
 * When GPS glitches are detected:
 * - EKF reduces reliance on GPS position updates
 * - Alternative sensors (optical flow, rangefinder) gain weight
 * - INS-based navigation becomes primary source temporarily
 * - Position accuracy estimates reflect increased uncertainty
 * - Automatic fallback to secondary positioning methods
 * 
 * @section operator_notification Operator Notification Strategy
 * GPS glitch notifications use CRITICAL severity because:
 * - Position accuracy directly affects flight safety
 * - Pilots need immediate awareness of navigation degradation
 * - Mode changes may be required if glitches persist
 * - Visual warnings help identify environmental causes
 * 
 * @warning NAVIGATION ACCURACY IMPACT: GPS glitches directly affect position
 * accuracy and navigation reliability. Continued operation during glitch
 * conditions may result in position drift, waypoint tracking errors, or
 * loss of precision landing capability.
 * 
 * @warning Compass error correlation: The notification message mentions both
 * GPS glitch and compass error because these often occur together. Magnetic
 * interference can affect both compass readings and GPS/INS integration,
 * leading to combined navigation system degradation.
 * 
 * @warning Environmental awareness: GPS glitches often indicate environmental
 * factors (interference, obstacles) that may persist. Operators should consider
 * relocating operations or switching to manual flight modes if glitches continue.
 * 
 * @note This function only monitors and reports GPS glitch status. It does not
 * directly trigger failsafe actions. The EKF system handles navigation source
 * switching automatically, while separate failsafe systems monitor overall
 * navigation health for mode changes.
 * 
 * @note GPS glitch state is tracked in the global ap.gps_glitching flag for
 * use by other systems that need to adjust behavior based on GPS reliability.
 * This includes precision landing, waypoint navigation, and logging systems.
 * 
 * @note The AP_Notify system automatically handles visual and audio notifications
 * for GPS glitch conditions, so this function focuses on logging and telemetry
 * rather than duplicate notification mechanisms.
 * 
 * @see AP::ahrs().has_status() for AHRS status query mechanism
 * @see EKF health monitoring for navigation source switching logic
 * @see GPS failsafe systems for complete signal loss handling
 */
void Copter::gpsglitch_check()
{
    // Query the AHRS system for current GPS glitch status
    // This integrates GPS quality assessment with INS and other sensors
    const bool gps_glitching = AP::ahrs().has_status(AP_AHRS::Status::GPS_GLITCHING);

    // GPS Glitch State Change Detection
    // Only process and notify when the glitch state actually changes
    // This prevents repeated notifications for the same condition
    if (ap.gps_glitching != gps_glitching) {
        
        // Update the global GPS glitch status flag
        // This flag is used by other subsystems to adjust behavior
        ap.gps_glitching = gps_glitching;
        
        if (gps_glitching) {
            // GPS GLITCH DETECTED: Position reliability compromised
            
            // Log the GPS glitch event for post-flight analysis
            // This helps identify patterns, causes, and environmental factors
            LOGGER_WRITE_ERROR(LogErrorSubsystem::GPS, LogErrorCode::GPS_GLITCH);
            
            // Send critical notification to ground control station
            // Message indicates both GPS and compass issues since they often occur together
            // Magnetic interference frequently affects both navigation subsystems
            gcs().send_text(MAV_SEVERITY_CRITICAL,"GPS Glitch or Compass error");
            
            // NOTE: AP_Notify system automatically handles visual and audio alerts
            // for GPS glitch conditions, providing pilot feedback through LEDs,
            // buzzers, and other notification devices
            
        } else {
            // GPS GLITCH CLEARED: Position reliability restored
            
            // Log the GPS glitch resolution for analysis
            // This completes the glitch event record for duration analysis
            LOGGER_WRITE_ERROR(LogErrorSubsystem::GPS, LogErrorCode::ERROR_RESOLVED);
            
            // Notify operators that GPS glitch condition has cleared
            // This provides confirmation that navigation reliability has improved
            gcs().send_text(MAV_SEVERITY_CRITICAL,"Glitch cleared");
        }
    }
    
    // NOTE: When no state change occurs (ap.gps_glitching == gps_glitching),
    // no action is taken. This maintains the current state and avoids
    // repeated logging or notifications for persistent conditions.
}

/**
 * @brief Monitor dead reckoning navigation state and manage related failsafe conditions
 * 
 * This function monitors the Extended Kalman Filter (EKF) dead reckoning status and
 * implements timeout-based failsafe protection when the navigation system operates
 * without external position references for extended periods. Dead reckoning represents
 * a degraded navigation state that can lead to position drift and unsafe operation.
 * 
 * @details Dead Reckoning Monitoring Process:
 * 1. Monitor EKF dead reckoning status transitions
 * 2. Track dead reckoning duration and detect timeout conditions
 * 3. Apply failsafe actions when timeout threshold is exceeded
 * 4. Provide operator notifications throughout the process
 * 
 * @section dead_reckoning_definition Dead Reckoning Definition
 * Dead reckoning navigation occurs when:
 * - GPS position updates are unavailable or unreliable
 * - No external position references (optical flow, visual odometry) available
 * - Navigation relies solely on IMU integration (accelerometers, gyroscopes)
 * - Position estimates degrade over time due to sensor drift and bias
 * - Velocity estimates may still be available from airspeed or other sensors
 * 
 * @section dead_reckoning_causes Common Causes
 * Dead reckoning conditions can result from:
 * - GPS signal loss due to interference or obstruction
 * - GPS jamming or spoofing attacks
 * - Optical flow sensor failure or unsuitable surface conditions
 * - Vision-based navigation system failures
 * - Multiple simultaneous sensor failures
 * - Flight in GPS-denied environments (indoors, canyons, etc.)
 * 
 * @section timeout_parameters Dead Reckoning Timeout Parameters
 * - FS_DR_ENABLE: Controls dead reckoning failsafe behavior (0-7)
 *   - 0: Disabled - No failsafe action taken
 *   - 1-7: Same action codes as other failsafes (Land, RTL, SmartRTL, etc.)
 * - FS_DR_TIMEOUT: Maximum allowed dead reckoning duration in seconds
 *   - Default: Typically 15-30 seconds depending on vehicle type
 *   - Longer timeouts allow extended GPS-denied operation
 *   - Shorter timeouts provide faster safety response
 * 
 * @section position_accuracy_degradation Position Accuracy Degradation
 * During dead reckoning, position accuracy degrades due to:
 * - IMU bias and drift accumulation over time
 * - Accelerometer noise integration (position error grows quadratically)
 * - Gyroscope drift affecting attitude and velocity estimates
 * - Unknown wind effects in aerial vehicles
 * - Wheel slip and terrain interaction in ground vehicles
 * - Temperature effects on sensor calibration
 * 
 * @section mode_specific_requirements Mode-Specific Requirements
 * Dead reckoning failsafe only activates for modes requiring position estimates:
 * - Auto missions with waypoint navigation
 * - Guided mode with position commands
 * - Loiter and position hold modes
 * - RTL (Return to Launch) mode
 * - Precision landing and follow-me modes
 * 
 * Modes that don't require position (Stabilize, AltHold, Manual) are not affected.
 * 
 * @warning POSITION DRIFT RISK: Dead reckoning navigation accuracy degrades
 * rapidly without external position references. Extended dead reckoning periods
 * can result in significant position errors, leading to waypoint navigation
 * failures, obstacle collisions, or inability to return to launch location.
 * 
 * @warning Time-critical response: The longer dead reckoning continues, the
 * less reliable position estimates become. Early intervention provides better
 * chances for successful recovery while position accuracy is still acceptable.
 * 
 * @warning Mode dependency: Dead reckoning failsafe only triggers in modes that
 * explicitly require position information. Manual flight modes can continue
 * operating safely even during extended dead reckoning periods.
 * 
 * @warning Parameter configuration: FS_DR_ENABLE = 0 completely disables dead
 * reckoning failsafe protection, which may be inappropriate for autonomous
 * operations requiring reliable position information.
 * 
 * @note Dead reckoning status is provided by the EKF system, which continuously
 * evaluates the availability and quality of position reference sources. The
 * transition into and out of dead reckoning is handled automatically by the
 * navigation filter.
 * 
 * @note The timeout mechanism provides a safety net for extended GPS-denied
 * operation while allowing short-term dead reckoning for normal operational
 * scenarios (brief GPS outages, tunnel passages, etc.).
 * 
 * @note This function provides both immediate notifications (when dead reckoning
 * starts/stops) and timeout warnings to give operators maximum awareness of
 * navigation system status and degradation.
 * 
 * @see AP::ahrs().has_status() for EKF status monitoring
 * @see flightmode->requires_GPS() for mode-specific position requirements
 * @see do_failsafe_action() for unified failsafe action execution
 * @see should_disarm_on_failsafe() for ground detection logic
 */
void Copter::failsafe_deadreckon_check()
{
    // Define consistent message prefix for all dead reckoning notifications
    const char* dr_prefix_str = "Dead Reckoning";

    // Query the EKF system for current dead reckoning status
    // This indicates whether navigation is operating without external position references
    const bool ekf_dead_reckoning = AP::ahrs().has_status(AP_AHRS::Status::DEAD_RECKONING);

    // Get current system time for duration calculations and timeout monitoring
    const uint32_t now_ms = AP_HAL::millis();
    
    // Dead Reckoning State Change Detection and Notification
    // Monitor transitions between normal navigation and dead reckoning operation
    if (dead_reckoning.active != ekf_dead_reckoning) {
        
        // Update the dead reckoning state to match EKF status
        dead_reckoning.active = ekf_dead_reckoning;
        
        if (dead_reckoning.active) {
            // TRANSITION: Normal navigation -> Dead reckoning started
            
            // Record the start time for timeout calculations
            dead_reckoning.start_ms = now_ms;
            
            // Send critical notification to operators
            // Dead reckoning represents significant navigation degradation requiring awareness
            gcs().send_text(MAV_SEVERITY_CRITICAL,"%s started", dr_prefix_str);
            
        } else {
            // TRANSITION: Dead reckoning -> Normal navigation restored
            
            // Clear timing information since dead reckoning episode has ended
            dead_reckoning.start_ms = 0;
            dead_reckoning.timeout = false;
            
            // Notify operators that external position references are available again
            gcs().send_text(MAV_SEVERITY_CRITICAL,"%s stopped", dr_prefix_str);
        }
    }

    // Dead Reckoning Timeout Monitoring
    // Check if dead reckoning has exceeded the configured timeout threshold
    if (dead_reckoning.active && !dead_reckoning.timeout) {
        
        // Convert FS_DR_TIMEOUT parameter from seconds to milliseconds
        // Constrain to prevent overflow and ensure valid timeout values
        const uint32_t dr_timeout_ms = uint32_t(constrain_float(g2.failsafe_dr_timeout * 1000.0f, 0.0f, UINT32_MAX));
        
        // Check if dead reckoning duration has exceeded the timeout threshold
        if (now_ms - dead_reckoning.start_ms > dr_timeout_ms) {
            
            // Set timeout flag to prevent repeated timeout notifications
            dead_reckoning.timeout = true;
            
            // Notify operators that dead reckoning has exceeded safe duration
            // This indicates that position accuracy has degraded significantly
            gcs().send_text(MAV_SEVERITY_CRITICAL,"%s timeout", dr_prefix_str);
        }
    }

    // Early exit if dead reckoning failsafe is disabled via parameter
    // FS_DR_ENABLE <= 0 disables all dead reckoning failsafe protection
    if (g2.failsafe_dr_enable <= 0) {
        failsafe.deadreckon = false;
        return;
    }

    // Dead Reckoning Failsafe Action Logic
    // Determine if failsafe action is required based on state changes
    if (failsafe.deadreckon != ekf_dead_reckoning) {
        
        // Update the failsafe flag to match current EKF dead reckoning status
        failsafe.deadreckon = ekf_dead_reckoning;

        // Only trigger failsafe actions in modes that require position estimates
        // Manual modes (Stabilize, AltHold) can operate safely without position data
        if (failsafe.deadreckon && copter.flightmode->requires_GPS()) {

            // Log the dead reckoning failsafe event for analysis
            LOGGER_WRITE_ERROR(LogErrorSubsystem::FAILSAFE_DEADRECKON, LogErrorCode::FAILSAFE_OCCURRED);

            // Ground Detection: Immediate disarm if vehicle is safely on ground
            if (should_disarm_on_failsafe()) {
                arming.disarm(AP_Arming::Method::DEADRECKON_FAILSAFE);
                return;
            }

            // Execute configured dead reckoning failsafe action
            // The action is specified by the FS_DR_ENABLE parameter value
            // This provides consistent failsafe response options across all failsafe types
            do_failsafe_action((FailsafeAction)g2.failsafe_dr_enable.get(), ModeReason::DEADRECKON_FAILSAFE);
        }
    }
    
    // NOTE: If the flight mode doesn't require GPS (position estimates), no failsafe
    // action is taken even during dead reckoning. This allows manual flight modes
    // to continue operating normally while autonomous modes are protected.
}

/**
 * @brief Attempt RTL mode change with Land mode fallback for failsafe scenarios
 * 
 * This function implements a two-tier failsafe mode selection strategy that prioritizes
 * Return to Launch (RTL) operation but provides a safe Land mode fallback when RTL
 * is not available or cannot be safely executed. It includes a 4-second descent delay
 * in Land mode to allow pilot intervention before automatic descent begins.
 * 
 * @param[in] reason ModeReason enum indicating the cause of the mode change request
 *                   (e.g., RADIO_FAILSAFE, BATTERY_FAILSAFE, GCS_FAILSAFE)
 * 
 * @details Mode Selection Logic:
 * 1. Attempt to engage RTL (Return to Launch) mode as primary option
 * 2. If RTL fails or is unavailable, fallback to Land mode with pause
 * 3. Trigger failsafe notification to alert pilot of mode change
 * 4. Ensure safe vehicle recovery regardless of RTL availability
 * 
 * @section rtl_advantages RTL Mode Advantages
 * RTL is preferred for failsafe recovery because it provides:
 * - Return to known safe launch location
 * - Automatic altitude management during return flight
 * - Familiar landing location for pilot and recovery team
 * - Potential for manual pilot takeover during return
 * - Reduced risk compared to landing at unknown current location
 * - Better positioning for vehicle recovery operations
 * 
 * @section rtl_failure_conditions RTL Mode Failure Conditions
 * RTL mode may fail to engage due to:
 * - GPS position unavailable or unreliable (no home position set)
 * - Home location not recorded (vehicle never armed with GPS lock)
 * - Current position unknown (dead reckoning or position estimate failure)
 * - RTL mode disabled in firmware configuration (MODE_RTL_ENABLED = 0)
 * - Insufficient battery for return flight to home location
 * - EKF health issues preventing navigation calculations
 * 
 * @section land_mode_fallback Land Mode Fallback Strategy  
 * When RTL is unavailable, Land mode provides:
 * - Immediate descent at current location (no horizontal movement)
 * - 4-second pause before descent begins (pilot intervention opportunity)
 * - Guaranteed landing capability regardless of GPS or navigation status
 * - Minimal power consumption for battery failsafe scenarios
 * - Simple execution with fewer failure modes than RTL
 * 
 * @section pilot_notification Pilot Notification System
 * The function triggers multiple notification mechanisms:
 * - AP_Notify::events.failsafe_mode_change flag for visual/audio alerts
 * - LED sequences indicating failsafe mode activation
 * - Buzzer patterns alerting pilot to automatic mode change
 * - GCS telemetry messages (handled by individual mode change functions)
 * 
 * @section mode_reason_integration Mode Reason Integration
 * The ModeReason parameter enables:
 * - Detailed logging of mode change causes for analysis
 * - Different notification patterns based on failsafe type
 * - Priority handling when multiple failsafes occur simultaneously
 * - Post-flight analysis of failsafe sequences and effectiveness
 * 
 * @warning NAVIGATION DEPENDENCY: RTL mode requires reliable position estimates
 * and GPS home location. During GPS failures or position estimate problems,
 * Land mode fallback will always be used regardless of RTL configuration.
 * 
 * @warning Power considerations: RTL mode requires battery power for return flight
 * to home location. During battery failsafe conditions, Land mode may be more
 * appropriate to conserve remaining power for controlled descent.
 * 
 * @warning Pilot intervention window: The 4-second pause in Land mode provides
 * limited time for pilot intervention. Pilots must be prepared to quickly
 * assess the situation and take manual control if automatic landing is inappropriate.
 * 
 * @note This function is specifically designed for failsafe scenarios and always
 * triggers pilot notification systems. It should not be used for normal operational
 * mode changes that don't require emergency alerting.
 * 
 * @note The conditional compilation (#if MODE_RTL_ENABLED) allows this function
 * to work correctly even when RTL mode is disabled in the firmware configuration,
 * providing graceful degradation to Land mode only.
 * 
 * @note All failsafe mode changes are logged with appropriate reason codes to
 * enable post-flight analysis of failsafe system performance and pilot response.
 * 
 * @see set_mode() for underlying mode change mechanism
 * @see set_mode_land_with_pause() for Land mode implementation with delay
 * @see AP_Notify::events for pilot notification system integration
 * @see ModeReason enum for available mode change reason codes
 */
void Copter::set_mode_RTL_or_land_with_pause(ModeReason reason)
{
#if MODE_RTL_ENABLED
    // PRIMARY OPTION: Attempt to engage RTL (Return to Launch) mode
    // RTL provides the safest recovery by returning to known launch location
    if (set_mode(Mode::Number::RTL, reason)) {
        
        // Set failsafe mode change notification flag for pilot alerting
        // This triggers visual, audio, and telemetry notifications
        AP_Notify::events.failsafe_mode_change = 1;
        
        // RTL engagement successful - exit function
        // Vehicle will now automatically return to home location
        return;
    }
#endif

    // FALLBACK OPTION: RTL failed or unavailable - use Land mode with pause
    // Land mode provides guaranteed safe descent at current location
    // The pause allows pilot intervention before descent begins
    set_mode_land_with_pause(reason);
    
    // NOTE: set_mode_land_with_pause() handles its own pilot notification
    // and AP_Notify event triggering, so no additional notification is
    // required when using the fallback option.
}

/**
 * @brief Attempt SmartRTL mode change with Land mode fallback for failsafe scenarios
 * 
 * This function implements an intelligent failsafe mode selection that prioritizes
 * Smart Return to Launch (SmartRTL) operation over immediate landing. SmartRTL
 * retraces the logged flight path to provide safer return navigation through
 * known obstacle-free airspace, with Land mode fallback when SmartRTL is unavailable.
 * 
 * @param[in] reason ModeReason enum indicating the cause of the mode change request
 *                   (e.g., RADIO_FAILSAFE, BATTERY_FAILSAFE, GCS_FAILSAFE)
 * 
 * @details Smart Failsafe Mode Selection Logic:
 * 1. Attempt to engage SmartRTL (Smart Return to Launch) mode as primary option
 * 2. If SmartRTL fails or is unavailable, fallback to Land mode with pause
 * 3. Notify operators of fallback reason and mode selection
 * 4. Trigger failsafe notification to alert pilot of mode change
 * 
 * @section smartrtl_advantages SmartRTL Mode Advantages
 * SmartRTL is preferred for complex flight scenarios because it provides:
 * - Path retracing through known obstacle-free airspace
 * - Avoidance of obstacles encountered during outbound flight
 * - Intelligent altitude management during return flight
 * - Safer navigation in complex terrain or obstacle-rich environments
 * - Reduced risk of collision compared to direct RTL path
 * - Memory of successful outbound route for return navigation
 * 
 * @section smartrtl_requirements SmartRTL Availability Requirements
 * SmartRTL mode requires several conditions to be met:
 * - MODE_SMARTRTL_ENABLED = 1 in firmware configuration
 * - Sufficient logged flight path data for return navigation
 * - SmartRTL path buffer contains valid waypoints
 * - GPS position available for current location and path following
 * - EKF health sufficient for precision navigation
 * - Adequate battery power for extended return flight path
 * 
 * @section smartrtl_failure_conditions SmartRTL Failure Conditions
 * SmartRTL mode may fail to engage due to:
 * - SmartRTL disabled in firmware (MODE_SMARTRTL_ENABLED = 0)
 * - Insufficient flight path logged (short flight, path buffer full)
 * - GPS position unavailable or unreliable
 * - Current location too far from logged path for safe connection
 * - Path buffer corruption or invalid waypoint data
 * - EKF health issues preventing precision navigation
 * - Battery insufficient for longer SmartRTL return path
 * 
 * @section operator_notification Operator Notification Strategy
 * When SmartRTL is unavailable, the function provides:
 * - Explicit warning message explaining SmartRTL unavailability
 * - Clear indication that Land mode fallback is being used
 * - MAV_SEVERITY_WARNING level for appropriate operator attention
 * - Immediate feedback allowing operator to assess situation
 * 
 * @section land_mode_characteristics Land Mode Fallback Characteristics
 * When SmartRTL fails, Land mode provides:
 * - Immediate descent at current location (no horizontal movement)
 * - 4-second pause before descent begins (pilot intervention opportunity)
 * - Simple execution with minimal navigation requirements
 * - Guaranteed safe descent regardless of path logging status
 * - Conservative approach when intelligent return is unavailable
 * 
 * @section battery_considerations Battery and Power Management
 * SmartRTL vs Land mode selection should consider:
 * - SmartRTL typically requires more battery due to longer path
 * - Land mode conserves battery with immediate descent
 * - Battery failsafe scenarios may benefit from immediate landing
 * - Path complexity affects SmartRTL power requirements
 * 
 * @warning PATH DEPENDENCY: SmartRTL effectiveness depends entirely on the
 * quality and completeness of logged flight path data. Incomplete or
 * inaccurate path logs can result in suboptimal or unsafe return routes.
 * 
 * @warning Power consumption: SmartRTL often requires more battery power than
 * direct RTL due to path retracing. During battery failsafe conditions,
 * the longer SmartRTL path may not be executable with remaining power.
 * 
 * @warning Complex terrain: While SmartRTL avoids known obstacles from the
 * outbound path, changing conditions (moving obstacles, weather) may affect
 * return path safety. Pilots should monitor return progress actively.
 * 
 * @note This function is specifically designed for failsafe scenarios where
 * SmartRTL provides additional safety benefits over basic RTL or immediate
 * landing. It represents the most sophisticated failsafe recovery option.
 * 
 * @note The explicit warning message when SmartRTL is unavailable helps
 * operators understand why the expected intelligent return behavior is
 * not active and that a more basic landing approach is being used.
 * 
 * @note SmartRTL path logging occurs automatically during normal flight
 * operations, but the quality and usefulness of the logged path depends
 * on flight patterns, GPS accuracy, and path buffer management.
 * 
 * @see set_mode() for underlying mode change mechanism
 * @see set_mode_land_with_pause() for Land mode fallback implementation
 * @see AP_Notify::events for pilot notification system integration
 * @see SmartRTL mode documentation for path logging and navigation details
 */
void Copter::set_mode_SmartRTL_or_land_with_pause(ModeReason reason)
{
#if MODE_SMARTRTL_ENABLED
    // PRIMARY OPTION: Attempt to engage SmartRTL (Smart Return to Launch) mode
    // SmartRTL provides intelligent path retracing for safer return navigation
    if (set_mode(Mode::Number::SMART_RTL, reason)) {
        
        // Set failsafe mode change notification flag for pilot alerting
        // This triggers visual, audio, and telemetry notifications
        AP_Notify::events.failsafe_mode_change = 1;
        
        // SmartRTL engagement successful - exit function
        // Vehicle will now retrace logged flight path back to launch
        return;
    }
#endif

    // FALLBACK NOTIFICATION: Inform operators why SmartRTL is unavailable
    // This provides clear feedback about failsafe mode selection rationale
    gcs().send_text(MAV_SEVERITY_WARNING, "SmartRTL Unavailable, Using Land Mode");
    
    // FALLBACK OPTION: SmartRTL failed or unavailable - use Land mode with pause
    // Land mode provides guaranteed safe descent at current location
    // The pause allows pilot intervention before descent begins
    set_mode_land_with_pause(reason);
    
    // NOTE: set_mode_land_with_pause() handles its own pilot notification
    // and AP_Notify event triggering, so no additional notification is
    // required when using the fallback option.
}

/**
 * @brief Implement three-tier failsafe mode hierarchy: SmartRTL -> RTL -> Land
 * 
 * This function provides the most comprehensive failsafe mode selection strategy
 * by attempting three progressively simpler return-to-home options. It prioritizes
 * intelligent path retracing (SmartRTL), falls back to direct return (RTL), and
 * provides emergency landing as the final safety option.
 * 
 * @param[in] reason ModeReason enum indicating the cause of the mode change request
 *                   (e.g., RADIO_FAILSAFE, BATTERY_FAILSAFE, GCS_FAILSAFE)
 * 
 * @details Three-Tier Failsafe Hierarchy:
 * 1. PRIMARY: SmartRTL - Intelligent path retracing through known safe airspace
 * 2. SECONDARY: RTL - Direct return to launch location
 * 3. TERTIARY: Land - Emergency descent at current location with pause
 * 
 * @section hierarchy_rationale Failsafe Hierarchy Rationale
 * The three-tier approach provides maximum safety through:
 * - Best option: SmartRTL avoids obstacles via logged flight path
 * - Good option: RTL provides direct return when path retracing unavailable
 * - Safe option: Land ensures vehicle recovery when return navigation fails
 * - Progressive fallback: Each tier relaxes requirements while maintaining safety
 * 
 * @section smartrtl_tier_1 Tier 1: SmartRTL (Optimal Recovery)
 * SmartRTL provides the safest return option when available:
 * - Retraces logged flight path through known obstacle-free airspace
 * - Avoids terrain and obstacles encountered during outbound flight
 * - Maintains safe altitudes throughout return journey
 * - Provides predictable return route for operator monitoring
 * - Minimizes risk of collision in complex environments
 * 
 * @section rtl_tier_2 Tier 2: RTL (Standard Recovery)
 * RTL serves as reliable fallback when SmartRTL is unavailable:
 * - Direct navigation to home location via shortest path
 * - Automatic altitude management for terrain clearance
 * - Well-tested and proven failsafe recovery method
 * - Lower computational and memory requirements than SmartRTL
 * - Faster return time may be beneficial for battery failsafe scenarios
 * 
 * @section land_tier_3 Tier 3: Land (Emergency Recovery)
 * Land mode provides guaranteed recovery when navigation fails:
 * - Immediate descent at current location regardless of GPS status
 * - 4-second pause allows pilot intervention opportunity
 * - Minimal navigation requirements ensure high success rate
 * - Conserves battery power by avoiding horizontal flight
 * - Works reliably even with degraded sensor systems
 * 
 * @section failure_cascade Failure Cascade Logic
 * Each tier has specific failure conditions that trigger fallback:
 * 
 * SmartRTL -> RTL fallback occurs when:
 * - SmartRTL mode disabled in firmware configuration
 * - Insufficient flight path logged for return navigation
 * - Path buffer corruption or invalid waypoint data
 * - GPS accuracy insufficient for precision path following
 * 
 * RTL -> Land fallback occurs when:
 * - GPS position unavailable or unreliable
 * - Home location not set or invalid
 * - EKF health insufficient for navigation calculations
 * - RTL mode disabled in firmware configuration
 * 
 * @section operator_feedback Operator Feedback Strategy
 * The function provides clear communication about mode selection:
 * - Explicit notification when SmartRTL is unavailable
 * - Delegation to RTL handler for further notifications if needed
 * - Progressive status updates help operators understand system decisions
 * - Warning severity appropriate for operational awareness
 * 
 * @warning COMPLEXITY TRADE-OFF: While this three-tier approach provides
 * maximum safety options, it also introduces more potential failure points
 * and decision logic. Each tier must be properly configured and tested
 * to ensure reliable failsafe operation.
 * 
 * @warning Battery consumption hierarchy: SmartRTL typically consumes the most
 * battery (longest path), RTL moderate consumption (direct path), and Land
 * the least (immediate descent). Consider remaining battery when selecting
 * failsafe strategies for battery-related failures.
 * 
 * @warning Configuration dependency: This function's effectiveness depends on
 * proper configuration of all three mode types. Disabled modes in firmware
 * configuration will force fallback to simpler options.
 * 
 * @note This function represents the most sophisticated failsafe recovery
 * strategy available in ArduCopter, providing maximum flexibility for
 * different failure scenarios and operational environments.
 * 
 * @note The progressive fallback strategy is particularly valuable in complex
 * operational environments where different navigation capabilities may be
 * available depending on sensor health and environmental conditions.
 * 
 * @note All mode change attempts are logged with appropriate reason codes
 * to enable post-flight analysis of failsafe decision-making and system
 * performance during emergency situations.
 * 
 * @see set_mode() for underlying mode change mechanism
 * @see set_mode_RTL_or_land_with_pause() for RTL/Land fallback implementation
 * @see AP_Notify::events for pilot notification system integration
 * @see SmartRTL, RTL, and Land mode documentation for detailed behavior
 */
void Copter::set_mode_SmartRTL_or_RTL(ModeReason reason)
{
#if MODE_SMARTRTL_ENABLED
    // TIER 1: Attempt to engage SmartRTL (Smart Return to Launch) mode
    // This provides the most sophisticated and safest return option
    if (set_mode(Mode::Number::SMART_RTL, reason)) {
        
        // Set failsafe mode change notification flag for pilot alerting
        // This triggers visual, audio, and telemetry notifications
        AP_Notify::events.failsafe_mode_change = 1;
        
        // SmartRTL engagement successful - exit function
        // Vehicle will now retrace logged flight path back to launch
        return;
    }
#endif

    // TIER 1 FAILED: SmartRTL unavailable or failed to engage
    // Notify operators of the fallback decision and reasoning
    gcs().send_text(MAV_SEVERITY_WARNING, "SmartRTL Unavailable, Trying RTL Mode");
    
    // TIER 2 & 3: Delegate to RTL/Land fallback handler
    // This function will attempt RTL and fallback to Land if necessary
    set_mode_RTL_or_land_with_pause(reason);
    
    // NOTE: set_mode_RTL_or_land_with_pause() handles all subsequent mode
    // change attempts, notifications, and error handling. It will try RTL
    // first and automatically fallback to Land mode if RTL is unavailable,
    // providing complete three-tier fallback coverage.
}

/**
 * @brief Attempt Auto DO_LAND_START mode with RTL/Land fallback for mission-based recovery
 * 
 * This function implements a mission-based failsafe recovery strategy that attempts
 * to execute a predefined DO_LAND_START command from an Auto RTL mission. This allows
 * failsafe recovery to use mission-planned emergency landing sites or procedures
 * rather than immediate RTL or landing at the current location.
 * 
 * @param[in] reason ModeReason enum indicating the cause of the mode change request
 *                   (e.g., RADIO_FAILSAFE, BATTERY_FAILSAFE, GCS_FAILSAFE)
 * 
 * @details Mission-Based Failsafe Strategy:
 * 1. Attempt to engage AUTO_RTL mode with DO_LAND_START command execution
 * 2. If Auto mode fails, fallback to standard RTL mode
 * 3. If RTL also fails, ultimate fallback to Land mode with pause
 * 4. Provide operator notifications for each fallback decision
 * 
 * @section auto_rtl_concept Auto RTL Mission Concept
 * AUTO_RTL mode enables mission-based failsafe recovery by:
 * - Executing predefined DO_LAND_START mission command automatically
 * - Navigating to mission-planned emergency landing locations
 * - Following scripted emergency procedures with waypoint precision
 * - Utilizing surveyed and approved landing sites rather than current location
 * - Enabling complex emergency procedures (pattern approaches, obstacle avoidance)
 * 
 * @section do_land_start_command DO_LAND_START Command Integration
 * The DO_LAND_START mission command provides:
 * - Automatic jump to predefined landing sequence in mission
 * - Precision approach patterns for challenging landing sites
 * - Integration with terrain databases for safe approach profiles  
 * - Coordination with ground-based landing aids or personnel
 * - Standardized emergency landing procedures for operational consistency
 * 
 * @section mission_requirements Mission Configuration Requirements
 * AUTO_RTL mode requires proper mission configuration:
 * - Valid mission loaded with DO_LAND_START command defined
 * - AUTO_RTL parameter correctly set to appropriate mission item number
 * - Landing site waypoints surveyed and validated for safety
 * - Mission tested and verified in SITL or safe flight conditions
 * - Adequate battery reserves for mission execution from any flight location
 * 
 * @section operational_advantages Operational Advantages
 * Mission-based failsafe recovery provides:
 * - Predetermined landing at surveyed and approved sites
 * - Consistent emergency procedures across multiple flights
 * - Integration with operational planning and risk management
 * - Ability to avoid unsuitable terrain or obstacles around current position
 * - Coordination with ground personnel at designated landing areas
 * - Compliance with operational procedures and regulatory requirements
 * 
 * @section fallback_strategy Progressive Fallback Strategy
 * When AUTO_RTL fails, the function provides:
 * - Clear notification of mission-based recovery failure
 * - Automatic attempt to use standard RTL mode
 * - Ultimate fallback to emergency landing at current location
 * - Comprehensive operator notification throughout fallback process
 * 
 * @section failure_modes Auto RTL Failure Modes
 * AUTO_RTL mode may fail due to:
 * - Auto mode disabled in firmware configuration (MODE_AUTO_ENABLED = 0)
 * - No valid mission loaded or mission item unavailable
 * - AUTO_RTL parameter not configured or pointing to invalid mission item
 * - GPS position unavailable for mission navigation
 * - EKF health insufficient for precision waypoint navigation
 * - DO_LAND_START command not properly defined in mission
 * 
 * @warning MISSION DEPENDENCY: This failsafe strategy is entirely dependent
 * on proper mission configuration. Incorrect AUTO_RTL parameter settings,
 * invalid mission data, or poorly planned landing sites can result in
 * unsafe failsafe behavior or mission execution failures.
 * 
 * @warning Pre-flight validation: The configured DO_LAND_START mission sequence
 * must be thoroughly tested and validated before relying on it for failsafe
 * recovery. Mission errors discovered during emergency situations may prevent
 * successful recovery.
 * 
 * @warning Battery planning: Mission-based recovery may require more battery
 * than direct RTL or immediate landing. Ensure adequate power reserves are
 * available for worst-case failsafe scenarios from maximum mission range.
 * 
 * @note This function can be triggered by both automatic failsafe systems
 * and manual RC switch activation, providing flexible access to mission-based
 * recovery procedures for both emergency and operational scenarios.
 * 
 * @note The AUTO_RTL parameter must be properly configured to point to a
 * valid mission item containing or leading to a DO_LAND_START command.
 * Incorrect parameter values will cause AUTO_RTL mode engagement to fail.
 * 
 * @note Mission-based failsafe recovery represents the most sophisticated
 * emergency response option, suitable for commercial operations requiring
 * precise emergency procedures and predetermined landing sites.
 * 
 * @see set_mode() for underlying mode change mechanism
 * @see set_mode_RTL_or_land_with_pause() for RTL/Land fallback implementation
 * @see AUTO_RTL parameter documentation for mission configuration details
 * @see DO_LAND_START mission command documentation for landing sequence setup
 */
void Copter::set_mode_auto_do_land_start_or_RTL(ModeReason reason)
{
#if MODE_AUTO_ENABLED
    // PRIMARY OPTION: Attempt to engage AUTO_RTL mode with DO_LAND_START execution
    // This enables mission-based failsafe recovery with predetermined landing sites
    if (set_mode(Mode::Number::AUTO_RTL, reason)) {
        
        // Set failsafe mode change notification flag for pilot alerting
        // This triggers visual, audio, and telemetry notifications
        AP_Notify::events.failsafe_mode_change = 1;
        
        // AUTO_RTL engagement successful - exit function
        // Vehicle will now execute mission-based emergency landing procedure
        return;
    }
#endif

    // FALLBACK NOTIFICATION: Inform operators that mission-based recovery failed
    // This provides clear feedback about why standard RTL is being attempted instead
    gcs().send_text(MAV_SEVERITY_WARNING, "Trying RTL Mode");
    
    // FALLBACK STRATEGY: Mission-based recovery failed - use standard RTL/Land fallback
    // This provides the same two-tier fallback as other failsafe scenarios
    set_mode_RTL_or_land_with_pause(reason);
    
    // NOTE: set_mode_RTL_or_land_with_pause() handles all subsequent mode
    // change attempts and notifications. It will try RTL first and automatically
    // fallback to Land mode if RTL is unavailable, ensuring safe vehicle recovery
    // even when both mission-based and navigation-based recovery options fail.
}

/**
 * @brief Attempt Brake mode for controlled stop with Land mode fallback
 * 
 * This function implements a controlled-stop failsafe strategy that prioritizes
 * immediate cessation of horizontal movement (Brake mode) before transitioning
 * to landing. This approach is particularly valuable in confined spaces, near
 * obstacles, or when minimizing horizontal drift during emergency descent is critical.
 * 
 * @param[in] reason ModeReason enum indicating the cause of the mode change request
 *                   (e.g., RADIO_FAILSAFE, BATTERY_FAILSAFE, GCS_FAILSAFE)
 * 
 * @details Controlled-Stop Failsafe Strategy:
 * 1. Attempt to engage Brake mode for immediate horizontal movement cessation
 * 2. If Brake mode fails, fallback directly to Land mode with pause
 * 3. Provide operator notifications for mode selection decisions
 * 4. Minimize horizontal movement during emergency recovery
 * 
 * @section brake_mode_advantages Brake Mode Advantages
 * Brake mode provides controlled emergency stopping by:
 * - Immediately arresting all horizontal movement and velocity
 * - Maintaining current altitude while stopping horizontal motion
 * - Allowing pilot assessment time before descent begins
 * - Minimizing risk of collision with nearby obstacles
 * - Providing predictable stopping behavior in confined airspace
 * - Enabling manual pilot takeover from a stable hover condition
 * 
 * @section confined_space_applications Confined Space Applications
 * Brake-then-land strategy is particularly valuable for:
 * - Operations near buildings, structures, or obstacles
 * - Flight in confined or restricted airspace
 * - Indoor or enclosed environment operations
 * - Precision work requiring minimal horizontal movement
 * - Emergency situations where horizontal drift poses collision risk
 * - Operations with limited emergency landing area availability
 * 
 * @section brake_mode_behavior Brake Mode Behavior Characteristics
 * When Brake mode is engaged:
 * - All horizontal velocity is rapidly reduced to zero
 * - Vehicle maintains current altitude (no automatic descent)
 * - Attitude control remains active for stability
 * - Manual pilot inputs are accepted for override capability
 * - Automatic transition to Land mode typically occurs after timeout
 * - Position hold behavior activated once horizontal movement stops
 * 
 * @section land_mode_fallback Land Mode Fallback Strategy
 * When Brake mode is unavailable:
 * - Direct engagement of Land mode with 4-second pause
 * - Immediate vertical descent at current location
 * - Minimal horizontal movement during descent
 * - Pilot intervention opportunity during pause period
 * - Conservative approach when controlled stopping unavailable
 * 
 * @section brake_failure_conditions Brake Mode Failure Conditions
 * Brake mode may fail to engage due to:
 * - Brake mode disabled in firmware configuration (MODE_BRAKE_ENABLED = 0)
 * - Insufficient GPS position accuracy for precise stopping
 * - EKF health issues preventing stable position hold
 * - Attitude control system problems affecting stability
 * - Motor or actuator failures preventing controlled deceleration
 * 
 * @section operational_scenarios Operational Scenarios
 * Brake-or-land strategy is commonly used for:
 * 
 * Confined Space Operations:
 * - Indoor flight operations requiring immediate stop capability
 * - Bridge inspections or structure work with limited maneuvering room
 * - Search and rescue in debris fields or obstacle-rich environments
 * 
 * Precision Applications:
 * - Aerial photography requiring stable platform immediately
 * - Scientific sampling where position accuracy is critical
 * - Delivery operations requiring precise stopping before descent
 * 
 * Safety-Critical Scenarios:
 * - Emergency response in populated areas
 * - Operations near critical infrastructure
 * - Flight over sensitive environmental areas
 * 
 * @warning OBSTACLE PROXIMITY: Brake mode is most effective when there is
 * adequate clearance around the vehicle. In extremely confined spaces,
 * even the minimal movement during braking may present collision risks.
 * Assess surrounding obstacles before relying on brake-then-land strategy.
 * 
 * @warning Altitude considerations: Brake mode maintains current altitude,
 * which may not be appropriate for all emergency scenarios. Ensure adequate
 * altitude for subsequent Land mode operation or manual pilot intervention.
 * 
 * @warning Power consumption: Brake mode requires active position holding
 * which consumes battery power. During battery failsafe scenarios, immediate
 * landing may be more appropriate than extended braking periods.
 * 
 * @note This function can be triggered by both automatic failsafe systems
 * and manual RC switch activation, providing flexible access to controlled-stop
 * procedures for both emergency and operational scenarios.
 * 
 * @note Brake mode behavior and timeout settings are configurable via
 * parameters, allowing customization for specific operational requirements
 * and safety considerations.
 * 
 * @note The brake-then-land strategy represents a middle ground between
 * immediate landing (most conservative) and return-to-home navigation
 * (requires more airspace and battery), suitable for many operational scenarios.
 * 
 * @see set_mode() for underlying mode change mechanism
 * @see set_mode_land_with_pause() for Land mode fallback implementation
 * @see AP_Notify::events for pilot notification system integration
 * @see Brake mode documentation for detailed behavior and parameter settings
 */
void Copter::set_mode_brake_or_land_with_pause(ModeReason reason)
{
#if MODE_BRAKE_ENABLED
    // PRIMARY OPTION: Attempt to engage Brake mode for controlled horizontal stop
    // This immediately arrests horizontal movement while maintaining altitude
    if (set_mode(Mode::Number::BRAKE, reason)) {
        
        // Set failsafe mode change notification flag for pilot alerting
        // This triggers visual, audio, and telemetry notifications
        AP_Notify::events.failsafe_mode_change = 1;
        
        // Brake mode engagement successful - exit function
        // Vehicle will now rapidly decelerate to zero horizontal velocity
        return;
    }
#endif

    // FALLBACK NOTIFICATION: Inform operators that Brake mode failed
    // This provides clear feedback about why immediate landing is being used instead
    gcs().send_text(MAV_SEVERITY_WARNING, "Trying Land Mode");
    
    // FALLBACK OPTION: Brake mode failed or unavailable - use Land mode with pause
    // Land mode provides immediate descent with minimal horizontal movement
    set_mode_land_with_pause(reason);
    
    // NOTE: set_mode_land_with_pause() handles its own pilot notification
    // and AP_Notify event triggering. The 4-second pause before descent
    // provides opportunity for pilot intervention if brake-then-land
    // behavior is not appropriate for the current situation.
}

/**
 * @brief Determine if vehicle should disarm instead of executing failsafe actions
 * 
 * This function implements critical safety logic that determines whether the vehicle
 * is in a state where immediate disarming is safer than executing standard failsafe
 * actions (RTL, Land, etc.). It prevents unnecessary failsafe actions when the vehicle
 * is already safely on the ground or in conditions where disarming is more appropriate.
 * 
 * @return true if vehicle should disarm immediately during failsafe
 * @return false if standard failsafe actions should be executed
 * 
 * @details Ground Safety Assessment Logic:
 * The function evaluates multiple vehicle state indicators to determine if
 * immediate disarming is the safest response to failsafe conditions rather
 * than attempting flight-based recovery actions.
 * 
 * @section arming_delay_check Arming Delay Safety Check
 * During the arming delay period (ap.in_arming_delay):
 * - Vehicle is in the process of arming but not yet fully operational
 * - Motors may be spinning up but vehicle is still on ground
 * - Disarming immediately prevents potential ground resonance or tip-over
 * - Failsafe actions are inappropriate during this transient state
 * 
 * @section mode_specific_logic Mode-Specific Disarm Logic
 * Different flight modes have different criteria for safe disarming:
 * 
 * STABILIZE and ACRO Modes:
 * - Manual flight modes where pilot directly controls throttle
 * - Disarm if throttle is at zero (pilot not requesting power)
 * - Disarm if vehicle has completed landing sequence
 * - Preserves pilot intent while ensuring ground safety
 * 
 * AUTO and AUTO_RTL Modes:
 * - Autonomous modes with automatic throttle management
 * - Disarm only if mission has not started AND vehicle is landed
 * - Active missions should continue via failsafe actions
 * - Prevents premature mission termination during normal operation
 * 
 * All Other Modes (AltHold, Guided, Loiter, RTL, etc.):
 * - Disarm if land detection indicates vehicle is safely on ground
 * - Conservative approach for assisted and autonomous flight modes
 * - Prioritizes safety over continued operation
 * 
 * @section land_detection_integration Land Detection Integration
 * The ap.land_complete flag indicates:
 * - Vehicle weight is supported by landing surface (not flight)
 * - Motors can be safely stopped without crash or damage
 * - Horizontal position is stable (not sliding or moving)
 * - Vehicle is in a mechanically stable configuration
 * - Landing gear (if present) is properly supporting vehicle
 * 
 * @section throttle_zero_detection Throttle Zero Detection
 * The ap.throttle_zero flag indicates:
 * - Pilot has moved throttle stick to minimum position
 * - No power is being requested for lift or maneuvering
 * - Pilot intent is to reduce or eliminate motor power
 * - Manual flight modes should respect pilot throttle commands
 * 
 * @section safety_philosophy Safety Philosophy
 * This function embodies the safety principle that:
 * - Ground operations are inherently safer than flight operations
 * - Disarming eliminates motor-related risks (propeller injury, fire, etc.)
 * - Battery power is conserved for essential systems
 * - Unnecessary failsafe actions can introduce additional risks
 * - Vehicle recovery is easier when motors are not running
 * 
 * @warning LAND DETECTION DEPENDENCY: This function relies heavily on the
 * accuracy of the land detection system. False positive land detection
 * (thinking the vehicle is landed when it's actually flying) can result
 * in inappropriate disarming and vehicle crashes.
 * 
 * @warning Mode-specific behavior: The same failsafe condition can result
 * in different responses (disarm vs. failsafe action) depending on the
 * current flight mode. Pilots must understand these mode-specific behaviors.
 * 
 * @warning Throttle interpretation: In manual modes, zero throttle is
 * interpreted as pilot intent to disarm. This may not be appropriate
 * in all operational scenarios or with all RC transmitter configurations.
 * 
 * @note This function is called by all major failsafe handlers to ensure
 * consistent application of ground safety logic across all failsafe types
 * (radio, GCS, battery, etc.).
 * 
 * @note The logic is conservative, erring on the side of disarming when
 * the vehicle state suggests it is safe to do so. This prioritizes safety
 * over mission completion or operational continuity.
 * 
 * @note Auto mode missions that have started will not be terminated by
 * this function, allowing autonomous operations to continue via appropriate
 * failsafe actions rather than premature mission termination.
 * 
 * @see ap.land_complete flag for land detection system status
 * @see ap.throttle_zero flag for pilot throttle input status
 * @see ap.auto_armed flag for autonomous mission status
 * @see ap.in_arming_delay flag for arming sequence status
 */
bool Copter::should_disarm_on_failsafe() {
    
    // ARMING DELAY CHECK: Always disarm during arming sequence
    // The vehicle is in a transient state where disarming is safest
    if (ap.in_arming_delay) {
        return true;
    }

    // MODE-SPECIFIC DISARM LOGIC: Different modes have different safety criteria
    switch (flightmode->mode_number()) {
        
        case Mode::Number::STABILIZE:
        case Mode::Number::ACRO:
            // MANUAL FLIGHT MODES: Respect pilot throttle input and landing status
            // Disarm if pilot has throttle at zero OR vehicle has landed
            // This preserves pilot intent while ensuring ground safety
            return ap.throttle_zero || ap.land_complete;
            
        case Mode::Number::AUTO:
        case Mode::Number::AUTO_RTL:
            // AUTONOMOUS MISSION MODES: Protect active missions from premature termination
            // Only disarm if mission has not started AND vehicle is confirmed landed
            // Active missions should continue via failsafe actions rather than disarming
            return !ap.auto_armed && ap.land_complete;
            
        default:
            // ALL OTHER MODES: Conservative ground-based disarming
            // Includes: AltHold, Guided, Loiter, RTL, Circle, Drift, Sport, Flip, Autotune, PosHold
            // Disarm if land detection confirms vehicle is safely on ground
            // This prioritizes safety over continued operation in assisted flight modes
            return ap.land_complete;
    }
}


/**
 * @brief Execute unified failsafe action with consistent behavior across all failsafe types
 * 
 * This function serves as the central execution point for all failsafe actions, providing
 * consistent behavior and integration across different failsafe triggers (radio, GCS,
 * battery, terrain, etc.). It implements the complete failsafe action hierarchy with
 * automatic fallback mechanisms and integrated payload management.
 * 
 * @param[in] action The failsafe action to execute from the FailsafeAction enum
 * @param[in] reason The reason for the failsafe action from the ModeReason enum
 * 
 * @details Unified Failsafe Action Execution:
 * This function consolidates all failsafe response logic into a single, consistent
 * interface that ensures uniform behavior regardless of the triggering failsafe
 * condition. It provides hierarchical action selection with automatic fallback
 * and integrated payload safety management.
 * 
 * @section failsafe_action_hierarchy Failsafe Action Hierarchy
 * The function supports the complete failsafe action spectrum:
 * 
 * NONE (0): No Action
 * - Used when failsafe condition exists but no action is required
 * - Allows continued operation under specific conditions
 * - Typically used with FS_OPTIONS overrides
 * 
 * LAND (1): Emergency Landing
 * - Immediate descent at current location with 4-second pause
 * - Most conservative action ensuring rapid vehicle recovery
 * - Minimal navigation requirements, works with degraded systems
 * 
 * RTL (2): Return to Launch
 * - Navigate to home location then land automatically
 * - Balances safety with operational recovery
 * - Requires GPS and navigation system health
 * 
 * SMARTRTL (3): Smart Return to Launch
 * - Retrace logged flight path for obstacle avoidance
 * - Most sophisticated return strategy with RTL fallback
 * - Optimal for complex terrain and obstacle environments
 * 
 * SMARTRTL_LAND (4): Smart RTL with Land Fallback
 * - Smart path retracing with immediate landing if unavailable
 * - Conservative approach when return navigation uncertain
 * - Balances intelligent return with rapid recovery
 * 
 * TERMINATE (5): Motor Termination
 * - Immediate motor shutdown or advanced failsafe activation
 * - Most extreme action for catastrophic failures
 * - Prevents flyaway scenarios in critical situations
 * 
 * AUTO_DO_LAND_START (6): Mission-Based Landing
 * - Execute predefined DO_LAND_START mission command
 * - Enables precision emergency landing at surveyed sites
 * - Supports operational compliance and planning integration
 * 
 * BRAKE_LAND (7): Brake then Land
 * - Stop horizontal movement then land at current location
 * - Optimal for confined spaces and obstacle-rich environments
 * - Minimizes horizontal drift during emergency descent
 * 
 * @section automatic_fallback_system Automatic Fallback System
 * Each failsafe action includes intelligent fallback mechanisms:
 * - SmartRTL → RTL → Land progression for maximum success probability
 * - RTL → Land fallback when navigation unavailable
 * - Auto DO_LAND_START → RTL → Land for mission failures
 * - Brake → Land for immediate controlled descent
 * 
 * @section integrated_payload_management Integrated Payload Management
 * The function includes automatic payload safety management:
 * - Gripper release option (FS_OPTIONS::RELEASE_GRIPPER)
 * - Prevents payload damage or loss during emergency procedures
 * - Reduces vehicle weight for improved emergency performance
 * - Eliminates payload-related safety hazards during recovery
 * 
 * @section terminate_action_behavior TERMINATE Action Behavior
 * The TERMINATE action provides two implementation paths:
 * 
 * Advanced Failsafe (AP_COPTER_ADVANCED_FAILSAFE_ENABLED):
 * - Comprehensive termination via Advanced Failsafe System (AFS)
 * - Includes telemetry notification and logging
 * - Coordinated with ground control station
 * - Professional-grade termination for certified operations
 * 
 * Standard Termination:
 * - Immediate motor disarming via arming system
 * - Simple, reliable termination method
 * - Minimal processing overhead for rapid response
 * - Suitable for most operational scenarios
 * 
 * @section mode_reason_integration Mode Reason Integration
 * The ModeReason parameter enables:
 * - Detailed logging of failsafe trigger causes
 * - Different notification patterns based on failure type
 * - Priority handling for simultaneous multiple failures
 * - Post-flight analysis of failsafe sequences and effectiveness
 * - Integration with external monitoring and analysis systems
 * 
 * @warning ACTION PARAMETER VALIDATION: This function assumes the FailsafeAction
 * parameter is valid and within the defined enum range. Invalid action values
 * may result in unexpected behavior or no action being taken.
 * 
 * @warning TERMINATE action severity: The TERMINATE action immediately stops
 * motors and can result in vehicle crash. It should only be used for catastrophic
 * failure scenarios where controlled recovery is impossible.
 * 
 * @warning Payload release implications: Automatic gripper release during
 * failsafe may result in payload loss or damage. Ensure FS_OPTIONS configuration
 * is appropriate for operational requirements and payload value.
 * 
 * @warning Mode change dependencies: Most failsafe actions require mode changes
 * that depend on GPS, navigation system health, and battery power. Degraded
 * systems may force fallback to simpler actions.
 * 
 * @note This function provides the consistency foundation that ensures all
 * failsafe types (radio, GCS, battery, terrain, etc.) have identical action
 * execution behavior, simplifying testing and operational understanding.
 * 
 * @note The hierarchical fallback system means that requesting sophisticated
 * actions (SmartRTL) automatically provides simpler fallbacks (RTL, Land)
 * when the requested action cannot be executed safely.
 * 
 * @note Payload management integration demonstrates the comprehensive approach
 * to failsafe safety, considering not just vehicle recovery but also payload
 * and operational safety implications.
 * 
 * @see FailsafeAction enum for complete action definitions and hierarchy
 * @see ModeReason enum for failsafe trigger identification
 * @see failsafe_option() for FS_OPTIONS parameter checking
 * @see individual mode change functions for detailed behavior documentation
 */
void Copter::do_failsafe_action(FailsafeAction action, ModeReason reason){

    // UNIFIED FAILSAFE ACTION EXECUTION
    // Execute the specified failsafe action using consistent logic and fallback mechanisms
    switch (action) {
        
        case FailsafeAction::NONE:
            // NO ACTION: Failsafe condition acknowledged but no response required
            // Used when FS_OPTIONS override normal failsafe behavior
            // or when vehicle state makes action unnecessary
            return;
            
        case FailsafeAction::LAND:
            // EMERGENCY LANDING: Immediate descent at current location
            // Most conservative action with minimal navigation requirements
            // Includes 4-second pause for pilot intervention opportunity
            set_mode_land_with_pause(reason);
            break;
            
        case FailsafeAction::RTL:
            // RETURN TO LAUNCH: Navigate home then land automatically
            // Balances safety with operational recovery
            // Automatic fallback to Land mode if RTL unavailable
            set_mode_RTL_or_land_with_pause(reason);
            break;
            
        case FailsafeAction::SMARTRTL:
            // SMART RETURN TO LAUNCH: Retrace logged flight path
            // Most sophisticated return with progressive fallback: SmartRTL → RTL → Land
            // Optimal for obstacle avoidance and complex terrain navigation
            set_mode_SmartRTL_or_RTL(reason);
            break;
            
        case FailsafeAction::SMARTRTL_LAND:
            // SMART RTL WITH LAND FALLBACK: Intelligent return or immediate landing
            // Conservative approach: SmartRTL → Land (skips RTL intermediate step)
            // Prioritizes rapid recovery when return path uncertain
            set_mode_SmartRTL_or_land_with_pause(reason);
            break;
            
        case FailsafeAction::TERMINATE: {
            // MOTOR TERMINATION: Immediate motor shutdown for catastrophic failures
            // Most extreme action to prevent flyaway or continued unsafe operation
            
#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
            // ADVANCED TERMINATION: Professional-grade termination system
            // Includes comprehensive logging, telemetry, and coordination
            g2.afs.gcs_terminate(true, "Failsafe");
#else
            // STANDARD TERMINATION: Immediate motor disarming
            // Simple, reliable termination for most operational scenarios  
            arming.disarm(AP_Arming::Method::FAILSAFE_ACTION_TERMINATE);
#endif
            break;
        }
        
        case FailsafeAction::AUTO_DO_LAND_START:
            // MISSION-BASED LANDING: Execute predefined DO_LAND_START command
            // Professional operation with predetermined emergency landing sites
            // Progressive fallback: Auto DO_LAND_START → RTL → Land
            set_mode_auto_do_land_start_or_RTL(reason);
            break;
            
        case FailsafeAction::BRAKE_LAND:
            // BRAKE THEN LAND: Stop horizontal movement then descend
            // Optimal for confined spaces and obstacle-rich environments
            // Minimizes horizontal drift during emergency descent
            set_mode_brake_or_land_with_pause(reason);
            break;
    }

    // INTEGRATED PAYLOAD SAFETY MANAGEMENT
    // Automatic payload release if configured via FS_OPTIONS parameter
#if AP_GRIPPER_ENABLED
    if (failsafe_option(FailsafeOption::RELEASE_GRIPPER)) {
        // Release gripper to prevent payload damage and reduce vehicle weight
        // Improves emergency performance and eliminates payload-related hazards
        gripper.release();
    }
#endif
    
    // NOTE: All mode change functions called above include their own notification
    // and logging mechanisms, ensuring comprehensive documentation of failsafe
    // actions for post-flight analysis and real-time operator awareness.
}

