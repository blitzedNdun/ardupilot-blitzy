/**
 * @file GCS_MAVLink_Tracker.cpp
 * @brief MAVLink communication implementation for ArduPilot AntennaTracker
 * 
 * @details This file implements the MAVLink protocol interface for the AntennaTracker 
 *          autopilot, providing bidirectional communication with ground control stations,
 *          target tracking capabilities, and servo control functions. The implementation
 *          handles vehicle status reporting, command processing, target acquisition,
 *          and safety validation for antenna tracking operations.
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp
 */

#include "GCS_MAVLink_Tracker.h"
#include "Tracker.h"

/**
 * @brief Return the MAVLink frame type identifier for AntennaTracker
 * 
 * @details This function provides the vehicle type identification for MAVLink 
 *          communication, allowing ground control stations and other systems
 *          to identify this vehicle as an antenna tracker. This identification
 *          is critical for proper protocol handling and UI display.
 * 
 * @return MAV_TYPE_ANTENNA_TRACKER Fixed frame type for antenna tracking systems
 * 
 * @note This function is called frequently during telemetry transmission
 * @see MAVLink common message set specification for vehicle type definitions
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:4-7
 */
MAV_TYPE GCS_Tracker::frame_type() const
{
    return MAV_TYPE_ANTENNA_TRACKER;
}

/**
 * @brief Calculate and return the MAVLink base mode flags for current system state
 * 
 * @details This function computes the standard MAVLink base mode flags based on the
 *          current tracker mode and safety state. The base mode provides generic
 *          MAVLink ground stations with standardized information about vehicle
 *          capabilities and current operational state, enabling basic status
 *          display and mode-appropriate command sets.
 * 
 * @return uint8_t Bitmask of MAV_MODE_FLAG values representing current system state
 * 
 * @note The custom_mode field provides more precise ArduPilot-specific mode information
 * @warning Mode flag interpretation varies between different MAVLink implementations
 * 
 * **Mode Flag Mapping:**
 * - MANUAL: Enables MAV_MODE_FLAG_MANUAL_INPUT_ENABLED
 * - STOP: No additional flags (passive state)
 * - SCAN/SERVOTEST/AUTO/GUIDED: Enables guided and stabilize flags
 * - INITIALISING: No additional flags (boot state)
 * 
 * **Safety State Logic:**
 * - Armed if safety switch not disarmed AND not initialising AND soft-armed
 * - Safety switch state takes precedence over software arming state
 * - Initialising mode prevents arming regardless of other conditions
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:34-76
 */
uint8_t GCS_MAVLINK_Tracker::base_mode() const
{
    uint8_t _base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
    
    // Map tracker-specific modes to standard MAVLink base mode flags
    // Note: Base mode flags provide limited information for ArduPilot systems
    // The custom_mode field contains the precise ArduPilot mode information
    // that ground stations should use for detailed mode-specific functionality
    switch (tracker.mode->number()) {
    case Mode::Number::MANUAL:
        // Manual mode allows direct pilot control of servo outputs
        _base_mode |= MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;
        break;

    case Mode::Number::STOP:
        // Stop mode holds current position - no additional flags needed
        break;

    case Mode::Number::SCAN:
    case Mode::Number::SERVOTEST:
    case Mode::Number::AUTO:
    case Mode::Number::GUIDED:
        // Autonomous modes with guidance and stabilization capabilities
        _base_mode |= MAV_MODE_FLAG_GUIDED_ENABLED |
            MAV_MODE_FLAG_STABILIZE_ENABLED;
        // Note: MAV_MODE_FLAG_AUTO_ENABLED is not used as it implies
        // autonomous goal generation, which ArduPilot does not perform
        break;

    case Mode::Number::INITIALISING:
        // Initialization mode - system not ready for normal operation
        break;
    }

    // Determine armed state based on safety switch and software arming status
    // Safety validation prevents accidental servo movement during setup
    if (hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED &&
        tracker.mode != &tracker.mode_initialising &&
        hal.util->get_soft_armed()) {
        _base_mode |= MAV_MODE_FLAG_SAFETY_ARMED;
    }

    return _base_mode;
}

/**
 * @brief Return the ArduPilot-specific custom mode number
 * 
 * @details Provides the precise tracker mode number for MAVLink communication.
 *          This custom mode field contains the definitive mode information that
 *          ground control stations should use for mode-specific functionality,
 *          UI display, and command validation. Unlike base_mode flags, this
 *          value directly maps to ArduPilot's internal mode enumeration.
 * 
 * @return uint32_t Current tracker mode number from Mode::Number enumeration
 * 
 * @note This is the primary mode identifier used by ArduPilot ground stations
 * @see Mode::Number enumeration for complete mode definitions
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:78-81
 */
uint32_t GCS_Tracker::custom_mode() const
{
    return (uint32_t)tracker.mode->number();
}

/**
 * @brief Determine and return the current vehicle system status
 * 
 * @details This function maps the tracker's operational state to standard
 *          MAVLink system status codes. The status provides ground control
 *          stations with information about system readiness and current
 *          operational phase, enabling appropriate UI indicators and
 *          command filtering.
 * 
 * @return MAV_STATE System status code indicating operational readiness
 *         - MAV_STATE_CALIBRATING: System is initializing and not ready
 *         - MAV_STATE_ACTIVE: System is operational and ready for commands
 * 
 * @note Initializing mode indicates system startup and prevents normal operation
 * @warning Commands may be rejected during calibration state
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:83-89
 */
MAV_STATE GCS_MAVLINK_Tracker::vehicle_system_status() const
{
    if (tracker.mode == &tracker.mode_initialising) {
        return MAV_STATE_CALIBRATING;
    }
    return MAV_STATE_ACTIVE;
}

/**
 * @brief Transmit navigation controller status telemetry to ground control station
 * 
 * @details This function sends real-time navigation controller output data via
 *          MAVLink NAV_CONTROLLER_OUTPUT message. The telemetry provides ground
 *          control stations with current tracking performance data including
 *          bearing, pitch angles, distance to target, and altitude difference.
 *          This information is essential for monitoring tracking accuracy and
 *          diagnosing pointing performance issues.
 * 
 * @note Called periodically based on telemetry stream configuration (typically 1-10Hz)
 * @warning Distance is clamped to UINT16_MAX (65535m) to prevent overflow
 * 
 * **Telemetry Data Transmitted:**
 * - nav_roll: Not used (set to 0) - trackers don't roll
 * - nav_pitch: Current pitch angle in degrees to track target
 * - nav_bearing: Bearing angle in degrees to target (transmitted twice)  
 * - target_bearing: Same as nav_bearing for antenna trackers
 * - wp_dist: Distance to target in meters (clamped to prevent overflow)
 * - alt_error: Altitude difference using configured altitude source
 * - aspd_error: Not used (set to 0) - trackers don't have airspeed
 * - xtrack_error: Not used (set to 0) - trackers don't follow waypoint paths
 * 
 * **Altitude Source Selection:**
 * - ALT_SOURCE_BARO: Uses barometric altitude difference
 * - Other sources: Uses GPS altitude difference
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:91-106
 */
void GCS_MAVLINK_Tracker::send_nav_controller_output() const
{
    // Select altitude difference source based on configuration
    // Barometric altitude provides better short-term stability
    // GPS altitude provides absolute reference but may have noise
	float alt_diff = (tracker.g.alt_source == ALT_SOURCE_BARO) ? 
                     tracker.nav_status.alt_difference_baro : 
                     tracker.nav_status.alt_difference_gps;

    // Transmit navigation controller telemetry with current tracking status
    mavlink_msg_nav_controller_output_send(
        chan,
        0,                                                    // nav_roll (unused for trackers)
        tracker.nav_status.pitch,                            // nav_pitch - pitch angle to target
        tracker.nav_status.bearing,                          // nav_bearing - bearing to target
        tracker.nav_status.bearing,                          // target_bearing - same as nav_bearing
        MIN(tracker.nav_status.distance, UINT16_MAX),       // wp_dist - distance clamped to prevent overflow
        alt_diff,                                            // alt_error - altitude difference to target
        0,                                                   // aspd_error (unused for trackers)
        0);                                                  // xtrack_error (unused for trackers)
}

/**
 * @brief Process SET_ATTITUDE_TARGET MAVLink command with comprehensive safety validation
 * 
 * @details This function handles attitude target commands from external systems,
 *          performing extensive safety validation before accepting attitude setpoints.
 *          The validation ensures that only appropriate attitude commands are
 *          processed and that the tracker remains in a safe operational state.
 *          Commands are only accepted in GUIDED mode to prevent interference
 *          with other autonomous operations.
 * 
 * @param[in] msg MAVLink message containing attitude target command
 * 
 * @warning Commands are silently rejected if validation fails - no error response sent
 * @note Only processes commands when tracker is in GUIDED mode for safety
 * 
 * **Safety Validation Sequence:**
 * 1. Mode validation - must be in GUIDED mode
 * 2. Roll rate validation - must be zero (trackers don't roll)
 * 3. Type mask validation - ensures appropriate control authority
 * 4. Throttle validation - must be ignored (trackers don't have throttle)
 * 5. Attitude vs rate control validation
 * 6. Control axis validation - at least one axis must be controlled
 * 
 * **Type Mask Bit Definitions:**
 * - Bit 0: Ignore body roll rate (must be set)
 * - Bit 2: Ignore body yaw rate (determines rate vs angle control)
 * - Bit 3: Ignore body pitch rate 
 * - Bit 4: Ignore body yaw rate
 * - Bit 6: Ignore throttle (must be set)
 * - Bit 7: Ignore attitude (rejected - continuous motion not supported)
 * 
 * **Command Rejection Conditions:**
 * - Not in GUIDED mode
 * - Non-zero roll rate specified
 * - Roll rate not marked as ignored
 * - Throttle not marked as ignored  
 * - Attitude marked as ignored (continuous motion)
 * - Both pitch and yaw rates marked as ignored
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:108-144
 */
void GCS_MAVLINK_Tracker::handle_set_attitude_target(const mavlink_message_t &msg)
{
    // Decode the attitude target command packet
    mavlink_set_attitude_target_t packet;
    mavlink_msg_set_attitude_target_decode(&msg, &packet);

    // Safety Check 1: Only accept attitude commands in GUIDED mode
    // This prevents interference with other autonomous modes and ensures
    // the operator has explicitly enabled external control
    if (tracker.mode != &tracker.mode_guided) {
        return;
    }

    // Safety Check 2: Validate roll rate is zero
    // Antenna trackers do not have roll capability - reject non-zero roll commands
    if (!is_zero(packet.body_roll_rate)) {
        return;
    }
    
    // Safety Check 3: Verify roll rate is marked as ignored in type mask
    // Type mask bit 0 should be set to indicate roll rate is not used
    if (!(packet.type_mask & (1<<0))) {
        // Roll rate not marked as ignored - reject command
        return;
    }
    
    // Safety Check 4: Verify throttle is marked as ignored
    // Antenna trackers do not have throttle control - type mask bit 6 must be set
    if (!(packet.type_mask & (1<<6))) {
        // Throttle not marked as ignored - reject command
        return;
    }
    
    // Safety Check 5: Reject commands that ignore attitude entirely
    // Type mask bit 7 set means ignore attitude - we don't support continuous motion
    if (packet.type_mask & (1<<7)) {
        // Continuous motion not supported - reject command
        return;
    }
    
    // Safety Check 6: Ensure at least one control axis is active
    // Both pitch rate (bit 3) and yaw rate (bit 4) ignored means no control possible
    if ((packet.type_mask & (1<<3)) && (packet.type_mask&(1<<4))) {
        // No control axes available - reject command
        return;
    }

    // Determine control mode: yaw rate vs yaw angle control
    // Type mask bit 2 controls whether yaw rate is used
    const bool use_yaw_rate = !(packet.type_mask & (1<<2));

    // Execute validated attitude command through guided mode handler
    // Quaternion attitude setpoint with optional yaw rate control
    tracker.mode_guided.set_angle(
        Quaternion(packet.q[0],packet.q[1],packet.q[2],packet.q[3]),
        use_yaw_rate,
        packet.body_yaw_rate);
}

/**
 * @brief Transmit PID controller tuning telemetry for pitch and yaw axes
 * 
 * @details This function sends real-time PID controller performance data to
 *          ground control stations for tuning and analysis purposes. The
 *          telemetry includes target/actual values and individual PID component
 *          contributions (P, I, D, FF) for both pitch and yaw control loops.
 *          Transmission is controlled by parameter mask settings and available
 *          bandwidth to prevent communication saturation.
 * 
 * @note Called periodically when PID telemetry is enabled via gcs_pid_mask parameter
 * @warning Bandwidth-limited - stops transmission if insufficient space available
 * 
 * **PID Telemetry Data Transmitted:**
 * - target: Desired setpoint value
 * - actual: Current measured value  
 * - FF: Feed-forward component contribution
 * - P: Proportional component contribution
 * - I: Integral component contribution
 * - D: Derivative component contribution
 * - slew_rate: Rate limiting information
 * - Dmod: Modified derivative term
 * 
 * **Transmission Control:**
 * - Pitch PID: Enabled when gcs_pid_mask bit 0 is set
 * - Yaw PID: Enabled when gcs_pid_mask bit 1 is set
 * - Bandwidth: Stops transmission if insufficient payload space
 * 
 * **Usage for Tuning:**
 * - Monitor tracking performance and controller response
 * - Analyze PID component contributions for optimization
 * - Detect oscillations, overshoot, and steady-state errors
 * - Validate feed-forward effectiveness and derivative filtering
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:189-228
 */
void GCS_MAVLINK_Tracker::send_pid_tuning()
{
    const Parameters &g = tracker.g;

    // Transmit Pitch PID telemetry if enabled in parameter mask
    if (g.gcs_pid_mask & 1) {
        const AP_PIDInfo *pid_info = &g.pidPitch2Srv.get_pid_info();
        mavlink_msg_pid_tuning_send(chan, PID_TUNING_PITCH,
                                    pid_info->target,      // Desired pitch servo output
                                    pid_info->actual,      // Current pitch position
                                    pid_info->FF,          // Feed-forward contribution
                                    pid_info->P,           // Proportional term
                                    pid_info->I,           // Integral term
                                    pid_info->D,           // Derivative term
                                    pid_info->slew_rate,   // Rate limiting applied
                                    pid_info->Dmod);       // Modified derivative
        
        // Check bandwidth availability before sending more telemetry
        if (!HAVE_PAYLOAD_SPACE(chan, PID_TUNING)) {
            return;
        }
    }

    // Transmit Yaw PID telemetry if enabled in parameter mask  
    if (g.gcs_pid_mask & 2) {
        const AP_PIDInfo *pid_info = &g.pidYaw2Srv.get_pid_info();
        mavlink_msg_pid_tuning_send(chan, PID_TUNING_YAW,
                                    pid_info->target,      // Desired yaw servo output
                                    pid_info->actual,      // Current yaw position
                                    pid_info->FF,          // Feed-forward contribution
                                    pid_info->P,           // Proportional term
                                    pid_info->I,           // Integral term
                                    pid_info->D,           // Derivative term
                                    pid_info->slew_rate,   // Rate limiting applied
                                    pid_info->Dmod);       // Modified derivative
        
        // Final bandwidth check to prevent communication overflow
        if (!HAVE_PAYLOAD_SPACE(chan, PID_TUNING)) {
            return;
        }
    }
}

/**
 * @brief Process received MAVLink packets with target filtering and message routing
 * 
 * @details This function intercepts and processes specific MAVlink messages required
 *          for target tracking functionality. It implements target system filtering
 *          to focus tracking on a specific vehicle and extracts position and
 *          pressure data for antenna pointing calculations. The function acts as
 *          a message filter and router, handling tracking-specific messages while
 *          delegating other messages to the base MAVLink handler.
 * 
 * @param[in] status MAVLink reception status information
 * @param[in] msg Received MAVLink message to process
 * 
 * @note This function is called for every received MAVLink packet
 * @warning Target filtering may cause messages from other systems to be ignored
 * 
 * **Message Processing Flow:**
 * 1. Target system filtering based on sysid_target parameter
 * 2. Message type identification and routing
 * 3. Specific message decoding and data extraction
 * 4. Tracker state update with new target information
 * 5. Delegation to base class for standard message processing
 * 
 * **Processed Message Types:**
 * - HEARTBEAT: Target identification and stream request initiation
 * - GLOBAL_POSITION_INT: Target position updates for tracking calculations  
 * - SCALED_PRESSURE: Barometric data for altitude tracking
 * 
 * **Target Filtering Logic:**
 * - If sysid_target is 0: Process messages from any system
 * - If sysid_target is set: Only process messages from matching system ID
 * - Non-matching messages are passed to base handler without processing
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:267-301
 */
void GCS_MAVLINK_Tracker::packetReceived(const mavlink_status_t &status,
                                         const mavlink_message_t &msg)
{
    // Target system filtering for focused tracking operation
    // If a specific target system ID is configured, only process messages
    // from that system to avoid interference from multiple vehicles
    if ((tracker.g.sysid_target != 0) && (tracker.g.sysid_target != msg.sysid)) {
        // Message not from target system - delegate to base handler
        GCS_MAVLINK::packetReceived(status, msg);
        return;
    }

    // Route tracking-specific messages for specialized processing
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT:
    {
        // Process heartbeat for target identification and stream requests
        // This enables automatic target locking and telemetry configuration
        mavlink_check_target(msg);
        break;
    }

    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
    {
        // Extract global position data for antenna pointing calculations
        // Position updates are critical for accurate target tracking
        mavlink_global_position_int_t packet;
        mavlink_msg_global_position_int_decode(&msg, &packet);
        tracker.tracking_update_position(packet);
        break;
    }
    
    case MAVLINK_MSG_ID_SCALED_PRESSURE:
    {
        // Extract barometric pressure data for altitude calculations
        // Pressure data improves altitude tracking accuracy and stability
        mavlink_scaled_pressure_t packet;
        mavlink_msg_scaled_pressure_decode(&msg, &packet);
        tracker.tracking_update_pressure(packet);
        break;
    }
    }
    
    // Delegate all messages to base handler for standard MAVLink processing
    // This ensures normal telemetry, commands, and protocol functions continue
    GCS_MAVLINK::packetReceived(status, msg);
}

/**
 * @brief Handle message transmission requests with tracker-specific filtering
 * 
 * @details This function manages the transmission of telemetry messages, providing
 *          tracker-specific handling for certain message types while delegating
 *          standard messages to the base MAVLink implementation. Wind messages
 *          are filtered out as they are not applicable to antenna tracker systems.
 * 
 * @param[in] id Message type identifier from ap_message enumeration
 * 
 * @return bool True if message was handled successfully, false if transmission failed
 * 
 * @note Wind messages are not applicable to antenna trackers and are suppressed
 * @see ap_message enumeration for complete message type list
 * 
 * **Message Handling:**
 * - MSG_WIND: Suppressed (not applicable to stationary antenna trackers)
 * - All others: Delegated to base MAVLink transmission handler
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:339-350
 */
bool GCS_MAVLINK_Tracker::try_send_message(enum ap_message id)
{
    switch(id) {
    case MSG_WIND: 
        // Wind messages not applicable to antenna trackers - suppress transmission
        return true;
    default:
        // Delegate all other messages to base MAVLink handler
        return GCS_MAVLINK::try_send_message(id);
    }
    return true;
}

/**
 * @brief Automatic target acquisition and telemetry stream configuration
 * 
 * @details This function implements automatic target locking functionality by
 *          analyzing heartbeat messages from potential tracking targets. When
 *          an appropriate vehicle is detected, the tracker locks onto that
 *          system ID and automatically requests position and pressure telemetry
 *          streams. This enables plug-and-play operation without manual
 *          configuration of target system parameters.
 * 
 * @param[in] msg MAVLink heartbeat message from potential target vehicle
 * 
 * @warning Only locks onto first suitable target - subsequent targets ignored
 * @note Telemetry stream requests sent on all communication channels
 * 
 * **Target Selection Criteria:**
 * - Target not already locked (target_set flag)
 * - Vehicle type suitable for tracking (excludes trackers, GCS, controllers, gimbals)
 * - First qualifying vehicle becomes the locked target
 * 
 * **Automatic Configuration Actions:**
 * 1. Set sysid_target parameter to lock onto specific vehicle
 * 2. Request GLOBAL_POSITION_INT stream for position tracking
 * 3. Request SCALED_PRESSURE stream for altitude data
 * 4. Set target_set flag to prevent further target changes
 * 
 * **Excluded Vehicle Types:**
 * - MAV_TYPE_ANTENNA_TRACKER: Other antenna trackers
 * - MAV_TYPE_GCS: Ground control stations  
 * - MAV_TYPE_ONBOARD_CONTROLLER: Companion computers
 * - MAV_TYPE_GIMBAL: Camera gimbals
 * 
 * **Post-Lock Behavior:**
 * - Position updates received via packetReceived() filtering
 * - Pressure updates integrated for altitude tracking
 * - Target system ID filtering ensures focused tracking
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:352-381
 */
void GCS_MAVLINK_Tracker::mavlink_check_target(const mavlink_message_t &msg)
{
    // Prevent target changes once a target has been acquired
    // This ensures stable tracking and prevents switching between vehicles
    if (tracker.target_set) {
        return;
    }

    // Decode heartbeat message to extract vehicle type information
    mavlink_heartbeat_t packet;
    mavlink_msg_heartbeat_decode(&msg, &packet);

    // Filter out inappropriate vehicle types that should not be tracked
    // Only actual vehicles (planes, copters, rovers, etc.) are suitable targets
    if ((packet.type == MAV_TYPE_ANTENNA_TRACKER) ||       // Other antenna trackers
        (packet.type == MAV_TYPE_GCS) ||                   // Ground control stations
        (packet.type == MAV_TYPE_ONBOARD_CONTROLLER) ||    // Companion computers
        (packet.type == MAV_TYPE_GIMBAL)) {                // Camera gimbals
        return;
    }

    // Lock target system ID if not already configured
    // This parameter setting persists and focuses all tracking on this vehicle
    if (tracker.g.sysid_target == 0) {
        tracker.g.sysid_target.set(msg.sysid);
    }

    // Request essential telemetry streams from the target vehicle
    // These streams provide the position and altitude data needed for tracking
    // Note: Stream requests are sent on all channels but success is not guaranteed
    tracker.gcs().request_datastream_position(msg.sysid, msg.compid);    // Position updates
    tracker.gcs().request_datastream_airpressure(msg.sysid, msg.compid); // Pressure/altitude data

    // Mark target as acquired to prevent further target changes
    // This ensures stable tracking and consistent telemetry filtering
    tracker.target_set = true;
}

/**
 * @brief Handle barometer calibration command with altitude reference reset
 * 
 * @details This function processes barometer calibration commands, delegating
 *          the core calibration to the base MAVLink handler while implementing
 *          tracker-specific altitude reference reset functionality. When
 *          calibration is successful, the altitude difference tracking is
 *          reset to establish a new baseline for target altitude calculations.
 * 
 * @param[in] msg MAVLink message containing calibration command parameters
 * 
 * @return MAV_RESULT Command execution result
 *         - MAV_RESULT_ACCEPTED: Calibration completed successfully
 *         - Other values: Delegated from base handler (invalid params, etc.)
 * 
 * @note Altitude calibration reset occurs on next barometer update cycle
 * @warning Altitude difference tracking will be reset after successful calibration
 * 
 * **Calibration Process:**
 * 1. Delegate calibration execution to base MAVLink handler
 * 2. If calibration successful, flag altitude reference reset
 * 3. Next barometer update will zero the altitude difference baseline
 * 
 * **Safety Considerations:**
 * - Calibration should be performed with tracker in known position
 * - Altitude reference reset affects tracking accuracy until target reacquired
 * - Ground operators should be aware of temporary altitude offset changes
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:419-427
 */
MAV_RESULT GCS_MAVLINK_Tracker::_handle_command_preflight_calibration_baro(const mavlink_message_t &msg)
{
    // Delegate barometer calibration to base implementation
    MAV_RESULT ret = GCS_MAVLINK::_handle_command_preflight_calibration_baro(msg);
    
    // If calibration was successful, reset altitude difference tracking
    if (ret == MAV_RESULT_ACCEPTED) {
        // Flag altitude calibration reset for next barometer update
        // This establishes a new altitude reference baseline for tracking
        tracker.nav_status.need_altitude_calibration = true;
    }
    return ret;
}

/**
 * @brief Process servo arm/disarm commands with parameter validation
 * 
 * @details This function handles MAVLink arm/disarm commands specific to
 *          antenna tracker servo control. The function validates command
 *          parameters and executes the appropriate servo control action,
 *          providing safety through explicit parameter checking and
 *          clear command acknowledgment responses.
 * 
 * @param[in] packet MAVLink command packet containing arm/disarm parameters
 * 
 * @return MAV_RESULT Command execution result
 *         - MAV_RESULT_ACCEPTED: Command executed successfully
 *         - MAV_RESULT_UNSUPPORTED: Invalid parameter value
 * 
 * @warning Servo arming enables physical movement - ensure safe positioning
 * @note Parameter validation prevents accidental or invalid state changes
 * 
 * **Command Parameter Validation:**
 * - param1 = 1.0: Arm servos (enable movement)
 * - param1 = 0.0: Disarm servos (disable movement)
 * - Other values: Rejected as unsupported
 * 
 * **Safety Features:**
 * - Explicit parameter value checking prevents invalid states
 * - Clear success/failure response for ground control station feedback
 * - Physical servo control separated from command validation logic
 * 
 * **Operational Considerations:**
 * - Armed servos will respond to tracking commands and mode changes  
 * - Disarmed servos provide safety during maintenance and setup
 * - Servo state affects all movement modes (manual, auto, guided)
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:429-440
 */
MAV_RESULT GCS_MAVLINK_Tracker::handle_command_component_arm_disarm(const mavlink_command_int_t &packet)
{
    // Validate and execute arm command (param1 = 1.0)
    if (is_equal(packet.param1,1.0f)) {
        tracker.arm_servos();
        return MAV_RESULT_ACCEPTED;
    }
    
    // Validate and execute disarm command (param1 = 0.0)  
    if (is_zero(packet.param1))  {
        tracker.disarm_servos();
        return MAV_RESULT_ACCEPTED;
    }
    
    // Reject invalid parameter values
    return MAV_RESULT_UNSUPPORTED;
}

/**
 * @brief Process MAVLink integer parameter commands with tracker-specific handling
 * 
 * @details This function dispatches and processes MAVLink commands that use
 *          integer parameters, providing tracker-specific implementations for
 *          servo control and mission management while delegating unrecognized
 *          commands to the base MAVLink handler. Each command includes safety
 *          validation and appropriate mode transitions for safe operation.
 * 
 * @param[in] packet MAVLink command packet with integer parameters
 * @param[in] msg Original MAVLink message for context and routing
 * 
 * @return MAV_RESULT Command execution result
 *         - MAV_RESULT_ACCEPTED: Command executed successfully
 *         - MAV_RESULT_FAILED: Command execution failed
 *         - Other values: Delegated from base handler
 * 
 * @note Mode transitions are automatic for servo and mission commands
 * @warning Servo commands will override current tracking operation
 * 
 * **Supported Commands:**
 * 
 * **MAV_CMD_DO_SET_SERVO:**
 * - Forces tracker into SERVOTEST mode for direct servo control
 * - param1: Servo channel number to control
 * - param2: PWM output value (typically 1000-2000µs)
 * - Enables manual servo positioning for testing and calibration
 * - Overrides automatic tracking until mode change
 * 
 * **MAV_CMD_MISSION_START:**
 * - Transitions tracker to AUTO mode for autonomous operation
 * - Typically sent by MAVProxy/mavutil ground control software
 * - Enables automatic tracking based on configured parameters
 * - Requires valid home position and target acquisition
 * 
 * **Safety and Validation:**
 * - Servo commands validated through mode_servotest.set_servo()
 * - Mode transitions use appropriate ModeReason for logging
 * - Failed servo operations return explicit failure status
 * - Unknown commands delegated to base handler for standard processing
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:490-510
 */
MAV_RESULT GCS_MAVLINK_Tracker::handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg)
{
    switch(packet.command) {

    case MAV_CMD_DO_SET_SERVO:
        // Transition to servo test mode for direct servo control
        // This mode allows manual positioning of servos for testing and calibration
        tracker.set_mode(tracker.mode_servotest, ModeReason::SERVOTEST);

        // Validate and execute servo positioning command
        // param1: servo channel, param2: PWM output value
        if (!tracker.mode_servotest.set_servo(packet.param1, packet.param2)) {
            return MAV_RESULT_FAILED;
        }
        return MAV_RESULT_ACCEPTED;

    case MAV_CMD_MISSION_START:
        // Transition to autonomous tracking mode
        // This command is typically sent by MAVProxy/mavutil when "auto" is entered
        tracker.set_mode(tracker.mode_auto, ModeReason::GCS_COMMAND);
        return MAV_RESULT_ACCEPTED;

    default:
        // Delegate unrecognized commands to base MAVLink handler
        // This ensures standard MAVLink commands continue to function
        return GCS_MAVLINK::handle_command_int_packet(packet, msg);
    }
}

/**
 * @brief Central MAVLink message dispatcher for tracker-specific message handling
 * 
 * @details This function serves as the primary message router for MAVLink messages
 *          requiring tracker-specific processing. It identifies message types and
 *          dispatches them to appropriate specialized handlers while ensuring
 *          all messages are also processed by the base MAVLink implementation
 *          for standard protocol functionality.
 * 
 * @param[in] msg MAVLink message to process and route
 * 
 * @note All messages are delegated to base handler after tracker-specific processing
 * @warning Message processing order affects behavior - tracker handlers run first
 * 
 * **Message Routing Table:**
 * 
 * **SET_ATTITUDE_TARGET:** External attitude control commands
 * - Processed by handle_set_attitude_target()
 * - Enables companion computer or GCS attitude control
 * - Requires GUIDED mode and extensive safety validation
 * 
 * **MISSION_WRITE_PARTIAL_LIST:** Mission upload initiation (conditional)
 * - Processed by handle_message_mission_write_partial_list()
 * - Handles MAVProxy 'wp sethome' command sequences
 * - Only compiled if AP_TRACKER_SET_HOME_VIA_MISSION_UPLOAD_ENABLED
 * 
 * **MISSION_ITEM:** Individual waypoint/home position data (conditional)
 * - Processed by handle_message_mission_item() 
 * - Receives and validates home position updates
 * - Only compiled if AP_TRACKER_SET_HOME_VIA_MISSION_UPLOAD_ENABLED
 * 
 * **MANUAL_CONTROL:** Direct manual tracking control
 * - Processed by handle_message_manual_control()
 * - Enables joystick or manual control input for tracking
 * - Provides direct servo control bypass of autonomous tracking
 * 
 * **GLOBAL_POSITION_INT:** Target position updates for tracking
 * - Processed by handle_message_global_position_int()
 * - Updates tracker target position for antenna pointing
 * - Critical for accurate target following
 * 
 * **SCALED_PRESSURE:** Barometric pressure data for altitude tracking  
 * - Processed by handle_message_scaled_pressure()
 * - Provides altitude information for 3D target tracking
 * - Supplements GPS altitude with barometric data
 * 
 * **Processing Flow:**
 * 1. Message type identification via msgid field
 * 2. Dispatch to tracker-specific handler function
 * 3. Specialized processing for tracker functionality
 * 4. Delegation to base MAVLink handler for standard protocol processing
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:524-557
 */
void GCS_MAVLINK_Tracker::handle_message(const mavlink_message_t &msg)
{
    switch (msg.msgid) {

    case MAVLINK_MSG_ID_SET_ATTITUDE_TARGET:
        // External attitude control command processing
        handle_set_attitude_target(msg);
        break;

#if AP_TRACKER_SET_HOME_VIA_MISSION_UPLOAD_ENABLED
    case MAVLINK_MSG_ID_MISSION_WRITE_PARTIAL_LIST:
        // Mission upload initiation - typically from MAVProxy 'wp sethome'
        handle_message_mission_write_partial_list(msg);
        break;

    case MAVLINK_MSG_ID_MISSION_ITEM:
        // Individual mission item - used for home position updates
        handle_message_mission_item(msg);
        break;
#endif

    case MAVLINK_MSG_ID_MANUAL_CONTROL:
        // Direct manual control input for tracking override
        handle_message_manual_control(msg);
        break;

    case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
        // Target vehicle position updates for tracking calculations
        handle_message_global_position_int(msg);
        break;

    case MAVLINK_MSG_ID_SCALED_PRESSURE:
        // Barometric pressure data for altitude tracking
        handle_message_scaled_pressure(msg);
        break;
    }

    // Delegate all messages to base MAVLink handler for standard processing
    // This ensures normal protocol functions (parameters, logging, etc.) continue
    GCS_MAVLINK::handle_message(msg);
}


#if AP_TRACKER_SET_HOME_VIA_MISSION_UPLOAD_ENABLED
/**
 * @brief Handle mission upload initiation for home position updates
 * 
 * @details This function processes the initial phase of mission upload operations,
 *          specifically designed to handle home position updates via MAVProxy's
 *          'wp sethome' command. When a mission upload starts at waypoint index 0,
 *          it indicates a home position update request, triggering the waypoint
 *          reception state machine and requesting the new home position data.
 * 
 * @param[in] msg MAVLink message containing mission write partial list parameters
 * 
 * @note Only compiled when AP_TRACKER_SET_HOME_VIA_MISSION_UPLOAD_ENABLED is defined
 * @warning Sets waypoint_receiving state that affects subsequent mission message handling
 * 
 * **Mission Upload Protocol Flow:**
 * 1. Ground station sends MISSION_WRITE_PARTIAL_LIST to initiate upload
 * 2. If start_index is 0, this indicates home position update
 * 3. Tracker sets waypoint_receiving flag to enable mission item reception
 * 4. Tracker requests the mission item data via MSG_NEXT_MISSION_REQUEST_WAYPOINTS
 * 5. Ground station responds with MISSION_ITEM containing new home position
 * 
 * **Home Position Update Logic:**
 * - start_index == 0: Home position update requested
 * - Other indices: Ignored (trackers don't support multi-waypoint missions)
 * - waypoint_receiving flag enables subsequent MISSION_ITEM processing
 * 
 * **Integration with MAVProxy:**
 * - MAVProxy 'wp sethome lat lon alt' triggers this message sequence
 * - Enables remote home position updates without physical access
 * - Supports GPS coordinate and altitude specification
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:586-597
 */
void GCS_MAVLINK_Tracker::handle_message_mission_write_partial_list(const mavlink_message_t &msg)
{
        // Decode mission write partial list message
        mavlink_mission_write_partial_list_t packet;
        mavlink_msg_mission_write_partial_list_decode(&msg, &packet);
        
        // Check if this is a home position update (waypoint index 0)
        if (packet.start_index == 0)
        {
            // Enable waypoint reception for home position update
            waypoint_receiving = true;
            
            // Request the home position data from ground station
            send_message(MSG_NEXT_MISSION_REQUEST_WAYPOINTS);
        }
}

/**
 * @brief Process mission item messages for home position updates with coordinate frame conversion
 * 
 * @details This function handles individual MISSION_ITEM messages containing new home
 *          position data. It performs comprehensive coordinate frame conversion from
 *          various MAVLink coordinate systems to ArduPilot's internal Location format,
 *          validates the mission upload state, and updates the tracker's home position.
 *          The function supports multiple coordinate reference frames and provides
 *          detailed error handling with appropriate acknowledgment responses.
 * 
 * @param[in] msg MAVLink message containing mission item data
 * 
 * @note Only processes sequence 0 (home position) - other waypoints ignored
 * @warning Requires waypoint_receiving flag to be set by prior MISSION_WRITE_PARTIAL_LIST
 * 
 * **Supported Coordinate Frames:**
 * 
 * **MAV_FRAME_MISSION/MAV_FRAME_GLOBAL:**
 * - Absolute GPS coordinates with MSL altitude
 * - x: Latitude in decimal degrees → lat in 1e7 format
 * - y: Longitude in decimal degrees → lng in 1e7 format  
 * - z: Altitude in meters → alt in centimeters (MSL reference)
 * 
 * **MAV_FRAME_LOCAL_NED:** (North-East-Down relative to current home)
 * - x: North offset in meters → converted to latitude difference
 * - y: East offset in meters → converted to longitude difference
 * - z: Down offset in meters → converted to altitude (sign inverted)
 * - Uses spherical earth approximation with latitude cosine correction
 * 
 * **MAV_FRAME_LOCAL:** (Local coordinate system relative to home)
 * - Similar to LOCAL_NED but with different altitude sign convention
 * - x: North offset → latitude conversion
 * - y: East offset → longitude conversion  
 * - z: Up offset in meters → altitude above home
 * 
 * **MAV_FRAME_GLOBAL_RELATIVE_ALT:**
 * - Absolute GPS coordinates with relative altitude
 * - x: Latitude in decimal degrees → lat in 1e7 format
 * - y: Longitude in decimal degrees → lng in 1e7 format
 * - z: Altitude relative to home → alt above home reference
 * 
 * **Validation and Safety Checks:**
 * 1. Coordinate frame support validation
 * 2. Mission upload state verification (waypoint_receiving flag)
 * 3. Sequence number validation (must be 0 for home position)
 * 4. Home position setting validation through tracker.set_home()
 * 
 * **Error Handling:**
 * - MAV_MISSION_UNSUPPORTED_FRAME: Unsupported coordinate frame
 * - MAV_MISSION_ERROR: Invalid upload state or home setting failure
 * - MAV_MISSION_ACCEPTED: Successful home position update
 * 
 * **Protocol Completion:**
 * - Sends MISSION_ACK with result code to ground station
 * - Clears waypoint_receiving flag on successful home update
 * - Provides status message for operator feedback
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:610-695
 */
void GCS_MAVLINK_Tracker::handle_message_mission_item(const mavlink_message_t &msg)
{
        mavlink_mission_item_t packet;
        MAV_MISSION_RESULT result = MAV_MISSION_ACCEPTED;

        // Decode mission item message containing position data
        mavlink_msg_mission_item_decode(&msg, &packet);

        Location tell_command;

        // Convert coordinates from MAVLink frame to ArduPilot Location format
        // Each frame requires different conversion algorithms and reference systems
        switch (packet.frame)
        {
        case MAV_FRAME_MISSION:
        case MAV_FRAME_GLOBAL:
        {
            // Absolute GPS coordinates with mean sea level altitude
            tell_command = Location{
                int32_t(1.0e7f*packet.x), // Latitude: degrees → 1e7 format
                int32_t(1.0e7f*packet.y), // Longitude: degrees → 1e7 format
                int32_t(packet.z*1.0e2f), // Altitude: meters → centimeters MSL
                Location::AltFrame::ABSOLUTE
            };
            break;
        }

#ifdef MAV_FRAME_LOCAL_NED
        case MAV_FRAME_LOCAL_NED:  // North-East-Down relative to home position
        {
            // Convert local NED coordinates to global GPS coordinates
            // Uses spherical earth approximation with latitude cosine correction
            tell_command = Location{
                int32_t(1.0e7f*degrees(packet.x/(RADIUS_OF_EARTH*cosf(radians(home.lat/1.0e7f)))) + home.lat),
                int32_t(1.0e7f*degrees(packet.y/RADIUS_OF_EARTH) + home.lng),
                int32_t(-packet.z*1.0e2f), // NED Down → Up conversion (sign inversion)
                Location::AltFrame::ABOVE_HOME
            };
            break;
        }
#endif

#ifdef MAV_FRAME_LOCAL
        case MAV_FRAME_LOCAL:  // Local coordinate system relative to home position
        {
            // Convert local coordinates to global GPS coordinates
            // Similar to NED but with different altitude sign convention
            tell_command = {
                int32_t(1.0e7f*degrees(packet.x/(RADIUS_OF_EARTH*cosf(radians(home.lat/1.0e7f)))) + home.lat),
                int32_t(1.0e7f*degrees(packet.y/RADIUS_OF_EARTH) + home.lng),
                int32_t(packet.z*1.0e2f), // Local Up coordinate (no sign inversion)
                Location::AltFrame::ABOVE_HOME
            };
            break;
        }
#endif

        case MAV_FRAME_GLOBAL_RELATIVE_ALT:  // Absolute lat/lng with relative altitude
        {
            // GPS coordinates with altitude relative to home position
            tell_command = {
                int32_t(1.0e7f * packet.x), // Latitude: degrees → 1e7 format
                int32_t(1.0e7f * packet.y), // Longitude: degrees → 1e7 format
                int32_t(packet.z * 1.0e2f), // Altitude: meters → centimeters above home
                Location::AltFrame::ABOVE_HOME
            };
            break;
        }

        default:
            // Unsupported coordinate frame - reject mission item
            result = MAV_MISSION_UNSUPPORTED_FRAME;
            break;
        }

        // Exit early if coordinate frame conversion failed
        if (result != MAV_MISSION_ACCEPTED) goto mission_failed;

        // Validate mission upload state - must be actively receiving waypoints
        if (!waypoint_receiving) {
            result = MAV_MISSION_ERROR;
            goto mission_failed;
        }

        // Process home position update (sequence 0 only)
        if (packet.seq == 0) {
            // Attempt to set new home position with validation
            if (!tracker.set_home(tell_command, false)) {
                result = MAV_MISSION_ERROR;
                goto mission_failed;
            }
            
            // Notify operator of successful home position update
            send_text(MAV_SEVERITY_INFO,"New HOME received");
            
            // Clear waypoint reception state - mission upload complete
            waypoint_receiving = false;
        }

mission_failed:
        // Send mission acknowledgment with result status
        // This completes the mission upload protocol sequence
        mavlink_msg_mission_ack_send(
            chan,
            msg.sysid,        // Target system ID
            msg.compid,       // Target component ID  
            result,           // Mission result code
            MAV_MISSION_TYPE_MISSION); // Mission type identifier
}
#endif

/**
 * @brief Process manual control input for direct tracking override
 * 
 * @details This function handles MANUAL_CONTROL messages that provide direct
 *          joystick or manual input for antenna tracker control. The manual
 *          control input can override automatic tracking and provide direct
 *          servo positioning, enabling manual pointing and testing capabilities.
 * 
 * @param[in] msg MAVLink message containing manual control data
 * 
 * @note Manual control input is processed regardless of current flight mode
 * @warning Manual input may override automatic tracking operations
 * 
 * **Manual Control Parameters:**
 * - x: Roll/azimuth control input (joystick X-axis)
 * - y: Pitch control input (joystick Y-axis)  
 * - z: Throttle input (not applicable to trackers)
 * - r: Yaw rate input (joystick twist/rudder)
 * - buttons: Button state bitmask for auxiliary functions
 * 
 * **Integration with Tracking System:**
 * - Input processed through tracker.tracking_manual_control()
 * - Manual input can supplement or override autonomous tracking
 * - Provides operator control during target acquisition or setup
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:739-744
 */
void GCS_MAVLINK_Tracker::handle_message_manual_control(const mavlink_message_t &msg)
{
        // Decode manual control input data
        mavlink_manual_control_t packet;
        mavlink_msg_manual_control_decode(&msg, &packet);
        
        // Process manual control input through tracking system
        tracker.tracking_manual_control(packet);
}

/**
 * @brief Process target vehicle position updates for tracking calculations
 * 
 * @details This function handles GLOBAL_POSITION_INT messages containing target
 *          vehicle position data. The position information is critical for
 *          antenna pointing calculations and enables accurate target tracking.
 *          Position updates are integrated into the tracking system's navigation
 *          algorithms to maintain accurate antenna pointing.
 * 
 * @param[in] msg MAVLink message containing global position data
 * 
 * @note Position updates drive the core tracking functionality
 * @warning Stale position data will degrade tracking accuracy
 * 
 * **Position Data Elements:**
 * - time_boot_ms: System uptime when position was measured
 * - lat: Latitude in 1e7 degrees (GPS coordinates)
 * - lon: Longitude in 1e7 degrees (GPS coordinates)
 * - alt: Altitude in millimeters above MSL
 * - relative_alt: Altitude above home position in millimeters
 * - vx, vy, vz: Velocity components in cm/s (North, East, Down)
 * - hdg: Vehicle heading in centidegrees
 * 
 * **Tracking Integration:**
 * - Position data processed through tracker.tracking_update_position()
 * - Updates antenna pointing calculations in real-time
 * - Integrates with velocity data for predictive tracking
 * - Combines with pressure data for accurate 3D positioning
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:746-752
 */
void GCS_MAVLINK_Tracker::handle_message_global_position_int(const mavlink_message_t &msg)
{
        // Decode global position message
        mavlink_global_position_int_t packet;
        mavlink_msg_global_position_int_decode(&msg, &packet);
        
        // Update tracking system with new target position
        tracker.tracking_update_position(packet);
}

/**
 * @brief Process barometric pressure data for altitude tracking enhancement
 * 
 * @details This function handles SCALED_PRESSURE messages containing barometric
 *          pressure and temperature data from the target vehicle. This information
 *          supplements GPS altitude data and provides improved altitude tracking
 *          accuracy, especially important for precise 3D antenna pointing.
 * 
 * @param[in] msg MAVLink message containing scaled pressure data
 * 
 * @note Pressure data improves altitude tracking accuracy over GPS alone
 * @warning Pressure altitude affected by weather conditions and calibration
 * 
 * **Pressure Data Elements:**
 * - time_boot_ms: System uptime when measurement was taken
 * - press_abs: Absolute pressure in hectopascals (hPa)
 * - press_diff: Differential pressure for airspeed (not used in tracking)
 * - temperature: Temperature in centidegrees Celsius
 * - temperature_press_diff: Differential pressure temperature (airspeed sensor)
 * 
 * **Tracking Integration:**
 * - Pressure data processed through tracker.tracking_update_pressure()
 * - Provides barometric altitude reference for tracking calculations
 * - Supplements GPS altitude with higher resolution short-term data
 * - Enables altitude difference calculations for tracking accuracy
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:754-760
 */
void GCS_MAVLINK_Tracker::handle_message_scaled_pressure(const mavlink_message_t &msg)
{
        // Decode scaled pressure message
        mavlink_scaled_pressure_t packet;
        mavlink_msg_scaled_pressure_decode(&msg, &packet);
        
        // Update tracking system with barometric data
        tracker.tracking_update_pressure(packet);
}

/**
 * @brief Transmit tracker position telemetry with stationary/mobile detection
 * 
 * @details This function sends the tracker's current position via GLOBAL_POSITION_INT
 *          message, with behavior dependent on the tracker's mobility configuration.
 *          For stationary trackers, it reports the fixed position with zero velocity
 *          and current heading. For mobile trackers, it delegates to the base
 *          implementation which may include motion data and GPS-based positioning.
 * 
 * @note Called periodically as part of standard telemetry streams
 * @warning Stationary flag affects position reporting behavior significantly
 * 
 * **Stationary Tracker Telemetry:**
 * - Uses configured current_loc position (typically manually set)
 * - Reports zero velocity in all axes (stationary assumption)
 * - Includes current heading from AHRS system for antenna orientation
 * - Altitude reported as absolute (millimeters above MSL)  
 * - Home altitude set to 0 (not applicable for stationary trackers)
 * 
 * **Mobile Tracker Telemetry:**
 * - Delegates to base GCS_MAVLINK implementation
 * - May include GPS-based position updates and motion data
 * - Supports tracking antenna installations on moving platforms
 * 
 * **Telemetry Data Fields:**
 * - time_boot_ms: System uptime timestamp
 * - lat: Tracker latitude in 1e7 degrees
 * - lon: Tracker longitude in 1e7 degrees
 * - alt: Tracker altitude in millimeters above MSL
 * - relative_alt: Altitude above home (0 for stationary trackers)
 * - vx, vy, vz: Velocity components (0 for stationary trackers)
 * - hdg: Current heading from AHRS in centidegrees
 * 
 * **Use Cases:**
 * - Ground control station mapping display
 * - Relative position calculations for multi-tracker setups  
 * - Antenna orientation and pointing verification
 * - System health monitoring and diagnostics
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:762-782
 */
void GCS_MAVLINK_Tracker::send_global_position_int()
{
    // Check tracker mobility configuration
    if (!tracker.stationary) {
        // Mobile tracker - use base implementation with GPS tracking
        GCS_MAVLINK::send_global_position_int();
        return;
    }

    // Stationary tracker - send fixed position with current heading
    mavlink_msg_global_position_int_send(
        chan,
        AP_HAL::millis(),             // System uptime timestamp
        tracker.current_loc.lat,      // Latitude in 1e7 degrees
        tracker.current_loc.lng,      // Longitude in 1e7 degrees
        tracker.current_loc.alt,      // Altitude in millimeters above MSL
        0,                            // Relative altitude (0 for stationary)
        0,                            // North velocity cm/s (stationary)
        0,                            // East velocity cm/s (stationary)
        0,                            // Down velocity cm/s (stationary)
        tracker.ahrs.yaw_sensor);     // Current heading in centidegrees
}

/**
 * @brief Transmit available flight mode information with mode enumeration
 * 
 * @details This function implements the MAVLink available modes protocol by
 *          transmitting information about a specific flight mode based on the
 *          requested index. It provides ground control stations with complete
 *          mode information including names, numbers, and capabilities for
 *          proper mode selection UI and validation.
 * 
 * @param[in] index Mode index to transmit (1-based indexing)
 * 
 * @return uint8_t Total number of available modes for enumeration completion
 * 
 * @note Index parameter uses 1-based numbering as per MAVLink protocol
 * @warning Invalid index values are handled gracefully but return mode count
 * 
 * **Available Tracker Modes:**
 * 1. MANUAL: Direct manual control of servo outputs
 * 2. STOP: Hold current position, no movement
 * 3. SCAN: Automated scanning pattern operation
 * 4. GUIDED: External control via MAVLink commands
 * 5. SERVOTEST: Individual servo testing and calibration
 * 6. AUTO: Autonomous target tracking operation
 * 7. INITIALISING: System startup and calibration mode
 * 
 * **MAVLink Protocol Compliance:**
 * - Uses MAV_STANDARD_MODE_NON_STANDARD for ArduPilot-specific modes
 * - Provides mode count for enumeration completion
 * - Includes mode number for direct mode change commands
 * - Transmits human-readable mode names for UI display
 * 
 * **Ground Station Integration:**
 * - Enables mode selection dropdown population
 * - Supports mode change validation and feedback
 * - Provides mode-specific UI customization data
 * - Facilitates automated testing and scripting
 * 
 * **Index Validation:**
 * - Converts 1-based index to 0-based array access
 * - Bounds checking prevents array overflow
 * - Invalid indices return total mode count without transmission
 * 
 * Source: AntennaTracker/GCS_MAVLink_Tracker.cpp:784-827
 */
uint8_t GCS_MAVLINK_Tracker::send_available_mode(uint8_t index) const
{
    // Define array of all available tracker modes
    const Mode* modes[] {
        &tracker.mode_manual,       // Direct manual servo control
        &tracker.mode_stop,         // Hold current position
        &tracker.mode_scan,         // Automated scanning pattern
        &tracker.mode_guided,       // External MAVLink control
        &tracker.mode_servotest,    // Individual servo testing
        &tracker.mode_auto,         // Autonomous target tracking
        &tracker.mode_initialising, // System startup mode
    };

    const uint8_t mode_count = ARRAY_SIZE(modes);

    // Convert 1-based index to 0-based array index
    const uint8_t index_zero = index - 1;
    
    // Validate index bounds to prevent array overflow
    if (index_zero >= mode_count) {
        // Invalid index - return mode count without transmission
        return mode_count;
    }

    // Extract mode information from mode object
    const char* name = modes[index_zero]->name();
    const uint8_t mode_number = (uint8_t)modes[index_zero]->number();

    // Transmit mode information via MAVLink available modes message
    mavlink_msg_available_modes_send(
        chan,
        mode_count,                                        // Total available modes
        index,                                            // Current mode index (1-based)
        MAV_STANDARD_MODE::MAV_STANDARD_MODE_NON_STANDARD, // ArduPilot custom modes
        mode_number,                                      // Mode number for commands
        0,                                                // Mode properties bitmask
        name                                              // Human-readable mode name
    );

    return mode_count;
}
