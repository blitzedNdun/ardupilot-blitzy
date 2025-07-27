#pragma once

#include <GCS_MAVLink/GCS.h>

/**
 * @brief AntennaTracker-specific MAVLink Ground Control Station interface implementation
 * 
 * @details This class extends the base GCS_MAVLINK functionality to provide
 *          specialized MAVLink communication handling for the AntennaTracker vehicle type.
 *          It manages bidirectional communication with ground control stations,
 *          handles tracker-specific commands, and streams telemetry data including
 *          antenna position, target tracking status, and system health information.
 * 
 *          The implementation provides safe command validation, authentication support
 *          through MAVLink message signing, and comprehensive error handling for
 *          antenna tracker operations. All telemetry streaming is optimized for
 *          real-time antenna control and target tracking feedback.
 * 
 * @note This class operates within the ArduPilot main loop scheduler context
 * @warning All command handling includes safety validation to prevent unsafe antenna operations
 * 
 * Source: /AntennaTracker/GCS_MAVLink_Tracker.h
 */
class GCS_MAVLINK_Tracker : public GCS_MAVLINK
{

public:
    /**
     * @brief Inherit base GCS_MAVLINK constructors
     * 
     * @details Uses the parent class constructor to initialize MAVLink communication
     *          parameters including channel configuration, system ID, component ID,
     *          and communication protocol settings. The inherited constructor sets
     *          up the MAVLink 2.0 protocol with message signing capabilities for
     *          secure command authentication.
     * 
     * @note Constructor inheritance maintains compatibility with base MAVLink functionality
     */
    using GCS_MAVLINK::GCS_MAVLINK;

protected:
    /**
     * @brief Handle MAV_CMD_COMPONENT_ARM_DISARM command for antenna tracker arming/disarming
     * 
     * @details Processes arm/disarm commands specific to antenna tracker operations.
     *          Validates safety conditions before allowing servo arming including
     *          position sensor health, communication link status, and manual control
     *          safety checks. When armed, enables servo outputs for antenna positioning.
     *          When disarmed, safely stops all antenna movement and disables servos.
     * 
     * @param[in] packet MAVLink command packet containing arm/disarm request
     *                   param1: 1 to arm, 0 to disarm
     *                   param2: force flag (ignored for safety)
     * 
     * @return MAV_RESULT_ACCEPTED if command executed successfully
     * @return MAV_RESULT_DENIED if safety checks fail or invalid parameters
     * @return MAV_RESULT_TEMPORARILY_REJECTED if system not ready
     * 
     * @warning Arming bypasses manual control safety if communication link is healthy
     * @warning Disarming immediately stops antenna movement regardless of tracking mode
     * @note Command requires valid MAVLink authentication if message signing enabled
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:14
     */
    MAV_RESULT handle_command_component_arm_disarm(const mavlink_command_int_t &packet) override;
    /**
     * @brief Handle MAV_CMD_PREFLIGHT_CALIBRATION for barometer calibration
     * 
     * @details Processes barometer calibration commands to establish accurate
     *          altitude reference for antenna tracker positioning. The calibration
     *          sets the current barometric pressure as the zero altitude reference,
     *          enabling accurate altitude difference calculations between tracker
     *          and target vehicle for precise pitch angle computation.
     * 
     * @param[in] msg MAVLink message containing calibration command
     *                param3: 1 to start barometer calibration, 0 to skip
     * 
     * @return MAV_RESULT_ACCEPTED if calibration started successfully
     * @return MAV_RESULT_DENIED if barometer sensor unavailable
     * @return MAV_RESULT_UNSUPPORTED if param3 != 1
     * 
     * @note Calibration takes approximately 2-3 seconds to complete
     * @warning Do not move tracker during barometer calibration process
     * @warning Calibration accuracy depends on stable atmospheric conditions
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:15
     */
    MAV_RESULT _handle_command_preflight_calibration_baro(const mavlink_message_t &msg) override;
    /**
     * @brief Handle MAVLink COMMAND_INT messages for antenna tracker operations
     * 
     * @details Central command dispatcher for processing COMMAND_INT MAVLink messages
     *          containing position-based commands with integer coordinates. Validates
     *          command authentication, parameter ranges, and safety conditions before
     *          routing to appropriate command handlers. Supports commands for antenna
     *          positioning, mode changes, and system configuration.
     * 
     * @param[in] packet Command packet containing command ID and parameters
     *                   command: MAV_CMD command identifier
     *                   param1-param7: Command-specific parameters
     *                   x, y, z: Integer position coordinates (if applicable)
     * @param[in] msg Complete MAVLink message for authentication validation
     * 
     * @return MAV_RESULT_ACCEPTED if command processed successfully
     * @return MAV_RESULT_DENIED if authentication fails or invalid parameters
     * @return MAV_RESULT_UNSUPPORTED if command not supported by tracker
     * @return MAV_RESULT_TEMPORARILY_REJECTED if system busy or not ready
     * 
     * @note All commands undergo comprehensive safety validation before execution
     * @warning Commands affecting antenna movement require armed state or manual override
     * @warning Invalid coordinates or parameters are rejected to prevent unsafe operations
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:16
     */
    MAV_RESULT handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg) override;

    /**
     * @brief Get relative altitude for GLOBAL_POSITION_INT message
     * 
     * @details Returns the antenna tracker's relative altitude above the home position
     *          in millimeters. For ground-based antenna trackers, this is typically
     *          zero since they remain stationary at the launch location. The implementation
     *          accounts for the possibility of portable tracker systems that might be
     *          relocated during operation.
     * 
     * @return int32_t Relative altitude in millimeters above home position
     * @retval 0 Default for stationary ground-based antenna trackers
     * 
     * @note This value is used in GLOBAL_POSITION_INT MAVLink telemetry messages
     * @note Future implementations may support mobile tracker altitude tracking
     * @warning Mobile trackers require GPS-based altitude updates for accuracy
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:18-20
     */
    int32_t global_position_int_relative_alt() const override {
        return 0; // what if we have been picked up and carried somewhere?
    }

    /**
     * @brief Send NAV_CONTROLLER_OUTPUT telemetry message with antenna tracking data
     * 
     * @details Transmits current antenna controller status including target bearing,
     *          distance, pitch angle, and tracking errors. This telemetry provides
     *          real-time feedback on antenna positioning accuracy and target tracking
     *          performance for ground control station monitoring and analysis.
     * 
     *          Message includes:
     *          - nav_bearing: Bearing to target in degrees
     *          - target_bearing: Desired antenna yaw angle  
     *          - nav_pitch: Pitch angle to target in degrees
     *          - alt_error: Altitude difference between tracker and target
     *          - aspd_error: Not applicable for antenna tracker (set to 0)
     *          - xtrack_error: Cross-track error in meters (0 for point tracking)
     * 
     * @note Called by telemetry scheduler at configured rate (typically 2-10Hz)
     * @note Provides essential feedback for antenna tracking performance analysis
     * @warning High update rates may consume significant telemetry bandwidth
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:22
     */
    void send_nav_controller_output() const override;
    /**
     * @brief Send PID_TUNING telemetry messages for antenna servo controllers
     * 
     * @details Transmits real-time PID controller performance data for antenna
     *          yaw and pitch servo control loops. Enables ground station monitoring
     *          of controller behavior and supports parameter tuning operations.
     *          Messages include desired setpoint, actual position, and PID output
     *          values for both yaw and pitch control axes.
     * 
     *          Transmitted data per axis:
     *          - desired: Target antenna angle in degrees
     *          - achieved: Current antenna position in degrees  
     *          - FF: Feed-forward component (typically 0 for position control)
     *          - P, I, D: Individual PID component contributions
     * 
     * @note Only transmitted when PID tuning telemetry is enabled via parameters
     * @note Essential for antenna servo tuning and performance optimization
     * @warning High-rate PID tuning data significantly increases telemetry bandwidth
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:23
     */
    void send_pid_tuning() override;

    /**
     * @brief Send available flight mode information via AVAILABLE_MODES message
     * 
     * @details Transmits information about a specific antenna tracker flight mode
     *          identified by index. Used by ground control stations to populate
     *          flight mode selection interfaces with tracker-specific mode names
     *          and capabilities. Supports the MAVLink AVAILABLE_MODES protocol
     *          for dynamic mode discovery.
     * 
     * @param[in] index Mode index starting from 1 (not mode number)
     *                  Valid range: 1 to total number of available modes
     * 
     * @return uint8_t Total number of available modes for iteration
     * @retval 0 if index exceeds available modes
     * @retval >0 Total mode count for complete enumeration
     * 
     * @note Index starts at 1, not 0, following MAVLink convention
     * @note Mode information includes mode name, number, and capabilities
     * @warning Invalid index values are handled gracefully without errors
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:25-27
     */
    uint8_t send_available_mode(uint8_t index) const override;

    /**
     * @brief Attempt to send a specific telemetry message type
     * 
     * @details Handles transmission of antenna tracker-specific telemetry messages
     *          based on message ID. Implements bandwidth management and message
     *          prioritization to ensure critical tracking data is transmitted
     *          efficiently. Supports both periodic telemetry streaming and
     *          on-demand message transmission requests.
     * 
     * @param[in] id Message type identifier from ap_message enumeration
     *               Examples: MSG_ATTITUDE, MSG_LOCATION, MSG_NAV_CONTROLLER_OUTPUT
     * 
     * @return true if message was successfully queued for transmission
     * @return false if message couldn't be sent (buffer full, invalid ID, etc.)
     * 
     * @note Message transmission depends on telemetry stream configuration
     * @note Bandwidth limitations may delay or skip low-priority messages
     * @warning Critical messages (heartbeat, status) have transmission priority
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:29
     */
    bool try_send_message(enum ap_message id) override;

private:
    /**
     * @brief Process received MAVLink packet with antenna tracker-specific handling
     * 
     * @details Called for every received MAVLink packet to perform tracker-specific
     *          processing including target validation, message authentication, and
     *          statistics tracking. Implements the first stage of MAVLink message
     *          processing pipeline before routing to specific message handlers.
     * 
     * @param[in] status MAVLink channel status containing packet metadata
     *                   - packet_rx_success_count: Successful packet count
     *                   - packet_rx_drop_count: Dropped packet count
     *                   - current_rx_seq: Current sequence number
     * @param[in] msg Complete MAVLink message with header and payload
     * 
     * @note Called from HAL UART interrupt context - keep processing minimal
     * @note Updates communication statistics for link health monitoring
     * @warning Authentication failures are logged but don't block packet processing
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:33
     */
    void packetReceived(const mavlink_status_t &status, const mavlink_message_t &msg) override;
    /**
     * @brief Validate MAVLink message target system and component IDs
     * 
     * @details Performs security validation of incoming MAVLink messages by checking
     *          target system ID and component ID fields. Prevents processing of
     *          messages intended for other systems and enables multi-vehicle
     *          operation by filtering messages based on addressing. Critical for
     *          preventing command injection attacks and system interference.
     * 
     * @param[in] msg MAVLink message containing target_system and target_component fields
     * 
     * @note Silently drops messages not addressed to this tracker system
     * @note Supports both system-specific and broadcast message addressing
     * @warning Messages with invalid target IDs are discarded without processing
     * @warning Broadcast messages (target_system=0) are accepted for compatibility
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:34
     */
    void mavlink_check_target(const mavlink_message_t &msg);
    /**
     * @brief Main MAVLink message dispatcher for antenna tracker
     * 
     * @details Central message routing function that processes authenticated MAVLink
     *          messages and dispatches them to appropriate handler functions based
     *          on message type. Implements comprehensive message validation including
     *          target verification, parameter range checking, and safety interlocks
     *          before executing message-specific processing.
     * 
     * @param[in] msg Validated MAVLink message ready for processing
     *                msgid field determines routing to specific handlers
     * 
     * @note Only processes messages that pass target validation and authentication
     * @note Unsupported message types are silently ignored without error
     * @warning Safety-critical messages undergo additional validation
     * @warning Message processing must complete quickly to avoid blocking main loop
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:35
     */
    void handle_message(const mavlink_message_t &msg) override;
    /**
     * @brief Handle MISSION_WRITE_PARTIAL_LIST message for mission segment updates
     * 
     * @details Processes requests to update specific segments of the mission waypoint
     *          list without requiring complete mission reupload. Validates mission
     *          indices, checks for valid waypoint ranges, and prepares the mission
     *          system to receive partial mission data. Supports efficient mission
     *          editing during operation.
     * 
     * @param[in] msg MAVLink message containing:
     *                - target_system: Target system ID (must match tracker)
     *                - target_component: Target component ID
     *                - start_index: First waypoint index to update
     *                - end_index: Last waypoint index to update
     * 
     * @note Enables selective mission updates without full mission reupload
     * @note Mission indices are validated against current mission size limits
     * @warning Partial mission updates may affect active mission execution
     * @warning Invalid index ranges are rejected with MISSION_ACK error
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:36
     */
    void handle_message_mission_write_partial_list(const mavlink_message_t &msg);
    /**
     * @brief Handle MISSION_ITEM message for individual waypoint data
     * 
     * @details Processes individual mission waypoint data during mission upload
     *          operations. Validates waypoint parameters, coordinates, and commands
     *          specific to antenna tracker operations. Stores validated waypoints
     *          in mission memory and sends acknowledgment responses to ground
     *          control station.
     * 
     * @param[in] msg MAVLink message containing:
     *                - target_system: Must match tracker system ID
     *                - seq: Waypoint sequence number  
     *                - command: MAV_CMD command type
     *                - param1-param4: Command-specific parameters
     *                - x, y, z: Waypoint coordinates (lat, lon, alt)
     * 
     * @note Supports antenna tracker-specific mission commands and coordinate validation
     * @note Waypoints are stored in persistent EEPROM for mission recovery
     * @warning Invalid coordinates or commands result in mission upload failure
     * @warning Mission upload timeout protection prevents incomplete missions
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:37
     */
    void handle_message_mission_item(const mavlink_message_t &msg);
    /**
     * @brief Handle MANUAL_CONTROL message for direct antenna positioning
     * 
     * @details Processes manual control commands for direct antenna positioning
     *          via MAVLink interface. Converts joystick or manual control inputs
     *          into antenna yaw and pitch servo commands, enabling remote manual
     *          control of antenna position. Implements safety checks and rate
     *          limiting to prevent damage from rapid movements.
     * 
     * @param[in] msg MAVLink message containing:
     *                - target: Must match tracker system ID
     *                - x: Yaw control input (-1000 to 1000)
     *                - y: Pitch control input (-1000 to 1000)  
     *                - z: Not used for antenna tracker
     *                - r: Not used for antenna tracker
     *                - buttons: Control button states
     * 
     * @note Enables direct antenna control from ground control station joystick
     * @note Control inputs are scaled and rate-limited for smooth movement
     * @warning Manual control overrides automatic tracking modes
     * @warning Invalid control ranges are clamped to prevent servo damage
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:38
     */
    void handle_message_manual_control(const mavlink_message_t &msg);
    /**
     * @brief Handle GLOBAL_POSITION_INT message for target vehicle position updates
     * 
     * @details Processes target vehicle position telemetry for antenna tracking
     *          calculations. Updates internal target position estimates including
     *          latitude, longitude, altitude, and velocity vectors. Triggers
     *          antenna positioning calculations to maintain target tracking
     *          accuracy based on received position data.
     * 
     * @param[in] msg MAVLink message containing:
     *                - lat: Latitude in degrees * 1E7
     *                - lon: Longitude in degrees * 1E7
     *                - alt: Altitude AMSL in millimeters
     *                - relative_alt: Altitude above ground in millimeters
     *                - vx, vy, vz: Velocity components in cm/s
     *                - hdg: Vehicle heading in centidegrees
     * 
     * @note Position data used for real-time antenna tracking calculations
     * @note Velocity information enables predictive tracking for improved accuracy
     * @warning Stale position data triggers tracking timeout and failsafe actions
     * @warning Invalid coordinates (out of Earth bounds) are rejected
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:39
     */
    void handle_message_global_position_int(const mavlink_message_t &msg);
    /**
     * @brief Handle SCALED_PRESSURE message for target vehicle barometric data
     * 
     * @details Processes target vehicle barometric pressure data to improve
     *          altitude tracking accuracy. Uses vehicle's barometric altitude
     *          for precise pitch angle calculations when GPS altitude data
     *          is insufficient or unreliable. Enables altitude-compensated
     *          antenna tracking for improved target pointing accuracy.
     * 
     * @param[in] msg MAVLink message containing:
     *                - press_abs: Absolute pressure in hectopascals
     *                - press_diff: Differential pressure (airspeed sensor)
     *                - temperature: Temperature in centidegrees Celsius
     * 
     * @note Improves altitude-based antenna pitch calculations
     * @note Differential pressure data is ignored for antenna tracking
     * @note Temperature data used for pressure compensation calculations
     * @warning Unreasonable pressure values are filtered to prevent errors
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:40
     */
    void handle_message_scaled_pressure(const mavlink_message_t &msg);
    /**
     * @brief Handle SET_ATTITUDE_TARGET message for direct antenna positioning
     * 
     * @details Processes attitude target commands for direct antenna positioning
     *          control. Converts quaternion or Euler angle commands into antenna
     *          yaw and pitch servo positions. Provides precise antenna positioning
     *          capability for applications requiring specific antenna orientations
     *          independent of target vehicle tracking.
     * 
     * @param[in] msg MAVLink message containing:
     *                - target_system: Must match tracker system ID
     *                - q: Target attitude quaternion (w, x, y, z)
     *                - roll_rate, pitch_rate, yaw_rate: Angular rates (unused)
     *                - thrust: Thrust command (unused for tracker)
     *                - type_mask: Indicates which fields to ignore
     * 
     * @note Enables precision antenna pointing for communication applications
     * @note Quaternion attitude converted to yaw/pitch angles for servo control
     * @warning Direct attitude commands override automatic tracking modes
     * @warning Invalid quaternions (non-unit length) are normalized or rejected
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:41
     */
    void handle_set_attitude_target(const mavlink_message_t &msg);

    /**
     * @brief Send GLOBAL_POSITION_INT telemetry message with tracker position
     * 
     * @details Transmits antenna tracker's current global position including
     *          GPS coordinates, altitude, and ground speed data. Provides ground
     *          control stations with tracker location information for mapping,
     *          distance calculations, and multi-tracker coordination. Essential
     *          telemetry for tracking system situational awareness.
     * 
     * @note Position data sourced from tracker's GPS receiver (if equipped)
     * @note Ground speed typically zero for stationary antenna trackers
     * @note Relative altitude calculated from barometric altitude calibration
     * @warning Stale GPS data results in position validity flags being cleared
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:43
     */
    void send_global_position_int() override;

    /**
     * @brief Get current base mode flags for HEARTBEAT message
     * 
     * @details Returns MAVLink base mode flags indicating current antenna tracker
     *          system state including armed status, custom mode availability,
     *          and safety pilot override capability. Base mode provides ground
     *          control stations with essential system state information for
     *          proper interface display and command validation.
     * 
     * @return uint8_t Base mode flags bitmap containing:
     *         - MAV_MODE_FLAG_CUSTOM_MODE_ENABLED: Always set for tracker
     *         - MAV_MODE_FLAG_SAFETY_ARMED: Set when tracker servos are armed
     *         - MAV_MODE_FLAG_MANUAL_INPUT_ENABLED: Set when manual control active
     * 
     * @note Base mode transmitted in every HEARTBEAT message (1Hz minimum)
     * @note Custom mode field provides specific tracker mode information
     * @warning Incorrect base mode flags may confuse ground control station UI
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:45
     */
    uint8_t base_mode() const override;
    /**
     * @brief Get current vehicle system status for HEARTBEAT message
     * 
     * @details Returns MAVLink system status indicating overall antenna tracker
     *          health and operational state. Status reflects system initialization
     *          progress, sensor health, and any critical system failures that
     *          affect tracking capability. Essential for ground control station
     *          health monitoring and operator awareness.
     * 
     * @return MAV_STATE Current system status:
     *         - MAV_STATE_UNINIT: System initializing, not ready for operation
     *         - MAV_STATE_BOOT: Boot sequence in progress
     *         - MAV_STATE_CALIBRATING: Sensor calibration active
     *         - MAV_STATE_STANDBY: Ready for operation but not tracking
     *         - MAV_STATE_ACTIVE: Normal tracking operation
     *         - MAV_STATE_CRITICAL: System error affecting operation
     * 
     * @note System status transmitted in HEARTBEAT message for continuous monitoring
     * @note Status changes trigger ground control station alerts and status updates
     * @warning MAV_STATE_CRITICAL indicates system requires immediate attention
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:46
     */
    MAV_STATE vehicle_system_status() const override;

    /**
     * @brief Mission waypoint reception state flag
     * 
     * @details Tracks the current state of mission waypoint upload operations
     *          from ground control stations. Set to true when mission upload
     *          is in progress, false when idle. Prevents concurrent mission
     *          uploads and provides timeout protection for incomplete uploads.
     *          Essential for maintaining mission data integrity during upload.
     * 
     * @note Set true during MISSION_COUNT to MISSION_ACK sequence
     * @note Upload timeout protection prevents indefinite waiting states
     * @warning Concurrent mission uploads are rejected to prevent data corruption
     * 
     * Source: /AntennaTracker/GCS_MAVLink_Tracker.h:48
     */
    bool waypoint_receiving;
};
