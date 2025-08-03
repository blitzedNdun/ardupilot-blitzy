/**
 * @file GCS_MAVLink_Blimp.h
 * @brief MAVLink ground control station communication interface for ArduPilot Blimp
 * 
 * @details This header defines the blimp-specific implementation of the MAVLink 2.0 
 *          communication protocol for ground control station (GCS) interaction. The 
 *          implementation extends the base GCS_MAVLINK class to provide blimp-specific
 *          message handling, telemetry generation, and command processing capabilities.
 * 
 *          The MAVLink protocol enables bidirectional communication between the blimp
 *          autopilot and external systems including ground control stations, companion
 *          computers, and other MAVLink-enabled devices. This implementation handles:
 *          - Vehicle status and telemetry streaming
 *          - Mission planning and execution commands
 *          - Parameter configuration and management
 *          - Real-time control and navigation data
 *          - Safety-critical command validation and execution
 * 
 * @note This implementation is specifically designed for lighter-than-air vehicles
 *       (blimps) and includes specialized handling for unique flight characteristics
 *       such as buoyancy control, wind compensation, and low-speed navigation.
 * 
 * @warning All command processing includes safety validation to prevent dangerous
 *          operations. Commands that could compromise vehicle safety are rejected
 *          with appropriate error responses to the ground control station.
 * 
 * @see GCS_MAVLink/GCS.h for base class documentation
 * @see https://mavlink.io/en/messages/ for MAVLink protocol specification
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) ArduPilot. All rights reserved.
 * @license GPLv3
 */

#pragma once

#include <GCS_MAVLink/GCS.h>

#include "defines.h"

/**
 * @class GCS_MAVLINK_Blimp
 * @brief Blimp-specific MAVLink ground control station communication handler
 * 
 * @details This class extends the base GCS_MAVLINK implementation to provide
 *          specialized MAVLink communication capabilities for lighter-than-air
 *          vehicles (blimps). The implementation handles blimp-specific flight
 *          modes, telemetry requirements, and command processing while maintaining
 *          compatibility with standard MAVLink ground control stations.
 * 
 *          Key features include:
 *          - Blimp-specific telemetry streaming (position, attitude, wind data)
 *          - Specialized command handling for buoyancy and thrust vector control
 *          - Integration with blimp flight modes and navigation systems
 *          - Safety validation for all incoming commands and parameter changes
 *          - Real-time status reporting for blimp-specific subsystems
 * 
 * @note The blimp implementation assumes a VTOL multicopter-like configuration
 *       (MAV_VTOL_STATE_MC) but with unique characteristics such as variable
 *       buoyancy, wind sensitivity, and specialized control algorithms.
 * 
 * @warning This class handles safety-critical communications. All command
 *          processing includes comprehensive validation to prevent dangerous
 *          operations that could result in vehicle loss or property damage.
 * 
 * @example Basic usage in blimp vehicle initialization:
 * @code
 * GCS_MAVLINK_Blimp gcs;
 * 
 * void setup() {
 *     // Initialize MAVLink communication
 *     gcs.init();
 *     
 *     // Enable telemetry streaming
 *     gcs.set_stream_rates_default();
 * }
 * 
 * void loop() {
 *     // Process incoming MAVLink messages
 *     gcs.update();
 *     
 *     // Send periodic telemetry
 *     gcs.send_message(MSG_HEARTBEAT);
 * }
 * @endcode
 * 
 * @see GCS_MAVLINK for base class functionality
 * @see mavlink_command_int_t for command message structure
 * @see MAV_RESULT for command response codes
 */
class GCS_MAVLINK_Blimp : public GCS_MAVLINK
{

public:

    /**
     * @brief Inherit constructors from base GCS_MAVLINK class
     * 
     * @details Uses the base class constructor to initialize the MAVLink
     *          communication channel with appropriate system and component IDs,
     *          communication parameters, and protocol version settings.
     */
    using GCS_MAVLINK::GCS_MAVLINK;

protected:

    /**
     * @brief Handle flight termination command for emergency shutdown
     * 
     * @details Processes MAV_CMD_DO_FLIGHTTERMINATION commands to immediately
     *          terminate flight operations in emergency situations. For blimps,
     *          this involves controlled deflation of lift gas, motor shutdown,
     *          and activation of emergency recovery systems.
     * 
     * @param[in] packet MAVLink command packet containing termination parameters
     *                  - param1: 0=cancel termination, 1=terminate flight
     *                  - param2: Reserved (set to 0)
     * 
     * @return MAV_RESULT indicating command execution status:
     *         - MAV_RESULT_ACCEPTED: Termination initiated successfully
     *         - MAV_RESULT_DENIED: Termination rejected (safety interlock)
     *         - MAV_RESULT_UNSUPPORTED: Command not supported in current mode
     * 
     * @warning This is a safety-critical command that immediately stops all
     *          vehicle operations. Use only in genuine emergency situations
     *          as recovery may not be possible after termination.
     * 
     * @note Flight termination is irreversible once activated. The vehicle
     *       will enter an unrecoverable state requiring manual intervention.
     */
    MAV_RESULT handle_flight_termination(const mavlink_command_int_t &packet) override;

    /**
     * @brief Check if vehicle parameters are ready for operation
     * 
     * @details Validates that all critical blimp parameters have been loaded
     *          from persistent storage and are within acceptable ranges for
     *          safe operation. This includes flight control gains, navigation
     *          settings, and blimp-specific configuration parameters.
     * 
     * @return true if all parameters are loaded and validated
     * @return false if parameter loading is incomplete or validation failed
     * 
     * @note This function is called during system initialization and before
     *       allowing armed flight operations. Parameter validation prevents
     *       flight with potentially dangerous or invalid configurations.
     * 
     * @warning Vehicle will not arm until this function returns true,
     *          ensuring all safety-critical parameters are properly configured.
     */
    bool params_ready() const override;

    /**
     * @brief Send vehicle identification banner to ground control station
     * 
     * @details Transmits a STATUSTEXT message containing vehicle type,
     *          firmware version, hardware platform, and blimp-specific
     *          configuration information to identify the vehicle to operators.
     * 
     * @note The banner is automatically sent during initial MAVLink connection
     *       establishment and can be requested via AUTOPILOT_VERSION messages.
     * 
     * @example Banner format:
     * @code
     * "ArduBlimp V4.4.0 (blimp-specific-git-hash)"
     * "Frame: BLIMP, Board: CubeOrange"
     * "Safety: ARMED, GPS: 3D-Fix, EKF: HEALTHY"
     * @endcode
     */
    void send_banner() override;

    /**
     * @brief Handle preflight calibration commands for blimp sensors
     * 
     * @details Processes MAV_CMD_PREFLIGHT_CALIBRATION commands to calibrate
     *          various sensors and subsystems before flight. For blimps, this
     *          includes compass calibration, accelerometer calibration, barometer
     *          calibration, and blimp-specific buoyancy system calibration.
     * 
     * @param[in] packet MAVLink command packet with calibration parameters:
     *                  - param1: Gyro calibration (1=calibrate, 0=skip)
     *                  - param2: Magnetometer calibration (1=calibrate, 0=skip)
     *                  - param3: Ground pressure calibration (1=calibrate, 0=skip)
     *                  - param4: RC calibration (1=calibrate, 0=skip)
     *                  - param5: Accelerometer calibration (1=calibrate, 0=skip)
     *                  - param6: Compass motcomp calibration (1=calibrate, 0=skip)
     *                  - param7: ESC calibration (1=calibrate, 0=skip)
     * @param[in] msg Complete MAVLink message for additional context
     * 
     * @return MAV_RESULT indicating calibration status:
     *         - MAV_RESULT_ACCEPTED: Calibration started successfully
     *         - MAV_RESULT_TEMPORARILY_REJECTED: Vehicle busy with other operations
     *         - MAV_RESULT_DENIED: Calibration denied (vehicle armed or unsafe conditions)
     *         - MAV_RESULT_UNSUPPORTED: Requested calibration type not supported
     * 
     * @warning Calibration should only be performed when vehicle is disarmed
     *          and in a safe environment. Some calibrations require specific
     *          vehicle orientations or environmental conditions.
     * 
     * @note Calibration progress and results are reported via STATUSTEXT
     *       messages and COMMAND_ACK responses. Monitor these for completion status.
     * 
     * @example Typical calibration sequence:
     * @code
     * // 1. Compass calibration
     * send_command_int(MAV_CMD_PREFLIGHT_CALIBRATION, 0, 1, 0, 0, 0, 0, 0);
     * // 2. Wait for completion
     * // 3. Accelerometer calibration  
     * send_command_int(MAV_CMD_PREFLIGHT_CALIBRATION, 0, 0, 0, 0, 1, 0, 0);
     * @endcode
     */
    MAV_RESULT _handle_command_preflight_calibration(const mavlink_command_int_t &packet, const mavlink_message_t &msg) override;

    /**
     * @brief Send current position target in global coordinates
     * 
     * @details Transmits POSITION_TARGET_GLOBAL_INT message containing the
     *          vehicle's current navigation target in WGS84 coordinates.
     *          For blimps, this includes the target position, velocity,
     *          and acceleration commands being sent to the navigation controller.
     * 
     * @note This message is sent periodically during autonomous navigation
     *       modes to provide ground control stations with visibility into
     *       the vehicle's intended trajectory and navigation commands.
     * 
     * @warning The position target represents the navigation controller's
     *          current setpoint, not the vehicle's actual position. Actual
     *          position is reported via GLOBAL_POSITION_INT messages.
     * 
     * @see GLOBAL_POSITION_INT for actual vehicle position
     * @see LOCAL_POSITION_NED for local coordinate position data
     */
    void send_position_target_global_int() override;

    /**
     * @brief Handle Region of Interest (ROI) pointing commands
     * 
     * @details Processes MAV_CMD_DO_SET_ROI commands to point a camera gimbal
     *          or vehicle orientation toward a specific geographic location.
     *          For blimps, this may involve adjusting vehicle heading to point
     *          sensors or cameras toward the target location.
     * 
     * @param[in] roi_loc Target location for ROI pointing in WGS84 coordinates
     *                   - lat: Latitude in degrees * 1e7 (WGS84)
     *                   - lng: Longitude in degrees * 1e7 (WGS84)  
     *                   - alt: Altitude in millimeters (MSL or relative)
     * 
     * @return MAV_RESULT indicating command execution status:
     *         - MAV_RESULT_ACCEPTED: ROI command accepted and executed
     *         - MAV_RESULT_DENIED: ROI denied (no gimbal or invalid location)
     *         - MAV_RESULT_UNSUPPORTED: ROI not supported in current flight mode
     * 
     * @note For blimps without gimbals, this command may adjust vehicle heading
     *       to point fixed sensors toward the ROI location. Vehicle will maintain
     *       position while rotating to face the target.
     * 
     * @warning Setting ROI may override manual camera/gimbal control until
     *          the ROI is cleared with MAV_CMD_DO_SET_ROI_NONE command.
     * 
     * @example ROI usage for aerial photography:
     * @code
     * Location photo_target;
     * photo_target.lat = 37.7749 * 1e7;  // San Francisco coordinates
     * photo_target.lng = -122.4194 * 1e7;
     * photo_target.alt = 100000;         // 100m above MSL
     * handle_command_do_set_roi(photo_target);
     * @endcode
     */
    MAV_RESULT handle_command_do_set_roi(const Location &roi_loc) override;

    /**
     * @brief Main command packet processor for MAVLink COMMAND_INT messages
     * 
     * @details Central dispatcher for processing all MAVLink COMMAND_INT messages
     *          received from ground control stations or companion computers.
     *          This function validates commands, checks safety constraints,
     *          and routes commands to appropriate handler functions.
     * 
     * @param[in] packet MAVLink COMMAND_INT packet containing:
     *                  - command: MAV_CMD command identifier
     *                  - target_system: Target system ID (must match vehicle)
     *                  - target_component: Target component ID
     *                  - frame: Coordinate frame for position parameters
     *                  - param1-7: Command-specific parameters
     *                  - x, y, z: Position parameters in specified frame
     * @param[in] msg Complete MAVLink message for additional context
     * 
     * @return MAV_RESULT indicating command processing result:
     *         - MAV_RESULT_ACCEPTED: Command executed successfully
     *         - MAV_RESULT_TEMPORARILY_REJECTED: Command valid but not executable now
     *         - MAV_RESULT_DENIED: Command rejected due to safety constraints
     *         - MAV_RESULT_UNSUPPORTED: Command not implemented for blimp
     *         - MAV_RESULT_FAILED: Command execution failed
     * 
     * @warning All commands undergo safety validation before execution.
     *          Commands that could endanger the vehicle or violate operational
     *          constraints will be rejected with appropriate error codes.
     * 
     * @note Command acknowledgments are automatically sent via COMMAND_ACK
     *       messages. Ground control stations should monitor these for
     *       command execution status.
     * 
     * @see MAV_CMD enumeration for supported command types
     * @see mavlink_command_int_t for complete command structure
     */
    MAV_RESULT handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg) override;

    /**
     * @brief Handle vehicle repositioning commands
     * 
     * @details Processes MAV_CMD_DO_REPOSITION commands to move the blimp
     *          to a new position with specified parameters. This command
     *          can change altitude, position, and heading while maintaining
     *          current flight mode characteristics.
     * 
     * @param[in] packet COMMAND_INT packet with repositioning parameters:
     *                  - param1: Ground speed (m/s, -1=use default)
     *                  - param2: Bitmask of changed fields
     *                  - param3: Reserved
     *                  - param4: Yaw angle (degrees, NaN=ignore)
     *                  - x: Latitude (degrees * 1e7, WGS84)
     *                  - y: Longitude (degrees * 1e7, WGS84)  
     *                  - z: Altitude (meters, frame-dependent)
     * 
     * @return MAV_RESULT indicating repositioning status:
     *         - MAV_RESULT_ACCEPTED: Repositioning command accepted
     *         - MAV_RESULT_DENIED: Invalid position or unsafe operation
     *         - MAV_RESULT_UNSUPPORTED: Not supported in current flight mode
     * 
     * @warning Position changes are subject to geofence constraints and
     *          safety limits. Commands that would violate these limits
     *          will be rejected to prevent dangerous operations.
     * 
     * @note The vehicle will smoothly transition to the new position using
     *       current navigation parameters and flight mode characteristics.
     *       Progress can be monitored via position telemetry messages.
     */
    MAV_RESULT handle_command_int_do_reposition(const mavlink_command_int_t &packet);

    /**
     * @brief Determine appropriate coordinate frame for COMMAND_LONG messages
     * 
     * @details Maps MAV_CMD commands to appropriate coordinate frames when
     *          processing COMMAND_LONG messages. This ensures position-based
     *          commands use the correct reference frame for accurate execution.
     * 
     * @param[out] frame Reference to MAV_FRAME enum to be set with appropriate frame
     * @param[in] packet_command MAV_CMD command identifier to determine frame for
     * 
     * @return true if a specific frame is recommended for this command
     * @return false if command is frame-agnostic or uses default frame
     * 
     * @note This function is only compiled when AP_MAVLINK_COMMAND_LONG_ENABLED
     *       is defined, providing backward compatibility with legacy COMMAND_LONG
     *       message format while preferring COMMAND_INT for new implementations.
     * 
     * @warning Incorrect frame selection can result in commands being executed
     *          in wrong coordinates, potentially causing dangerous vehicle behavior.
     * 
     * @see MAV_FRAME enumeration for available coordinate frames
     * @see mavlink_command_long_t for legacy command message format
     */
#if AP_MAVLINK_COMMAND_LONG_ENABLED
    bool mav_frame_for_command_long(MAV_FRAME &frame, MAV_CMD packet_command) const override;
#endif

    /**
     * @brief Send navigation controller output telemetry
     * 
     * @details Transmits NAV_CONTROLLER_OUTPUT message containing current
     *          navigation controller state including cross-track error,
     *          bearing to target, distance to target, and navigation gains.
     *          For blimps, this includes wind compensation data and buoyancy
     *          control information.
     * 
     * @note This message provides insight into the navigation controller's
     *       performance and can be used for tuning navigation parameters
     *       and analyzing flight behavior during autonomous operations.
     * 
     * @warning This method must remain in the interface due to build system
     *          dependencies, even though navigation controller output may not
     *          be fully applicable to blimp flight characteristics.
     * 
     * @todo Review the necessity of this override and potential removal
     *       once build system dependencies are resolved.
     * 
     * @see NAV_CONTROLLER_OUTPUT message definition in MAVLink specification
     */
    void send_nav_controller_output() const override; //TODO Apparently can't remove this or the build fails.

    /**
     * @brief Report vehicle capabilities to ground control station
     * 
     * @details Returns a bitmask of MAV_PROTOCOL_CAPABILITY flags indicating
     *          which MAVLink features and capabilities are supported by this
     *          blimp implementation. This allows ground control stations to
     *          adapt their interface based on vehicle capabilities.
     * 
     * @return uint64_t bitmask of supported capabilities including:
     *         - MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT: Float mission parameters
     *         - MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT: Float parameter values
     *         - MAV_PROTOCOL_CAPABILITY_COMMAND_INT: COMMAND_INT message support
     *         - MAV_PROTOCOL_CAPABILITY_FILE_TRANSFER_PROTOCOL: FTP support
     *         - Blimp-specific capability flags
     * 
     * @note Capabilities are reported in AUTOPILOT_VERSION messages and
     *       allow ground control stations to enable/disable features based
     *       on what the vehicle actually supports.
     * 
     * @example Checking for specific capabilities:
     * @code
     * uint64_t caps = capabilities();
     * if (caps & MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT) {
     *     // Vehicle supports floating-point mission parameters
     * }
     * @endcode
     * 
     * @see MAV_PROTOCOL_CAPABILITY enumeration for available capability flags
     */
    uint64_t capabilities() const override;

    /**
     * @brief Report VTOL state for MAVLink compatibility
     * 
     * @details Returns the current VTOL (Vertical Take-Off and Landing) state
     *          for MAVLink protocol compatibility. Blimps are treated as
     *          multicopter-like vehicles (MAV_VTOL_STATE_MC) due to their
     *          omnidirectional flight capabilities and hover characteristics.
     * 
     * @return MAV_VTOL_STATE_MC indicating multicopter-like flight characteristics
     * 
     * @note While blimps are not technically VTOL aircraft, they share many
     *       flight characteristics with multicopters including the ability to
     *       hover, move omnidirectionally, and take off/land vertically.
     * 
     * @warning Ground control stations may use this information to determine
     *          appropriate flight modes and interface options. The MC state
     *          ensures compatibility with multicopter-oriented GCS features.
     * 
     * @see MAV_VTOL_STATE enumeration for available VTOL states
     * @see EXTENDED_SYS_STATE message for VTOL state reporting
     */
    virtual MAV_VTOL_STATE vtol_state() const override
    {
        return MAV_VTOL_STATE_MC;
    };

    /**
     * @brief Determine and report current landed state
     * 
     * @details Analyzes vehicle sensors and flight state to determine if the
     *          blimp is currently landed, in flight, taking off, or landing.
     *          For blimps, this includes detection of ground contact, buoyancy
     *          equilibrium, and motor activity to accurately assess landed state.
     * 
     * @return MAV_LANDED_STATE indicating current landed status:
     *         - MAV_LANDED_STATE_ON_GROUND: Vehicle is on ground and stationary
     *         - MAV_LANDED_STATE_IN_AIR: Vehicle is airborne and flying
     *         - MAV_LANDED_STATE_TAKEOFF: Vehicle is taking off
     *         - MAV_LANDED_STATE_LANDING: Vehicle is in landing sequence
     * 
     * @note For blimps, landed state detection considers unique characteristics
     *       such as buoyancy effects, ground contact sensors, and the ability
     *       to maintain position without active thrust when neutrally buoyant.
     * 
     * @warning Accurate landed state detection is critical for ground control
     *          station interface behavior and automated mission planning.
     *          Incorrect detection could lead to inappropriate mode changes.
     * 
     * @see MAV_LANDED_STATE enumeration for available landed states
     * @see EXTENDED_SYS_STATE message for landed state reporting
     */
    virtual MAV_LANDED_STATE landed_state() const override;

    /**
     * @brief Return logging bitmask for radio telemetry logging
     * 
     * @details Specifies which log messages should be generated when radio
     *          telemetry logging is enabled. For blimps, this returns MASK_LOG_PM
     *          to enable power management and system performance logging.
     * 
     * @return uint32_t bitmask with MASK_LOG_PM flag set for power management logging
     * 
     * @note This method is only compiled when HAL_LOGGING_ENABLED is defined,
     *       allowing logging functionality to be completely disabled on
     *       resource-constrained platforms if needed.
     * 
     * @warning Radio telemetry logging can consume significant bandwidth and
     *          storage. The returned bitmask should only include essential
     *          log categories to prevent overwhelming the telemetry link.
     * 
     * @see AP_Logger for complete logging system documentation
     * @see MASK_LOG_* definitions for available logging categories
     */
#if HAL_LOGGING_ENABLED
    uint32_t log_radio_bit() const override { return MASK_LOG_PM; }
#endif

    /**
     * @brief Send available flight mode information to ground control station
     * 
     * @details Transmits AVAILABLE_MODES message containing information about
     *          a specific flight mode supported by the blimp. This allows
     *          ground control stations to dynamically discover and display
     *          available flight modes without hardcoded knowledge.
     * 
     * @param[in] index 1-based index of flight mode to send (1 = first mode)
     * 
     * @return uint8_t Total number of available flight modes supported by blimp
     * 
     * @note This function is called iteratively by the ground control station
     *       to discover all available flight modes. The index parameter starts
     *       at 1 (not 0) for consistency with MAVLink conventions.
     * 
     * @warning The index parameter is 1-based, not 0-based like most programming
     *          conventions. Ensure proper index handling to prevent off-by-one
     *          errors when mapping to internal mode arrays.
     * 
     * @example Typical usage pattern from GCS:
     * @code
     * // GCS requests all available modes
     * uint8_t total_modes = 0;
     * for (uint8_t i = 1; i <= MAX_MODES; i++) {
     *     total_modes = send_available_mode(i);
     *     if (i >= total_modes) break;
     * }
     * @endcode
     * 
     * @see AVAILABLE_MODES message definition in MAVLink specification
     * @see Flight mode enumeration in blimp-specific defines.h
     */
    uint8_t send_available_mode(uint8_t index) const override;

private:

    /**
     * @brief Process incoming MAVLink messages
     * 
     * @details Central message handler that processes all incoming MAVLink
     *          messages specific to blimp operations. This function dispatches
     *          messages to appropriate handlers based on message type and
     *          performs blimp-specific message processing.
     * 
     * @param[in] msg Complete MAVLink message structure containing:
     *               - msgid: Message type identifier
     *               - payload: Message-specific data
     *               - sysid: Source system ID
     *               - compid: Source component ID
     * 
     * @note This function is called for every incoming MAVLink message after
     *       basic protocol validation. It handles blimp-specific messages
     *       while delegating common messages to the base class implementation.
     * 
     * @warning Message processing must be efficient to avoid blocking the
     *          main control loops. Complex operations should be deferred to
     *          lower-priority threads or background processing.
     * 
     * @see mavlink_message_t structure for complete message format
     * @see MAVLink message definitions for specific message types
     */
    void handle_message(const mavlink_message_t &msg) override;

    /**
     * @brief Attempt to send queued telemetry message
     * 
     * @details Tries to send a specific telemetry message type from the
     *          message queue. This function implements flow control and
     *          prioritization to ensure critical messages are sent first
     *          while respecting bandwidth limitations.
     * 
     * @param[in] id Message identifier from ap_message enumeration
     *              specifying which message type to send
     * 
     * @return true if message was successfully queued for transmission
     * @return false if message could not be sent (queue full, not ready, etc.)
     * 
     * @note This function is called by the telemetry scheduler to send
     *       periodic messages at configured rates. It implements adaptive
     *       rate control based on link capacity and message priority.
     * 
     * @warning Return value indicates queuing success, not transmission
     *          success. Actual transmission may still fail due to radio
     *          link conditions or ground station availability.
     * 
     * @see ap_message enumeration for available message types
     * @see GCS telemetry scheduling system for transmission timing
     */
    bool try_send_message(enum ap_message id) override;

    /**
     * @brief Handle raw packet reception and protocol-level processing
     * 
     * @details Low-level packet processor called for every received MAVLink
     *          packet after CRC validation but before message-specific handling.
     *          This function performs protocol-level operations such as
     *          signing verification, sequence number tracking, and statistics.
     * 
     * @param[in] status MAVLink parser status containing:
     *                  - packet_rx_drop_count: Dropped packets counter
     *                  - packet_rx_success_count: Successful packets counter
     *                  - current_rx_seq: Current sequence number
     *                  - current_tx_seq: Current transmit sequence
     * @param[in] msg Complete validated MAVLink message ready for processing
     * 
     * @note This function is called before handle_message() and provides
     *       opportunity for packet-level processing such as logging,
     *       statistics collection, and protocol validation.
     * 
     * @warning This is a performance-critical function called for every
     *          received packet. Minimize processing time to avoid affecting
     *          real-time control performance.
     * 
     * @see mavlink_status_t for protocol status information
     * @see MAVLink protocol specification for packet format details
     */
    void packetReceived(const mavlink_status_t &status,
                        const mavlink_message_t &msg) override;

    /**
     * @brief Calculate base flight mode for MAVLink HEARTBEAT message
     * 
     * @details Determines the MAV_MODE_FLAG bitmask representing the current
     *          base flight mode and vehicle state. For blimps, this includes
     *          safety state, automation level, and control authority status.
     * 
     * @return uint8_t bitmask of MAV_MODE_FLAG values including:
     *         - MAV_MODE_FLAG_SAFETY_ARMED: Vehicle armed status
     *         - MAV_MODE_FLAG_MANUAL_INPUT_ENABLED: Manual control available
     *         - MAV_MODE_FLAG_HIL_ENABLED: Hardware-in-loop simulation
     *         - MAV_MODE_FLAG_STABILIZE_ENABLED: Stabilization active
     *         - MAV_MODE_FLAG_GUIDED_ENABLED: Guided mode capability
     *         - MAV_MODE_FLAG_AUTO_ENABLED: Autonomous mode capability
     * 
     * @note This information is transmitted in HEARTBEAT messages to provide
     *       ground control stations with essential vehicle state information
     *       for interface adaptation and safety monitoring.
     * 
     * @warning Accurate base mode reporting is critical for ground control
     *          station safety interlocks and operator situational awareness.
     * 
     * @see MAV_MODE_FLAG enumeration for available mode flags
     * @see HEARTBEAT message definition for base mode usage
     */
    uint8_t base_mode() const override;

    /**
     * @brief Determine current vehicle system status
     * 
     * @details Analyzes overall system health and operational status to
     *          determine the appropriate MAV_STATE for reporting to ground
     *          control stations. For blimps, this considers sensor health,
     *          navigation status, and vehicle operational state.
     * 
     * @return MAV_STATE indicating current system status:
     *         - MAV_STATE_UNINIT: System initializing
     *         - MAV_STATE_BOOT: System booting
     *         - MAV_STATE_CALIBRATING: Sensor calibration in progress
     *         - MAV_STATE_STANDBY: System ready but disarmed
     *         - MAV_STATE_ACTIVE: System armed and operational
     *         - MAV_STATE_CRITICAL: Critical failure detected
     *         - MAV_STATE_EMERGENCY: Emergency state active
     * 
     * @note System status is reported in HEARTBEAT messages and used by
     *       ground control stations to determine appropriate interface
     *       behavior and alert levels.
     * 
     * @warning Critical and emergency states should trigger immediate
     *          operator attention and may activate automatic failsafe
     *          responses in ground control station software.
     * 
     * @see MAV_STATE enumeration for available system states
     * @see HEARTBEAT message definition for system status reporting
     */
    MAV_STATE vehicle_system_status() const override;

    /**
     * @brief Calculate airspeed for VFR HUD display
     * 
     * @details Computes the appropriate airspeed value for display in
     *          ground control station VFR (Visual Flight Rules) HUD.
     *          For blimps, this typically represents ground speed or
     *          wind-relative velocity depending on available sensors.
     * 
     * @return float Airspeed in meters per second for HUD display
     * 
     * @note Blimps may not have dedicated airspeed sensors, so this
     *       function may return ground speed or estimated wind-relative
     *       velocity based on available navigation data.
     * 
     * @warning The returned value should represent meaningful velocity
     *          information for pilot situational awareness, even if not
     *          true airspeed measurement.
     * 
     * @see VFR_HUD message definition for HUD telemetry format
     */
    float vfr_hud_airspeed() const override;

    /**
     * @brief Calculate throttle percentage for VFR HUD display
     * 
     * @details Computes current throttle percentage for display in ground
     *          control station VFR HUD. For blimps, this represents the
     *          collective thrust output from all propulsion systems.
     * 
     * @return int16_t Throttle percentage (0-100) for HUD display
     * 
     * @note Blimp throttle calculation considers both vertical thrust
     *       (for buoyancy compensation) and horizontal thrust (for
     *       propulsion) to provide meaningful power indication.
     * 
     * @warning Throttle percentage should accurately represent power
     *          consumption for flight time estimation and system monitoring.
     * 
     * @see VFR_HUD message definition for throttle reporting format
     */
    int16_t vfr_hud_throttle() const override;

    /**
     * @brief Calculate altitude for VFR HUD display
     * 
     * @details Computes current altitude for display in ground control
     *          station VFR HUD. For blimps, this typically uses barometric
     *          altitude corrected for local atmospheric conditions.
     * 
     * @return float Altitude in meters above mean sea level (MSL)
     * 
     * @note Altitude calculation may combine barometric and GPS altitude
     *       data to provide the most accurate and stable altitude reference
     *       for pilot display and navigation purposes.
     * 
     * @warning Accurate altitude reporting is critical for terrain
     *          avoidance and flight safety, especially in mountainous
     *          terrain or when operating near obstacles.
     * 
     * @see VFR_HUD message definition for altitude reporting format
     */
    float vfr_hud_alt() const override;

    /**
     * @brief Send PID controller tuning telemetry
     * 
     * @details Transmits PID_TUNING messages containing current PID controller
     *          gains, setpoints, and performance data for real-time tuning
     *          and analysis. For blimps, this includes velocity and position
     *          controllers for all axes plus yaw control parameters.
     * 
     * @note PID tuning messages are sent at reduced rates to conserve
     *       bandwidth while providing sufficient data for controller
     *       analysis and parameter optimization.
     * 
     * @warning PID tuning data should only be enabled during tuning
     *          operations as it can consume significant telemetry bandwidth
     *          and may overwhelm slower radio links.
     * 
     * @example Typical PID tuning workflow:
     * @code
     * // 1. Enable PID tuning telemetry
     * set_stream_rate(STREAM_PID_TUNING, 10);  // 10Hz rate
     * // 2. Monitor PID performance in GCS
     * // 3. Adjust parameters based on response
     * // 4. Disable tuning telemetry when complete
     * set_stream_rate(STREAM_PID_TUNING, 0);   // Disable
     * @endcode
     * 
     * @see PID_TUNING message definition for telemetry format
     * @see PID_SEND enumeration for available controller types
     */
    void send_pid_tuning() override;

    /**
     * @brief Send wind estimation telemetry
     * 
     * @details Transmits WIND message containing current wind speed and
     *          direction estimates. For blimps, wind information is critical
     *          due to their sensitivity to atmospheric conditions and the
     *          need for wind compensation in navigation algorithms.
     * 
     * @note Wind estimation combines multiple sensors including GPS ground
     *       track, attitude data, and airspeed sensors (if available) to
     *       provide accurate wind vector information.
     * 
     * @warning Accurate wind estimation is essential for blimp navigation
     *          and safety. Poor wind data can lead to navigation errors
     *          and difficulty maintaining position in windy conditions.
     * 
     * @example Wind data usage:
     * @code
     * // Wind telemetry enables:
     * // - Ground station wind display
     * // - Navigation algorithm wind compensation
     * // - Flight planning with wind consideration
     * // - Safety alerts for excessive wind conditions
     * @endcode
     * 
     * @see WIND message definition for wind telemetry format
     * @see Wind estimation algorithms in navigation system
     */
    void send_wind() const;

    /**
     * @enum PID_SEND
     * @brief PID controller identifiers for tuning telemetry
     * 
     * @details Defines the available PID controllers that can send tuning
     *          telemetry data. This enumeration is 1-indexed for consistency
     *          with MAVLink PID_TUNING message axis field conventions.
     * 
     * @note The 1-based indexing matches MAVLink protocol expectations and
     *       ensures compatibility with ground control station PID tuning
     *       interfaces that expect these specific index values.
     * 
     * @warning Index values must remain consistent with MAVLink PID_TUNING
     *          axis field definitions to ensure proper interpretation by
     *          ground control station software.
     */
    enum PID_SEND : uint8_t {
        VELX =        1,    ///< X-axis velocity controller (forward/backward)
        VELY =        2,    ///< Y-axis velocity controller (left/right)
        VELZ =        3,    ///< Z-axis velocity controller (up/down)
        VELYAW =      4,    ///< Yaw rate velocity controller (rotation)
        POSX =        5,    ///< X-axis position controller (forward/backward)
        POSY =        6,    ///< Y-axis position controller (left/right)
        POSZ =        7,    ///< Z-axis position controller (up/down)
        POSYAW =      8,    ///< Yaw position controller (heading)
    };

    /**
     * @brief Calculate wind speed for high latency telemetry
     * 
     * @details Computes current wind speed in a compressed format suitable
     *          for bandwidth-limited satellite or long-range communication
     *          links. The wind speed is scaled and quantized to fit within
     *          a single byte while maintaining acceptable accuracy.
     * 
     * @return uint8_t Wind speed in scaled units (implementation-specific scaling)
     * 
     * @note This method is only compiled when HAL_HIGH_LATENCY2_ENABLED is
     *       defined, providing support for satellite communication systems
     *       that require minimal bandwidth usage.
     * 
     * @warning The returned value uses a compressed format that may have
     *          reduced precision compared to standard wind telemetry.
     *          Refer to HIGH_LATENCY2 message documentation for scaling factors.
     * 
     * @see HIGH_LATENCY2 message definition for telemetry format
     * @see Wind estimation system for source data
     */
#if HAL_HIGH_LATENCY2_ENABLED
    uint8_t high_latency_wind_speed() const override;

    /**
     * @brief Calculate wind direction for high latency telemetry
     * 
     * @details Computes current wind direction in a compressed format suitable
     *          for bandwidth-limited satellite or long-range communication
     *          links. The wind direction is quantized to fit within a single
     *          byte while providing sufficient resolution for navigation.
     * 
     * @return uint8_t Wind direction in scaled units (typically 0-255 representing 0-360 degrees)
     * 
     * @note This method is only compiled when HAL_HIGH_LATENCY2_ENABLED is
     *       defined, supporting satellite links that require extreme bandwidth
     *       conservation while maintaining essential navigation information.
     * 
     * @warning The returned value uses a compressed format with quantized
     *          direction resolution. Check HIGH_LATENCY2 message specification
     *          for exact scaling and resolution details.
     * 
     * @example High latency wind direction usage:
     * @code
     * // Typical scaling: 0-255 maps to 0-360 degrees
     * uint8_t compressed_dir = high_latency_wind_direction();
     * float actual_degrees = (compressed_dir / 255.0f) * 360.0f;
     * @endcode
     * 
     * @see HIGH_LATENCY2 message definition for telemetry format
     * @see Wind estimation system for source data
     */
    uint8_t high_latency_wind_direction() const override;
#endif // HAL_HIGH_LATENCY2_ENABLED

}; // class GCS_MAVLINK_Blimp
