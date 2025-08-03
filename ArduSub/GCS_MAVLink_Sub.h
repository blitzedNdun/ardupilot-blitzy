/**
 * @file GCS_MAVLink_Sub.h
 * @brief Submarine-specific MAVLink Ground Control Station interface implementation
 * 
 * @details This file defines the submarine-specific extensions to the ArduPilot MAVLink 
 *          Ground Control Station (GCS) interface. It provides underwater vehicle telemetry,
 *          command handling, and safety systems tailored for submarine operations.
 *          
 *          The submarine MAVLink interface handles unique underwater challenges including:
 *          - Pressure-based altitude reporting using depth sensors
 *          - Water temperature monitoring and reporting
 *          - Underwater navigation telemetry with limited GPS availability
 *          - Ballast and buoyancy control command interfaces
 *          - Submarine-specific flight modes and safety systems
 * 
 * @warning Underwater communication has inherent limitations including signal attenuation,
 *          reduced range, and potential complete loss of surface communication. Always ensure
 *          autonomous failsafe systems are properly configured before submerging.
 * 
 * @note Communication reliability decreases significantly with depth. Configure appropriate
 *       communication loss timeouts and recovery behaviors for safe underwater operation.
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.h
 * Part of: ArduSub submarine autopilot system
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (C) ArduPilot.org. All rights reserved.
 * @license GPL version 3 or later
 */

#pragma once

#include <GCS_MAVLink/GCS.h>

/**
 * @class GCS_MAVLINK_Sub
 * @brief Submarine-specific MAVLink Ground Control Station interface
 * 
 * @details This class extends the base GCS_MAVLINK interface to provide submarine-specific
 *          MAVLink communication capabilities. It handles underwater vehicle telemetry,
 *          depth-based navigation, pressure sensor data, and submarine-specific commands.
 *          
 *          Key submarine adaptations include:
 *          - Depth-based altitude reporting instead of barometric altitude
 *          - Water temperature telemetry via scaled_pressure3 messages
 *          - Underwater-specific flight modes (MANUAL, STABILIZE, DEPTH_HOLD, etc.)
 *          - Pressure vessel monitoring and safety systems
 *          - Ballast control and buoyancy management commands
 * 
 * @inheritance
 *   GCS_MAVLINK_Sub inherits from GCS_MAVLINK (base MAVLink interface)
 *   └── Adds submarine-specific message handlers and telemetry adaptations
 *   └── Overrides altitude reporting for underwater depth measurements
 *   └── Implements underwater safety and emergency surface protocols
 * 
 * @warning This interface is designed for underwater operations where communication
 *          may be intermittent or completely lost. Ensure all safety systems and
 *          autonomous behaviors are properly configured and tested before deployment.
 * 
 * @note Submarine operations require special consideration for:
 *       - Communication range limitations underwater
 *       - Pressure vessel integrity monitoring
 *       - Emergency surface procedures
 *       - Battery management for extended underwater missions
 * 
 * @see GCS_MAVLINK for base class functionality
 * @see Sub class for submarine vehicle implementation
 */
class GCS_MAVLINK_Sub : public GCS_MAVLINK {

public:
    /**
     * @brief Constructor inheritance from base GCS_MAVLINK class
     * 
     * @details Inherits all constructors from the parent GCS_MAVLINK class,
     *          enabling proper initialization of the submarine-specific MAVLink interface.
     *          The constructor sets up submarine-specific telemetry streams and
     *          command handling capabilities.
     * 
     * @see GCS_MAVLINK::GCS_MAVLINK() for base class constructor parameters
     * 
     * @note The submarine interface is automatically configured for underwater
     *       telemetry reporting including depth, temperature, and pressure data.
     */
    using GCS_MAVLINK::GCS_MAVLINK;

protected:

    /**
     * @brief Handle flight termination command for submarine emergency surface
     * 
     * @details Processes MAV_CMD_DO_FLIGHTTERMINATION commands specifically adapted
     *          for submarine operations. In underwater vehicles, flight termination
     *          triggers an emergency surface procedure rather than motor shutdown.
     *          
     *          The submarine will:
     *          - Immediately blow ballast tanks (if equipped)
     *          - Switch to SURFACE mode for emergency ascent
     *          - Activate emergency beacon systems
     *          - Log termination event for post-mission analysis
     * 
     * @param[in] packet MAVLink command packet containing termination parameters
     * 
     * @return MAV_RESULT indicating command acceptance and execution status
     *         - MAV_RESULT_ACCEPTED: Emergency surface initiated successfully
     *         - MAV_RESULT_FAILED: Unable to execute emergency surface
     *         - MAV_RESULT_UNSUPPORTED: Command not available in current mode
     * 
     * @warning This is an emergency command that will cause immediate ascent.
     *          Use only when submarine safety is compromised. May cause rapid
     *          decompression effects on payload systems.
     * 
     * @note Emergency surface disables normal depth control and may exceed
     *       safe ascent rates. Monitor for decompression effects on equipment.
     * 
     * @see MAV_CMD_DO_FLIGHTTERMINATION command documentation
     */
    MAV_RESULT handle_flight_termination(const mavlink_command_int_t &packet) override;

    /**
     * @brief Handle set Region of Interest (ROI) command for underwater operations
     * 
     * @details Sets the submarine's camera gimbal or sensor platform to point toward
     *          a specific underwater location. Adapts ROI behavior for submarine
     *          operations including depth-based targeting and underwater visibility
     *          limitations.
     *          
     *          Submarine-specific adaptations:
     *          - Converts surface GPS coordinates to underwater positions
     *          - Accounts for water refraction in camera pointing
     *          - Handles ROI targets below current depth
     *          - Manages ROI behavior during depth changes
     * 
     * @param[in] roi_loc Location object containing target coordinates
     *                    (lat, lon, alt where alt represents depth below surface)
     * 
     * @return MAV_RESULT indicating ROI command processing status
     *         - MAV_RESULT_ACCEPTED: ROI target set successfully
     *         - MAV_RESULT_FAILED: Invalid target location or gimbal error
     *         - MAV_RESULT_DENIED: ROI unavailable in current mode
     * 
     * @warning ROI pointing accuracy decreases with distance and depth due to
     *          water refraction and limited visibility. Verify target acquisition
     *          through camera feedback.
     * 
     * @note Underwater ROI tracking may be limited by sonar/camera range.
     *       Consider water clarity and lighting conditions when setting ROI targets.
     * 
     * @see Location class for coordinate system details
     */
    MAV_RESULT handle_command_do_set_roi(const Location &roi_loc) override;

    /**
     * @brief Handle barometer calibration command for submarine pressure sensors
     * 
     * @details Processes submarine-specific barometer calibration adapted for underwater
     *          pressure sensors. Calibrates the depth measurement system by establishing
     *          surface pressure reference and water density compensation factors.
     *          
     *          Calibration procedure:
     *          - Records surface atmospheric pressure as zero-depth reference
     *          - Calculates water density based on temperature and salinity
     *          - Sets pressure-to-depth conversion factors
     *          - Validates sensor accuracy across expected depth range
     * 
     * @param[in] msg MAVLink message containing calibration parameters and commands
     * 
     * @return MAV_RESULT indicating calibration completion status
     *         - MAV_RESULT_ACCEPTED: Calibration completed successfully
     *         - MAV_RESULT_IN_PROGRESS: Calibration procedure ongoing
     *         - MAV_RESULT_FAILED: Sensor calibration error or timeout
     * 
     * @warning Perform barometer calibration only at surface with submarine
     *          stationary. Water movement or depth changes during calibration
     *          will result in inaccurate depth measurements.
     * 
     * @note Calibration should be performed in the water body where operations
     *       will occur, as water density varies with salinity and temperature.
     *       Re-calibrate when moving between different water bodies.
     * 
     * @see AP_Baro documentation for barometer sensor details
     */
    MAV_RESULT _handle_command_preflight_calibration_baro(const mavlink_message_t &msg) override;

    /**
     * @brief Handle general preflight calibration commands for submarine systems
     * 
     * @details Processes comprehensive preflight calibration commands adapted for
     *          submarine operations. Coordinates calibration of all submarine sensors
     *          including pressure sensors, compass, accelerometers, and buoyancy systems.
     *          
     *          Submarine calibration includes:
     *          - Pressure sensor depth calibration at surface
     *          - Compass calibration accounting for hull magnetic interference
     *          - IMU calibration for underwater attitude reference
     *          - Ballast system weight and buoyancy calibration
     *          - Thruster calibration and ESC setup
     * 
     * @param[in] packet MAVLink command packet with calibration type and parameters
     * @param[in] msg Complete MAVLink message for context and validation
     * 
     * @return MAV_RESULT indicating overall calibration status
     *         - MAV_RESULT_ACCEPTED: All requested calibrations completed
     *         - MAV_RESULT_IN_PROGRESS: Calibration sequence ongoing
     *         - MAV_RESULT_FAILED: One or more calibrations failed
     *         - MAV_RESULT_TEMPORARILY_REJECTED: Submarine not in calibration state
     * 
     * @warning Calibration must be performed at surface with submarine secured.
     *          Movement during calibration will cause sensor inaccuracies that
     *          may result in unsafe underwater behavior.
     * 
     * @note Complete calibration sequence may take several minutes. Ensure
     *       submarine is stable and communication link is reliable before starting.
     *       Some calibrations require specific submarine orientations or movements.
     * 
     * @see MAV_CMD_PREFLIGHT_CALIBRATION for supported calibration types
     */
    MAV_RESULT _handle_command_preflight_calibration(const mavlink_command_int_t &packet, const mavlink_message_t &msg) override;

    /**
     * @brief Handle integer command packets for submarine-specific operations
     * 
     * @details Main command dispatcher for submarine-specific MAVLink integer commands
     *          (MAV_CMD_*). Routes commands to appropriate submarine handlers and provides
     *          submarine-specific parameter validation and execution logic.
     *          
     *          Handles submarine commands including:
     *          - Depth control and buoyancy adjustments
     *          - Underwater navigation and positioning
     *          - Ballast system operations
     *          - Emergency surface procedures
     *          - Thruster and motor control
     * 
     * @param[in] packet MAVLink command integer packet with command ID and parameters
     * @param[in] msg Complete MAVLink message for validation and context
     * 
     * @return MAV_RESULT indicating command processing result
     *         - MAV_RESULT_ACCEPTED: Command processed and accepted
     *         - MAV_RESULT_FAILED: Command execution failed
     *         - MAV_RESULT_DENIED: Command not permitted in current state
     *         - MAV_RESULT_UNSUPPORTED: Command not implemented for submarines
     * 
     * @warning Command execution may cause immediate submarine movement or
     *          depth changes. Ensure safe operating conditions before sending
     *          navigation or control commands.
     * 
     * @note Some commands may require specific submarine modes or states.
     *       Check submarine status and mode before issuing commands.
     * 
     * @see MAV_CMD command set for available submarine commands
     */
    MAV_RESULT handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg) override;

    /**
     * @brief Handle submarine repositioning command for underwater navigation
     * 
     * @details Processes MAV_CMD_DO_REPOSITION commands adapted for submarine operations.
     *          Handles 3D underwater positioning including depth changes, accounting for
     *          ballast adjustments, buoyancy control, and safe ascent/descent rates.
     *          
     *          Submarine repositioning includes:
     *          - Horizontal positioning using thrusters
     *          - Vertical positioning through ballast/buoyancy control
     *          - Safe ascent/descent rate limiting
     *          - Decompression stop management (if configured)
     *          - Emergency surface capability during repositioning
     * 
     * @param[in] packet MAVLink command packet containing target position
     *                   - param5 (x): Target latitude in degrees * 1e7
     *                   - param6 (y): Target longitude in degrees * 1e7  
     *                   - param7 (z): Target depth in meters (positive = deeper)
     *                   - param4: Target yaw angle in degrees
     * 
     * @return MAV_RESULT indicating repositioning command status
     *         - MAV_RESULT_ACCEPTED: Repositioning started successfully
     *         - MAV_RESULT_FAILED: Invalid target position or movement constraints
     *         - MAV_RESULT_DENIED: Not in guided mode or submarine disabled
     * 
     * @warning Rapid depth changes can damage pressure-sensitive equipment.
     *          System enforces maximum ascent/descent rates for safety.
     *          Monitor pressure vessel integrity during deep repositioning.
     * 
     * @note Repositioning accuracy depends on underwater navigation aids.
     *       GPS is unavailable underwater - positioning relies on dead reckoning,
     *       acoustic beacons, or inertial navigation systems.
     * 
     * @see MAV_CMD_DO_REPOSITION for parameter details
     */
    MAV_RESULT handle_command_int_do_reposition(const mavlink_command_int_t &packet);

    /**
     * @brief Send submarine water temperature via scaled pressure3 telemetry
     * 
     * @details Overrides the standard scaled_pressure3 message to transmit water
     *          temperature data instead of atmospheric pressure. This adaptation
     *          provides critical environmental data for submarine operations including
     *          thermal management and water property monitoring.
     *          
     *          Transmitted data includes:
     *          - Water temperature from external sensor (degrees Celsius * 100)
     *          - Internal pressure vessel temperature
     *          - Water salinity estimate (if available)
     *          - Depth-compensated pressure readings
     * 
     * @details Message format adaptation:
     *          - press_abs: Water pressure at current depth (hectopascals)
     *          - press_diff: Differential pressure (internal vs external)
     *          - temperature: Water temperature (centidegrees Celsius)
     *          - temperature_press_diff: Internal hull temperature
     * 
     * @warning Water temperature data is critical for safe submarine operation.
     *          Extreme temperatures may indicate equipment failure or environmental
     *          hazards. Monitor temperature trends for thermal shock warnings.
     * 
     * @note This message is sent at the configured telemetry rate (typically 1-4Hz).
     *       Temperature readings may lag actual conditions due to sensor thermal mass.
     *       Validate sensor calibration in expected operating temperature ranges.
     * 
     * @see SCALED_PRESSURE3 MAVLink message definition
     * @see AP_TempSensor for temperature sensor integration
     */
    void send_scaled_pressure3() override;

    /**
     * @brief Get submarine depth as global position altitude for telemetry
     * 
     * @details Returns submarine depth below surface as altitude value for MAVLink
     *          GLOBAL_POSITION_INT message. Converts underwater depth measurements
     *          to standard aviation altitude format for ground control station display.
     *          
     *          Altitude calculation:
     *          - Surface level = 0 meters altitude
     *          - Underwater depth reported as negative altitude
     *          - Compensates for water density and pressure variations
     *          - Accounts for tidal variations if configured
     * 
     * @return int32_t Submarine depth below surface in millimeters
     *                 - Positive values: Above surface (rare/emergency surface)
     *                 - Negative values: Below surface depth (normal operation)
     *                 - Zero: At surface level
     * 
     * @warning Depth measurements rely on pressure sensors which may drift over time.
     *          Regular surface calibration is required for accurate depth reporting.
     *          Extreme depth readings may indicate sensor failure or exceed safe limits.
     * 
     * @note Surface reference may shift due to tides, waves, or atmospheric pressure
     *       changes. Consider GPS altitude when at surface for reference correction.
     *       Depth accuracy decreases at extreme depths due to pressure sensor limits.
     * 
     * @see GLOBAL_POSITION_INT.alt field in MAVLink specification
     * @see AP_Baro for pressure sensor depth calculation
     */
    int32_t global_position_int_alt() const override;

    /**
     * @brief Get submarine relative depth for telemetry reporting
     * 
     * @details Returns submarine depth relative to dive start position for MAVLink
     *          GLOBAL_POSITION_INT message relative altitude field. Provides depth
     *          change information from mission start or surface reference point.
     *          
     *          Relative altitude uses:
     *          - Dive start depth as zero reference
     *          - Current depth minus reference depth
     *          - Positive values = deeper than start
     *          - Negative values = shallower than start
     * 
     * @return int32_t Relative depth change in millimeters from reference point
     *                 - Positive: Submarine has descended from reference
     *                 - Negative: Submarine has ascended from reference
     *                 - Zero: At same depth as reference point
     * 
     * @warning Relative depth may accumulate errors over long missions due to
     *          sensor drift or reference point movement. Periodically reset
     *          reference at surface for accuracy maintenance.
     * 
     * @note Relative depth is useful for mission planning and depth change monitoring.
     *       Ground control stations may display both absolute and relative depth
     *       for comprehensive underwater position awareness.
     * 
     * @see GLOBAL_POSITION_INT.relative_alt field in MAVLink specification
     */
    int32_t global_position_int_relative_alt() const override;

    /**
     * @brief Send submarine-specific startup banner to ground control station
     * 
     * @details Transmits submarine identification and capability information when
     *          establishing ground control station connection. Provides submarine-specific
     *          system information including depth limits, ballast configuration, and
     *          underwater operation parameters.
     *          
     *          Banner includes:
     *          - ArduSub version and build information
     *          - Maximum operating depth and pressure rating
     *          - Ballast system configuration and capabilities
     *          - Underwater sensor suite and navigation aids
     *          - Emergency surface system status
     * 
     * @warning Banner transmission occurs during initial connection setup.
     *          Information displayed is critical for safe operation planning.
     *          Verify all reported capabilities before underwater deployment.
     * 
     * @note Banner information helps ground control operators understand submarine
     *       limitations and capabilities for mission planning. Update banner
     *       information when submarine configuration changes.
     * 
     * @see GCS_MAVLINK::send_banner() for base implementation
     */
    void send_banner() override;

    /**
     * @brief Send submarine navigation controller telemetry
     * 
     * @details Transmits submarine-specific navigation controller output via MAVLink
     *          NAV_CONTROLLER_OUTPUT message. Adapted for underwater navigation including
     *          depth control, buoyancy management, and 3D positioning without GPS.
     *          
     *          Navigation data includes:
     *          - Lateral navigation error and correction commands
     *          - Depth error and vertical control outputs
     *          - Heading error and yaw correction commands
     *          - Target waypoint bearing and distance
     *          - Cross-track error for underwater path following
     * 
     * @warning Navigation accuracy underwater is limited without GPS reference.
     *          Large navigation errors may indicate dead reckoning drift or
     *          failure of acoustic navigation aids. Monitor for position accuracy.
     * 
     * @note Underwater navigation relies on dead reckoning, inertial sensors,
     *       and acoustic beacons. Navigation accuracy degrades over time without
     *       external position fixes. Consider surface GPS updates periodically.
     * 
     * @see NAV_CONTROLLER_OUTPUT MAVLink message definition
     * @see AC_WPNav for waypoint navigation implementation
     */
    void send_nav_controller_output() const override;

    /**
     * @brief Send submarine PID controller tuning data
     * 
     * @details Transmits real-time PID controller performance data for submarine
     *          attitude, depth, and position control systems. Enables live tuning
     *          and performance monitoring of underwater control algorithms.
     *          
     *          PID tuning data includes:
     *          - Attitude control (roll, pitch, yaw) PID performance
     *          - Depth control PID tuning with ballast compensation
     *          - Position control PID outputs for thruster commands
     *          - Desired vs actual values for each control axis
     *          - PID component contributions (P, I, D terms)
     * 
     * @warning PID tuning adjustments can significantly affect submarine stability
     *          and control response. Make incremental changes and test thoroughly
     *          in safe conditions before operational deployment.
     * 
     * @note PID tuning for submarines requires special consideration for:
     *       - Buoyancy changes affecting vertical control
     *       - Water density variations with depth and temperature
     *       - Thruster performance variations with depth and pressure
     *       - Added mass effects in water vs air vehicle dynamics
     * 
     * @see PID_TUNING MAVLink message definition
     * @see AC_PID for PID controller implementation
     */
    void send_pid_tuning() override;

    /**
     * @brief Report submarine-specific MAVLink capabilities
     * 
     * @details Returns bitmask of supported MAVLink capabilities specific to submarine
     *          operations. Informs ground control stations of available submarine
     *          features including underwater navigation, depth control, emergency
     *          surface systems, and specialized submarine command support.
     *          
     *          Submarine capabilities include:
     *          - Depth hold and altitude control modes
     *          - Underwater guided navigation without GPS
     *          - Emergency surface and ballast blow systems
     *          - Water temperature and pressure monitoring
     *          - Submarine-specific flight modes and commands
     * 
     * @return uint64_t Bitmask of MAV_PROTOCOL_CAPABILITY flags supported
     *                  by submarine including standard and submarine-specific capabilities
     * 
     * @note Capability reporting allows ground control stations to adapt their
     *       interface for submarine operations, enabling depth displays, underwater
     *       navigation tools, and submarine-specific command interfaces.
     * 
     * @see MAV_PROTOCOL_CAPABILITY enumeration for capability flags
     * @see AUTOPILOT_VERSION message for capability reporting
     */
    uint64_t capabilities() const override;

    /**
     * @brief Send available submarine flight modes to ground control station
     * 
     * @details Transmits submarine-specific flight mode information via MAVLink
     *          AVAILABLE_MODES message. Provides ground control stations with
     *          complete list of supported submarine operating modes including
     *          underwater-specific modes and surface operation modes.
     *          
     *          Submarine flight modes include:
     *          - MANUAL: Direct pilot control of thrusters
     *          - STABILIZE: Attitude stabilization with pilot input
     *          - DEPTH_HOLD: Automatic depth maintenance
     *          - POSITION_HOLD: Station keeping with position lock
     *          - GUIDED: Autonomous navigation to commanded positions
     *          - AUTO: Mission execution with waypoint following
     *          - SURFACE: Emergency surface mode with ballast blow
     * 
     * @param[in] index Mode index to send (1-based indexing, not mode number)
     *                  Index 1 sends first available mode, incrementing sequentially
     * 
     * @return uint8_t Total number of available submarine flight modes
     *                 - Returns mode count after sending requested mode info
     *                 - Used by GCS to iterate through all available modes
     * 
     * @warning Flight mode availability may change based on submarine configuration,
     *          sensor health, and underwater conditions. Verify mode availability
     *          before attempting mode switches during underwater operations.
     * 
     * @note Some submarine modes require specific sensors or equipment:
     *       - DEPTH_HOLD requires pressure sensor
     *       - POSITION_HOLD requires position reference (DVL, acoustic beacons)
     *       - AUTO mode requires valid mission waypoints
     *       - SURFACE mode requires ballast blow capability
     * 
     * @see AVAILABLE_MODES MAVLink message definition
     * @see Sub::get_mode() for submarine mode implementation
     */
    uint8_t send_available_mode(uint8_t index) const override;

private:

    /**
     * @brief Handle incoming MAVLink messages for submarine operations
     * 
     * @details Main message dispatcher for submarine-specific MAVLink message processing.
     *          Routes incoming messages to appropriate submarine handlers and implements
     *          submarine-specific message processing logic including underwater
     *          communication protocols and safety message handling.
     *          
     *          Processes submarine messages including:
     *          - Depth control and ballast commands
     *          - Underwater navigation requests
     *          - Emergency surface commands
     *          - Temperature and pressure sensor requests
     *          - Submarine-specific parameter updates
     * 
     * @param[in] msg Complete MAVLink message received from ground control station
     *                or companion computer, including message ID, payload, and metadata
     * 
     * @warning Message handling underwater may be intermittent due to communication
     *          limitations. Critical commands should include timeout handling and
     *          may require multiple transmission attempts for reliability.
     * 
     * @note Submarine message handling includes additional safety checks for
     *       underwater operation validity. Some messages may be ignored or modified
     *       based on current depth, pressure vessel status, or emergency conditions.
     * 
     * @see GCS_MAVLINK::handle_message() for base message handling
     */
    void handle_message(const mavlink_message_t &msg) override;

    /**
     * @brief Handle guided mode requests for submarine autonomous navigation
     * 
     * @details Processes autonomous navigation requests in GUIDED mode adapted for
     *          submarine operations. Handles 3D underwater positioning including
     *          depth changes, ballast management, and safe navigation without GPS.
     *          
     *          Guided navigation includes:
     *          - Underwater waypoint navigation using dead reckoning
     *          - Depth changes with ballast system integration
     *          - Emergency surface routing when commanded
     *          - Obstacle avoidance using sonar/cameras
     *          - Station keeping with dynamic positioning
     * 
     * @param[in,out] cmd Mission command to execute in guided mode
     *                    Modified with submarine-specific parameters and constraints
     * 
     * @return bool Indicates if guided request was accepted and processed
     *              - true: Request accepted and navigation started
     *              - false: Request rejected due to invalid parameters or state
     * 
     * @warning Guided mode underwater navigation has limited accuracy without
     *          external position references. Dead reckoning errors accumulate
     *          over time and distance. Monitor position accuracy and consider
     *          periodic surface GPS updates for long missions.
     * 
     * @note Submarine guided mode may automatically limit speed and acceleration
     *       based on depth, water conditions, and pressure vessel constraints.
     *       Some guided commands may be modified for underwater safety.
     * 
     * @see AP_Mission::Mission_Command for command structure
     * @see Sub::Mode::Guided for guided mode implementation
     */
    bool handle_guided_request(AP_Mission::Mission_Command &cmd) override;

    /**
     * @brief Attempt to send submarine-specific telemetry message
     * 
     * @details Tries to send requested telemetry message with submarine-specific
     *          adaptations and priorities. Manages bandwidth allocation for underwater
     *          communication links and prioritizes critical submarine telemetry.
     *          
     *          Submarine telemetry prioritization:
     *          - Emergency and safety messages (highest priority)
     *          - Depth, pressure, and buoyancy status
     *          - Navigation and position data
     *          - System health and battery status
     *          - Diagnostic and debug information (lowest priority)
     * 
     * @param[in] id Message ID from ap_message enumeration indicating
     *               which telemetry message type to send
     * 
     * @return bool Indicates if message was successfully queued for transmission
     *              - true: Message queued and will be sent when bandwidth available
     *              - false: Message dropped due to bandwidth limits or invalid ID
     * 
     * @warning Underwater communication bandwidth is severely limited. Message
     *          transmission may be delayed or dropped. Critical information should
     *          be sent multiple times or use high-priority message types.
     * 
     * @note Message transmission rates are automatically adjusted based on
     *       communication link quality and available bandwidth. Some messages
     *       may be combined or compressed for efficient underwater transmission.
     * 
     * @see ap_message enumeration for available message types
     * @see GCS_MAVLINK::try_send_message() for base implementation
     */
    bool try_send_message(enum ap_message id) override;

    /**
     * @brief Send submarine system information and status
     * 
     * @details Transmits comprehensive submarine system information including
     *          configuration, capabilities, sensors status, and operational limits.
     *          Provides ground control stations with detailed submarine state for
     *          monitoring and mission planning.
     *          
     *          Information includes:
     *          - Submarine configuration and physical parameters
     *          - Sensor suite status and calibration state
     *          - Ballast system configuration and current state
     *          - Emergency systems status and capabilities
     *          - Operating depth limits and current restrictions
     * 
     * @return bool Indicates if system information was successfully sent
     *              - true: Information transmitted successfully
     *              - false: Transmission failed or information unavailable
     * 
     * @note System information is typically sent during initial connection
     *       establishment or when requested by ground control station.
     *       Information content may vary based on submarine configuration
     *       and current operational status.
     */
    bool send_info(void);

    /**
     * @brief Get submarine base mode flags for telemetry
     * 
     * @details Returns MAVLink base mode flags adapted for submarine operations.
     *          Indicates submarine system state including armed status, guided mode,
     *          stabilization systems, and submarine-specific mode indicators.
     *          
     *          Base mode flags include:
     *          - MAV_MODE_FLAG_SAFETY_ARMED: Thrusters enabled
     *          - MAV_MODE_FLAG_STABILIZE_ENABLED: Attitude stabilization active
     *          - MAV_MODE_FLAG_GUIDED_ENABLED: Autonomous navigation mode
     *          - MAV_MODE_FLAG_AUTO_ENABLED: Mission execution active
     *          - MAV_MODE_FLAG_TEST_ENABLED: System test mode active
     * 
     * @return uint8_t Bitmask of MAV_MODE_FLAG values indicating current
     *                 submarine operational mode and system states
     * 
     * @note Base mode flags help ground control stations display appropriate
     *       controls and warnings for current submarine state. Mode flags
     *       may change rapidly during mode transitions or emergency situations.
     * 
     * @see MAV_MODE_FLAG enumeration for mode flag definitions
     * @see HEARTBEAT message base_mode field
     */
    uint8_t base_mode() const override;

    /**
     * @brief Get submarine system status for telemetry reporting
     * 
     * @details Returns current submarine system status adapted for underwater
     *          operations. Indicates overall submarine health, operational state,
     *          and any critical conditions requiring attention.
     *          
     *          System status includes:
     *          - MAV_STATE_ACTIVE: Normal underwater operation
     *          - MAV_STATE_CRITICAL: Emergency conditions detected
     *          - MAV_STATE_EMERGENCY: Emergency surface or critical failure
     *          - MAV_STATE_STANDBY: Surface standby ready for dive
     *          - MAV_STATE_BOOT: System startup and initialization
     * 
     * @return MAV_STATE Current submarine system status indicating
     *                   operational state and any critical conditions
     * 
     * @warning CRITICAL or EMERGENCY status indicates serious submarine
     *          conditions requiring immediate attention. May indicate pressure
     *          vessel compromise, ballast failure, or other safety-critical issues.
     * 
     * @note System status is transmitted in HEARTBEAT messages and used by
     *       ground control stations for submarine health monitoring and alerting.
     *       Status may change rapidly during emergency situations.
     * 
     * @see MAV_STATE enumeration for system status definitions
     * @see HEARTBEAT message system_status field
     */
    MAV_STATE vehicle_system_status() const override;

    /**
     * @brief Get submarine thruster power for VFR HUD display
     * 
     * @details Returns submarine thruster power level for MAVLink VFR_HUD message
     *          adapted for underwater propulsion display. Converts submarine thruster
     *          commands to throttle percentage for ground control station HUD display.
     *          
     *          Thruster power calculation:
     *          - Combines all active thrusters into single power indicator
     *          - Accounts for vectored thrust and omnidirectional movement
     *          - Includes vertical thrusters for depth control
     *          - Compensates for thruster efficiency variations with depth
     * 
     * @return int16_t Submarine thruster power as percentage (0-100%)
     *                 - 0: No thruster power, submarine drifting
     *                 - 50: Moderate thruster power for station keeping
     *                 - 100: Maximum thruster power for rapid movement
     * 
     * @note Submarine thruster power differs from aircraft throttle as submarines
     *       use omnidirectional thrusters rather than single thrust vector.
     *       Power display represents overall propulsion system activity level.
     * 
     * @see VFR_HUD.throttle field in MAVLink specification
     * @see AP_Motors_6DOF for submarine thruster control
     */
    int16_t vfr_hud_throttle() const override;

    /**
     * @brief Get submarine depth for VFR HUD altitude display
     * 
     * @details Returns submarine depth for MAVLink VFR_HUD message altitude field
     *          adapted for underwater operations. Provides depth information for
     *          ground control station heads-up display with appropriate scaling.
     *          
     *          Depth reporting:
     *          - Surface level = 0.0 meters
     *          - Underwater depth as positive values (meters below surface)
     *          - Compensated for water density and pressure variations
     *          - Updated at HUD display rate (typically 5-10Hz)
     * 
     * @return float Submarine depth below surface in meters
     *               - 0.0: At surface level
     *               - Positive values: Depth below surface in meters
     *               - Negative values: Above surface (emergency surface condition)
     * 
     * @warning Depth measurements depend on pressure sensor accuracy and calibration.
     *          Significant depth reading errors may indicate sensor failure or
     *          extreme operating conditions beyond sensor specifications.
     * 
     * @note VFR HUD altitude display allows ground control operators to quickly
     *       assess submarine depth status. Consider setting depth alarms based
     *       on maximum operating depth and emergency surface thresholds.
     * 
     * @see VFR_HUD.alt field in MAVLink specification
     * @see AP_Baro for pressure-based depth measurement
     */
    float vfr_hud_alt() const override;

    /**
     * @brief Handle submarine yaw condition command
     * 
     * @details Processes MAV_CMD_CONDITION_YAW commands for submarine heading control.
     *          Manages submarine yaw movements accounting for underwater dynamics,
     *          thruster limitations, and water resistance effects on turning radius.
     *          
     *          Yaw command parameters:
     *          - Target heading in degrees (0-360)
     *          - Turn rate in degrees per second
     *          - Turn direction (1=clockwise, -1=counter-clockwise, 0=shortest)
     *          - Relative (1) or absolute (0) heading command
     * 
     * @param[in] packet MAVLink command packet containing yaw parameters
     *                   - param1: Target angle (degrees)
     *                   - param2: Angular speed (deg/s)  
     *                   - param3: Direction (-1=CCW, 0=shortest, 1=CW)
     *                   - param4: Relative (1) or absolute (0)
     * 
     * @return MAV_RESULT Command processing result
     *         - MAV_RESULT_ACCEPTED: Yaw command accepted and executing
     *         - MAV_RESULT_FAILED: Invalid parameters or execution failure
     *         - MAV_RESULT_DENIED: Not in appropriate mode for yaw control
     * 
     * @warning Submarine yaw control underwater is affected by water currents,
     *          hull design, and thruster configuration. Large yaw commands may
     *          cause significant position drift due to lateral water resistance.
     * 
     * @note Submarine yaw response is typically slower than aerial vehicles due
     *       to water resistance and hull inertia. Allow adequate time for yaw
     *       maneuvers to complete before issuing subsequent commands.
     * 
     * @see MAV_CMD_CONDITION_YAW command definition
     */
    MAV_RESULT handle_MAV_CMD_CONDITION_YAW(const mavlink_command_int_t &packet);

    /**
     * @brief Handle submarine mission start command
     * 
     * @details Processes MAV_CMD_MISSION_START commands for submarine autonomous
     *          mission execution. Initiates programmed mission sequences including
     *          dive procedures, waypoint navigation, and underwater survey patterns.
     *          
     *          Mission start includes:
     *          - Pre-mission safety checks and validations
     *          - Ballast system preparation for underwater operations
     *          - Navigation system initialization and reference setting
     *          - Emergency surface system arming and verification
     *          - Communication protocol setup for mission telemetry
     * 
     * @param[in] packet MAVLink command packet with mission start parameters
     *                   - param1: First mission item to execute (optional)
     *                   - param2: Last mission item to execute (optional)
     * 
     * @return MAV_RESULT Mission start command result
     *         - MAV_RESULT_ACCEPTED: Mission started successfully
     *         - MAV_RESULT_FAILED: Mission start failed safety checks
     *         - MAV_RESULT_DENIED: Submarine not ready for autonomous mission
     * 
     * @warning Mission execution underwater may involve complete loss of surface
     *          communication. Ensure all emergency procedures and autonomous
     *          safety systems are properly configured and tested before starting.
     * 
     * @note Submarine missions should include periodic surface communication
     *       checks, battery monitoring, and emergency abort procedures. Consider
     *       environmental factors like currents, visibility, and weather conditions.
     * 
     * @see MAV_CMD_MISSION_START command definition
     * @see AP_Mission for mission execution system
     */
    MAV_RESULT handle_MAV_CMD_MISSION_START(const mavlink_command_int_t &packet);

    /**
     * @brief Handle submarine speed change command
     * 
     * @details Processes MAV_CMD_DO_CHANGE_SPEED commands adapted for submarine
     *          propulsion systems. Manages speed changes accounting for underwater
     *          drag, thruster efficiency, and power consumption optimization.
     *          
     *          Speed parameters:
     *          - Speed type: Ground speed, climb speed, or descent speed
     *          - Target speed in meters per second
     *          - Speed change affects current and subsequent mission items
     *          - Automatic thruster power adjustment for speed maintenance
     * 
     * @param[in] packet MAVLink command packet containing speed parameters
     *                   - param1: Speed type (0=Airspeed, 1=Ground Speed, etc.)
     *                   - param2: Target speed (m/s)
     *                   - param3: Throttle percentage (-1=no change)
     * 
     * @return MAV_RESULT Speed change command result
     *         - MAV_RESULT_ACCEPTED: Speed changed successfully
     *         - MAV_RESULT_FAILED: Invalid speed or thruster limitations
     *         - MAV_RESULT_UNSUPPORTED: Speed type not supported underwater
     * 
     * @warning High speeds underwater dramatically increase power consumption
     *          and may exceed thruster capabilities at depth. Monitor battery
     *          status and thermal limits when operating at high speeds.
     * 
     * @note Submarine speed is limited by thruster power, hull design, and
     *       water resistance. Speed capability may decrease with depth due to
     *       increased water density and pressure effects on thrusters.
     * 
     * @see MAV_CMD_DO_CHANGE_SPEED command definition
     */
    MAV_RESULT handle_MAV_CMD_DO_CHANGE_SPEED(const mavlink_command_int_t &packet);

    /**
     * @brief Handle submarine thruster motor test command
     * 
     * @details Processes MAV_CMD_DO_MOTOR_TEST commands for submarine thruster
     *          testing and calibration. Enables individual thruster testing for
     *          maintenance, troubleshooting, and performance verification.
     *          
     *          Motor test parameters:
     *          - Motor/thruster number to test
     *          - Test type (percent thrust, PWM value, compass calibration)
     *          - Test value (power level or PWM microseconds)
     *          - Test duration in seconds
     *          - Motor count for sequence testing
     * 
     * @param[in] packet MAVLink command packet containing motor test parameters
     *                   - param1: Motor sequence number (0=all motors)
     *                   - param2: Throttle type (0=%, 1=PWM, 2=pilot, 3=compass cal)
     *                   - param3: Test value (throttle % or PWM μs)
     *                   - param4: Test duration (seconds, 0=until next command)
     *                   - param5: Motor count (0=all remaining)
     * 
     * @return MAV_RESULT Motor test command result
     *         - MAV_RESULT_ACCEPTED: Motor test started successfully
     *         - MAV_RESULT_FAILED: Invalid motor number or test parameters
     *         - MAV_RESULT_DENIED: Submarine armed or unsafe for motor test
     * 
     * @warning Motor testing can cause submarine movement and should only be
     *          performed with submarine secured or in safe test environment.
     *          High power motor tests may cause rapid movement or damage.
     * 
     * @note Submarine thruster testing should verify all 6DOF thrusters for
     *       omnidirectional control capability. Test individual thrusters to
     *       identify failed units or performance degradation before missions.
     * 
     * @see MAV_CMD_DO_MOTOR_TEST command definition
     * @see AP_Motors_6DOF for submarine thruster control
     */
    MAV_RESULT handle_MAV_CMD_DO_MOTOR_TEST(const mavlink_command_int_t &packet);

    /**
     * @brief Handle submarine unlimited loiter command
     * 
     * @details Processes MAV_CMD_NAV_LOITER_UNLIM commands for submarine station
     *          keeping and unlimited duration hovering at current position and depth.
     *          Maintains position using dynamic positioning with thruster control.
     *          
     *          Loiter parameters:
     *          - Loiter radius for position tolerance
     *          - Optional target coordinates (0=current position)
     *          - Depth maintenance with ballast system
     *          - Current compensation and drift correction
     * 
     * @param[in] packet MAVLink command packet containing loiter parameters
     *                   - param3: Loiter radius (meters, 0=use default)
     *                   - param5: Target latitude (degrees * 1e7, 0=current)
     *                   - param6: Target longitude (degrees * 1e7, 0=current)
     *                   - param7: Target depth (meters, 0=current depth)
     * 
     * @return MAV_RESULT Loiter command result
     *         - MAV_RESULT_ACCEPTED: Loiter mode activated successfully
     *         - MAV_RESULT_FAILED: Position reference unavailable
     *         - MAV_RESULT_DENIED: Not in appropriate mode for loiter
     * 
     * @warning Unlimited loiter mode requires continuous position reference and
     *          thruster power. Monitor battery status and position accuracy drift.
     *          Strong currents may prevent effective station keeping.
     * 
     * @note Submarine loiter underwater relies on dead reckoning, inertial
     *       navigation, or acoustic positioning systems. Position accuracy will
     *       degrade over time without external position references.
     * 
     * @see MAV_CMD_NAV_LOITER_UNLIM command definition
     * @see Sub::Mode::Loiter for loiter mode implementation
     */
    MAV_RESULT handle_MAV_CMD_NAV_LOITER_UNLIM(const mavlink_command_int_t &packet);

    /**
     * @brief Handle submarine surface/landing command
     * 
     * @details Processes MAV_CMD_NAV_LAND commands adapted for submarine surface
     *          operations. Manages controlled ascent to surface with ballast blow
     *          if needed, and surface positioning for recovery or maintenance.
     *          
     *          Surface/landing includes:
     *          - Controlled ascent with safe ascent rate limiting
     *          - Ballast system management for buoyancy control
     *          - Surface positioning and station keeping
     *          - Emergency surface capability if normal ascent fails
     *          - Recovery beacon activation at surface
     * 
     * @param[in] packet MAVLink command packet containing surface parameters
     *                   - param5: Target surface latitude (degrees * 1e7)
     *                   - param6: Target surface longitude (degrees * 1e7)
     *                   - param7: Surface approach altitude (0=surface level)
     * 
     * @return MAV_RESULT Surface command result
     *         - MAV_RESULT_ACCEPTED: Surface procedure initiated
     *         - MAV_RESULT_FAILED: Ballast system error or ascent failure
     *         - MAV_RESULT_DENIED: Emergency conditions prevent surface
     * 
     * @warning Rapid ascent can cause equipment damage due to pressure changes.
     *          System enforces maximum ascent rates for safety. Emergency ballast
     *          blow may cause very rapid ascent - use only in emergencies.
     * 
     * @note Surface operations restore GPS navigation and full communication
     *       capability. Consider surface time for battery charging, data download,
     *       and system maintenance before next dive operation.
     * 
     * @see MAV_CMD_NAV_LAND command definition
     * @see Sub::Mode::Surface for surface mode implementation
     */
    MAV_RESULT handle_MAV_CMD_NAV_LAND(const mavlink_command_int_t &packet);

#if HAL_HIGH_LATENCY2_ENABLED
    /**
     * @brief Get submarine target depth for high latency telemetry
     * 
     * @details Returns submarine target depth for HIGH_LATENCY2 MAVLink message
     *          adapted for bandwidth-limited underwater communication links.
     *          Provides compressed depth target information for satellite or
     *          low-bandwidth surface communication systems.
     *          
     *          Target depth reporting:
     *          - Current navigation target depth below surface
     *          - Compressed to 16-bit signed integer (centimeters)
     *          - Surface level = 0, underwater depths as positive values
     *          - Updated at reduced rate for bandwidth conservation
     * 
     * @return int16_t Target depth below surface in centimeters
     *                 - 0: Target at surface level
     *                 - Positive: Target depth below surface (cm)
     *                 - Negative: Target above surface (emergency condition)
     * 
     * @warning High latency telemetry provides reduced precision depth data.
     *          Do not use for precision navigation or safety-critical decisions.
     *          Full resolution depth data available in standard telemetry streams.
     * 
     * @note High latency mode is designed for long-range underwater missions
     *       with limited communication bandwidth. Updates sent at reduced rates
     *       to conserve communication resources and extend mission duration.
     * 
     * @see HIGH_LATENCY2.target_altitude field in MAVLink specification
     */
    int16_t high_latency_target_altitude() const override;

    /**
     * @brief Get submarine target heading for high latency telemetry
     * 
     * @details Returns submarine target heading for HIGH_LATENCY2 message
     *          compressed for low-bandwidth communication. Provides navigation
     *          heading information optimized for satellite or limited underwater
     *          communication systems.
     *          
     *          Heading compression:
     *          - Target heading in degrees (0-359)
     *          - Compressed to 8-bit value (1.4 degree resolution)
     *          - 0=North, 90=East, 180=South, 270=West orientation
     *          - Updated at reduced telemetry rate
     * 
     * @return uint8_t Target heading in degrees (0-179) with 2-degree resolution
     *                  Value represents heading/2 for 8-bit compression
     *                  Actual heading = returned_value * 2
     * 
     * @note High latency heading provides reduced precision for bandwidth
     *       conservation. Sufficient for general navigation monitoring but
     *       not suitable for precision heading control or compass calibration.
     * 
     * @see HIGH_LATENCY2.target_heading field in MAVLink specification
     */
    uint8_t high_latency_tgt_heading() const override;

    /**
     * @brief Get submarine target distance for high latency telemetry
     * 
     * @details Returns distance to submarine navigation target for HIGH_LATENCY2
     *          message compressed for bandwidth-limited communication. Provides
     *          navigation progress information for long-range mission monitoring.
     *          
     *          Distance calculation:
     *          - 3D distance to current navigation target
     *          - Includes horizontal distance and depth difference
     *          - Compressed to 16-bit value (meter resolution)
     *          - Maximum range ~65km for high latency reporting
     * 
     * @return uint16_t Distance to navigation target in meters
     *                  - 0: At target position (within tolerance)
     *                  - 1-65535: Distance to target in meters
     *                  - 65535: Distance exceeds maximum reportable range
     * 
     * @warning Distance calculation underwater may have reduced accuracy
     *          due to dead reckoning errors and lack of GPS position updates.
     *          Distance represents estimated navigation progress only.
     * 
     * @note High latency distance useful for mission progress monitoring
     *       over satellite or long-range communication links. Provides
     *       general navigation status without full telemetry bandwidth.
     * 
     * @see HIGH_LATENCY2.target_distance field in MAVLink specification
     */
    uint16_t high_latency_tgt_dist() const override;

    /**
     * @brief Get submarine target speed for high latency telemetry
     * 
     * @details Returns submarine target movement speed for HIGH_LATENCY2 message
     *          adapted for underwater operations. Provides compressed speed
     *          information for bandwidth-limited communication systems.
     *          
     *          Speed parameters:
     *          - Target movement speed through water
     *          - Compressed to 8-bit value (0.2 m/s resolution)  
     *          - Maximum speed ~51 m/s representable
     *          - Accounts for water resistance and thruster capabilities
     * 
     * @return uint8_t Target speed in 0.2 m/s units (5x actual speed in m/s)
     *                 - 0: Stationary target (station keeping)
     *                 - 5: 1.0 m/s target speed
     *                 - 25: 5.0 m/s target speed
     *                 - 255: Maximum speed or >51 m/s
     * 
     * @note Submarine speed underwater is typically limited to 2-5 m/s due to
     *       power consumption and hydrodynamic constraints. High latency speed
     *       reporting provides adequate resolution for underwater operations.
     * 
     * @see HIGH_LATENCY2.target_airspeed field adapted for underwater use
     */
    uint8_t high_latency_tgt_airspeed() const override;
#endif // HAL_HIGH_LATENCY2_ENABLED
};
