/**
 * @file GCS_MAVLink_Plane.h
 * @brief ArduPlane-specific MAVLink Ground Control Station communication interface
 * 
 * @details This header defines the GCS_MAVLINK_Plane class which extends the base 
 *          MAVLink GCS functionality with fixed-wing aircraft specific features.
 *          Handles plane-specific message types, flight modes, and control logic
 *          for traditional fixed-wing and VTOL (Vertical Take-Off and Landing) aircraft.
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) 2009-2024 ArduPilot Project. All rights reserved.
 * @license GPLv3+ - GNU General Public License version 3 or later
 * 
 * Key Features:
 * - Fixed-wing specific MAVLink message handling
 * - VTOL transition command processing
 * - Airspeed and angle-of-attack telemetry
 * - Plane-specific flight mode management
 * - Advanced mission command processing for fixed-wing operations
 * - Wind estimation and reporting
 * - Specialized PID tuning interfaces for plane control surfaces
 * 
 * Integration with ArduPilot Systems:
 * - Inherits from GCS_MAVLink base class for core protocol handling
 * - Integrates with QuadPlane system for VTOL functionality
 * - Connects to AP_Airspeed for airspeed measurement and reporting
 * - Uses AP_Logger for flight data logging and telemetry
 */

#pragma once

#include <GCS_MAVLink/GCS.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Airspeed/AP_Airspeed_config.h>
#include "quadplane.h"
#include "defines.h"

/**
 * @class GCS_MAVLINK_Plane
 * @brief ArduPlane-specific Ground Control Station MAVLink communication handler
 * 
 * @details Extends the base GCS_MAVLINK class to provide fixed-wing aircraft specific
 *          MAVLink message processing, telemetry streaming, and command handling.
 *          This class implements the MAVLink protocol interface for ArduPlane,
 *          supporting both traditional fixed-wing and VTOL aircraft configurations.
 * 
 * Architecture Overview:
 * - Inherits core MAVLink functionality from GCS_MAVLINK base class
 * - Overrides virtual methods to provide plane-specific implementations
 * - Handles fixed-wing specific message types and flight modes
 * - Integrates with QuadPlane for VTOL transition management
 * - Provides specialized telemetry for airspeed, wind, and flight dynamics
 * 
 * Key Responsibilities:
 * - Process incoming MAVLink commands with plane-specific validation
 * - Generate telemetry streams optimized for fixed-wing operations
 * - Handle mission commands specific to fixed-wing flight patterns
 * - Manage VTOL state transitions and reporting
 * - Provide real-time flight data including airspeed, wind, and attitudes
 * - Support advanced features like autotune, parachute deployment, and motor testing
 * 
 * Protocol Compliance:
 * - Implements MAVLink 2.0 protocol specification
 * - Supports message signing for secure communications
 * - Provides backward compatibility with MAVLink 1.0 when required
 * - Handles both COMMAND_LONG and COMMAND_INT message types
 * 
 * Performance Characteristics:
 * - Optimized for real-time telemetry streaming at configurable rates
 * - Minimal latency for critical flight control commands
 * - Efficient message packing for bandwidth-constrained radio links
 * - Adaptive rate control based on link capacity and message priority
 * 
 * Safety Features:
 * - Command validation with range checking and safety interlocks
 * - Failsafe integration for communication loss scenarios
 * - Parameter change validation with flight safety considerations
 * - Emergency command processing with immediate response capability
 * 
 * @note This class is instantiated automatically by the GCS system and should not
 *       be created directly by user code. Access is provided through the global
 *       gcs() function which returns the active GCS instance.
 * 
 * @warning Modifications to this class can affect flight safety. All changes
 *          must be thoroughly tested in SITL simulation before flight testing.
 * 
 * @see GCS_MAVLINK Base class documentation for inherited functionality
 * @see ArduPlane documentation for vehicle-specific flight modes and parameters
 * @see MAVLink protocol specification at https://mavlink.io/
 */
class GCS_MAVLINK_Plane : public GCS_MAVLINK
{

public:
    
    /**
     * @brief Default constructor inherited from base GCS_MAVLINK class
     * @details Uses the base class constructor to initialize MAVLink communication
     *          parameters including system ID, component ID, and communication channel.
     *          The ArduPlane-specific functionality is added through method overrides.
     */
    using GCS_MAVLINK::GCS_MAVLINK;

protected:

#if HAL_LOGGING_ENABLED
    /**
     * @brief Get the logging bitmask for radio/power management messages
     * @return uint32_t Bitmask value MASK_LOG_PM for power management logging
     * @details Override of base class method to specify which log messages should
     *          be recorded when radio telemetry logging is enabled. Returns the
     *          power management mask to log battery and power-related telemetry.
     */
    uint32_t log_radio_bit() const override { return MASK_LOG_PM; }
#endif

#if AP_MAVLINK_MISSION_SET_CURRENT_ENABLED
    /**
     * @brief Handle MAVLink mission set current command for plane-specific validation
     * @param mission Reference to the AP_Mission object managing waypoint navigation
     * @param msg MAVLink message containing the mission set current command
     * @details Processes requests to change the current active mission item with
     *          plane-specific validation. Ensures the target mission item is valid
     *          for fixed-wing flight characteristics and current aircraft state.
     * @note Only compiled when AP_MAVLINK_MISSION_SET_CURRENT_ENABLED is defined
     * @see AP_Mission::set_current_cmd() for mission item validation logic
     */
    void handle_mission_set_current(AP_Mission &mission, const mavlink_message_t &msg) override;
#endif

    /**
     * @brief Handle preflight calibration commands for plane-specific sensors
     * @param packet MAVLink command packet containing calibration parameters
     * @param msg Original MAVLink message for additional context
     * @return MAV_RESULT Command execution result (ACCEPTED, DENIED, etc.)
     * @details Processes preflight calibration requests including:
     *          - Airspeed sensor calibration for pitot tube systems
     *          - Compass calibration with motor interference compensation
     *          - Accelerometer calibration for precise attitude estimation
     *          - Barometer calibration for altitude reference
     * @warning Vehicle must be disarmed before calibration procedures
     * @see MAV_CMD_PREFLIGHT_CALIBRATION documentation for parameter details
     */
    MAV_RESULT handle_command_preflight_calibration(const mavlink_command_int_t &packet, const mavlink_message_t &msg) override;
    
    /**
     * @brief Handle MAVLink COMMAND_INT packets with plane-specific processing
     * @param packet Command packet containing command ID and parameters
     * @param msg Original MAVLink message for context and routing
     * @return MAV_RESULT Command execution result indicating success or failure
     * @details Primary command dispatcher for COMMAND_INT messages, routing to
     *          appropriate handlers based on command ID. Supports plane-specific
     *          commands including VTOL transitions, speed changes, and navigation.
     * @note COMMAND_INT provides higher precision coordinates than COMMAND_LONG
     * @see handle_command_int_* methods for specific command implementations
     */
    MAV_RESULT handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg) override;
    
    /**
     * @brief Handle command to set the current mission item
     * @param packet Command packet with mission item index and parameters
     * @return MAV_RESULT Command execution result
     * @details Changes the active mission item index with validation for plane
     *          flight characteristics. Ensures target waypoint is reachable and
     *          compatible with current flight mode and aircraft capabilities.
     * @see AP_Mission::set_current_cmd() for mission management details
     */
    MAV_RESULT handle_command_do_set_mission_current(const mavlink_command_int_t &packet) override;

    /**
     * @brief Send position target information for guided mode operations
     * @details Transmits POSITION_TARGET_GLOBAL_INT messages containing the current
     *          target position for guided flight modes. Includes target coordinates,
     *          velocities, and control flags indicating which parameters are active.
     * @note Only sends when in guided mode with active position targets
     * @see POSITION_TARGET_GLOBAL_INT message definition in MAVLink specification
     */
    void send_position_target_global_int() override;

    /**
     * @brief Send angle of attack and sideslip angle telemetry
     * @details Transmits AOA_SSA (Angle of Attack and Sideslip Angle) message
     *          containing aerodynamic angle measurements critical for fixed-wing
     *          flight analysis and control system tuning.
     * @note Requires airspeed sensor and calibrated angle-of-attack measurement
     * @see AOA_SSA message definition for data format details
     */
    void send_aoa_ssa();
    
    /**
     * @brief Send current aircraft attitude information
     * @details Override of base method to send ATTITUDE message with plane-specific
     *          attitude data including roll, pitch, yaw angles and angular rates.
     *          Optimized for fixed-wing telemetry requirements and update rates.
     * @note Sent at high frequency (typically 10-50Hz) for flight control monitoring
     * @see ATTITUDE message definition in MAVLink specification
     */
    void send_attitude() const override;
    
    /**
     * @brief Send attitude target information for guided attitude control
     * @details Transmits ATTITUDE_TARGET message containing the desired attitude
     *          setpoints when in guided attitude control mode. Used for advanced
     *          flight control and autopilot integration with external systems.
     * @see ATTITUDE_TARGET message definition for parameter details
     */
    void send_attitude_target() override;
    
    /**
     * @brief Send wind estimation telemetry
     * @details Transmits WIND message containing estimated wind speed and direction
     *          derived from airspeed, ground speed, and heading measurements.
     *          Critical for fixed-wing flight planning and performance analysis.
     * @note Wind estimation requires airspeed sensor for accuracy
     * @see WIND message definition and wind estimation algorithms
     */
    void send_wind() const;

    /**
     * @brief Check if telemetry stream rates should be persisted across reboots
     * @return bool Always returns true for ArduPlane to maintain stream configuration
     * @details ArduPlane always persists stream rates to maintain consistent telemetry
     *          configuration across power cycles, ensuring reliable ground station
     *          communication in operational environments.
     */
    bool persist_streamrates() const override { return true; }

    /**
     * @brief Get MAVLink capabilities bitmask for ArduPlane features
     * @return uint64_t Bitmask of supported MAVLink capabilities
     * @details Returns capability flags indicating supported features such as:
     *          - Mission planning and execution
     *          - Parameter management
     *          - Flight mode changes
     *          - VTOL operations (if QuadPlane enabled)
     *          - Terrain following and obstacle avoidance
     * @see MAV_PROTOCOL_CAPABILITY enum for available capability flags
     */
    uint64_t capabilities() const override;

    /**
     * @brief Send navigation controller output telemetry
     * @details Transmits NAV_CONTROLLER_OUTPUT message containing navigation
     *          controller internal states including cross-track error, bearing
     *          error, and target bearing. Essential for navigation performance
     *          analysis and autopilot tuning.
     * @see NAV_CONTROLLER_OUTPUT message definition for field descriptions
     */
    void send_nav_controller_output() const override;
    
    /**
     * @brief Send PID tuning information for control system analysis
     * @details Transmits PID_TUNING messages for active control loops including
     *          pitch, roll, and yaw controllers. Provides real-time insight into
     *          control system performance for tuning and optimization.
     * @note Requires LOG_PIDTUNING parameter to be enabled for transmission
     * @see PID_TUNING message definition and control system documentation
     */
    void send_pid_tuning() override;

    /**
     * @brief Handle manual control input from RC transmitter or joystick
     * @param packet MAVLink manual control packet with axis values
     * @param tnow Current timestamp in milliseconds
     * @details Processes manual control inputs for direct pilot override or
     *          assisted flight modes. Handles plane-specific control mapping
     *          including throttle, elevator, aileron, and rudder channels.
     * @note Input values are normalized to -1000 to +1000 range
     * @see MANUAL_CONTROL message definition for axis assignments
     */
    void handle_manual_control_axes(const mavlink_manual_control_t &packet, const uint32_t tnow) override;
    
    /**
     * @brief Handle precision landing target information
     * @param packet Landing target message with position and orientation
     * @param timestamp_ms Message timestamp for position estimation
     * @details Processes landing target updates for precision landing operations.
     *          Integrates target position into navigation system for automated
     *          precision approaches and landings on marked targets.
     * @note Requires precision landing hardware and software configuration
     * @see LANDING_TARGET message definition and precision landing documentation
     */
    void handle_landing_target(const mavlink_landing_target_t &packet, uint32_t timestamp_ms) override;

    /**
     * @brief Send available flight mode information to ground control station
     * @param index Mode index (1-based) to send information for
     * @return uint8_t Total number of available flight modes
     * @details Responds to requests for available flight mode information by
     *          sending mode details including name, description, and capabilities.
     *          Used by ground control stations to populate flight mode selection UI.
     * @note Index parameter starts at 1, not 0
     * @see AVAILABLE_MODES message definition for transmitted data format
     */
    uint8_t send_available_mode(uint8_t index) const override;

private:

    /**
     * @brief Send PID controller information for a specific control axis
     * @param pid_info Pointer to PID controller data structure
     * @param axis Control axis identifier (roll, pitch, yaw, etc.)
     * @param achieved Actual achieved value for the controlled parameter
     * @details Helper method to format and send PID_TUNING messages containing
     *          controller gains, errors, and outputs for real-time tuning analysis.
     *          Used internally by send_pid_tuning() to transmit individual axis data.
     * @note Internal method not exposed to external callers
     * @see send_pid_tuning() for public interface to PID telemetry
     */
    void send_pid_info(const struct AP_PIDInfo *pid_info, const uint8_t axis, const float achieved);

    /**
     * @brief Main MAVLink message handler dispatcher
     * @param msg Received MAVLink message to process
     * @details Central message processing function that routes incoming MAVLink
     *          messages to appropriate handlers based on message ID. Handles
     *          plane-specific messages and delegates to base class for common types.
     * @note Override of base class virtual method for plane-specific processing
     * @see GCS_MAVLINK::handle_message() for base class implementation
     */
    void handle_message(const mavlink_message_t &msg) override;
    
    /**
     * @brief Handle guided mode mission command requests
     * @param cmd Mission command structure to validate and process
     * @return bool True if command was accepted and processed successfully
     * @details Processes mission commands received in guided mode with plane-specific
     *          validation including airspeed limits, turn radius constraints, and
     *          altitude change rate limits appropriate for fixed-wing aircraft.
     * @see AP_Mission::Mission_Command structure definition
     */
    bool handle_guided_request(AP_Mission::Mission_Command &cmd) override;
    
    /**
     * @brief Handle altitude change requests for guided navigation
     * @param location Target location with new altitude to validate and set
     * @details Validates and processes altitude change requests ensuring they
     *          meet fixed-wing flight envelope constraints including minimum
     *          airspeed, maximum climb/descent rates, and terrain clearance.
     * @warning Altitude changes are subject to aircraft performance limits
     * @see Location class for coordinate system and altitude reference details
     */
    void handle_change_alt_request(Location &location) override;
    
    /**
     * @brief Handle DO_REPOSITION command for guided position changes
     * @param packet Command packet with target position and movement parameters
     * @return MAV_RESULT Command execution result
     * @details Processes repositioning commands with plane-specific path planning
     *          including turn radius calculations, airspeed maintenance, and
     *          obstacle avoidance integration for safe navigation.
     * @see MAV_CMD_DO_REPOSITION documentation for parameter definitions
     */
    MAV_RESULT handle_command_int_do_reposition(const mavlink_command_int_t &packet);
    
    /**
     * @brief Handle DO_CHANGE_ALTITUDE command for altitude adjustments
     * @param packet Command packet with target altitude and climb rate
     * @return MAV_RESULT Command execution result
     * @details Processes altitude change commands with validation for aircraft
     *          performance limits, airspace restrictions, and terrain clearance.
     *          Ensures altitude changes respect fixed-wing climb/descent capabilities.
     * @see MAV_CMD_DO_CHANGE_ALTITUDE documentation for parameter usage
     */
    MAV_RESULT handle_command_int_DO_CHANGE_ALTITUDE(const mavlink_command_int_t &packet);
    
    /**
     * @brief Handle guided slew rate commands for smooth control transitions
     * @param packet Command packet with slew rate parameters and targets
     * @return MAV_RESULT Command execution result
     * @details Processes guided commands that specify controlled rate changes
     *          for smooth transitions in pitch, roll, and yaw. Prevents abrupt
     *          control inputs that could cause structural stress or loss of control.
     * @note Slew rates are aircraft-specific and validated against flight envelope
     */
    MAV_RESULT handle_command_int_guided_slew_commands(const mavlink_command_int_t &packet);
    
    /**
     * @brief Handle autotune enable/disable commands
     * @param packet Command packet with autotune control parameters
     * @return MAV_RESULT Command execution result
     * @details Processes requests to enable or disable automatic PID controller
     *          tuning for pitch, roll, and yaw axes. Manages autotune state
     *          transitions and safety checks for in-flight tuning operations.
     * @warning Autotune should only be enabled in safe flight conditions
     * @see MAV_CMD_DO_AUTOTUNE_ENABLE documentation and autotune safety guidelines
     */
    MAV_RESULT handle_MAV_CMD_DO_AUTOTUNE_ENABLE(const mavlink_command_int_t &packet);
    
    /**
     * @brief Handle speed change commands for airspeed or ground speed control
     * @param packet Command packet with speed target and control mode
     * @return MAV_RESULT Command execution result
     * @details Processes speed change requests with validation against aircraft
     *          performance limits, stall speeds, and structural limitations.
     *          Handles both airspeed and ground speed target modifications.
     * @see MAV_CMD_DO_CHANGE_SPEED documentation for speed type parameters
     */
    MAV_RESULT handle_command_DO_CHANGE_SPEED(const mavlink_command_int_t &packet);
    
    /**
     * @brief Handle motor test commands for ground testing and verification
     * @param packet Command packet with motor test parameters
     * @return MAV_RESULT Command execution result
     * @details Processes motor test requests for individual motor/servo testing
     *          with safety interlocks to prevent accidental activation during flight.
     *          Supports both fixed-wing control surfaces and VTOL motor testing.
     * @warning Motor tests are only permitted when aircraft is disarmed and on ground
     * @see MAV_CMD_DO_MOTOR_TEST documentation for parameter definitions
     */
    MAV_RESULT handle_MAV_CMD_DO_MOTOR_TEST(const mavlink_command_int_t &packet);
    
    /**
     * @brief Handle parachute deployment commands for emergency situations
     * @param packet Command packet with parachute control parameters
     * @return MAV_RESULT Command execution result
     * @details Processes parachute deployment commands with appropriate safety
     *          checks and state validation. Manages parachute system integration
     *          for emergency recovery scenarios and testing procedures.
     * @warning Parachute deployment is irreversible and should only be used in emergencies
     * @see MAV_CMD_DO_PARACHUTE documentation and parachute system configuration
     */
    MAV_RESULT handle_MAV_CMD_DO_PARACHUTE(const mavlink_command_int_t &packet);
    
    /**
     * @brief Handle VTOL transition commands for QuadPlane aircraft
     * @param packet Command packet with transition parameters and target mode
     * @return MAV_RESULT Command execution result
     * @details Processes VTOL transition requests between fixed-wing and multirotor
     *          flight modes for QuadPlane aircraft. Manages transition timing,
     *          airspeed requirements, and control surface coordination.
     * @note Only available when HAL_QUADPLANE_ENABLED is defined
     * @see MAV_CMD_DO_VTOL_TRANSITION documentation and QuadPlane configuration
     */
    MAV_RESULT handle_command_DO_VTOL_TRANSITION(const mavlink_command_int_t &packet);

    /**
     * @brief Handle SET_POSITION_TARGET_GLOBAL_INT messages for guided mode
     * @param msg MAVLink message with global position target and control flags
     * @details Processes position target commands in global coordinates with
     *          plane-specific validation and path planning. Handles coordinate
     *          transformations and validates targets against flight envelope limits.
     * @see SET_POSITION_TARGET_GLOBAL_INT message definition for coordinate system
     */
    void handle_set_position_target_global_int(const mavlink_message_t &msg);
    
    /**
     * @brief Handle SET_POSITION_TARGET_LOCAL_NED messages for local navigation
     * @param msg MAVLink message with local NED position target and control flags
     * @details Processes position targets in local North-East-Down coordinate frame
     *          with conversion to global coordinates and plane-specific validation.
     *          Used for precise local maneuvering and formation flight operations.
     * @see SET_POSITION_TARGET_LOCAL_NED message definition for NED coordinate system
     */
    void handle_set_position_target_local_ned(const mavlink_message_t &msg);
    
    /**
     * @brief Handle SET_ATTITUDE_TARGET messages for direct attitude control
     * @param msg MAVLink message with attitude target quaternion and rate commands
     * @details Processes attitude control commands for direct control of aircraft
     *          orientation and angular rates. Provides low-level control access
     *          for advanced flight control applications and research platforms.
     * @note Requires careful validation to prevent dangerous attitude commands
     * @see SET_ATTITUDE_TARGET message definition for quaternion and rate formats
     */
    void handle_set_attitude_target(const mavlink_message_t &msg);

#if HAL_QUADPLANE_ENABLED
#if AP_MAVLINK_COMMAND_LONG_ENABLED
    /**
     * @brief Convert MAV_CMD_NAV_TAKEOFF from COMMAND_LONG to COMMAND_INT format
     * @param in Input COMMAND_LONG message with takeoff parameters
     * @param out Output COMMAND_INT message with converted parameters
     * @details Converts takeoff commands from legacy COMMAND_LONG format to
     *          COMMAND_INT format for QuadPlane VTOL takeoff operations.
     *          Handles coordinate conversion and parameter mapping for compatibility.
     * @note Only available when both HAL_QUADPLANE_ENABLED and AP_MAVLINK_COMMAND_LONG_ENABLED
     * @see convert_COMMAND_LONG_to_COMMAND_INT() for general conversion logic
     */
    void convert_MAV_CMD_NAV_TAKEOFF_to_COMMAND_INT(const mavlink_command_long_t &in, mavlink_command_int_t &out);
    
    /**
     * @brief Convert generic COMMAND_LONG messages to COMMAND_INT format
     * @param in Input COMMAND_LONG message to convert
     * @param out Output COMMAND_INT message with converted parameters
     * @param frame Coordinate frame for position parameters (default: MAV_FRAME_GLOBAL_RELATIVE_ALT)
     * @details General conversion utility for transforming legacy COMMAND_LONG
     *          messages to higher-precision COMMAND_INT format. Handles coordinate
     *          system transformations and parameter type conversions.
     * @note Override of base class method for QuadPlane-specific handling
     * @see MAV_FRAME enumeration for available coordinate reference frames
     */
    void convert_COMMAND_LONG_to_COMMAND_INT(const mavlink_command_long_t &in, mavlink_command_int_t &out, MAV_FRAME frame = MAV_FRAME_GLOBAL_RELATIVE_ALT) override;
#endif
    /**
     * @brief Handle NAV_TAKEOFF commands for QuadPlane VTOL operations
     * @param packet Command packet with takeoff parameters and target altitude
     * @return MAV_RESULT Command execution result
     * @details Processes takeoff commands for QuadPlane aircraft with VTOL
     *          capability. Manages transition from ground to vertical flight mode,
     *          climb to target altitude, and optional transition to forward flight.
     * @note Only available when HAL_QUADPLANE_ENABLED is defined
     * @see MAV_CMD_NAV_TAKEOFF documentation and QuadPlane takeoff procedures
     */
    MAV_RESULT handle_command_MAV_CMD_NAV_TAKEOFF(const mavlink_command_int_t &packet);
#endif

    /**
     * @brief Attempt to send a specific message type if bandwidth permits
     * @param id Message type identifier from ap_message enumeration
     * @return bool True if message was sent successfully, false if deferred
     * @details Override of base class method to handle plane-specific message
     *          prioritization and rate limiting. Manages bandwidth allocation
     *          for critical flight data versus diagnostic information.
     * @see ap_message enumeration for available message types
     */
    bool try_send_message(enum ap_message id) override;
    
    /**
     * @brief Process received MAVLink packet with plane-specific handling
     * @param status MAVLink parser status with packet statistics
     * @param msg Received and parsed MAVLink message
     * @details Callback invoked for each successfully received MAVLink packet.
     *          Handles packet statistics, sequence number tracking, and
     *          plane-specific protocol processing before message dispatch.
     * @note Override of base class virtual method for custom packet processing
     * @see mavlink_status_t structure for parser state information
     */
    void packetReceived(const mavlink_status_t &status, const mavlink_message_t &msg) override;

    /**
     * @brief Get base flight mode flags for MAVLink reporting
     * @return uint8_t Bitmask of active base mode flags
     * @details Returns MAV_MODE_FLAG values indicating fundamental aircraft state
     *          including armed status, autopilot enabled, guided mode active, etc.
     *          Used in HEARTBEAT messages for basic system status reporting.
     * @see MAV_MODE_FLAG enumeration for available mode flags
     */
    uint8_t base_mode() const override;
    
    /**
     * @brief Get current vehicle system status for MAVLink reporting
     * @return MAV_STATE Current system state enumeration value
     * @details Returns the current system state including boot, standby, active,
     *          critical, emergency, or poweroff states for comprehensive system
     *          status reporting to ground control stations.
     * @see MAV_STATE enumeration for available system states
     */
    MAV_STATE vehicle_system_status() const override;

    /**
     * @brief Get airspeed value for VFR HUD display
     * @return float Current airspeed in meters per second
     * @details Provides airspeed data for Variable Flight Rules Head-Up Display
     *          information. Returns indicated airspeed from pitot tube sensor
     *          or estimated airspeed if sensor unavailable.
     * @note Returns 0.0 if no airspeed sensor configured or measurement invalid
     * @see VFR_HUD message definition and airspeed sensor configuration
     */
    float vfr_hud_airspeed() const override;
    
    /**
     * @brief Get throttle percentage for VFR HUD display
     * @return int16_t Current throttle setting as percentage (0-100)
     * @details Provides throttle position data for VFR HUD display showing
     *          current engine power setting as percentage of maximum throttle.
     *          Value is scaled and limited to 0-100 range for display consistency.
     * @see VFR_HUD message definition for throttle field usage
     */
    int16_t vfr_hud_throttle() const override;
    
    /**
     * @brief Get climb rate for VFR HUD display
     * @return float Current vertical speed in meters per second (positive = climb)
     * @details Provides climb rate data for VFR HUD display showing vertical
     *          velocity derived from barometric altitude or GPS altitude rate.
     *          Positive values indicate climbing, negative values indicate descending.
     * @see VFR_HUD message definition and climb rate calculation methods
     */
    float vfr_hud_climbrate() const override;
    
#if HAL_HIGH_LATENCY2_ENABLED
    /**
     * @brief Get target altitude for high latency telemetry
     * @return int16_t Target altitude in meters above mean sea level
     * @details Provides target altitude information for bandwidth-constrained
     *          telemetry links. Returns the current navigation target altitude
     *          for mission or guided mode operations.
     * @note Only compiled when HAL_HIGH_LATENCY2_ENABLED is defined
     * @see HIGH_LATENCY2 message definition for altitude field scaling
     */
    int16_t high_latency_target_altitude() const override;
    
    /**
     * @brief Get target heading for high latency telemetry
     * @return uint8_t Target heading in degrees (0-179, scaled from 0-358)
     * @details Provides target heading information for high latency links.
     *          Returns the desired aircraft heading for navigation or control.
     * @note Value is scaled to 0-179 range representing 0-358 degrees
     * @see HIGH_LATENCY2 message definition for heading field encoding
     */
    uint8_t high_latency_tgt_heading() const override;
    
    /**
     * @brief Get target distance for high latency telemetry
     * @return uint16_t Distance to target in decameters (10m units)
     * @details Provides distance to navigation target for high latency telemetry.
     *          Returns distance to next waypoint or guided mode target.
     * @note Distance is encoded in decameters to fit 16-bit field
     * @see HIGH_LATENCY2 message definition for distance field scaling
     */
    uint16_t high_latency_tgt_dist() const override;
    
    /**
     * @brief Get target airspeed for high latency telemetry
     * @return uint8_t Target airspeed in m/s * 5 encoding
     * @details Provides target airspeed information for high latency links.
     *          Returns the desired aircraft airspeed for current flight mode.
     * @note Airspeed is encoded as m/s * 5 for higher resolution in 8-bit field
     * @see HIGH_LATENCY2 message definition for airspeed field encoding
     */
    uint8_t high_latency_tgt_airspeed() const override;
    
    /**
     * @brief Get wind speed for high latency telemetry
     * @return uint8_t Wind speed in m/s * 5 encoding
     * @details Provides estimated wind speed for high latency telemetry.
     *          Returns wind speed magnitude derived from airspeed vector analysis.
     * @note Wind speed is encoded as m/s * 5 for higher resolution
     * @see HIGH_LATENCY2 message definition and wind estimation algorithms
     */
    uint8_t high_latency_wind_speed() const override;
    
    /**
     * @brief Get wind direction for high latency telemetry
     * @return uint8_t Wind direction in degrees / 2 encoding (0-179 for 0-358°)
     * @details Provides estimated wind direction for high latency telemetry.
     *          Returns wind direction in degrees with 2-degree resolution.
     * @note Direction is encoded as degrees / 2 to fit 8-bit field
     * @see HIGH_LATENCY2 message definition for wind direction encoding
     */
    uint8_t high_latency_wind_direction() const override;
#endif // HAL_HIGH_LATENCY2_ENABLED

#if AP_AIRSPEED_HYGROMETER_ENABLE
    /**
     * @brief Send hygrometer sensor telemetry data
     * @details Transmits humidity and temperature measurements from integrated
     *          hygrometer sensors. Used for atmospheric condition monitoring
     *          and icing condition detection for flight safety analysis.
     * @note Only compiled when AP_AIRSPEED_HYGROMETER_ENABLE is defined
     * @see HYGROMETER_SENSOR message definition and sensor configuration
     */
    void send_hygrometer();
    
    /**
     * @brief Index tracker for hygrometer sensor message transmission
     * @details Tracks the last hygrometer sensor index sent to support
     *          multiple sensor instances and round-robin transmission scheduling.
     */
    uint8_t last_hygrometer_send_idx;
#endif

    /**
     * @brief Get current VTOL state for MAVLink reporting
     * @return MAV_VTOL_STATE Current VTOL transition state
     * @details Returns the current VTOL state for QuadPlane aircraft including
     *          undefined, transition to fixed-wing, transition to multicopter,
     *          fixed-wing mode, and multicopter mode states.
     * @note Returns MAV_VTOL_STATE_UNDEFINED for non-VTOL aircraft
     * @see MAV_VTOL_STATE enumeration and QuadPlane state machine documentation
     */
    MAV_VTOL_STATE vtol_state() const override;
    
    /**
     * @brief Get current landed state for MAVLink reporting
     * @return MAV_LANDED_STATE Current ground/flight state
     * @details Returns whether aircraft is on ground, in air, or transitioning
     *          between states. Used for ground control station display and
     *          automated ground support equipment integration.
     * @see MAV_LANDED_STATE enumeration and landing detection algorithms
     */
    MAV_LANDED_STATE landed_state() const override;

};
