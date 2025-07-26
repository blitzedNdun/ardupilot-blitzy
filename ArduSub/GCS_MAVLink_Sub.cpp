/**
 * @file GCS_MAVLink_Sub.cpp
 * @brief Submarine-specific MAVLink communication protocol implementation
 * 
 * @details This file implements the submarine-specific MAVLink message handlers
 *          for the ArduPilot ArduSub autopilot system. It provides underwater vehicle
 *          specific telemetry transmission, command processing, and parameter management
 *          for autonomous and remotely operated underwater vehicles (ROVs/AUVs).
 * 
 *          Key underwater vehicle features implemented:
 *          - 3D underwater navigation and depth control
 *          - Submarine-specific telemetry (lights, tether, temperature)
 *          - Manual control integration for ROV operations
 *          - Underwater positioning and attitude control
 *          - Leak detection and safety monitoring
 * 
 * @author ArduPilot Dev Team
 * @date 2024
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp
 */

#include "Sub.h"

#include "GCS_MAVLink_Sub.h"
#include <AP_RPM/AP_RPM_config.h>

/**
 * @brief Returns the MAVLink vehicle frame type for submarine vehicles
 * 
 * @details Identifies this vehicle as a submarine for MAVLink protocol purposes.
 *          This enables ground control stations to recognize the vehicle type
 *          and provide appropriate interface controls for underwater operations.
 * 
 * @return MAV_TYPE_SUBMARINE Indicates this is a submarine/underwater vehicle
 * 
 * @note This is called during MAVLink heartbeat message generation
 * @see MAVLink common message set vehicle type definitions
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:frame_type()
 */
MAV_TYPE GCS_Sub::frame_type() const
{
    return MAV_TYPE_SUBMARINE;
}

/**
 * @brief Calculate MAVLink base mode flags for submarine vehicle state
 * 
 * @details Generates standard MAVLink mode flags to indicate submarine operational
 *          state to ground control stations. These flags provide a generic
 *          indication of vehicle capabilities and current operational mode.
 *          
 *          The base mode includes stabilization, guidance, manual input,
 *          arming status, and custom mode capability flags appropriate
 *          for underwater vehicle operations.
 * 
 * @return uint8_t Bitmask of MAV_MODE_FLAG values indicating current state:
 *                 - MAV_MODE_FLAG_STABILIZE_ENABLED: Always set for sub
 *                 - MAV_MODE_FLAG_GUIDED_ENABLED: Set for autonomous modes
 *                 - MAV_MODE_FLAG_MANUAL_INPUT_ENABLED: Manual override available
 *                 - MAV_MODE_FLAG_SAFETY_ARMED: Motors armed and ready
 *                 - MAV_MODE_FLAG_CUSTOM_MODE_ENABLED: Sub-specific modes available
 * 
 * @note The actual operational mode is better represented by custom_mode()
 *       which provides ArduSub-specific mode information
 * @warning Base mode flags are ambiguous for ArduPilot - use custom mode instead
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:base_mode()
 */
uint8_t GCS_MAVLINK_Sub::base_mode() const
{
    uint8_t _base_mode = MAV_MODE_FLAG_STABILIZE_ENABLED;

    // work out the base_mode. This value is not very useful
    // for APM, but we calculate it as best we can so a generic
    // MAVLink enabled ground station can work out something about
    // what the MAV is up to. The actual bit values are highly
    // ambiguous for most of the APM flight modes. In practice, you
    // only get useful information from the custom_mode, which maps to
    // the APM flight mode and has a well defined meaning in the
    // ArduPlane documentation
    switch (sub.control_mode) {
    case Mode::Number::AUTO:
    case Mode::Number::GUIDED:
    case Mode::Number::CIRCLE:
    case Mode::Number::POSHOLD:
        _base_mode |= MAV_MODE_FLAG_GUIDED_ENABLED;
        // note that MAV_MODE_FLAG_AUTO_ENABLED does not match what
        // APM does in any mode, as that is defined as "system finds its own goal
        // positions", which APM does not currently do
        break;
    default:
        break;
    }

    // all modes except INITIALISING have some form of manual
    // override if stick mixing is enabled
    _base_mode |= MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;

    if (sub.motors.armed()) {
        _base_mode |= MAV_MODE_FLAG_SAFETY_ARMED;
    }

    // indicate we have set a custom mode
    _base_mode |= MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;

    return _base_mode;
}

/**
 * @brief Returns submarine-specific custom flight mode identifier
 * 
 * @details Provides the current ArduSub flight mode as a numerical identifier
 *          for MAVLink communication. This gives ground control stations
 *          specific information about the submarine's operational mode.
 *          
 *          Common submarine modes include:
 *          - MANUAL: Direct pilot control of all thrusters
 *          - STABILIZE: Attitude stabilization with manual depth control
 *          - ALT_HOLD: Automatic depth holding with manual lateral control
 *          - POSHOLD: 3D position holding using GPS and depth sensors
 *          - AUTO: Autonomous mission execution
 *          - GUIDED: External computer control
 * 
 * @return uint32_t Current submarine flight mode number (Mode::Number enum)
 * 
 * @note More reliable than base_mode() for determining actual operational state
 * @see Mode::Number enumeration for complete list of submarine modes
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:custom_mode()
 */
uint32_t GCS_Sub::custom_mode() const
{
    return (uint32_t)sub.control_mode;
}

/**
 * @brief Determine current submarine system operational status
 * 
 * @details Evaluates submarine system health and operational state to provide
 *          appropriate MAVLink system status. Critical for underwater operations
 *          where failsafe conditions may indicate immediate safety concerns
 *          such as leak detection, battery depletion, or navigation failure.
 * 
 * @return MAV_STATE Current system state:
 *         - MAV_STATE_CRITICAL: Failsafe triggered (leak, battery, comms loss)
 *         - MAV_STATE_ACTIVE: Motors armed and operational
 *         - MAV_STATE_BOOT: System still initializing sensors and subsystems
 *         - MAV_STATE_STANDBY: Ready for operation but disarmed
 * 
 * @note Critical state indicates immediate attention required for safety
 * @warning In underwater environment, critical state may require emergency ascent
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:vehicle_system_status()
 */
MAV_STATE GCS_MAVLINK_Sub::vehicle_system_status() const
{
    // set system as critical if any failsafe have triggered
    if (sub.any_failsafe_triggered())  {
        return MAV_STATE_CRITICAL;
    }

    if (sub.motors.armed()) {
        return MAV_STATE_ACTIVE;
    }
    if (!sub.ap.initialised) {
    	return MAV_STATE_BOOT;
    }

    return MAV_STATE_STANDBY;
}

/**
 * @brief Send submarine identification banner to ground control station
 * 
 * @details Transmits startup banner information including firmware version
 *          and submarine frame configuration. Provides essential identification
 *          information for operators to confirm vehicle type and configuration.
 *          
 *          Frame types may include vectored ROV configurations, hybrid
 *          designs, or specialized underwater vehicle configurations.
 * 
 * @note Called during initial MAVLink connection establishment
 * @note Frame string provides motor configuration and thruster layout info
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:send_banner()
 */
void GCS_MAVLINK_Sub::send_banner()
{
    GCS_MAVLINK::send_banner();
    send_text(MAV_SEVERITY_INFO, "Frame: %s", sub.motors.get_frame_string());
}

/**
 * @brief Send submarine navigation controller output telemetry
 * 
 * @details Transmits current navigation controller status including attitude
 *          targets, waypoint bearing/distance, and position errors for
 *          underwater navigation monitoring. Critical for ROV/AUV operations
 *          where 3D navigation accuracy is essential for mission success.
 * 
 *          Telemetry includes:
 *          - Roll/pitch/yaw attitude targets in degrees
 *          - Bearing to destination waypoint
 *          - Distance to destination (limited to UINT16_MAX)
 *          - Vertical position error for depth control
 * 
 * @note Attitude targets are converted from centidegrees to degrees
 * @note Distance values clamped to prevent overflow for long-range missions
 * @warning Large position errors may indicate GPS loss or current drift
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:send_nav_controller_output()
 */
void GCS_MAVLINK_Sub::send_nav_controller_output() const
{
    const Vector3f &targets = sub.attitude_control.get_att_target_euler_cd();
    mavlink_msg_nav_controller_output_send(
        chan,
        targets.x * 1.0e-2f,
        targets.y * 1.0e-2f,
        targets.z * 1.0e-2f,
        sub.wp_nav.get_wp_bearing_to_destination_cd() * 1.0e-2f,
        MIN(sub.wp_nav.get_wp_distance_to_destination_cm() * 1.0e-2f, UINT16_MAX),
        sub.pos_control.get_pos_error_U_cm() * 1.0e-2f,
        0,
        0);
}

/**
 * @brief Get submarine throttle percentage for VFR HUD display
 * 
 * @details Provides current motor throttle as percentage for ground control
 *          station HUD display. For submarines, this represents the overall
 *          thruster power output across all motors in the current configuration.
 * 
 * @return int16_t Throttle percentage (0-100) for HUD display
 * 
 * @note Throttle represents collective thruster power, not individual motor outputs
 * @note Value scaled from 0.0-1.0 float to 0-100 integer percentage
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:vfr_hud_throttle()
 */
int16_t GCS_MAVLINK_Sub::vfr_hud_throttle() const
{
    return (int16_t)(sub.motors.get_throttle() * 100);
}

/**
 * @brief Get submarine altitude/depth for VFR HUD display
 * 
 * @details Returns current submarine altitude above mean sea level for
 *          ground control station HUD display. For underwater operations,
 *          negative values indicate depth below surface.
 * 
 * @return float Altitude above mean sea level in meters (negative = depth)
 * 
 * @note Negative altitude values indicate underwater depth
 * @note Value derived from barometric pressure and GPS altitude fusion
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:vfr_hud_alt()
 */
float GCS_MAVLINK_Sub::vfr_hud_alt() const
{
    return sub.get_alt_msl();
}

/**
 * @brief Send underwater temperature sensor data via scaled pressure message
 * 
 * @details Workaround to transmit temperature sensor readings using the
 *          SCALED_PRESSURE3 MAVLink message. Critical for underwater operations
 *          where water temperature affects buoyancy, battery performance,
 *          and equipment operation.
 *          
 *          Temperature monitoring is essential for:
 *          - Thermal management of electronics
 *          - Buoyancy compensation calculations  
 *          - Battery performance optimization
 *          - Ice formation detection in cold water
 * 
 * @note Temperature transmitted in centidegrees (temperature * 100)
 * @note Pressure fields set to zero as this is temperature-only transmission
 * @warning Returns early if temperature sensor unavailable or reading fails
 * 
 * TODO: Implement differential pressure temperature integration
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:send_scaled_pressure3()
 */
// Work around to get temperature sensor data out
void GCS_MAVLINK_Sub::send_scaled_pressure3()
{
#if AP_TEMPERATURE_SENSOR_ENABLED
    float temperature;
    if (!sub.temperature_sensor.get_temperature(temperature)) {
        return;
    }
    mavlink_msg_scaled_pressure3_send(
        chan,
        AP_HAL::millis(),
        0,
        0,
        temperature * 100,
        0); // TODO: use differential pressure temperature
#endif
}

/**
 * @brief Send submarine-specific operational telemetry via named value floats
 * 
 * @details Transmits comprehensive submarine operational data including camera
 *          positioning, lighting control, tether management, and pilot interface
 *          status. Essential for ROV operations where operators need real-time
 *          feedback on all submarine subsystems.
 *          
 *          Transmitted parameters:
 *          - CamTilt: Camera tilt position (0.0-1.0 normalized)
 *          - CamPan: Camera pan position (0.0-1.0 normalized)  
 *          - TetherTrn: Tether rotation tracking (quarter turns)
 *          - Lights1: Primary lights intensity (0.0-1.0)
 *          - Lights2: Secondary lights intensity (0.0-1.0)
 *          - PilotGain: Current pilot input gain multiplier
 *          - InputHold: Input hold engagement status (boolean)
 *          - RollPitch: Roll/pitch flag status
 *          - RFTarget: Rangefinder target distance in meters
 * 
 * @return bool Always returns true indicating successful transmission
 * 
 * @note Assumes hard-wired telemetry with sufficient bandwidth for all data
 * @note Camera positions inverted (1 - normalized_value) for display consistency
 * @warning Payload size checked before each transmission to prevent overflow
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:send_info()
 */
bool GCS_MAVLINK_Sub::send_info()
{
    // Just do this all at once, hopefully the hard-wire telemetry requirement means this is ok
    // Name is char[10]
    CHECK_PAYLOAD_SIZE(NAMED_VALUE_FLOAT);
    send_named_float("CamTilt",
                     1 - (SRV_Channels::get_output_norm(SRV_Channel::k_mount_tilt) / 2.0f + 0.5f));

    CHECK_PAYLOAD_SIZE(NAMED_VALUE_FLOAT);
    send_named_float("CamPan",
                     1 - (SRV_Channels::get_output_norm(SRV_Channel::k_mount_pan) / 2.0f + 0.5f));

    CHECK_PAYLOAD_SIZE(NAMED_VALUE_FLOAT);
    send_named_float("TetherTrn",
                     sub.quarter_turn_count/4);

    CHECK_PAYLOAD_SIZE(NAMED_VALUE_FLOAT);
    send_named_float("Lights1",
                     SRV_Channels::get_output_norm(SRV_Channel::k_lights1) / 2.0f + 0.5f);

    CHECK_PAYLOAD_SIZE(NAMED_VALUE_FLOAT);
    send_named_float("Lights2",
                     SRV_Channels::get_output_norm(SRV_Channel::k_rcin10) / 2.0f + 0.5f);

    CHECK_PAYLOAD_SIZE(NAMED_VALUE_FLOAT);
    send_named_float("PilotGain", sub.gain);

    CHECK_PAYLOAD_SIZE(NAMED_VALUE_FLOAT);
    send_named_float("InputHold", sub.input_hold_engaged);

    CHECK_PAYLOAD_SIZE(NAMED_VALUE_FLOAT);
    send_named_float("RollPitch", sub.roll_pitch_flag);

    CHECK_PAYLOAD_SIZE(NAMED_VALUE_FLOAT);
    send_named_float("RFTarget", sub.mode_surftrak.get_rangefinder_target_cm() * 0.01f);

    return true;
}

/**
 * @brief Send submarine PID controller tuning telemetry
 * 
 * @details Transmits real-time PID controller performance data for submarine
 *          attitude and position control systems. Critical for underwater
 *          vehicle tuning where hydrodynamic forces and buoyancy variations
 *          require careful controller optimization.
 *          
 *          Transmitted PID data based on configured mask (g.gcs_pid_mask):
 *          - Roll rate control (bit 0): Roll attitude stabilization
 *          - Pitch rate control (bit 1): Pitch attitude stabilization  
 *          - Yaw rate control (bit 2): Heading control and rotation
 *          - Vertical acceleration (bit 3): Depth control and buoyancy
 *          
 *          Each PID message includes:
 *          - Target setpoint vs actual measurement
 *          - P, I, D, and FF (feedforward) contributions
 *          - Slew rate limiting and derivative modification
 * 
 * @note Values scaled from centidegrees/centi-units to standard units
 * @note Vertical acceleration includes gravity compensation for underwater ops
 * @warning Early return if insufficient payload space to prevent data corruption
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:send_pid_tuning()
 */
/*
  send PID tuning message
 */
void GCS_MAVLINK_Sub::send_pid_tuning()
{
    const Parameters &g = sub.g;
    AP_AHRS &ahrs = AP::ahrs();
    AC_AttitudeControl_Sub &attitude_control = sub.attitude_control;

    const Vector3f &gyro = ahrs.get_gyro();
    if (g.gcs_pid_mask & 1) {
        const AP_PIDInfo &pid_info = attitude_control.get_rate_roll_pid().get_pid_info();
        mavlink_msg_pid_tuning_send(chan, PID_TUNING_ROLL,
                                    pid_info.target*0.01f,
                                    degrees(gyro.x),
                                    pid_info.FF*0.01f,
                                    pid_info.P*0.01f,
                                    pid_info.I*0.01f,
                                    pid_info.D*0.01f,
                                    pid_info.slew_rate,
                                    pid_info.Dmod);
        if (!HAVE_PAYLOAD_SPACE(chan, PID_TUNING)) {
            return;
        }
    }
    if (g.gcs_pid_mask & 2) {
        const AP_PIDInfo &pid_info = attitude_control.get_rate_pitch_pid().get_pid_info();
        mavlink_msg_pid_tuning_send(chan, PID_TUNING_PITCH,
                                    pid_info.target*0.01f,
                                    degrees(gyro.y),
                                    pid_info.FF*0.01f,
                                    pid_info.P*0.01f,
                                    pid_info.I*0.01f,
                                    pid_info.D*0.01f,
                                    pid_info.slew_rate,
                                    pid_info.Dmod);
        if (!HAVE_PAYLOAD_SPACE(chan, PID_TUNING)) {
            return;
        }
    }
    if (g.gcs_pid_mask & 4) {
        const AP_PIDInfo &pid_info = attitude_control.get_rate_yaw_pid().get_pid_info();
        mavlink_msg_pid_tuning_send(chan, PID_TUNING_YAW,
                                    pid_info.target*0.01f,
                                    degrees(gyro.z),
                                    pid_info.FF*0.01f,
                                    pid_info.P*0.01f,
                                    pid_info.I*0.01f,
                                    pid_info.D*0.01f,
                                    pid_info.slew_rate,
                                    pid_info.Dmod);
        if (!HAVE_PAYLOAD_SPACE(chan, PID_TUNING)) {
            return;
        }
    }
    if (g.gcs_pid_mask & 8) {
        const AP_PIDInfo &pid_info = sub.pos_control.get_accel_U_pid().get_pid_info();
        mavlink_msg_pid_tuning_send(chan, PID_TUNING_ACCZ,
                                    pid_info.target*0.01f,
                                    -(ahrs.get_accel_ef().z + GRAVITY_MSS),
                                    pid_info.FF*0.01f,
                                    pid_info.P*0.01f,
                                    pid_info.I*0.01f,
                                    pid_info.D*0.01f,
                                    pid_info.slew_rate,
                                    pid_info.Dmod);
        if (!HAVE_PAYLOAD_SPACE(chan, PID_TUNING)) {
            return;
        }
    }
}

/**
 * @brief Check if submarine vehicle initialization is complete
 * 
 * @details Indicates whether the submarine has completed full system
 *          initialization including sensor calibration, parameter loading,
 *          and subsystem startup. Critical for underwater operations where
 *          premature operation could result in loss of vehicle control.
 * 
 * @return bool true if vehicle fully initialized and ready for operation
 *              false if still in startup/initialization phase
 * 
 * @note Vehicle must be initialized before arming or autonomous operation
 * @warning Operating uninitialized vehicle underwater is extremely dangerous
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:vehicle_initialised()
 */
bool GCS_Sub::vehicle_initialised() const {
    return sub.ap.initialised;
}

/**
 * @brief Attempt to send submarine-specific MAVLink message
 * 
 * @details Routes submarine-specific messages and handles underwater vehicle
 *          telemetry transmission. Implements priority-based message scheduling
 *          to ensure critical underwater data is transmitted when payload
 *          space is available.
 *          
 *          Submarine-specific message handling:
 *          - MSG_NAMED_FLOAT: Submarine operational telemetry (lights, camera, tether)
 *          - MSG_TERRAIN_REQUEST: Underwater terrain/bathymetry requests
 *          - MSG_TERRAIN_REPORT: Depth mapping and terrain navigation data
 *          - MSG_WIND: Placeholder (no wind underwater, returns true)
 * 
 * @param[in] id Message identifier from ap_message enumeration
 * 
 * @return bool true if message sent successfully or handled
 *              false if insufficient buffer space for transmission
 * 
 * @note Payload size checked before transmission to prevent buffer overflow
 * @note Falls back to base class for standard messages not handled here
 * @warning Returns false if insufficient serial TX buffer space available
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:try_send_message()
 */
// try to send a message, return false if it won't fit in the serial tx buffer
bool GCS_MAVLINK_Sub::try_send_message(enum ap_message id)
{
    switch (id) {

    case MSG_NAMED_FLOAT:
        send_info();
        break;

#if AP_TERRAIN_AVAILABLE
    case MSG_TERRAIN_REQUEST:
        CHECK_PAYLOAD_SIZE(TERRAIN_REQUEST);
        sub.terrain.send_request(chan);
        break;
    case MSG_TERRAIN_REPORT:
        CHECK_PAYLOAD_SIZE(TERRAIN_REPORT);
        sub.terrain.send_report(chan);
        break;
#endif

    case MSG_WIND: // other vehicles do something custom with wind:
        return true;

    default:
        return GCS_MAVLINK::try_send_message(id);
    }

    return true;
}

/**
 * @brief Handle guided mode mission command for submarine
 * 
 * @details Processes guided mode mission commands specific to underwater
 *          vehicle operations. Enables external computer control for
 *          autonomous underwater vehicle (AUV) missions and advanced
 *          ROV operations requiring precision navigation.
 * 
 * @param[in] cmd Mission command to execute in guided mode
 * 
 * @return bool true if command accepted and executed successfully
 *              false if command rejected or execution failed
 * 
 * @note Only available when submarine is in GUIDED flight mode
 * @warning Command validation performed by submarine flight mode handler
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:handle_guided_request()
 */
bool GCS_MAVLINK_Sub::handle_guided_request(AP_Mission::Mission_Command &cmd)
{
    return sub.do_guided(cmd);
}

/**
 * @brief Handle barometer calibration command for underwater operations
 * 
 * @details Performs barometer calibration essential for accurate depth
 *          control in submarine operations. Barometer provides primary
 *          depth reference for underwater vehicles where GPS is unavailable.
 *          
 *          Calibration process:
 *          1. Verifies submarine is disarmed for safety
 *          2. Validates barometer hardware functionality
 *          3. Initiates calibration with surface pressure reference
 * 
 * @param[in] msg MAVLink message containing calibration parameters
 * 
 * @return MAV_RESULT Command execution result:
 *         - MAV_RESULT_ACCEPTED: Calibration started successfully
 *         - MAV_RESULT_FAILED: Safety check failed or hardware error
 * 
 * @note Must be performed at surface with known atmospheric pressure
 * @warning Vehicle must be disarmed during calibration for safety
 * @warning Inaccurate depth readings if calibration performed underwater
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:_handle_command_preflight_calibration_baro()
 */
MAV_RESULT GCS_MAVLINK_Sub::_handle_command_preflight_calibration_baro(const mavlink_message_t &msg)
{
    if (sub.motors.armed()) {
        gcs().send_text(MAV_SEVERITY_INFO, "Disarm before calibration.");
        return MAV_RESULT_FAILED;
    }

    if (!sub.control_check_barometer()) {
        return MAV_RESULT_FAILED;
    }

    AP::baro().calibrate(true);
    return MAV_RESULT_ACCEPTED;
}

/**
 * @brief Handle submarine-specific preflight calibration commands
 * 
 * @details Processes calibration commands for submarine sensor systems,
 *          with special handling for underwater vehicle requirements.
 *          CompassMot calibration is not supported for submarines due to
 *          different thruster configurations and magnetic field interactions.
 * 
 * @param[in] packet MAVLink command packet with calibration parameters
 * @param[in] msg Original MAVLink message for context
 * 
 * @return MAV_RESULT Command execution result:
 *         - MAV_RESULT_UNSUPPORTED: CompassMot not available for submarines
 *         - Other values: Passed to base class for standard calibrations
 * 
 * @note CompassMot calibration disabled due to thruster configuration differences
 * @note Falls back to base class for other calibration types
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:_handle_command_preflight_calibration()
 */
MAV_RESULT GCS_MAVLINK_Sub::_handle_command_preflight_calibration(const mavlink_command_int_t &packet, const mavlink_message_t &msg)
{
    if (packet.y == 1) {
        // compassmot calibration
        //result = sub.mavlink_compassmot(chan);
        gcs().send_text(MAV_SEVERITY_INFO, "#CompassMot calibration not supported");
        return MAV_RESULT_UNSUPPORTED;
    }

    return GCS_MAVLINK::_handle_command_preflight_calibration(packet, msg);
}

/**
 * @brief Set region of interest (ROI) for submarine camera/sensor pointing
 * 
 * @details Commands submarine to point camera or sensors toward specified
 *          geographic location. Essential for underwater inspection missions,
 *          scientific data collection, and target tracking operations.
 *          
 *          ROI functionality enables:
 *          - Automatic camera pointing during survey missions
 *          - Sensor orientation for data collection
 *          - Target tracking for inspection tasks
 *          - Heading control for autonomous navigation
 * 
 * @param[in] roi_loc Geographic location (lat/lon/alt) to point toward
 * 
 * @return MAV_RESULT Command execution result:
 *         - MAV_RESULT_ACCEPTED: ROI set successfully
 *         - MAV_RESULT_FAILED: Invalid location coordinates
 * 
 * @note Only effective in AUTO mode for autonomous ROI tracking
 * @warning Invalid coordinates will cause command rejection
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:handle_command_do_set_roi()
 */
MAV_RESULT GCS_MAVLINK_Sub::handle_command_do_set_roi(const Location &roi_loc)
{
    if (!roi_loc.check_latlng()) {
        return MAV_RESULT_FAILED;
    }
    sub.mode_auto.set_auto_yaw_roi(roi_loc);
    return MAV_RESULT_ACCEPTED;
}

/**
 * @brief Handle submarine reposition command for 3D underwater navigation
 * 
 * @details Commands submarine to move to specified 3D position underwater.
 *          Critical for ROV operations, survey missions, and precision
 *          positioning tasks. Supports automatic mode switching to GUIDED
 *          if not already in guided mode.
 *          
 *          Reposition process:
 *          1. Validates current mode or mode change permission
 *          2. Performs comprehensive location validation
 *          3. Sets destination in guided mode controller
 *          4. Switches to GUIDED mode if required and permitted
 *          5. Confirms target position loaded successfully
 * 
 * @param[in] packet MAVLink command containing target position and flags
 *                   - param2: Mode change flags (MAV_DO_REPOSITION_FLAGS)
 *                   - x: Target latitude (degrees * 1e7)
 *                   - y: Target longitude (degrees * 1e7)
 *                   - z: Target altitude/depth (meters)
 * 
 * @return MAV_RESULT Command execution result:
 *         - MAV_RESULT_ACCEPTED: Position set and navigation started
 *         - MAV_RESULT_DENIED: Invalid location or mode restrictions
 *         - MAV_RESULT_FAILED: Mode change or target setting failed
 * 
 * @note Requires GUIDED mode or permission to change modes
 * @warning Location must pass sanitization against current position
 * @warning Mode change may fail if conditions not suitable for GUIDED mode
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:handle_command_int_do_reposition()
 */
MAV_RESULT GCS_MAVLINK_Sub::handle_command_int_do_reposition(const mavlink_command_int_t &packet)
{
    const bool change_modes = ((int32_t)packet.param2 & MAV_DO_REPOSITION_FLAGS_CHANGE_MODE) == MAV_DO_REPOSITION_FLAGS_CHANGE_MODE;
    if (!sub.flightmode->in_guided_mode() && !change_modes) {
        return MAV_RESULT_DENIED;
    }

    // sanity check location
    if (!check_latlng(packet.x, packet.y)) {
        return MAV_RESULT_DENIED;
    }

    Location request_location;
    if (!location_from_command_t(packet, request_location)) {
        return MAV_RESULT_DENIED;
    }

    if (request_location.sanitize(sub.current_loc)) {
        // if the location wasn't already sane don't load it
        return MAV_RESULT_DENIED; // failed as the location is not valid
    }

    // we need to do this first, as we don't want to change the flight mode unless we can also set the target
    if (!sub.mode_guided.guided_set_destination(request_location)) {
        return MAV_RESULT_FAILED;
    }

    if (!sub.flightmode->in_guided_mode()) {
        if (!sub.set_mode(Mode::Number::GUIDED, ModeReason::GCS_COMMAND)) {
            return MAV_RESULT_FAILED;
        }
        // the position won't have been loaded if we had to change the flight mode, so load it again
        if (!sub.mode_guided.guided_set_destination(request_location)) {
            return MAV_RESULT_FAILED;
        }
    }

    return MAV_RESULT_ACCEPTED;
}

/**
 * @brief Route and handle submarine-specific MAVLink command integers
 * 
 * @details Central dispatcher for submarine-specific MAVLink commands using
 *          integer parameters. Handles underwater vehicle navigation, control,
 *          and operational commands with appropriate validation and execution.
 *          
 *          Submarine-specific commands handled:
 *          - MAV_CMD_CONDITION_YAW: Heading control for underwater navigation
 *          - MAV_CMD_DO_CHANGE_SPEED: Velocity control for submarine movement
 *          - MAV_CMD_DO_MOTOR_TEST: Individual thruster testing and diagnostics
 *          - MAV_CMD_DO_REPOSITION: 3D underwater positioning commands
 *          - MAV_CMD_MISSION_START: Autonomous mission execution
 *          - MAV_CMD_NAV_LOITER_UNLIM: Position hold (translated to POSHOLD mode)
 *          - MAV_CMD_NAV_LAND: Surface/dock command (translated to SURFACE mode)
 * 
 * @param[in] packet MAVLink command integer packet with parameters
 * @param[in] msg Original MAVLink message for context
 * 
 * @return MAV_RESULT Command execution result from specific handler
 * 
 * @note Falls back to base class for unhandled command types
 * @note Mission start commands only support full mission execution (no partial)
 * @warning Command validation performed by individual handlers
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:handle_command_int_packet()
 */
MAV_RESULT GCS_MAVLINK_Sub::handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg)
{
    switch(packet.command) {

    case MAV_CMD_CONDITION_YAW:
        return handle_MAV_CMD_CONDITION_YAW(packet);

    case MAV_CMD_DO_CHANGE_SPEED:
        return handle_MAV_CMD_DO_CHANGE_SPEED(packet);

    case MAV_CMD_DO_MOTOR_TEST:
        return handle_MAV_CMD_DO_MOTOR_TEST(packet);

    case MAV_CMD_DO_REPOSITION:
        return handle_command_int_do_reposition(packet);

    case MAV_CMD_MISSION_START:
        if (!is_zero(packet.param1) || !is_zero(packet.param2)) {
            // first-item/last item not supported
            return MAV_RESULT_DENIED;
        }
        return handle_MAV_CMD_MISSION_START(packet);

    case MAV_CMD_NAV_LOITER_UNLIM:
        return handle_MAV_CMD_NAV_LOITER_UNLIM(packet);

    case MAV_CMD_NAV_LAND:
        return handle_MAV_CMD_NAV_LAND(packet);

    }

    return GCS_MAVLINK::handle_command_int_packet(packet, msg);
}

/**
 * @brief Handle unlimited loiter command for submarine position holding
 * 
 * @details Processes NAV_LOITER_UNLIM command by switching submarine to
 *          POSHOLD mode for indefinite 3D position holding underwater.
 *          Essential for station-keeping during inspections, data collection,
 *          or awaiting further commands.
 * 
 * @param[in] packet MAVLink command packet (parameters unused for unlimited loiter)
 * 
 * @return MAV_RESULT Command execution result:
 *         - MAV_RESULT_ACCEPTED: Successfully switched to POSHOLD mode
 *         - MAV_RESULT_FAILED: Mode change failed (e.g., not armed, sensor issues)
 * 
 * @note POSHOLD mode maintains current position using GPS and depth sensors
 * @warning Requires valid position estimate and functional positioning sensors
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:handle_MAV_CMD_NAV_LOITER_UNLIM()
 */
MAV_RESULT GCS_MAVLINK_Sub::handle_MAV_CMD_NAV_LOITER_UNLIM(const mavlink_command_int_t &packet)
{
        if (!sub.set_mode(Mode::Number::POSHOLD, ModeReason::GCS_COMMAND)) {
            return MAV_RESULT_FAILED;
        }
        return MAV_RESULT_ACCEPTED;
}

/**
 * @brief Handle landing command for submarine surface operation
 * 
 * @details Processes NAV_LAND command by switching submarine to SURFACE mode
 *          for controlled ascent to water surface. Critical for mission
 *          completion, emergency surfacing, or surface operations.
 *          
 *          Surface mode provides:
 *          - Controlled ascent to water surface
 *          - Automatic depth control to maintain surface position
 *          - Safe surfacing procedure to prevent rapid ascent
 * 
 * @param[in] packet MAVLink command packet (parameters unused for surface mode)
 * 
 * @return MAV_RESULT Command execution result:
 *         - MAV_RESULT_ACCEPTED: Successfully switched to SURFACE mode
 *         - MAV_RESULT_FAILED: Mode change failed (e.g., not armed, sensor issues)
 * 
 * @note SURFACE mode ascends to surface and maintains zero depth
 * @warning Rapid surfacing can be dangerous - mode provides controlled ascent
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:handle_MAV_CMD_NAV_LAND()
 */
MAV_RESULT GCS_MAVLINK_Sub::handle_MAV_CMD_NAV_LAND(const mavlink_command_int_t &packet)
{
        if (!sub.set_mode(Mode::Number::SURFACE, ModeReason::GCS_COMMAND)) {
            return MAV_RESULT_FAILED;
        }
        return MAV_RESULT_ACCEPTED;
}

/**
 * @brief Handle submarine heading control command
 * 
 * @details Processes CONDITION_YAW command for precise submarine heading
 *          control during autonomous missions. Essential for underwater
 *          navigation, camera pointing, and sensor orientation tasks.
 *          
 *          Command parameters:
 *          - param1: Target heading angle (0-360 degrees)
 *          - param2: Turn rate (degrees per second)
 *          - param3: Turn direction (-1=CCW, +1=CW)
 *          - param4: Reference frame (0=absolute, 1=relative to current)
 * 
 * @param[in] packet MAVLink command with yaw control parameters
 * 
 * @return MAV_RESULT Command execution result:
 *         - MAV_RESULT_ACCEPTED: Valid parameters, heading command set
 *         - MAV_RESULT_DENIED: Invalid angle range or reference frame
 * 
 * @note Only effective in AUTO mode for autonomous heading control
 * @note Angle must be within 0-360 degree range for validation
 * @warning Invalid parameters will cause command rejection
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:handle_MAV_CMD_CONDITION_YAW()
 */
MAV_RESULT GCS_MAVLINK_Sub::handle_MAV_CMD_CONDITION_YAW(const mavlink_command_int_t &packet)
{
        // param1 : target angle [0-360]
        // param2 : speed during change [deg per second]
        // param3 : direction (-1:ccw, +1:cw)
        // param4 : relative offset (1) or absolute angle (0)
        if ((packet.param1 >= 0.0f)   &&
            (packet.param1 <= 360.0f) &&
            (is_zero(packet.param4) || is_equal(packet.param4,1.0f))) {
            sub.mode_auto.set_auto_yaw_look_at_heading(packet.param1, packet.param2, (int8_t)packet.param3, (uint8_t)packet.param4);
            return MAV_RESULT_ACCEPTED;
        }
        return MAV_RESULT_DENIED;
}

/**
 * @brief Handle submarine speed change command for underwater navigation
 * 
 * @details Processes DO_CHANGE_SPEED command to modify submarine movement
 *          velocity during autonomous missions. Critical for adjusting
 *          speed based on underwater conditions, obstacle avoidance,
 *          or precision maneuvering requirements.
 *          
 *          Supported speed types:
 *          - SPEED_TYPE_GROUNDSPEED: Horizontal movement speed (m/s)
 *          - SPEED_TYPE_AIRSPEED: Treated as groundspeed for compatibility
 *          - Other types: Not supported for submarine operations
 * 
 * @param[in] packet MAVLink command with speed parameters:
 *                   - param1: Speed type (SPEED_TYPE enumeration)
 *                   - param2: Target speed in meters per second
 * 
 * @return MAV_RESULT Command execution result:
 *         - MAV_RESULT_ACCEPTED: Speed updated successfully
 *         - MAV_RESULT_DENIED: Invalid speed value or unsupported type
 * 
 * @note Speed converted to cm/s for internal waypoint navigation system
 * @note Climb/descent speeds not individually configurable for submarines
 * @warning Speed must be positive (> 0) for command acceptance
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:handle_MAV_CMD_DO_CHANGE_SPEED()
 */
MAV_RESULT GCS_MAVLINK_Sub::handle_MAV_CMD_DO_CHANGE_SPEED(const mavlink_command_int_t &packet)
{
    if (!is_positive(packet.param2)) {
        // Target speed must be larger than zero
        return MAV_RESULT_DENIED;
    }

    switch (SPEED_TYPE(packet.param1)) {
        case SPEED_TYPE_CLIMB_SPEED:
        case SPEED_TYPE_DESCENT_SPEED:
        case SPEED_TYPE_ENUM_END:
            break;

        case SPEED_TYPE_AIRSPEED: // Airspeed is treated as ground speed for GCS compatibility
        case SPEED_TYPE_GROUNDSPEED:
            sub.wp_nav.set_speed_NE_cms(packet.param2 * 100.0);
            return MAV_RESULT_ACCEPTED;
    }

    return MAV_RESULT_DENIED;
}

/**
 * @brief Handle mission start command for autonomous submarine operations
 * 
 * @details Initiates autonomous mission execution by switching submarine
 *          to AUTO mode. Critical for starting pre-programmed underwater
 *          missions including surveys, inspections, and scientific data
 *          collection operations.
 *          
 *          Mission start requirements:
 *          - Submarine must be armed for motor operation
 *          - Valid mission loaded with waypoints and commands
 *          - All critical sensors operational and healthy
 * 
 * @param[in] packet MAVLink command packet (parameters not used)
 * 
 * @return MAV_RESULT Command execution result:
 *         - MAV_RESULT_ACCEPTED: Mission started successfully in AUTO mode
 *         - MAV_RESULT_FAILED: Not armed or AUTO mode change failed
 * 
 * @note Submarine must be armed before mission start for safety
 * @warning Auto mode requires valid mission and functional navigation sensors
 * @warning Mission execution underwater requires careful pre-flight validation
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:handle_MAV_CMD_MISSION_START()
 */
MAV_RESULT GCS_MAVLINK_Sub::handle_MAV_CMD_MISSION_START(const mavlink_command_int_t &packet)
{
        if (sub.motors.armed() && sub.set_mode(Mode::Number::AUTO, ModeReason::GCS_COMMAND)) {
            return MAV_RESULT_ACCEPTED;
        }
        return MAV_RESULT_FAILED;
}

/**
 * @brief Handle individual thruster motor test command for submarine diagnostics
 * 
 * @details Executes controlled test of individual submarine thrusters for
 *          diagnostic purposes, configuration validation, and maintenance
 *          procedures. Essential for verifying correct thruster operation
 *          and orientation before underwater deployment.
 *          
 *          Test parameters:
 *          - param1: Motor sequence number (1 to max motors)
 *          - param2: Throttle type (0=percentage, 1=PWM, 2=pilot passthrough)
 *          - param3: Throttle value (range depends on type)
 *          - param4: Test duration timeout (seconds)
 * 
 * @param[in] packet MAVLink command with motor test parameters
 * 
 * @return MAV_RESULT Command execution result:
 *         - MAV_RESULT_ACCEPTED: Motor test executed successfully
 *         - MAV_RESULT_FAILED: Invalid parameters or test execution failed
 * 
 * @note Critical for validating thruster configuration and function
 * @warning Perform motor tests only in controlled environment
 * @warning Incorrect thruster operation underwater can cause loss of control
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:handle_MAV_CMD_DO_MOTOR_TEST()
 */
MAV_RESULT GCS_MAVLINK_Sub::handle_MAV_CMD_DO_MOTOR_TEST(const mavlink_command_int_t &packet)
{
        // param1 : motor sequence number (a number from 1 to max number of motors on the vehicle)
        // param2 : throttle type (0=throttle percentage, 1=PWM, 2=pilot throttle channel pass-through. See MOTOR_TEST_THROTTLE_TYPE enum)
        // param3 : throttle (range depends upon param2)
        // param4 : timeout (in seconds)
        if (!sub.handle_do_motor_test(packet)) {
            return MAV_RESULT_FAILED;
        }
        return MAV_RESULT_ACCEPTED;
}

/**
 * @brief Main submarine MAVLink message handler and dispatcher
 * 
 * @details Central message processing function for submarine-specific MAVLink
 *          messages. Handles critical underwater vehicle communications including
 *          manual control, positioning commands, attitude control, and
 *          specialized submarine telemetry processing.
 *          
 *          Key message types processed:
 *          - MANUAL_CONTROL: Joystick/gamepad control for ROV operations
 *          - RC_CHANNELS_OVERRIDE: Direct RC channel control
 *          - SET_ATTITUDE_TARGET: Precise attitude and thrust control
 *          - SET_POSITION_TARGET_*: 3D underwater positioning commands
 *          - TERRAIN_DATA/CHECK: Underwater terrain mapping
 *          - SYS_STATUS: External leak detector integration
 * 
 * @param[in] msg MAVLink message to process and handle
 * 
 * @note Falls back to base class for unhandled message types
 * @note Manual control includes failsafe heartbeat functionality
 * @warning Position commands validated for coordinate frame support
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:handle_message()
 */
void GCS_MAVLINK_Sub::handle_message(const mavlink_message_t &msg)
{
    switch (msg.msgid) {

    case MAVLINK_MSG_ID_MANUAL_CONTROL: {     // MAV ID: 69
        // Manual control message for joystick/gamepad ROV operation
        // Essential for real-time submarine piloting and manipulation tasks
        if (msg.sysid != gcs().sysid_gcs()) {
            break;    // Only accept control from our gcs
        }
        mavlink_manual_control_t packet;
        mavlink_msg_manual_control_decode(&msg, &packet);

        if (packet.target != gcs().sysid_this_mav()) {
            break; // only accept control aimed at us
        }

        // Transform joystick inputs to thruster commands for underwater control
        // x/y: horizontal movement, z: vertical (depth), r: rotation (yaw)
        // buttons: auxiliary functions (lights, camera, etc.)
        sub.transform_manual_control_to_rc_override(
            packet.x,
            packet.y,
            packet.z,
            packet.r,
            packet.buttons,
            packet.buttons2,
            packet.enabled_extensions,
            packet.s,
            packet.t,
            packet.aux1,
            packet.aux2,
            packet.aux3,
            packet.aux4,
            packet.aux5,
            packet.aux6
        );

        // Update failsafe system - manual control acts as pilot heartbeat
        sub.failsafe.last_pilot_input_ms = AP_HAL::millis();
        // a RC override message is considered to be a 'heartbeat'
        // from the ground station for failsafe purposes
        sysid_mygcs_seen(AP_HAL::millis());
        break;
    }

    case MAVLINK_MSG_ID_RC_CHANNELS_OVERRIDE: {     // MAV ID: 70
        // Direct RC channel override for submarine control
        // Allows precise control of individual thruster channels and auxiliaries
        if (msg.sysid != gcs().sysid_gcs()) {
            break;    // Only accept control from our gcs
        }

        // Update pilot input timestamp for failsafe monitoring
        sub.failsafe.last_pilot_input_ms = AP_HAL::millis();
        // a RC override message is considered to be a 'heartbeat'
        // from the ground station for failsafe purposes
        
        handle_rc_channels_override(msg);
        break;
    }

    
    case MAVLINK_MSG_ID_SET_ATTITUDE_TARGET: { // MAV ID: 82
        // Precise attitude and thrust control for submarine operations
        // Critical for underwater vehicle stability and orientation control
        
        // decode packet
        mavlink_set_attitude_target_t packet;
        mavlink_msg_set_attitude_target_decode(&msg, &packet);

        // Store attitude target for non-GPS operations (backup control)
        // ensure type_mask specifies to use attitude
        // the thrust can be used from the altitude hold
        if (packet.type_mask & (1<<6)) {
            sub.set_attitude_target_no_gps = {AP_HAL::millis(), packet};
        }

        // Verify both attitude and thrust are specified for guided control
        // ensure type_mask specifies to use attitude and thrust
        if ((packet.type_mask & ((1<<7)|(1<<6))) != 0) {
            break;
        }

        // Convert normalized thrust (0.0-1.0) to depth rate control
        // 0.5 = neutral (no vertical movement)
        // >0.5 = ascend, <0.5 = descend
        packet.thrust = constrain_float(packet.thrust, 0.0f, 1.0f);
        float climb_rate_cms = 0.0f;
        if (is_equal(packet.thrust, 0.5f)) {
            climb_rate_cms = 0.0f;  // Neutral - maintain current depth
        } else if (packet.thrust > 0.5f) {
            // Ascend at rate proportional to thrust above neutral
            // climb at up to WPNAV_SPEED_UP
            climb_rate_cms = (packet.thrust - 0.5f) * 2.0f * sub.wp_nav.get_default_speed_up_cms();
        } else {
            // Descend at rate proportional to thrust below neutral
            // descend at up to WPNAV_SPEED_DN
            climb_rate_cms = (packet.thrust - 0.5f) * 2.0f * sub.wp_nav.get_default_speed_down_cms();
        }
        
        // Apply attitude quaternion and climb rate to guided mode controller
        sub.mode_guided.guided_set_angle(Quaternion(packet.q[0],packet.q[1],packet.q[2],packet.q[3]), climb_rate_cms);
        break;
    }

    case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED: {   // MAV ID: 84
        // 3D position target in local NED coordinates for underwater navigation
        // Essential for precise submarine positioning and trajectory following
        // decode packet
        mavlink_set_position_target_local_ned_t packet;
        mavlink_msg_set_position_target_local_ned_decode(&msg, &packet);

        // Only process position commands in guided control modes
        // exit if vehicle is not in Guided mode or Auto-Guided mode
        if ((sub.control_mode != Mode::Number::GUIDED) && !(sub.control_mode == Mode::Number::AUTO && sub.auto_mode == Auto_NavGuided)) {
            break;
        }

        // Validate coordinate frame for underwater vehicle compatibility
        // Support for body-relative and NED earth-relative frames
        // check for supported coordinate frames
        if (packet.coordinate_frame != MAV_FRAME_LOCAL_NED &&
                packet.coordinate_frame != MAV_FRAME_LOCAL_OFFSET_NED &&
                packet.coordinate_frame != MAV_FRAME_BODY_NED &&
                packet.coordinate_frame != MAV_FRAME_BODY_OFFSET_NED &&
                packet.coordinate_frame != MAV_FRAME_BODY_FRD) {
            break;
        }

        // Parse type mask to determine which control inputs to use
        // Allows selective control of position, velocity, acceleration, and yaw
        bool pos_ignore      = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_POS_IGNORE;
        bool vel_ignore      = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_VEL_IGNORE;
        bool acc_ignore      = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_ACC_IGNORE;
        bool yaw_ignore      = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_YAW_IGNORE;
        bool yaw_rate_ignore = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_YAW_RATE_IGNORE;

        // Process position target if specified
        // prepare position
        Vector3f pos_vector;
        if (!pos_ignore) {
            // Convert from meters to centimeters (ArduPilot internal units)
            // Note: Z axis inverted for NED coordinate system (down = positive)
            pos_vector = Vector3f(packet.x * 100.0f, packet.y * 100.0f, -packet.z * 100.0f);
            
            // Transform body-relative coordinates to earth-relative (NE frame)
            // rotate from body-frame if necessary
            if (packet.coordinate_frame == MAV_FRAME_BODY_NED ||
                    packet.coordinate_frame == MAV_FRAME_BODY_FRD ||
                    packet.coordinate_frame == MAV_FRAME_BODY_OFFSET_NED) {
                sub.rotate_body_frame_to_NE(pos_vector.x, pos_vector.y);
            }
            
            // Convert offset coordinates to absolute by adding current position
            // add body offset if necessary
            if (packet.coordinate_frame == MAV_FRAME_LOCAL_OFFSET_NED ||
                    packet.coordinate_frame == MAV_FRAME_BODY_NED ||
                    packet.coordinate_frame == MAV_FRAME_BODY_FRD ||
                    packet.coordinate_frame == MAV_FRAME_BODY_OFFSET_NED) {
                pos_vector += sub.inertial_nav.get_position_neu_cm();
            }
        }

        // Process velocity target if specified  
        // prepare velocity
        Vector3f vel_vector;
        if (!vel_ignore) {
            // Convert from m/s to cm/s with Z-axis inversion for NED
            vel_vector = Vector3f(packet.vx * 100.0f, packet.vy * 100.0f, -packet.vz * 100.0f);
            
            // Transform body-relative velocities to earth frame
            // rotate from body-frame if necessary
            if (packet.coordinate_frame == MAV_FRAME_BODY_NED || packet.coordinate_frame == MAV_FRAME_BODY_FRD || packet.coordinate_frame == MAV_FRAME_BODY_OFFSET_NED) {
                sub.rotate_body_frame_to_NE(vel_vector.x, vel_vector.y);
            }
        }

        // Process yaw (heading) targets and rates
        // prepare yaw
        float yaw_cd =  0.0f;
        bool yaw_relative = false;
        float yaw_rate_cds = 0.0f;
        if (!yaw_ignore) {
            // Convert from radians to centidegrees
            yaw_cd = degrees(packet.yaw) * 100.0f;
            // Determine if yaw is relative to current heading or absolute
            yaw_relative = packet.coordinate_frame == MAV_FRAME_BODY_OFFSET_NED;
        }
        if (!yaw_rate_ignore) {
            // Convert yaw rate from rad/s to centidegrees/s
            yaw_rate_cds = degrees(packet.yaw_rate) * 100.0f;
        }

        // Dispatch appropriate control command based on specified targets
        // send request
        if (!pos_ignore && !vel_ignore && acc_ignore) {
            // Combined position and velocity control - trajectory following
            sub.mode_guided.guided_set_destination_posvel(pos_vector, vel_vector, !yaw_ignore, yaw_cd, !yaw_rate_ignore, yaw_rate_cds, yaw_relative);
        } else if (pos_ignore && !vel_ignore && acc_ignore) {
            // Velocity-only control - direct speed command
            sub.mode_guided.guided_set_velocity(vel_vector, !yaw_ignore, yaw_cd, !yaw_rate_ignore, yaw_rate_cds, yaw_relative);
        } else if (!pos_ignore && vel_ignore && acc_ignore) {
            // Position-only control - point navigation
            sub.mode_guided.guided_set_destination(pos_vector, !yaw_ignore, yaw_cd, !yaw_rate_ignore, yaw_rate_cds, yaw_relative);
        }

        break;
    }

    case MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT: {  // MAV ID: 86
        // Global position targeting using GPS coordinates for underwater navigation
        // Critical for long-range submarine missions and surface GPS fixes
        
        // decode packet
        mavlink_set_position_target_global_int_t packet;
        mavlink_msg_set_position_target_global_int_decode(&msg, &packet);

        // Validate submarine is in appropriate control mode for position commands
        // exit if vehicle is not in Guided, Auto-Guided, or Depth Hold modes
        if ((sub.control_mode != Mode::Number::GUIDED)
            && !(sub.control_mode == Mode::Number::AUTO && sub.auto_mode == Auto_NavGuided)
            && !(sub.control_mode == Mode::Number::ALT_HOLD)) {
            break;
        }

        // Parse control type mask for global position command
        bool z_ignore        = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_Z_IGNORE;
        bool pos_ignore      = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_POS_IGNORE;
        bool vel_ignore      = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_VEL_IGNORE;
        bool acc_ignore      = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_ACC_IGNORE;

        /*
         * for future use:
         * bool force           = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_FORCE;
         * bool yaw_ignore      = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_YAW_IGNORE;
         * bool yaw_rate_ignore = packet.type_mask & MAVLINK_SET_POS_TYPE_MASK_YAW_RATE_IGNORE;
         */

        // Special case: depth-only control in ALT_HOLD mode for submarines
        // Allows precise depth targeting without horizontal position changes
        if (!z_ignore && sub.control_mode == Mode::Number::ALT_HOLD) { // Control only target depth when in ALT_HOLD
            // Set depth target directly - altitude converted to depth (cm)
            sub.pos_control.set_pos_desired_U_cm(packet.alt*100);
            break;
        }

        Vector3f pos_neu_cm;  // position (North, East, Up coordinates) in centimeters

        if (!pos_ignore) {
            // Validate GPS coordinates for global position targeting
            // sanity check location
            if (!check_latlng(packet.lat_int, packet.lon_int)) {
                break;
            }
            
            // Convert MAVLink coordinate frame to ArduPilot altitude frame
            Location::AltFrame frame;
            if (!mavlink_coordinate_frame_to_location_alt_frame((MAV_FRAME)packet.coordinate_frame, frame)) {
                // unknown coordinate frame
                break;
            }
            
            // Create location object from global coordinates
            const Location loc{
                packet.lat_int,        // Latitude in degrees * 1e7
                packet.lon_int,        // Longitude in degrees * 1e7  
                int32_t(packet.alt*100), // Altitude in cm
                frame,                 // Altitude reference frame
            };
            
            // Convert global coordinates to local NEU (North-East-Up) frame
            if (!loc.get_vector_from_origin_NEU_cm(pos_neu_cm)) {
                break;
            }
        }

        // Dispatch control commands based on specified targets (similar to local case)
        if (!pos_ignore && !vel_ignore && acc_ignore) {
            // Combined position/velocity control for smooth trajectory following
            sub.mode_guided.guided_set_destination_posvel(pos_neu_cm, Vector3f(packet.vx * 100.0f, packet.vy * 100.0f, -packet.vz * 100.0f));
        } else if (pos_ignore && !vel_ignore && acc_ignore) {
            // Velocity-only control for direct speed commands
            sub.mode_guided.guided_set_velocity(Vector3f(packet.vx * 100.0f, packet.vy * 100.0f, -packet.vz * 100.0f));
        } else if (!pos_ignore && vel_ignore && acc_ignore) {
            // Position-only control for waypoint navigation
            sub.mode_guided.guided_set_destination(pos_neu_cm);
        }

        break;
    }

    case MAVLINK_MSG_ID_TERRAIN_DATA:
    case MAVLINK_MSG_ID_TERRAIN_CHECK:
        // Underwater terrain mapping and bathymetry data processing
        // Essential for submarine navigation in shallow or complex environments
#if AP_TERRAIN_AVAILABLE
        sub.terrain.handle_data(chan, msg);
#endif
        break;

    // External leak detector integration via MAVLink subsystem
    // This adds support for leak detectors in a separate enclosure
    // connected to a mavlink enabled subsystem
    case MAVLINK_MSG_ID_SYS_STATUS: {
        // Custom sensor bit for water/leak detection (0x20000000)
        uint32_t MAV_SENSOR_WATER = 0x20000000;
        mavlink_sys_status_t packet;
        mavlink_msg_sys_status_decode(&msg, &packet);
        
        // Trigger leak detection if water sensor enabled but unhealthy
        // Critical safety feature for underwater vehicle operations
        if ((packet.onboard_control_sensors_enabled & MAV_SENSOR_WATER) && !(packet.onboard_control_sensors_health & MAV_SENSOR_WATER)) {
            sub.leak_detector.set_detect();
        }
    }
        break;

    default:
        // Fall back to base class for standard MAVLink messages
        GCS_MAVLINK::handle_message(msg);
        break;
    }     // end switch
} // end handle mavlink

/**
 * @brief Report submarine MAVLink protocol capabilities
 * 
 * @details Returns bitmask of supported MAVLink protocol capabilities
 *          specific to submarine operations. Enables ground control stations
 *          to determine available features and adjust interface accordingly.
 *          
 *          Submarine-specific capabilities include:
 *          - Mission planning with float and integer coordinates
 *          - 3D position targeting (local NED and global GPS)
 *          - Precise attitude and thrust control
 *          - Flight termination for emergency situations
 *          - Terrain/bathymetry data support (if available)
 * 
 * @return uint64_t Bitmask of MAV_PROTOCOL_CAPABILITY flags
 * 
 * @note Terrain capability only included if terrain subsystem enabled
 * @note Combines submarine-specific capabilities with base class capabilities
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:capabilities()
 */
uint64_t GCS_MAVLINK_Sub::capabilities() const
{
    return (MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT |
            MAV_PROTOCOL_CAPABILITY_MISSION_INT |
            MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED |
            MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT |
            MAV_PROTOCOL_CAPABILITY_FLIGHT_TERMINATION |
#if AP_TERRAIN_AVAILABLE
            (sub.terrain.enabled() ? MAV_PROTOCOL_CAPABILITY_TERRAIN : 0) |
#endif
            MAV_PROTOCOL_CAPABILITY_SET_ATTITUDE_TARGET |
            GCS_MAVLINK::capabilities()
        );
}

/**
 * @brief Handle submarine flight termination command
 * 
 * @details Processes MAV_CMD_DO_FLIGHTTERMINATION command for emergency
 *          submarine shutdown. When activated, immediately disarms the vehicle
 *          causing all thrusters to stop. Critical safety function for
 *          emergency situations requiring immediate vehicle shutdown.
 * 
 * @param[in] packet MAVLink command packet containing termination parameters
 * 
 * @return MAV_RESULT Command execution result:
 *         - MAV_RESULT_ACCEPTED: Termination activated, vehicle disarmed
 *         - MAV_RESULT_FAILED: Termination not requested (param1 <= 0.5)
 * 
 * @note Uses TERMINATION method for disarming to bypass normal safety checks
 * @warning This is an emergency command that stops all propulsion immediately
 * @warning Vehicle will lose all active control and may sink/surface uncontrolled
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:handle_flight_termination()
 */
MAV_RESULT GCS_MAVLINK_Sub::handle_flight_termination(const mavlink_command_int_t &packet)
{
    if (packet.param1 > 0.5f) {
        sub.arming.disarm(AP_Arming::Method::TERMINATION);
        return MAV_RESULT_ACCEPTED;
    }
    return MAV_RESULT_FAILED;
}

/**
 * @brief Get submarine altitude for GLOBAL_POSITION_INT message
 * 
 * @details Returns submarine altitude above mean sea level (MSL) in millimeters
 *          for MAVLink GLOBAL_POSITION_INT message. For submarines, this
 *          represents depth below surface (negative values) or height above
 *          surface (positive values) relative to sea level datum.
 * 
 * @return int32_t Altitude in millimeters above MSL (negative for underwater)
 * 
 * @note Converts internal altitude representation to MAVLink standard units
 * @note Negative values indicate underwater depth below sea level
 * @note Used by ground control stations for 3D position display
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:global_position_int_alt()
 */
int32_t GCS_MAVLINK_Sub::global_position_int_alt() const
{
    return static_cast<int32_t>(sub.get_alt_msl() * 1000.0f);
}

/**
 * @brief Get submarine relative altitude for GLOBAL_POSITION_INT message
 * 
 * @details Returns submarine altitude relative to arming location in millimeters
 *          for MAVLink GLOBAL_POSITION_INT message. Provides relative depth/height
 *          change from initial dive position, useful for tracking vertical
 *          movement during underwater operations.
 * 
 * @return int32_t Relative altitude in millimeters from arming position
 * 
 * @note Converts internal relative altitude to MAVLink standard units
 * @note Zero represents initial arming depth/position
 * @note Negative values indicate descent below arming position
 * @note Positive values indicate ascent above arming position
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:global_position_int_relative_alt()
 */
int32_t GCS_MAVLINK_Sub::global_position_int_relative_alt() const
{
    return static_cast<int32_t>(sub.get_alt_rel() * 1000.0f);
}

#if HAL_HIGH_LATENCY2_ENABLED
/**
 * @brief Get target altitude for high latency telemetry
 * 
 * @details Returns submarine target altitude in meters for HIGH_LATENCY2
 *          telemetry message. Provides current altitude target including
 *          position control error compensation for bandwidth-limited
 *          communication links (satellite, cellular modems).
 * 
 * @return int16_t Target altitude in meters (0 if not in autonomous mode)
 * 
 * @note Only returns meaningful values in AUTO or GUIDED modes
 * @note Includes position control error for more accurate target representation
 * @note Optimized for low-bandwidth telemetry transmission
 * @note Return units are meters, converted from internal centimeter representation
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:high_latency_target_altitude()
 */
int16_t GCS_MAVLINK_Sub::high_latency_target_altitude() const
{
    AP_AHRS &ahrs = AP::ahrs();
    Location global_position_current;
    UNUSED_RESULT(ahrs.get_location(global_position_current));

    //return units are m
    if (sub.control_mode == Mode::Number::AUTO || sub.control_mode == Mode::Number::GUIDED) {
        return 0.01 * (global_position_current.alt + sub.pos_control.get_pos_error_U_cm());
    }
    return 0;
    
}

/**
 * @brief Get target heading for high latency telemetry
 * 
 * @details Returns submarine target heading in degrees/2 for HIGH_LATENCY2
 *          telemetry message. Provides bearing to current waypoint destination
 *          for bandwidth-limited communication links. Uses compressed
 *          representation to minimize telemetry data size.
 * 
 * @return uint8_t Target heading in degrees/2 (0-180 range, 0 if not autonomous)
 * 
 * @note Only returns meaningful values in AUTO or GUIDED modes
 * @note Return units are degrees/2 for bandwidth optimization
 * @note Converts internal centidegree bearing to compressed heading format
 * @note Uses 360-degree wrap to ensure valid compass bearing range
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:high_latency_tgt_heading()
 */
uint8_t GCS_MAVLINK_Sub::high_latency_tgt_heading() const
{
    // return units are deg/2
    if (sub.control_mode == Mode::Number::AUTO || sub.control_mode == Mode::Number::GUIDED) {
        // need to convert -18000->18000 to 0->360/2
        return wrap_360_cd(sub.wp_nav.get_wp_bearing_to_destination_cd()) / 200;
    }
    return 0;      
}
    
/**
 * @brief Get target distance for high latency telemetry
 * 
 * @details Returns distance to submarine target waypoint in decimeters for
 *          HIGH_LATENCY2 telemetry message. Provides remaining distance to
 *          current navigation target for bandwidth-limited communication
 *          links with range limit to prevent overflow.
 * 
 * @return uint16_t Distance to target in decimeters (0 if not autonomous)
 * 
 * @note Only returns meaningful values in AUTO or GUIDED modes
 * @note Return units are decimeters (0.1 meters) for bandwidth optimization
 * @note Clamped to UINT16_MAX to prevent overflow on very long distances
 * @note Converts internal centimeter distance to compressed format
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:high_latency_tgt_dist()
 */
uint16_t GCS_MAVLINK_Sub::high_latency_tgt_dist() const
{
    // return units are dm
    if (sub.control_mode == Mode::Number::AUTO || sub.control_mode == Mode::Number::GUIDED) {
        return MIN(sub.wp_nav.get_wp_distance_to_destination_cm() * 0.001, UINT16_MAX);
    }
    return 0;
}

/**
 * @brief Get target velocity for high latency telemetry
 * 
 * @details Returns submarine target velocity in m/s*5 for HIGH_LATENCY2
 *          telemetry message. Provides current desired 3D velocity magnitude
 *          for bandwidth-limited communication links. For submarines, this
 *          represents underwater speed rather than traditional airspeed.
 * 
 * @return uint8_t Target velocity in m/s*5 (0 if not autonomous)
 * 
 * @note Only returns meaningful values in AUTO or GUIDED modes
 * @note Return units are m/s*5 for bandwidth optimization (0.2 m/s resolution)
 * @note Calculates 3D velocity magnitude from North-East-Up components
 * @note Clamped to UINT8_MAX to prevent overflow on high velocities
 * @note Converts internal cm/s to compressed format
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:high_latency_tgt_airspeed()
 */
uint8_t GCS_MAVLINK_Sub::high_latency_tgt_airspeed() const
{
    // return units are m/s*5
    if (sub.control_mode == Mode::Number::AUTO || sub.control_mode == Mode::Number::GUIDED) {
        return MIN((sub.pos_control.get_vel_desired_NEU_cms().length()/100) * 5, UINT8_MAX);
    }
    return 0;
}
#endif // HAL_HIGH_LATENCY2_ENABLED

/**
 * @brief Send available submarine flight mode information
 * 
 * @details Transmits AVAILABLE_MODES message containing information about
 *          a specific submarine flight mode. Part of mode enumeration process
 *          that allows ground control stations to display and select from
 *          all available underwater vehicle operating modes.
 *          
 *          Submarine flight modes included:
 *          - MANUAL: Direct thruster control
 *          - STABILIZE: Attitude stabilization
 *          - ACRO: Acrobatic mode for advanced pilots
 *          - ALT_HOLD: Depth hold mode
 *          - SURFTRAK: Surface tracking mode
 *          - POSHOLD: Position and depth hold
 *          - AUTO: Autonomous mission execution
 *          - GUIDED: Computer-controlled navigation
 *          - CIRCLE: Circular pattern mode
 *          - SURFACE: Controlled ascent to surface
 *          - MOTOR_DETECT: Thruster configuration detection
 * 
 * @param[in] index Mode index to send (1-based indexing)
 * 
 * @return uint8_t Total number of available modes
 * 
 * @note Index parameter uses 1-based indexing as per MAVLink convention
 * @note Returns total mode count regardless of requested index validity
 * @note All submarine modes are marked as non-standard MAVLink modes
 * @note Mode properties bitmask currently unused (set to 0)
 * 
 * Source: ArduSub/GCS_MAVLink_Sub.cpp:send_available_mode()
 */
uint8_t GCS_MAVLINK_Sub::send_available_mode(uint8_t index) const
{
    const Mode* modes[] {
        &sub.mode_manual,
        &sub.mode_stabilize,
        &sub.mode_acro,
        &sub.mode_althold,
        &sub.mode_surftrak,
        &sub.mode_poshold,
        &sub.mode_auto,
        &sub.mode_guided,
        &sub.mode_circle,
        &sub.mode_surface,
        &sub.mode_motordetect,
    };

    const uint8_t mode_count = ARRAY_SIZE(modes);

    // Convert to zero indexed
    const uint8_t index_zero = index - 1;
    if (index_zero >= mode_count) {
        // Mode does not exist!?
        return mode_count;
    }

    // Ask the mode for its name and number
    const char* name = modes[index_zero]->name();
    const uint8_t mode_number = (uint8_t)modes[index_zero]->number();

    mavlink_msg_available_modes_send(
        chan,
        mode_count,
        index,
        MAV_STANDARD_MODE::MAV_STANDARD_MODE_NON_STANDARD,
        mode_number,
        0, // MAV_MODE_PROPERTY bitmask
        name
    );

    return mode_count;
}
