/**
 * @file GCS_MAVLink_Blimp.cpp
 * @brief MAVLink ground control station communication interface for ArduPilot Blimp
 * 
 * @details This module implements the MAVLink protocol interface specifically for
 *          lighter-than-air blimp vehicles, providing bidirectional communication
 *          between the flight controller and ground control stations. It handles
 *          telemetry streaming, command processing, parameter management, and
 *          mission control for blimp-specific operations.
 * 
 * Key responsibilities include:
 * - Vehicle state reporting and telemetry streaming
 * - Safety-critical command validation and execution
 * - Parameter synchronization with ground control stations
 * - Mission upload/download and execution monitoring
 * - Real-time control data transmission and acknowledgment
 * - Error handling and communication recovery procedures
 * 
 * @warning This module handles safety-critical communications that directly affect
 *          vehicle operation. All command validation must be thorough to prevent
 *          unsafe flight conditions or vehicle loss.
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp
 */
#include "Blimp.h"

#include "GCS_MAVLink_Blimp.h"
#include <AP_RPM/AP_RPM_config.h>
#include <AP_OpticalFlow/AP_OpticalFlow_config.h>

/**
 * @brief Retrieve the MAVLink frame type identifier for this blimp vehicle
 * 
 * @details Returns the specific MAVLink vehicle type that identifies this autopilot
 *          as a lighter-than-air blimp to ground control stations. This type
 *          information is used by GCS software to provide appropriate user interfaces,
 *          flight modes, and operational parameters specific to blimp vehicles.
 * 
 * @return MAV_TYPE The MAVLink vehicle type constant for blimp aircraft
 * 
 * @note This function is called during MAVLink heartbeat message generation
 *       to inform ground stations about the vehicle configuration
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:frame_type()
 */
MAV_TYPE GCS_Blimp::frame_type() const
{
    return blimp.get_frame_mav_type();
}

/**
 * @brief Generate the MAVLink base mode flags for current vehicle state
 * 
 * @details Constructs a bitmask of MAV_MODE_FLAG values that describe the current
 *          operational capabilities and state of the blimp. These flags inform
 *          ground control stations about available flight modes, arming status,
 *          and control authority levels.
 * 
 * The base mode always includes:
 * - MAV_MODE_FLAG_STABILIZE_ENABLED: Attitude stabilization is available
 * - MAV_MODE_FLAG_MANUAL_INPUT_ENABLED: Manual pilot input is accepted
 * - MAV_MODE_FLAG_CUSTOM_MODE_ENABLED: Custom flight modes are supported
 * 
 * Additionally includes:
 * - MAV_MODE_FLAG_SAFETY_ARMED: Set when motors are armed and ready for operation
 * 
 * @return uint8_t Bitmask of MAV_MODE_FLAG values describing current vehicle state
 * 
 * @warning The SAFETY_ARMED flag directly affects ground station safety displays
 *          and must accurately reflect the actual motor arming state to prevent
 *          operator confusion during critical flight phases
 * 
 * @note This function is called during every heartbeat message generation to
 *       provide real-time vehicle state information to ground control stations
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:base_mode()
 */
uint8_t GCS_MAVLINK_Blimp::base_mode() const
{
    // Start with basic blimp capabilities - stabilization and manual input always available
    uint8_t _base_mode = MAV_MODE_FLAG_STABILIZE_ENABLED;
    _base_mode |= MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;

    // Check motor arming state - critical for safety indication to GCS
    // Only set armed flag if motors object exists and is actually armed
    if (blimp.motors != nullptr && blimp.motors->armed()) {
        _base_mode |= MAV_MODE_FLAG_SAFETY_ARMED;
    }

    // Indicate support for ArduPilot custom flight modes beyond standard MAVLink modes
    _base_mode |= MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;

    return _base_mode;
}

/**
 * @brief Get the current custom flight mode identifier
 * 
 * @details Returns the ArduPilot-specific flight mode number that corresponds to
 *          the current control mode of the blimp. This allows ground control stations
 *          to display the specific flight mode name and provide appropriate controls
 *          for mode-specific parameters and operations.
 * 
 * @return uint32_t The current flight mode number as defined in Mode::Number enum
 * 
 * @note Custom modes extend beyond the standard MAVLink flight modes to provide
 *       ArduPilot-specific functionality like Loiter, RTL, and other advanced modes
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:custom_mode()
 */
uint32_t GCS_Blimp::custom_mode() const
{
    return (uint32_t)blimp.control_mode;
}

/**
 * @brief Determine current vehicle system status for MAVLink reporting
 * 
 * @details Analyzes multiple vehicle state indicators to provide a comprehensive
 *          system status that accurately reflects the vehicle's operational condition.
 *          This status is critical for ground control station displays and automated
 *          monitoring systems to assess vehicle health and safety.
 * 
 * Status priority hierarchy (highest to lowest):
 * 1. MAV_STATE_CRITICAL: Any failsafe condition is active
 * 2. MAV_STATE_BOOT: System is still initializing 
 * 3. MAV_STATE_STANDBY: Vehicle is on ground and ready
 * 4. MAV_STATE_ACTIVE: Normal flight operations
 * 
 * @return MAV_STATE Current system status code for MAVLink heartbeat messages
 * 
 * @warning Critical state indication is essential for operator safety awareness.
 *          Failsafe conditions must take absolute priority in status reporting
 *          to ensure immediate operator attention and response.
 * 
 * @note This function is called at high frequency during telemetry transmission,
 *       so state checks should be efficient and reliable.
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:vehicle_system_status()
 */
MAV_STATE GCS_MAVLINK_Blimp::vehicle_system_status() const
{
    // CRITICAL: Failsafe conditions always take highest priority for safety
    // Any active failsafe (RC loss, battery low, GPS failure, etc.) indicates critical state
    if (blimp.any_failsafe_triggered())  {
        return MAV_STATE_CRITICAL;
    }

    // STANDBY: Vehicle is on ground and safe for ground operations
    if (blimp.ap.land_complete) {
        return MAV_STATE_STANDBY;
    }
    
    // BOOT: System is still initializing - not ready for normal operations
    if (!blimp.ap.initialised) {
    	return MAV_STATE_BOOT;
    }

    // ACTIVE: Normal flight operations - vehicle is airborne and functioning normally
    return MAV_STATE_ACTIVE;
}


/**
 * @brief Transmit current position target to ground control station
 * 
 * @details Sends the POSITION_TARGET_GLOBAL_INT MAVLink message containing the
 *          current waypoint or target location that the vehicle is navigating towards.
 *          This provides ground control stations with real-time information about
 *          the vehicle's intended destination during autonomous flight operations.
 * 
 * The message includes:
 * - Current system timestamp for message correlation
 * - Target coordinates in global latitude/longitude/altitude format
 * - Type mask indicating which fields contain valid data
 * - Coordinate frame reference (MAV_FRAME_GLOBAL)
 * 
 * @note Only position coordinates are sent; velocity, acceleration, and attitude
 *       targets are masked as unused since blimp navigation focuses on position control
 * 
 * @warning If the current flight mode cannot provide a valid waypoint target,
 *          the function returns early without sending the message to prevent
 *          transmission of invalid navigation data
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:send_position_target_global_int()
 */
void GCS_MAVLINK_Blimp::send_position_target_global_int()
{
    // Attempt to get current waypoint target from active flight mode
    Location target;
    if (!blimp.flightmode->get_wp(target)) {
        // No valid target available - exit without sending message
        // This prevents sending invalid/stale navigation data to GCS
        return;
    }
    
    // Define type mask constants for message field filtering
    static constexpr uint16_t POSITION_TARGET_TYPEMASK_LAST_BYTE = 0xF000;
    
    // Configure type mask to ignore all fields except position coordinates
    // This tells the receiver that only lat/lng/alt fields contain valid data
    static constexpr uint16_t TYPE_MASK = POSITION_TARGET_TYPEMASK_VX_IGNORE | POSITION_TARGET_TYPEMASK_VY_IGNORE | POSITION_TARGET_TYPEMASK_VZ_IGNORE |
                                          POSITION_TARGET_TYPEMASK_AX_IGNORE | POSITION_TARGET_TYPEMASK_AY_IGNORE | POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                                          POSITION_TARGET_TYPEMASK_YAW_IGNORE | POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE | POSITION_TARGET_TYPEMASK_LAST_BYTE;

    // Transmit position target message with current navigation target
    mavlink_msg_position_target_global_int_send(
        chan,                    // MAVLink communication channel
        AP_HAL::millis(),       // time_boot_ms - system uptime for message correlation
        MAV_FRAME_GLOBAL,       // coordinate frame - global latitude/longitude/altitude
        TYPE_MASK,              // fields to ignore (all except position)
        target.lat,             // target latitude in degrees * 1e7
        target.lng,             // target longitude in degrees * 1e7
        target.alt * 0.01f,     // target altitude in meters (convert from cm)
        0.0f,                   // vx - velocity target (ignored)
        0.0f,                   // vy - velocity target (ignored)
        0.0f,                   // vz - velocity target (ignored)
        0.0f,                   // afx - acceleration target (ignored)
        0.0f,                   // afy - acceleration target (ignored)
        0.0f,                   // afz - acceleration target (ignored)
        0.0f,                   // yaw - heading target (ignored)
        0.0f);                  // yaw_rate - yaw rate target (ignored)
}

/**
 * @brief Send navigation controller output data (placeholder implementation)
 * 
 * @details This function is intended to transmit NAV_CONTROLLER_OUTPUT MAVLink
 *          messages containing navigation controller internal state information.
 *          Currently implemented as empty placeholder since blimp navigation
 *          controller output is not yet implemented for telemetry reporting.
 * 
 * When implemented, this would typically include:
 * - Navigation bearing to target
 * - Distance to target waypoint
 * - Cross-track error from desired path
 * - Target bearing and altitude error
 * 
 * @note Required by the MAVLink interface but currently unused for blimp vehicles.
 *       The build system requires this function to exist even if not implemented.
 * 
 * @todo Implement navigation controller telemetry for blimp-specific guidance data
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:send_nav_controller_output()
 */
void GCS_MAVLINK_Blimp::send_nav_controller_output() const
{
    // TODO: Implement navigation controller output telemetry
    // Currently empty as blimp navigation controller output is not yet implemented
}

/**
 * @brief Calculate airspeed value for VFR HUD display
 * 
 * @details Determines the most appropriate airspeed measurement for display in
 *          ground control station VFR (Visual Flight Rules) HUD instruments.
 *          For blimps, airspeed is critical for understanding wind effects and
 *          flight performance relative to the surrounding air mass.
 * 
 * Airspeed source priority:
 * 1. EKF3 wind estimation: True airspeed vector from advanced navigation filter
 * 2. GPS ground speed: Fallback when wind estimation unavailable
 * 
 * @return float Airspeed in meters per second for HUD display
 * 
 * @note Blimp airspeed characteristics differ significantly from fixed-wing aircraft
 *       due to their buoyant nature and sensitivity to wind conditions
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:vfr_hud_airspeed()
 */
float GCS_MAVLINK_Blimp::vfr_hud_airspeed() const
{
    Vector3f airspeed_vec_bf;
    
    // Attempt to get true airspeed from EKF3 wind estimation
    // This provides the most accurate airspeed relative to the air mass
    if (AP::ahrs().airspeed_vector_true(airspeed_vec_bf)) {
        // EKF3 wind estimation is active and providing valid airspeed data
        // Return magnitude of true airspeed vector in body frame
        return airspeed_vec_bf.length();
    }
    
    // Fallback to GPS ground speed when wind estimation unavailable
    // Less accurate for blimps but provides basic speed reference
    return AP::gps().ground_speed();
}

/**
 * @brief Get current throttle percentage for VFR HUD display
 * 
 * @details Retrieves the current motor throttle output as a percentage value
 *          suitable for ground control station HUD display. For blimps, throttle
 *          represents the power output to the propulsion system controlling
 *          forward movement and altitude changes.
 * 
 * @return int16_t Throttle percentage (0-100) scaled from motor output (0.0-1.0)
 *         Returns 0 if motor subsystem is not initialized
 * 
 * @warning Returns 0 when motors are not initialized to prevent displaying
 *          invalid throttle data that could mislead operators about vehicle state
 * 
 * @note Blimp throttle control differs from traditional aircraft as it must
 *       account for buoyancy compensation and multi-axis thrust vectoring
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:vfr_hud_throttle()
 */
int16_t GCS_MAVLINK_Blimp::vfr_hud_throttle() const
{
    // Safety check: ensure motor subsystem is properly initialized
    if (blimp.motors == nullptr) {
        // Return zero throttle when motors not available to prevent invalid display
        return 0;
    }
    
    // Convert motor throttle output (0.0-1.0) to percentage (0-100) for HUD display
    return (int16_t)(blimp.motors->get_throttle() * 100);
}

/**
 * @brief Transmit PID controller tuning telemetry to ground control station
 * 
 * @details Sends real-time PID controller internal state data for tuning and
 *          analysis purposes. This telemetry enables ground control stations
 *          to display controller performance graphs and assists with parameter
 *          optimization for different flight conditions and vehicle configurations.
 * 
 * The function transmits data for multiple PID controllers:
 * - Velocity controllers (X, Y, Z, Yaw) - Inner loop control
 * - Position controllers (X, Y, Z, Yaw) - Outer loop control
 * 
 * Each PID message includes:
 * - Target setpoint value
 * - Actual measured value  
 * - Feedforward, Proportional, Integral, and Derivative terms
 * - Slew rate limiting and derivative modification values
 * 
 * @note PID tuning messages are only sent for flight modes that actively use
 *       PID controllers. Manual and Land modes skip transmission since they
 *       don't utilize these control loops.
 * 
 * @warning Controller data is only transmitted if the GCS_PID_MASK parameter
 *          enables the specific axis to prevent telemetry bandwidth overload.
 *          Excessive PID telemetry can impact communication performance.
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:send_pid_tuning()
 */
void GCS_MAVLINK_Blimp::send_pid_tuning()
{
    // Skip PID telemetry for modes that don't use active control loops
    if (blimp.control_mode == Mode::Number::MANUAL || blimp.control_mode == Mode::Number::LAND) {
        // Manual mode: Direct pilot control, no PID controllers active
        // Land mode: Simple descent control, no complex PID loops required
        return;
    }

    // Define all available PID controller axes for blimp control
    // Ordered by control hierarchy: velocity (inner loop) then position (outer loop)
    static const int8_t axes[] = {
        PID_SEND::VELX,     // X-axis velocity controller (surge)
        PID_SEND::VELY,     // Y-axis velocity controller (sway)  
        PID_SEND::VELZ,     // Z-axis velocity controller (heave)
        PID_SEND::VELYAW,   // Yaw velocity controller (angular rate)
        PID_SEND::POSX,     // X-axis position controller (longitude)
        PID_SEND::POSY,     // Y-axis position controller (latitude)
        PID_SEND::POSZ,     // Z-axis position controller (altitude)
        PID_SEND::POSYAW    // Yaw position controller (heading)
    };
    
    // Iterate through each controller axis for telemetry transmission
    for (uint8_t i=0; i<ARRAY_SIZE(axes); i++) {
        // Check if this PID axis is enabled for telemetry transmission
        // GCS_PID_MASK parameter controls which controllers send data
        if (!(blimp.g.gcs_pid_mask & (1<<(axes[i]-1)))) {
            // This axis disabled in telemetry mask - skip to save bandwidth
            continue;
        }
        
        // Verify sufficient MAVLink payload space before transmission
        if (!HAVE_PAYLOAD_SPACE(chan, PID_TUNING)) {
            // Insufficient buffer space - exit to prevent message corruption
            return;
        }
        
        // Retrieve PID controller information based on axis type
        const AP_PIDInfo *pid_info = nullptr;
        switch (axes[i]) {
        case PID_SEND::VELX:
            // X-axis velocity PID (forward/backward movement control)
            pid_info = &blimp.pid_vel_xy.get_pid_info_x();
            break;
        case PID_SEND::VELY:
            // Y-axis velocity PID (left/right movement control)
            pid_info = &blimp.pid_vel_xy.get_pid_info_y();
            break;
        case PID_SEND::VELZ:
            // Z-axis velocity PID (up/down movement control)
            pid_info = &blimp.pid_vel_z.get_pid_info();
            break;
        case PID_SEND::VELYAW:
            // Yaw rate PID (rotation speed control)
            pid_info = &blimp.pid_vel_yaw.get_pid_info();
            break;
        case PID_SEND::POSX:
            // X-axis position PID (longitude/forward position control)
            pid_info = &blimp.pid_pos_xy.get_pid_info_x();
            break;
        case PID_SEND::POSY:
            // Y-axis position PID (latitude/sideways position control)
            pid_info = &blimp.pid_pos_xy.get_pid_info_y();
            break;
        case PID_SEND::POSZ:
            // Z-axis position PID (altitude position control)
            pid_info = &blimp.pid_pos_z.get_pid_info();
            break;
        case PID_SEND::POSYAW:
            // Yaw position PID (heading control)
            pid_info = &blimp.pid_pos_yaw.get_pid_info();
            break;
        default:
            // Unknown axis identifier - skip this iteration
            continue;
        }
        
        // Transmit PID tuning data if controller information is available
        if (pid_info != nullptr) {
            mavlink_msg_pid_tuning_send(chan,
                                        axes[i],            // PID axis identifier
                                        pid_info->target,   // Desired setpoint value
                                        pid_info->actual,   // Current measured value
                                        pid_info->FF,       // Feedforward term contribution
                                        pid_info->P,        // Proportional term contribution
                                        pid_info->I,        // Integral term contribution
                                        pid_info->D,        // Derivative term contribution
                                        pid_info->slew_rate,// Rate limiting applied
                                        pid_info->Dmod);    // Derivative modification factor
        }
    }
}

/**
 * @brief Check if vehicle initialization is complete
 * 
 * @details Indicates whether the blimp vehicle has completed its full
 *          initialization sequence and is ready for normal operation.
 *          This status affects parameter access, telemetry availability,
 *          and command processing capabilities.
 * 
 * @return bool True if vehicle initialization is complete, false otherwise
 * 
 * @note Used by the GCS interface to determine when full telemetry and
 *       command processing capabilities are available
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:vehicle_initialised()
 */
bool GCS_Blimp::vehicle_initialised() const
{
    return blimp.ap.initialised;
}

/**
 * @brief Attempt to transmit a specific telemetry message type
 * 
 * @details Handles blimp-specific message transmission within the MAVLink
 *          telemetry streaming framework. This function processes message
 *          requests from the scheduler and determines whether each message
 *          type should be sent, queued, or deferred based on current conditions.
 * 
 * Message processing includes:
 * - Payload size validation before transmission
 * - Blimp-specific message formatting and content
 * - Conditional message filtering based on vehicle state
 * - Fallback to base class for standard messages
 * 
 * @param[in] id The message type identifier from ap_message enum
 * 
 * @return bool True if message was successfully queued/sent, false if deferred
 * 
 * @note Return value affects message scheduling priority. False return causes
 *       the scheduler to retry the message in subsequent transmission cycles.
 * 
 * @warning Payload size must be validated before message transmission to
 *          prevent buffer overflows and communication link corruption
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:try_send_message()
 */
bool GCS_MAVLINK_Blimp::try_send_message(enum ap_message id)
{
    // Process blimp-specific message types
    switch (id) {

    case MSG_WIND:
        // Wind estimation data - critical for blimp flight planning
        CHECK_PAYLOAD_SIZE(WIND);  // Verify buffer space before transmission
        send_wind();               // Transmit current wind estimate
        break;

    case MSG_ADSB_VEHICLE:
        // ADS-B traffic information - currently unused for blimp operations
        // Blimps typically operate in uncontrolled airspace without ADS-B requirements
        break;

    default:
        // Delegate unknown/standard message types to base MAVLink handler
        // This ensures compatibility with common telemetry messages
        return GCS_MAVLINK::try_send_message(id);
    }
    
    // Message processed successfully by blimp-specific handler
    return true;
}

/**
 * @brief Process received MAVLink packet and update communication statistics
 * 
 * @details Called for every MAVLink packet received on this communication channel
 *          to handle packet validation, statistics tracking, and communication
 *          health monitoring. This is the entry point for all incoming MAVLink
 *          traffic before message-specific processing occurs.
 * 
 * Processing includes:
 * - Packet integrity validation and error detection
 * - Communication channel statistics updates
 * - Message routing and filtering decisions
 * - Protocol version compatibility checks
 * 
 * @param[in] status MAVLink parsing status containing packet statistics and errors
 * @param[in] msg Received MAVLink message with header and payload data
 * 
 * @note This function is called at high frequency during active communication
 *       and must be efficient to avoid impacting real-time performance
 * 
 * @warning Packet processing errors are tracked in status structure and may
 *          indicate communication link degradation requiring operator attention
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:packetReceived()
 */
void GCS_MAVLINK_Blimp::packetReceived(const mavlink_status_t &status,
                                       const mavlink_message_t &msg)
{
    // Delegate to base class for standard packet processing and statistics
    // This handles common MAVLink protocol functions and communication monitoring
    GCS_MAVLINK::packetReceived(status, msg);
}

/**
 * @brief Determine if parameter system is ready for GCS access
 * 
 * @details Checks whether the parameter system has completed initialization
 *          and is ready to handle parameter read/write requests from ground
 *          control stations. This prevents GCS confusion during system startup
 *          when parameter counts and values may be inconsistent.
 * 
 * Ready conditions:
 * - Board configuration errors present (failsafe mode - allow access)
 * - Parameter system initialization completed successfully
 * - All subsystems (including motors) have been allocated and configured
 * 
 * @return bool True if parameters are ready for GCS access, false if still initializing
 * 
 * @warning Returning false prevents parameter access which can cause GCS
 *          connection issues. However, this is necessary to prevent displaying
 *          incorrect parameter counts or values during system startup.
 * 
 * @note Board configuration errors trigger immediate parameter access to allow
 *       recovery procedures even when normal initialization has failed
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:params_ready()
 */
bool GCS_MAVLINK_Blimp::params_ready() const
{
    // Special case: Allow parameter access during board configuration errors
    // This enables recovery and troubleshooting even when initialization fails
    if (AP_BoardConfig::in_config_error()) {
        // Configuration error state - allow parameter access for recovery
        return true;
    }
    
    // Normal case: Parameters ready only after complete system initialization
    // This includes motor object allocation and all subsystem configuration
    // Prevents GCS from seeing inconsistent parameter counts during bootup
    return blimp.ap.initialised_params;
}

/**
 * @brief Send vehicle identification banner to ground control station
 * 
 * @details Transmits vehicle identification information when a ground control
 *          station first connects or requests system information. This helps
 *          operators verify they are connected to the correct vehicle and
 *          provides essential configuration details for proper GCS operation.
 * 
 * Banner information includes:
 * - Standard ArduPilot version and build information
 * - Blimp-specific frame type and configuration details
 * - Vehicle identification for multi-vehicle operations
 * 
 * @note Called automatically during GCS connection establishment and can
 *       be triggered manually through MAVLink commands for verification
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:send_banner()
 */
void GCS_MAVLINK_Blimp::send_banner()
{
    // Send standard ArduPilot banner with version and build information
    GCS_MAVLINK::send_banner();
    
    // Add blimp-specific frame configuration information
    // This helps operators identify the specific blimp configuration
    send_text(MAV_SEVERITY_INFO, "Frame: %s", blimp.get_frame_string());
}

/**
 * @brief Process preflight calibration commands from ground control station
 * 
 * @details Handles MAV_CMD_PREFLIGHT_CALIBRATION commands that initiate various
 *          sensor calibration procedures required before safe flight operations.
 *          For blimps, proper calibration is critical due to their sensitivity
 *          to environmental conditions and low-speed flight characteristics.
 * 
 * Supported calibrations include:
 * - Gyroscope bias calibration
 * - Accelerometer calibration and scaling
 * - Magnetometer/compass calibration and declination
 * - Barometer ground pressure reference
 * - Radio control input calibration
 * 
 * @param[in] packet MAVLink command packet with calibration parameters
 * @param[in] msg Complete MAVLink message for context and validation
 * 
 * @return MAV_RESULT Command execution result (ACCEPTED, DENIED, FAILED, etc.)
 * 
 * @warning Calibration procedures may temporarily disable flight controls
 *          and should only be performed when the vehicle is safely on the ground
 *          in a controlled environment
 * 
 * @note Delegates to base class implementation which handles standard
 *       ArduPilot calibration procedures common to all vehicle types
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:_handle_command_preflight_calibration()
 */
MAV_RESULT GCS_MAVLINK_Blimp::_handle_command_preflight_calibration(const mavlink_command_int_t &packet, const mavlink_message_t &msg)
{
    // Use standard ArduPilot calibration procedures
    // These handle common sensor calibration sequences appropriate for all vehicle types
    return GCS_MAVLINK::_handle_command_preflight_calibration(packet, msg);
}


/**
 * @brief Handle Region of Interest (ROI) targeting command
 * 
 * @details Processes MAV_CMD_DO_SET_ROI commands that direct the vehicle to
 *          point a gimbal, camera, or antenna toward a specific geographic
 *          location. For blimps, ROI functionality is typically used for
 *          aerial photography, surveillance, or communication link pointing.
 * 
 * @param[in] roi_loc Target location for ROI pointing in global coordinates
 * 
 * @return MAV_RESULT Command execution result
 *         - MAV_RESULT_FAILED: Invalid target coordinates provided
 *         - MAV_RESULT_ACCEPTED: Valid coordinates, ROI command accepted
 * 
 * @warning Invalid coordinates could cause pointing systems to move to
 *          undefined positions. Coordinate validation is mandatory before
 *          accepting ROI commands to prevent equipment damage.
 * 
 * @note ROI implementation is currently placeholder - the actual auto_yaw
 *       ROI functionality is commented out pending full implementation
 * 
 * @todo Complete auto_yaw ROI implementation for blimp-specific pointing control
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:handle_command_do_set_roi()
 */
MAV_RESULT GCS_MAVLINK_Blimp::handle_command_do_set_roi(const Location &roi_loc)
{
    // Validate geographic coordinates before processing ROI command
    if (!roi_loc.check_latlng()) {
        // Invalid latitude/longitude coordinates - reject command for safety
        return MAV_RESULT_FAILED;
    }
    
    // TODO: Implement ROI functionality for blimp auto-yaw control
    // blimp.flightmode->auto_yaw.set_roi(roi_loc);
    
    // Accept command with valid coordinates (implementation pending)
    return MAV_RESULT_ACCEPTED;
}

/**
 * @brief Handle vehicle repositioning command with safety validation
 * 
 * @details Processes MAV_CMD_DO_REPOSITION commands that direct the vehicle
 *          to fly to a new location. This command enables dynamic mission
 *          modification and emergency relocation capabilities for blimp operations.
 *          Extensive safety validation prevents dangerous or impossible repositioning.
 * 
 * Safety checks performed:
 * 1. Flight mode compatibility (must be in guided mode or allow mode change)
 * 2. Geographic coordinate validity (latitude/longitude bounds)
 * 3. Location parsing and format validation
 * 4. Location sanitization against current position for reasonableness
 * 
 * @param[in] packet MAVLink command packet containing target coordinates and flags
 * 
 * @return MAV_RESULT Command processing result
 *         - MAV_RESULT_DENIED: Safety check failed or invalid parameters
 *         - MAV_RESULT_ACCEPTED: All validations passed, repositioning approved
 * 
 * @warning This command can override current flight plans and navigate to
 *          arbitrary locations. All safety validations are critical to prevent
 *          flyaways, collisions, or flight into prohibited airspace.
 * 
 * @note The MAV_DO_REPOSITION_FLAGS_CHANGE_MODE flag allows repositioning
 *       from non-guided modes by automatically switching to guided mode
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:handle_command_int_do_reposition()
 */
MAV_RESULT GCS_MAVLINK_Blimp::handle_command_int_do_reposition(const mavlink_command_int_t &packet)
{
    // Check if mode change is requested to enable repositioning from non-guided modes
    const bool change_modes = ((int32_t)packet.param2 & MAV_DO_REPOSITION_FLAGS_CHANGE_MODE) == MAV_DO_REPOSITION_FLAGS_CHANGE_MODE;
    
    // Safety check: Ensure vehicle is in guided mode or mode change is authorized
    if (!blimp.flightmode->in_guided_mode() && !change_modes) {
        // Cannot reposition from current mode without explicit mode change permission
        return MAV_RESULT_DENIED;
    }

    // Validate geographic coordinates are within reasonable bounds
    if (!check_latlng(packet.x, packet.y)) {
        // Invalid latitude/longitude coordinates - reject for safety
        return MAV_RESULT_DENIED;
    }

    // Parse target location from command packet
    Location request_location {};
    if (!location_from_command_t(packet, request_location)) {
        // Failed to parse location from command parameters
        return MAV_RESULT_DENIED;
    }

    // Sanitize target location against current position for reasonableness
    if (request_location.sanitize(blimp.current_loc)) {
        // Location sanitization failed - target may be unreasonable or dangerous
        // This prevents extreme distance jumps that could indicate data corruption
        return MAV_RESULT_DENIED;
    }

    // All safety checks passed - accept repositioning command
    return MAV_RESULT_ACCEPTED;
}

/**
 * @brief Route and process integer-parameter MAVLink commands
 * 
 * @details Central dispatcher for MAVLink commands that use integer parameters
 *          (COMMAND_INT messages). This function routes commands to appropriate
 *          handlers based on command type and provides blimp-specific command
 *          processing while falling back to base class for standard commands.
 * 
 * Blimp-specific commands handled:
 * - MAV_CMD_DO_REPOSITION: Dynamic position changes with safety validation
 * - MAV_CMD_NAV_TAKEOFF: Takeoff procedures (placeholder acceptance)
 * 
 * @param[in] packet MAVLink command packet with integer parameters and coordinates
 * @param[in] msg Complete MAVLink message for context and validation
 * 
 * @return MAV_RESULT Command execution result indicating success, failure, or denial
 * 
 * @note Unknown commands are passed to the base class handler to ensure
 *       compatibility with standard MAVLink command sets
 * 
 * @warning Command routing must be comprehensive to prevent unhandled commands
 *          from causing unpredictable vehicle behavior
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:handle_command_int_packet()
 */
MAV_RESULT GCS_MAVLINK_Blimp::handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg)
{
    // Route commands to blimp-specific handlers
    switch (packet.command) {
    case MAV_CMD_DO_REPOSITION:
        // Dynamic vehicle repositioning with comprehensive safety validation
        return handle_command_int_do_reposition(packet);
        
    case MAV_CMD_NAV_TAKEOFF:
        // Takeoff command - currently accepted without specific implementation
        // TODO: Implement blimp-specific takeoff procedures
        return MAV_RESULT_ACCEPTED;
        
    default:
        // Delegate unknown commands to base class for standard processing
        // Ensures compatibility with common MAVLink command protocols
        return GCS_MAVLINK::handle_command_int_packet(packet, msg);
    }
}

#if AP_MAVLINK_COMMAND_LONG_ENABLED
/**
 * @brief Determine appropriate coordinate frame for COMMAND_LONG messages
 * 
 * @details Specifies the coordinate reference frame that should be used for
 *          specific MAVLink commands when received as COMMAND_LONG messages
 *          (with floating-point parameters). This ensures consistent coordinate
 *          interpretation between ground control stations and the autopilot.
 * 
 * Blimp-specific frame mappings:
 * - MAV_CMD_NAV_TAKEOFF: Uses MAV_FRAME_GLOBAL_RELATIVE_ALT for altitude reference
 * 
 * @param[out] frame Reference to store the determined coordinate frame
 * @param[in] packet_command MAVLink command identifier to check
 * 
 * @return bool True if blimp-specific frame determined, false for default handling
 * 
 * @note MAV_FRAME_GLOBAL_RELATIVE_ALT provides altitude relative to home position,
 *       which is appropriate for blimp takeoff operations that need consistent
 *       altitude references regardless of terrain elevation
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:mav_frame_for_command_long()
 */
bool GCS_MAVLINK_Blimp::mav_frame_for_command_long(MAV_FRAME &frame, MAV_CMD packet_command) const
{
    // Handle blimp-specific coordinate frame requirements
    if (packet_command == MAV_CMD_NAV_TAKEOFF) {
        // Takeoff altitude should be relative to home position for consistency
        frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
        return true;
    }
    
    // Use base class handling for standard commands
    return GCS_MAVLINK::mav_frame_for_command_long(frame, packet_command);
}
#endif

/**
 * @brief Process received MAVLink messages and route to appropriate handlers
 * 
 * @details Central message processing function that receives parsed MAVLink
 *          messages and routes them to appropriate handling functions based
 *          on message type. This enables blimp-specific message processing
 *          while maintaining compatibility with standard MAVLink protocols.
 * 
 * Message handling approach:
 * - Blimp-specific messages: Processed directly in this function
 * - Standard messages: Delegated to base class handlers
 * - Unsupported messages: Ignored safely without error
 * 
 * Currently handled message types:
 * - TERRAIN_DATA/TERRAIN_CHECK: Ignored (terrain following not implemented)
 * - All others: Delegated to standard MAVLink message processors
 * 
 * @param[in] msg Parsed MAVLink message with header and payload data
 * 
 * @note Message processing must be efficient to avoid impacting real-time
 *       performance during high-frequency message reception
 * 
 * @warning Unhandled messages should be explicitly ignored or delegated
 *          to prevent system instability from unexpected message types
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:handle_message()
 */
void GCS_MAVLINK_Blimp::handle_message(const mavlink_message_t &msg)
{
    // Route messages based on message ID for blimp-specific processing
    switch (msg.msgid) {

    case MAVLINK_MSG_ID_TERRAIN_DATA:
    case MAVLINK_MSG_ID_TERRAIN_CHECK:
        // Terrain following messages - currently ignored for blimp operations
        // Blimps typically operate at consistent altitudes without terrain following
        break;

    default:
        // Delegate all other messages to base MAVLink handler
        // This ensures compatibility with standard message processing
        GCS_MAVLINK::handle_message(msg);
        break;
    }     // end message routing switch
} // end MAVLink message handling


/**
 * @brief Handle emergency flight termination command
 * 
 * @details Processes MAV_CMD_DO_FLIGHTTERMINATION commands that immediately
 *          terminate flight operations for emergency situations. This is a
 *          safety-critical function that provides last-resort vehicle control
 *          when normal flight operations must be immediately ceased.
 * 
 * Termination procedure:
 * - Validates termination request parameter (must be > 0.5)
 * - Immediately disarms motors using TERMINATION method
 * - Bypasses normal disarming safety checks for emergency response
 * 
 * @param[in] packet MAVLink command packet with termination parameters
 * 
 * @return MAV_RESULT Command execution result
 *         - MAV_RESULT_FAILED: Invalid parameters or termination not requested
 *         - MAV_RESULT_ACCEPTED: Flight termination executed successfully
 * 
 * @warning This command immediately disarms the vehicle and will cause it
 *          to fall/crash if airborne. Only use in genuine emergency situations
 *          where continued flight poses greater risk than immediate landing.
 * 
 * @note The parameter threshold (0.5) provides protection against accidental
 *       activation while allowing reliable emergency termination when needed
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:handle_flight_termination()
 */
MAV_RESULT GCS_MAVLINK_Blimp::handle_flight_termination(const mavlink_command_int_t &packet)
{
    MAV_RESULT result = MAV_RESULT_FAILED;
    
    // Check if flight termination is actually requested (parameter > 0.5)
    if (packet.param1 > 0.5f) {
        // EMERGENCY: Immediately disarm motors using termination method
        // This bypasses normal safety checks for emergency response
        blimp.arming.disarm(AP_Arming::Method::TERMINATION);
        result = MAV_RESULT_ACCEPTED;
    }
    // If param1 <= 0.5, treat as invalid/cancelled termination request
    
    return result;
}

/**
 * @brief Calculate altitude value for VFR HUD display with compatibility options
 * 
 * @details Determines the appropriate altitude measurement for ground control
 *          station VFR HUD displays, with special handling for legacy compatibility.
 *          Altitude display is critical for blimp operations due to their
 *          unique flight envelope and buoyancy-dependent altitude control.
 * 
 * Altitude calculation modes:
 * - Legacy compatibility: Raw GPS altitude (relative) for older GCS software
 * - Standard mode: Processed altitude from base class (typically MSL or AGL)
 * 
 * @return float Altitude in meters for HUD display
 * 
 * @note The DevOptionVFR_HUDRelativeAlt option enables compatibility with
 *       older ground control stations that expect blimp altitude to be
 *       reported as relative rather than absolute altitude
 * 
 * @warning Altitude display inconsistencies between different GCS versions
 *          can cause operator confusion and potential safety issues
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:vfr_hud_alt()
 */
float GCS_MAVLINK_Blimp::vfr_hud_alt() const
{
    // Check if legacy compatibility mode is enabled for older GCS software
    if (blimp.g2.dev_options.get() & DevOptionVFR_HUDRelativeAlt) {
        // Legacy mode: Return raw GPS altitude for compatibility with older
        // MAVLink-aware devices that assume blimp returns relative altitude
        return blimp.current_loc.alt * 0.01f;  // Convert cm to meters
    }
    
    // Standard mode: Use base class altitude calculation (typically MSL or AGL)
    return GCS_MAVLINK::vfr_hud_alt();
}

/**
 * @brief Report MAVLink protocol capabilities supported by this blimp
 * 
 * @details Returns a bitmask of MAV_PROTOCOL_CAPABILITY flags indicating which
 *          advanced MAVLink features and message types are supported by this
 *          blimp implementation. Ground control stations use this information
 *          to enable appropriate UI elements and functionality.
 * 
 * Blimp-specific capabilities include:
 * - MISSION_FLOAT: Floating-point mission parameters supported
 * - MISSION_INT: Integer mission coordinate format supported  
 * - COMMAND_INT: Integer command parameter format supported
 * - SET_POSITION_TARGET_LOCAL_NED: Local coordinate position control
 * - SET_POSITION_TARGET_GLOBAL_INT: Global coordinate position control
 * - FLIGHT_TERMINATION: Emergency flight termination support
 * - SET_ATTITUDE_TARGET: Direct attitude control commands
 * 
 * @return uint64_t Bitmask of supported MAVLink protocol capabilities
 * 
 * @note Capabilities are combined with base class capabilities to provide
 *       complete feature set including both blimp-specific and standard functions
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:capabilities()
 */
uint64_t GCS_MAVLINK_Blimp::capabilities() const
{
    return (MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT |         // Support floating-point mission parameters
            MAV_PROTOCOL_CAPABILITY_MISSION_INT |           // Support integer mission coordinates
            MAV_PROTOCOL_CAPABILITY_COMMAND_INT |           // Support integer command parameters
            MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_LOCAL_NED |   // Local position control
            MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT |  // Global position control
            MAV_PROTOCOL_CAPABILITY_FLIGHT_TERMINATION |    // Emergency termination support
            MAV_PROTOCOL_CAPABILITY_SET_ATTITUDE_TARGET |   // Direct attitude control
            GCS_MAVLINK::capabilities());                   // Include base class capabilities
}

/**
 * @brief Determine current vehicle landed state for MAVLink reporting
 * 
 * @details Analyzes vehicle state to determine the appropriate landed state
 *          for MAVLink telemetry reporting. This information helps ground
 *          control stations provide appropriate controls and displays based
 *          on whether the vehicle is airborne, landing, or on the ground.
 * 
 * State determination priority:
 * 1. ON_GROUND: Land complete flag set (vehicle safely on ground)
 * 2. LANDING: Currently executing landing procedures
 * 3. IN_AIR: Default state for normal flight operations
 * 
 * @return MAV_LANDED_STATE Current landed state for telemetry reporting
 * 
 * @note For blimps, "landed" typically means tethered or secured rather
 *       than physically touching ground due to their buoyant nature
 * 
 * @todo Implement TAKEOFF state detection when takeoff procedures are
 *       fully implemented for blimp operations
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:landed_state()
 */
MAV_LANDED_STATE GCS_MAVLINK_Blimp::landed_state() const
{
    // Check if landing sequence has completed
    if (blimp.ap.land_complete) {
        // Vehicle is safely on ground/secured
        return MAV_LANDED_STATE_ON_GROUND;
    }
    
    // Check if currently executing landing procedures
    if (blimp.flightmode->is_landing()) {
        // Vehicle is in active landing sequence
        return MAV_LANDED_STATE_LANDING;
    }
    
    // TODO: Implement takeoff state detection
    // if (blimp.flightmode->is_taking_off()) {
    //     return MAV_LANDED_STATE_TAKEOFF;
    // }
    
    // Default state: Vehicle is airborne and operating normally
    return MAV_LANDED_STATE_IN_AIR;
}

/**
 * @brief Transmit current wind estimation data to ground control station
 * 
 * @details Sends WIND MAVLink message containing current wind speed, direction,
 *          and vertical component estimates from the vehicle's navigation filter.
 *          Wind information is particularly critical for blimp operations due
 *          to their high sensitivity to wind conditions and low flight speeds.
 * 
 * Wind data includes:
 * - Wind direction in degrees (meteorological convention: direction wind is coming from)
 * - Horizontal wind speed magnitude in m/s
 * - Vertical wind component (positive = upward) in m/s
 * 
 * @note Wind estimation requires valid airspeed data from the EKF. Without
 *       airspeed estimates, wind calculation is impossible and no message is sent
 * 
 * @warning Accurate wind estimation is essential for blimp flight planning
 *          and safety. Invalid wind data could lead to poor flight performance
 *          or inability to return to launch point against strong winds
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:send_wind()
 */
void GCS_MAVLINK_Blimp::send_wind() const
{
    Vector3f airspeed_vec_bf;
    
    // Verify that valid airspeed estimation is available
    if (!AP::ahrs().airspeed_vector_true(airspeed_vec_bf)) {
        // Cannot estimate wind without airspeed data - exit without sending
        // Wind estimation requires the difference between ground speed and airspeed
        return;
    }
    
    // Get current wind estimate from navigation filter
    const Vector3f wind = AP::ahrs().wind_estimate();
    
    // Transmit wind message with meteorological conventions
    mavlink_msg_wind_send(
        chan,
        degrees(atan2f(-wind.y, -wind.x)),  // Wind direction (degrees, from North)
        wind.length(),                      // Horizontal wind speed (m/s)
        wind.z);                           // Vertical wind component (m/s, + = up)
}

#if HAL_HIGH_LATENCY2_ENABLED
/**
 * @brief Get wind speed for high-latency telemetry transmission
 * 
 * @details Calculates wind speed in the compressed format required for
 *          HIGH_LATENCY2 MAVLink messages. These messages are optimized
 *          for low-bandwidth satellite or long-range communication links
 *          where data compression is essential.
 * 
 * @return uint8_t Wind speed in units of 0.2 m/s (multiply by 5 for m/s)
 *         Returns 0 if airspeed estimation is unavailable
 * 
 * @note High-latency format uses scaled integer values to minimize bandwidth
 *       while maintaining sufficient precision for operational use
 * 
 * @warning Without valid airspeed estimation, wind calculation is impossible
 *          and function returns 0 to indicate invalid/unavailable data
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:high_latency_wind_speed()
 */
uint8_t GCS_MAVLINK_Blimp::high_latency_wind_speed() const
{
    Vector3f airspeed_vec_bf;
    
    // Verify airspeed estimation is available for wind calculation
    if (!AP::ahrs().airspeed_vector_true(airspeed_vec_bf)) {
        // No airspeed data available - cannot estimate wind
        return 0;
    }
    
    // Get wind estimate and convert to high-latency format
    // Return units are m/s * 5 (0.2 m/s resolution)
    const Vector3f wind = AP::ahrs().wind_estimate();
    return wind.length() * 5;
}

/**
 * @brief Get wind direction for high-latency telemetry transmission
 * 
 * @details Calculates wind direction in the compressed format required for
 *          HIGH_LATENCY2 MAVLink messages. Direction is encoded as an 8-bit
 *          value representing 360 degrees / 256 = 1.4 degree resolution.
 * 
 * @return uint8_t Wind direction in units of 360°/256 (approximately 1.4° resolution)
 *         Returns 0 if airspeed estimation is unavailable
 * 
 * @note Direction follows meteorological convention (direction wind is coming from)
 *       and is compressed from full 360° range to 8-bit representation
 * 
 * @warning Without valid airspeed estimation, wind calculation is impossible
 *          and function returns 0 to indicate invalid/unavailable data
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:high_latency_wind_direction()
 */
uint8_t GCS_MAVLINK_Blimp::high_latency_wind_direction() const
{
    Vector3f airspeed_vec_bf;
    
    // Verify airspeed estimation is available for wind calculation
    if (!AP::ahrs().airspeed_vector_true(airspeed_vec_bf)) {
        // No airspeed data available - cannot estimate wind
        return 0;
    }
    
    // Calculate wind direction and convert to high-latency format
    const Vector3f wind = AP::ahrs().wind_estimate();
    
    // Convert from -180→180 range to 0→360 range, then compress to 8-bit
    // Final resolution: 360° / 256 = ~1.4° per unit
    return wrap_360(degrees(atan2f(-wind.y, -wind.x))) / 2;
}
#endif // HAL_HIGH_LATENCY2_ENABLED

/**
 * @brief Transmit available flight mode information to ground control station
 * 
 * @details Sends AVAILABLE_MODES MAVLink message containing information about
 *          a specific flight mode available on this blimp. Ground control stations
 *          use this information to populate mode selection menus and provide
 *          mode-specific user interface elements.
 * 
 * Available blimp flight modes:
 * - LAND: Autonomous landing/descent mode
 * - MANUAL: Direct pilot control without stabilization assistance
 * - VELOCITY: Velocity-controlled flight with position hold
 * - LOITER: Position hold and loiter at current location
 * - RTL: Return to launch point with autonomous landing
 * 
 * @param[in] index Mode index to transmit (1-based indexing for consistency with MAVLink)
 * 
 * @return uint8_t Total number of available modes for enumeration completion
 * 
 * @note Index parameter uses 1-based numbering to match MAVLink conventions,
 *       but is converted to 0-based for internal array access
 * 
 * @warning Invalid index values return the total mode count without sending
 *          a message, preventing array bounds violations
 * 
 * Source: Blimp/GCS_MAVLink_Blimp.cpp:send_available_mode()
 */
uint8_t GCS_MAVLINK_Blimp::send_available_mode(uint8_t index) const
{
    // Define array of available flight modes for blimp operations
    const Mode* modes[] {
        &blimp.mode_land,       // Autonomous landing/descent
        &blimp.mode_manual,     // Direct pilot control
        &blimp.mode_velocity,   // Velocity-controlled flight
        &blimp.mode_loiter,     // Position hold and loiter
        &blimp.mode_rtl,        // Return to launch
    };

    const uint8_t mode_count = ARRAY_SIZE(modes);

    // Convert from 1-based index (MAVLink convention) to 0-based array index
    const uint8_t index_zero = index - 1;
    
    // Validate index bounds to prevent array access violations
    if (index_zero >= mode_count) {
        // Invalid index - return mode count without sending message
        return mode_count;
    }

    // Retrieve mode information from the specified mode object
    const char* name = modes[index_zero]->name();
    const uint8_t mode_number = (uint8_t)modes[index_zero]->number();

    // Transmit available mode information to ground control station
    mavlink_msg_available_modes_send(
        chan,                                           // Communication channel
        mode_count,                                     // Total number of available modes
        index,                                          // Current mode index (1-based)
        MAV_STANDARD_MODE::MAV_STANDARD_MODE_NON_STANDARD, // ArduPilot custom modes
        mode_number,                                    // Mode number identifier
        0,                                             // MAV_MODE_PROPERTY bitmask (unused)
        name                                           // Human-readable mode name
    );

    return mode_count;
}
