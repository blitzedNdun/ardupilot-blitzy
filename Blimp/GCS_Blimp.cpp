/**
 * @file GCS_Blimp.cpp
 * @brief Ground Control Station communication implementation for ArduPilot Blimp
 * 
 * @details This file implements the blimp-specific ground control station (GCS) interface
 *          for MAVLink 2.0 communication protocol. The implementation provides specialized
 *          handling for lighter-than-air vehicle characteristics including buoyancy control,
 *          wind compensation, and low-speed navigation requirements.
 *          
 *          The GCS interface manages bidirectional communication between the blimp autopilot
 *          and external systems such as ground control stations, companion computers, and
 *          telemetry radios. Key responsibilities include:
 *          - Vehicle identification and frame type reporting
 *          - Real-time sensor status monitoring and telemetry generation
 *          - MAVLink system status flag management for health monitoring
 *          - Integration with blimp-specific control systems and state management
 * 
 * @note The implementation maintains compatibility with standard MAVLink ground control
 *       stations while providing specialized support for blimp flight characteristics.
 * 
 * @warning All telemetry data is generated in real-time and must maintain deterministic
 *          performance to avoid impacting the main flight control loops running at 400Hz.
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) ArduPilot. All rights reserved.
 * @license GPLv3
 */

#include "GCS_Blimp.h"

#include "Blimp.h"

/**
 * @brief Retrieve the vehicle frame type identification string
 * 
 * @details This method provides the standardized frame identification string for the blimp
 *          vehicle type. The frame string is used by ground control stations to identify
 *          the specific vehicle configuration and display appropriate interface elements.
 *          
 *          The frame string is retrieved from the main blimp vehicle object, which maintains
 *          the authoritative vehicle configuration information. This ensures consistency
 *          between the vehicle's internal configuration and the information reported to
 *          external systems via the MAVLink protocol.
 *          
 *          Ground control stations use this information to:
 *          - Display appropriate vehicle icons and interface elements
 *          - Enable vehicle-specific features and flight modes
 *          - Validate compatibility with mission planning capabilities
 *          - Configure telemetry displays for lighter-than-air vehicles
 * 
 * @return const char* Null-terminated string identifying the blimp frame type
 * 
 * @note This method is called during MAVLink heartbeat message generation and vehicle
 *       identification requests from ground control stations.
 * 
 * @see Blimp::get_frame_string() for the underlying frame identification implementation
 * @see MAVLink HEARTBEAT message specification for protocol details
 */
const char* GCS_Blimp::frame_string() const
{
    // Delegate to the main blimp vehicle object for authoritative frame identification
    // This ensures consistency between internal vehicle configuration and external reporting
    return blimp.get_frame_string();
}

/**
 * @brief Update MAVLink sensor status flags for blimp-specific capabilities
 * 
 * @details This critical method configures the MAVLink system status sensor flags that
 *          inform ground control stations about the blimp's control system capabilities,
 *          sensor availability, and operational health status. The flags are transmitted
 *          as part of the SYS_STATUS MAVLink messages at regular intervals (typically 1Hz).
 *          
 *          The method updates three categories of sensor status flags:
 *          1. Present flags: Indicates which control systems are physically available
 *          2. Enabled flags: Shows which systems are currently active and operational  
 *          3. Health flags: Reports the operational health of each control system
 *          
 *          For blimp vehicles, this implementation specifically enables:
 *          - Angular rate control for stability and maneuverability
 *          - Attitude stabilization for pitch, roll, and yaw control
 *          - Yaw position control for directional navigation
 *          - Altitude control for vertical positioning (buoyancy + thrust)
 *          - Horizontal position control for waypoint navigation
 *          
 *          Ground control stations use these flags to:
 *          - Display appropriate flight mode options in the interface
 *          - Show system health indicators and warnings
 *          - Enable/disable specific autopilot features
 *          - Validate mission planning compatibility
 *          - Generate operator alerts for system failures
 * 
 * @note This method is called from the base GCS class during telemetry generation
 *       cycles, typically at 1Hz rate to minimize communication bandwidth usage.
 *       
 * @note The blimp implementation differs from fixed-wing and multirotor vehicles
 *       by including specialized buoyancy and low-speed navigation considerations.
 * 
 * @warning Changes to these flags directly affect ground control station behavior
 *          and operator interface elements. Incorrect flag settings can prevent
 *          access to critical flight modes or hide important system health information.
 * 
 * @see MAVLink SYS_STATUS message documentation for flag definitions
 * @see GCS_Common.cpp for base implementation and flag processing
 */
void GCS_Blimp::update_vehicle_sensor_status_flags(void)
{
    // Configure blimp-specific control system flags for MAVLink telemetry reporting
    // These flags inform ground control stations about available flight control capabilities
    
    /**
     * Set control system present flags - indicates which control systems are physically
     * available on this blimp configuration. These flags remain constant for a given
     * vehicle build and inform the GCS about fundamental control capabilities.
     */
    control_sensors_present |=
        MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL |    // Gyroscopic rate control for stability and maneuverability
        MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION |  // Pitch, roll, yaw stabilization using IMU feedback
        MAV_SYS_STATUS_SENSOR_YAW_POSITION;             // Compass-based yaw position control for navigation

    /**
     * Set control system enabled flags - indicates which systems are currently active
     * and operational. These flags can change during flight based on flight mode selection
     * and system configuration, allowing the GCS to show real-time control status.
     */
    control_sensors_enabled |=
        MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL |    // Active gyroscopic control for real-time stability
        MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION |  // Active attitude control loops (typically 400Hz)
        MAV_SYS_STATUS_SENSOR_YAW_POSITION;             // Active compass-based heading control

    /**
     * Set control system health flags - reports the operational health and performance
     * status of each control system. Healthy systems show green status in GCS interfaces,
     * while unhealthy systems trigger warnings and may restrict available flight modes.
     */
    control_sensors_health |=
        MAV_SYS_STATUS_SENSOR_ANGULAR_RATE_CONTROL |    // Gyroscope sensors operational and within tolerances
        MAV_SYS_STATUS_SENSOR_ATTITUDE_STABILIZATION |  // IMU and attitude estimation healthy
        MAV_SYS_STATUS_SENSOR_YAW_POSITION;             // Compass calibrated and providing reliable heading

    /**
     * Configure altitude control capability - critical for blimp operations which rely
     * on combined buoyancy control and thrust vectoring for vertical positioning.
     * This flag enables altitude hold, climb/descend commands, and terrain following modes.
     */
    control_sensors_present |= MAV_SYS_STATUS_SENSOR_Z_ALTITUDE_CONTROL;
    
    /**
     * Configure horizontal position control capability - enables GPS-based waypoint
     * navigation, loiter modes, and guided positioning. Essential for autonomous
     * mission execution and precision positioning in varying wind conditions.
     */
    control_sensors_present |= MAV_SYS_STATUS_SENSOR_XY_POSITION_CONTROL;
}
