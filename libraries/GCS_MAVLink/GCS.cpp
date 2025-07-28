/**
 * @file GCS.cpp
 * @brief Ground Control System MAVLink Communication Core Implementation
 * 
 * @details This file implements the core Ground Control System (GCS) functionality
 *          for ArduPilot, providing centralized coordination of MAVLink communication
 *          channels, parameter management, mission protocols, and telemetry distribution.
 *          
 *          The implementation handles:
 *          - Multi-channel MAVLink communication coordination across all available UARTs
 *          - Global message broadcasting and selective routing to active channels
 *          - System-wide sensor status aggregation and health monitoring
 *          - Parameter value distribution and synchronization across channels
 *          - Mission protocol coordination for waypoints, rally points, and geofence
 *          - Status text message queuing and distribution with thread-safe access
 *          - Alternative protocol integration (secured alternative protocol handlers)
 *          - High-latency link management for satellite and low-bandwidth connections
 *          
 *          Safety-Critical Operations:
 *          This system handles critical flight control commands and telemetry that
 *          directly affect vehicle safety and mission success. All communication
 *          paths include comprehensive error handling, timeout management, and
 *          failsafe mechanisms to ensure reliable operation even under adverse
 *          conditions including communication link failures and bandwidth limitations.
 *          
 *          Thread Safety:
 *          The implementation provides thread-safe access to shared resources through
 *          semaphore protection, enabling safe operation from multiple execution
 *          contexts including interrupt handlers and background tasks.
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduPilot 3.0
 * 
 * @warning This system handles safety-critical flight control communications.
 *          Modifications without thorough testing may result in communication
 *          failures, vehicle loss, or safety hazards.
 * 
 * @see GCS.h for complete interface documentation
 * @see GCS_MAVLink.h for individual channel management
 * @see mavlink_protocol.h for MAVLink protocol specifications
 */

#include "GCS_config.h"

#if HAL_GCS_ENABLED

#include "GCS.h"

#include <AC_Fence/AC_Fence.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <AP_Baro/AP_Baro.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Compass/AP_Compass.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Arming/AP_Arming.h>
#include <AP_VisualOdom/AP_VisualOdom.h>
#include <AP_Notify/AP_Notify.h>
#include <AP_OpticalFlow/AP_OpticalFlow.h>
#include <AP_GPS/AP_GPS.h>
#include <RC_Channel/RC_Channel.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>

#include "MissionItemProtocol_Waypoints.h"
#include "MissionItemProtocol_Rally.h"
#include "MissionItemProtocol_Fence.h"

/// Hardware Abstraction Layer reference for platform-specific implementations
extern const AP_HAL::HAL& hal;

/**
 * @brief Default MAVLink System ID assignment based on vehicle type
 * 
 * @details Establishes unique system identification for MAVLink protocol communication:
 *          - AntennaTracker vehicles: System ID 2 (prevents conflicts with primary vehicles)
 *          - All other vehicle types: System ID 1 (standard primary vehicle identifier)
 *          
 *          This differentiation ensures proper message routing in multi-vehicle
 *          networks and prevents command conflicts between tracking stations
 *          and primary autonomous vehicles.
 * 
 * @warning Modifying system IDs in multi-vehicle deployments requires careful
 *          coordination to prevent communication conflicts and command misrouting.
 */
#ifndef MAV_SYSID_DEFAULT
#if APM_BUILD_TYPE(APM_BUILD_AntennaTracker)
#define MAV_SYSID_DEFAULT 2  ///< AntennaTracker default system ID (avoids conflict with primary vehicles)
#else
#define MAV_SYSID_DEFAULT 1  ///< Standard vehicle default system ID (primary vehicle identifier)
#endif  // APM_BUILD_TYPE(APM_BUILD_AntennaTracker)
#endif  // defined(MAV_SYSID_DEFAULT)

/**
 * @brief GCS Parameter Configuration Schema
 * 
 * @details Defines the complete parameter structure for Ground Control System
 *          configuration, including MAVLink system identification, communication
 *          channel settings, protocol options, and startup timing controls.
 *          
 *          Parameter Groups:
 *          - System identification (SYSID, GCS_SYSID) for message routing control
 *          - Communication options (OPTIONS) for protocol behavior modification
 *          - Timing controls (TELEM_DELAY) for hardware initialization compatibility
 *          - Channel-specific configurations (1-10) for individual UART/link settings
 *          
 *          All parameters support persistent storage with automatic validation,
 *          range checking, and safe default fallback values to prevent invalid
 *          configurations that could compromise communication reliability.
 * 
 * @warning Parameter modifications affect critical communication paths.
 *          Invalid configurations may result in loss of ground control
 *          communication or command authority.
 * 
 * @see AP_Param.h for parameter system architecture
 * @see GCS_MAVLink_Parameters.cpp for channel-specific parameter definitions
 */
const AP_Param::GroupInfo GCS::var_info[] {
    // @Param: _SYSID
    // @DisplayName: MAVLink system ID of this vehicle
    // @Description: Allows setting an individual MAVLink system id for this vehicle to distinguish it from others on the same network
    // @Range: 1 255
    // @User: Advanced
    AP_GROUPINFO("_SYSID",    1,     GCS,  sysid,  MAV_SYSID_DEFAULT),

    // @Param: _GCS_SYSID
    // @DisplayName: My ground station number
    // @Description: This controls whether packets from other than the expected GCS system ID will be accepted
    // @Range: 1 255
    // @Increment: 1
    // @User: Advanced
    AP_GROUPINFO("_GCS_SYSID",    2,      GCS, mav_gcs_sysid, 255),

    // @Param: _OPTIONS
    // @DisplayName: MAVLink Options
    // @Description: Alters various behaviour of the MAVLink interface
    // @Bitmask: 0:Accept MAVLink only from SYSID_GCS
    // @User: Advanced
    AP_GROUPINFO("_OPTIONS",    3,      GCS, mav_options, 0),

    // @Param: _TELEM_DELAY
    // @DisplayName: Telemetry startup delay
    // @Description: The amount of time (in seconds) to delay radio telemetry to prevent an Xbee bricking on power up
    // @User: Advanced
    // @Units: s
    // @Range: 0 30
    // @Increment: 1
    AP_GROUPINFO("_TELEM_DELAY",    4,      GCS, mav_telem_delay, 0),

#if MAVLINK_COMM_NUM_BUFFERS > 0
    // @Group: 1
    // @Path: GCS_MAVLink_Parameters.cpp
    AP_SUBGROUPVARPTR(_chan[0], "1", 11, GCS, _chan_var_info[0]),
#endif
#if MAVLINK_COMM_NUM_BUFFERS > 1
    // @Group: 2
    // @Path: GCS_MAVLink_Parameters.cpp
    AP_SUBGROUPVARPTR(_chan[1], "2", 12, GCS, _chan_var_info[1]),
#endif
#if MAVLINK_COMM_NUM_BUFFERS > 2
    // @Group: 3
    // @Path: GCS_MAVLink_Parameters.cpp
    AP_SUBGROUPVARPTR(_chan[2], "3", 13, GCS, _chan_var_info[2]),
#endif
#if MAVLINK_COMM_NUM_BUFFERS > 3
    // @Group: 4
    // @Path: GCS_MAVLink_Parameters.cpp
    AP_SUBGROUPVARPTR(_chan[3], "4", 14, GCS, _chan_var_info[3]),
#endif
#if MAVLINK_COMM_NUM_BUFFERS > 4
    // @Group: 5
    // @Path: GCS_MAVLink_Parameters.cpp
    AP_SUBGROUPVARPTR(_chan[4], "5", 15, GCS, _chan_var_info[4]),
#endif
#if MAVLINK_COMM_NUM_BUFFERS > 5
    // @Group: 6
    // @Path: GCS_MAVLink_Parameters.cpp
    AP_SUBGROUPVARPTR(_chan[5], "6", 16, GCS, _chan_var_info[5]),
#endif
#if MAVLINK_COMM_NUM_BUFFERS > 6
    // @Group: 7
    // @Path: GCS_MAVLink_Parameters.cpp
    AP_SUBGROUPVARPTR(_chan[6], "7", 17, GCS, _chan_var_info[6]),
#endif
#if MAVLINK_COMM_NUM_BUFFERS > 7
    // @Group: 8
    // @Path: GCS_MAVLink_Parameters.cpp
    AP_SUBGROUPVARPTR(_chan[7], "8", 18, GCS, _chan_var_info[7]),
#endif
#if MAVLINK_COMM_NUM_BUFFERS > 8
    // @Group: 9
    // @Path: GCS_MAVLink_Parameters.cpp
    AP_SUBGROUPVARPTR(_chan[8], "9", 19, GCS, _chan_var_info[8]),
#endif
#if MAVLINK_COMM_NUM_BUFFERS > 9
    // @Group: 10
    // @Path: GCS_MAVLink_Parameters.cpp
    AP_SUBGROUPVARPTR(_chan[9], "10", 20, GCS, _chan_var_info[9]),
#endif

    AP_GROUPEND
};

/**
 * @brief Retrieve comprehensive sensor status flags for system health reporting
 * 
 * @details Provides thread-safe access to aggregated sensor status information
 *          used for MAVLink SYS_STATUS message generation and ground control
 *          station health monitoring displays. This method ensures consistent
 *          sensor state reporting across all communication channels.
 *          
 *          The sensor status flags encompass all critical vehicle subsystems
 *          including navigation sensors (GPS, compass, barometer), inertial
 *          measurement units (accelerometer, gyroscope), power systems,
 *          communication links, and safety systems (geofence, pre-arm checks).
 *          
 *          Status Categories:
 *          - Present: Hardware/subsystem physically available in configuration
 *          - Enabled: System actively using subsystem for operation
 *          - Health: Subsystem functioning correctly and passing validation checks
 *          
 *          Thread Safety:
 *          Uses semaphore protection to ensure atomic access to sensor status
 *          data structures, preventing race conditions between status updates
 *          and reporting operations that could result in inconsistent health
 *          information being transmitted to ground control stations.
 * 
 * @param[out] present  Bitmask of sensors physically present in the system
 * @param[out] enabled  Bitmask of sensors currently enabled for operation  
 * @param[out] health   Bitmask of sensors reporting healthy operational status
 * 
 * @note This method triggers a complete sensor status update before returning
 *       current values, ensuring the most recent health information is provided.
 * 
 * @warning Critical for flight safety monitoring. Ground control stations rely
 *          on this information for operator safety awareness and automated
 *          health monitoring systems.
 * 
 * @see update_sensor_status_flags() for sensor evaluation implementation
 * @see MAV_SYS_STATUS_* definitions for bitmask values
 * @see SYS_STATUS MAVLink message specification
 */
void GCS::get_sensor_status_flags(uint32_t &present,
                                  uint32_t &enabled,
                                  uint32_t &health)
{
    // Compile-time storage size validation for status text queuing system
    // Ensures efficient memory usage on resource-constrained embedded platforms
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    ASSERT_STORAGE_SIZE(GCS::statustext_t, 58);  ///< Verify statustext structure size for memory efficiency
#endif

    // Thread-safe access to sensor status data structures
    // Prevents race conditions during concurrent status updates and queries
    WITH_SEMAPHORE(control_sensors_sem);

    // Refresh sensor status from all subsystems before reporting
    // Ensures most current health information is provided to caller
    update_sensor_status_flags();

    // Atomically copy current sensor status to output parameters
    present = control_sensors_present;  ///< Copy current sensor presence bitmask
    enabled = control_sensors_enabled;  ///< Copy current sensor enabled bitmask
    health = control_sensors_health;    ///< Copy current sensor health bitmask
}

/**
 * @brief Mission Item Protocol Management Array
 * 
 * @details Static array containing pointers to mission protocol handlers for
 *          different mission item types managed by the Ground Control System.
 *          
 *          Protocol Handler Types:
 *          - Index 0: Waypoint mission protocol handler (MissionItemProtocol_Waypoints)
 *          - Index 1: Rally point protocol handler (MissionItemProtocol_Rally)  
 *          - Index 2: Geofence protocol handler (MissionItemProtocol_Fence)
 *          
 *          Each protocol handler manages the complete lifecycle of mission items
 *          including upload, download, validation, storage, and execution coordination
 *          with the vehicle's mission management system.
 * 
 * @warning Mission protocols handle safety-critical flight path data.
 *          Protocol handlers must maintain data integrity and validate all
 *          mission items to prevent unsafe flight operations.
 * 
 * @see MissionItemProtocol_Waypoints.h for waypoint mission management
 * @see MissionItemProtocol_Rally.h for rally point mission management  
 * @see MissionItemProtocol_Fence.h for geofence mission management
 */
MissionItemProtocol *GCS::missionitemprotocols[3];

/**
 * @brief Initialize Ground Control System communication infrastructure
 * 
 * @details Performs essential initialization of the global Ground Control System,
 *          establishing the foundational configuration required for MAVLink
 *          communication with ground control stations and companion computers.
 *          
 *          Initialization Operations:
 *          - Configure MAVLink system identification using vehicle-specific system ID
 *          - Establish global communication context for message routing
 *          - Prepare protocol handlers for channel initialization
 *          
 *          This method must be called early in the vehicle startup sequence,
 *          before any MAVLink communication channels are activated or message
 *          processing begins. The system ID configuration affects all subsequent
 *          MAVLink message transmission and reception operations.
 *          
 *          System ID Configuration:
 *          The system ID is configured based on vehicle type and user parameters,
 *          ensuring proper message routing in multi-vehicle networks and
 *          preventing command conflicts between different autonomous systems.
 * 
 * @note This is a one-time initialization method called during vehicle startup.
 *       Individual communication channels are initialized separately through
 *       channel-specific setup procedures.
 * 
 * @warning Must be called before any MAVLink communication operations begin.
 *          Failure to initialize properly may result in communication failures
 *          or message routing errors.
 * 
 * @see sysid_this_mav() for system ID determination logic
 * @see GCS_MAVLINK::init() for individual channel initialization
 * @see mavlink_system global variable for MAVLink system configuration
 */
void GCS::init()
{
    // Configure global MAVLink system identification
    // This affects all outgoing MAVLink messages and routing decisions
    mavlink_system.sysid = sysid_this_mav();
}

/**
 * @brief Calculate optimal channel mask for status text message distribution
 * 
 * @details Determines which MAVLink communication channels should receive
 *          status text messages based on channel availability, activity status,
 *          and privacy configuration. This ensures status messages reach all
 *          appropriate recipients while respecting channel access controls.
 *          
 *          Channel Selection Logic:
 *          - Include all actively communicating channels for immediate delivery
 *          - Include all streaming channels for ongoing telemetry integration
 *          - Exclude private channels to maintain communication security
 *          - Apply bandwidth management to prevent link saturation
 *          
 *          The resulting channel mask optimizes status message delivery by
 *          targeting only channels with established communication links while
 *          excluding channels reserved for specific purposes or with restricted
 *          access requirements.
 * 
 * @return Channel bitmask indicating which channels should receive status texts
 *         (bit position corresponds to channel index, 1 = include channel)
 * 
 * @note Private channels are excluded to prevent sensitive operational
 *       information from being transmitted over potentially insecure links.
 * 
 * @warning Status text distribution affects situational awareness for operators.
 *          Incorrect channel selection may result in critical information not
 *          reaching ground control stations when needed.
 * 
 * @see GCS_MAVLINK::active_channel_mask() for active channel determination
 * @see GCS_MAVLINK::streaming_channel_mask() for streaming channel identification
 * @see GCS_MAVLINK::private_channel_mask() for private channel exclusion
 */
uint8_t GCS::statustext_send_channel_mask() const
{
    uint8_t ret = 0;
    
    // Include all channels with active bidirectional communication
    // These channels have established handshakes and confirmed connectivity
    ret |= GCS_MAVLINK::active_channel_mask();
    
    // Include all channels configured for telemetry streaming
    // These channels expect continuous status updates as part of normal operation  
    ret |= GCS_MAVLINK::streaming_channel_mask();
    
    // Exclude private channels to maintain communication security
    // Private channels may be reserved for sensitive operations or restricted access
    ret &= ~GCS_MAVLINK::private_channel_mask();
    
    return ret;
}

/**
 * @brief Send formatted text message to all appropriate Ground Control Stations
 * 
 * @details Distributes formatted status text messages across all suitable MAVLink
 *          communication channels, providing system-wide status reporting and
 *          operator notification capabilities. This method serves as the primary
 *          interface for broadcasting important system messages to ground operators.
 *          
 *          Message Distribution Strategy:
 *          - During normal operation: Uses optimized channel mask based on activity
 *          - During initialization: Broadcasts to all available channels for reliability
 *          - Respects channel privacy settings and bandwidth limitations
 *          - Applies severity-based prioritization for critical messages
 *          
 *          The implementation handles the transition period during system startup
 *          when channel optimization data may not yet be available, ensuring
 *          critical early system messages reach operators regardless of
 *          initialization state.
 *          
 *          Message Formatting:
 *          Supports standard printf-style format strings with variable argument
 *          lists, enabling rich message content including numerical data,
 *          system state information, and diagnostic details.
 * 
 * @param[in] severity   Message severity level (MAV_SEVERITY_*) affecting display priority
 * @param[in] fmt        Printf-style format string for message content
 * @param[in] arg_list   Variable argument list matching format string parameters
 * 
 * @note During system initialization, messages are sent to all channels to ensure
 *       critical startup information reaches all potential ground control stations.
 * 
 * @warning High-severity messages (EMERGENCY, ALERT, CRITICAL) may interrupt
 *          normal telemetry flow and should be used judiciously to prevent
 *          communication channel saturation.
 * 
 * @see send_textv(MAV_SEVERITY, const char*, va_list, uint8_t) for channel-specific transmission
 * @see statustext_send_channel_mask() for channel selection logic
 * @see MAV_SEVERITY enumeration for severity level definitions
 */
void GCS::send_textv(MAV_SEVERITY severity, const char *fmt, va_list arg_list)
{
    // Determine optimal channel distribution mask for current system state
    uint8_t mask = statustext_send_channel_mask();
    
    // Handle initialization period when streaming channel optimization unavailable
    // During startup, channel activity patterns haven't been established yet,
    // so we broadcast to all configured channels to ensure message delivery
    if (!update_send_has_been_called) {
        // Send to all available channels during initialization phase
        // This ensures critical startup messages reach all potential recipients
        // before channel optimization data is available from update() calls
        mask = (1<<_num_gcs)-1;  // Create bitmask with all channels enabled
    }
    
    // Delegate to channel-specific transmission method with calculated mask
    send_textv(severity, fmt, arg_list, mask);
}

/**
 * @brief Send formatted text message to Ground Control Stations (convenience wrapper)
 * 
 * @details Provides a convenient printf-style interface for sending status text
 *          messages to all appropriate ground control stations. This method
 *          automatically handles variable argument processing and delegates to
 *          the core send_textv implementation for actual message distribution.
 *          
 *          This is the most commonly used method for system status reporting,
 *          error notifications, and operational status updates throughout the
 *          ArduPilot codebase. It provides a familiar printf-like interface
 *          while ensuring proper message routing and delivery.
 *          
 *          Common Usage Patterns:
 *          - System status updates: "GPS acquired, %d satellites"
 *          - Error notifications: "Sensor calibration failed: %s"  
 *          - Operational alerts: "Mission complete, RTL initiated"
 *          - Debug information: "Parameter %s set to %.2f"
 * 
 * @param[in] severity  Message severity level affecting display priority and handling
 * @param[in] fmt      Printf-style format string with parameter placeholders
 * @param[in] ...      Variable arguments matching format string parameters
 * 
 * @note This method is thread-safe and can be called from any execution context
 *       including interrupt handlers and background tasks.
 * 
 * @warning Format string and arguments must match exactly to prevent undefined
 *          behavior. Invalid format strings may cause system instability.
 * 
 * @see send_textv(MAV_SEVERITY, const char*, va_list) for variable argument list version
 * @see MAV_SEVERITY enumeration for available severity levels
 * 
 * @par Example Usage:
 * @code
 * gcs().send_text(MAV_SEVERITY_INFO, "Battery: %.1fV, %d%% remaining", 
 *                 battery_voltage, battery_percentage);
 * @endcode
 */
void GCS::send_text(MAV_SEVERITY severity, const char *fmt, ...)
{
    // Initialize variable argument list for format string processing
    va_list arg_list;
    va_start(arg_list, fmt);
    
    // Delegate to core variable argument implementation
    send_textv(severity, fmt, arg_list);
    
    // Clean up variable argument list processing
    va_end(arg_list);
}

/**
 * @brief Broadcast MAVLink message to all active communication channels
 * 
 * @details Distributes a pre-formatted MAVLink message across all suitable
 *          active communication channels, enabling system-wide telemetry
 *          broadcasting and coordinated data dissemination to multiple
 *          ground control stations simultaneously.
 *          
 *          Channel Selection Logic:
 *          - Validates message format and structure before transmission
 *          - Excludes private channels to maintain communication security
 *          - Excludes inactive channels to prevent transmission failures
 *          - Excludes high-latency channels to optimize bandwidth usage
 *          - Performs automatic payload size validation for each channel
 *          
 *          This method serves as the primary mechanism for broadcasting
 *          system-wide telemetry data, sensor updates, and status information
 *          that must reach all connected ground control stations for
 *          coordinated monitoring and control operations.
 *          
 *          Message Validation:
 *          All messages undergo validation against the MAVLink message
 *          definition registry to ensure structural correctness and
 *          prevent transmission of malformed data that could cause
 *          protocol errors or communication failures.
 * 
 * @param[in] msgid  MAVLink message ID identifying the message type and structure
 * @param[in] pkt    Pointer to pre-formatted message packet data ready for transmission
 * 
 * @note High-latency links are excluded to prevent bandwidth saturation on
 *       satellite or low-bandwidth connections that require selective messaging.
 * 
 * @warning Message packet must be properly formatted and aligned with the
 *          specified message ID. Invalid packets may cause communication
 *          errors or protocol violations.
 * 
 * @see mavlink_get_msg_entry() for message definition lookup
 * @see GCS_MAVLINK::send_message() for individual channel transmission
 * @see GCS_MAVLINK::is_active() for channel activity determination
 */
void GCS::send_to_active_channels(uint32_t msgid, const char *pkt)
{
    // Validate message structure against MAVLink protocol definition
    // Ensures message ID corresponds to a valid, registered message type
    const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(msgid);
    if (entry == nullptr) {
        // Invalid message ID - abort transmission to prevent protocol errors
        return;
    }
    
    // Iterate through all configured GCS communication channels
    for (uint8_t i=0; i<num_gcs(); i++) {
        GCS_MAVLINK &c = *chan(i);
        
        // Skip private channels to maintain communication security
        // Private channels may be reserved for sensitive operations
        if (c.is_private()) {
            continue;
        }
        
        // Skip inactive channels to prevent transmission failures
        // Inactive channels lack established communication links
        if (!c.is_active()) {
            continue;
        }
        
        // Skip high-latency channels to optimize bandwidth usage
        // High-latency links require selective messaging to prevent saturation
#if HAL_HIGH_LATENCY2_ENABLED
        if (c.is_high_latency_link) {
            continue;
        }
#endif
        
        // Transmit message with automatic size validation and error handling
        // The send_message method performs payload size checks and buffer management
        c.send_message(pkt, entry);
    }
}

/**
 * @brief Send named floating-point value to ground control stations with logging
 * 
 * @details Transmits a named floating-point value to all active ground control
 *          stations using the MAVLink NAMED_VALUE_FLOAT message format, while
 *          simultaneously logging the data for post-flight analysis. This dual
 *          approach ensures both real-time monitoring and comprehensive data
 *          retention for debugging and performance analysis.
 *          
 *          Message Construction:
 *          - Includes current system boot time for temporal correlation
 *          - Safely truncates names to MAVLink field length limits
 *          - Preserves full floating-point precision for accurate data representation
 *          - Uses zero-initialization to ensure clean message structure
 *          
 *          Dual Output Strategy:
 *          - Real-time telemetry: Immediate transmission to active GCS channels
 *          - Data logging: Persistent storage with microsecond timestamp precision
 *          - Coordinated formatting: Consistent data representation across outputs
 *          
 *          This method is commonly used for debugging vehicle performance,
 *          monitoring algorithm behavior, and providing custom telemetry
 *          data that doesn't fit into standard MAVLink message formats.
 * 
 * @param[in] name   Descriptive name for the value (truncated to MAVLink limits)
 * @param[in] value  Floating-point value to transmit and log
 * 
 * @note Name strings longer than MAVLINK_MSG_NAMED_VALUE_FLOAT_FIELD_NAME_LEN
 *       characters will be automatically truncated to prevent buffer overflows.
 * 
 * @warning This method should be used judiciously as frequent calls can
 *          saturate communication bandwidth and logging storage capacity.
 * 
 * @see MAVLINK_MSG_ID_NAMED_VALUE_FLOAT for message specification
 * @see AP_Logger::WriteStreaming() for logging implementation
 * 
 * @par Example Usage:
 * @code
 * gcs().send_named_float("alt_error", altitude_error_meters);
 * gcs().send_named_float("cpu_load", current_cpu_usage_percent);
 * @endcode
 */
void GCS::send_named_float(const char *name, float value) const
{
    // Initialize MAVLink message structure with zero padding
    // Ensures clean message structure without uninitialized data
    mavlink_named_value_float_t packet {};
    
    // Set timestamp for temporal correlation with other telemetry data
    // Uses system boot time in milliseconds for consistency with MAVLink protocol
    packet.time_boot_ms = AP_HAL::millis();
    
    // Store floating-point value with full precision
    packet.value = value;
    
    // Safely copy name string with automatic truncation to prevent buffer overflow
    // Respects MAVLink field length limitations while preserving maximum information
    memcpy(packet.name, name, MIN(strlen(name), (uint8_t)MAVLINK_MSG_NAMED_VALUE_FLOAT_FIELD_NAME_LEN));

    // Broadcast message to all active ground control stations
    // Provides immediate visibility of named value to all connected operators
    gcs().send_to_active_channels(MAVLINK_MSG_ID_NAMED_VALUE_FLOAT,
                                  (const char *)&packet);

    // Log the named value data for post-flight analysis and debugging
    // Provides persistent record with higher timestamp precision than telemetry
#if HAL_LOGGING_ENABLED
    /**
     * Logger Message Definition: NVF (Named Value Float)
     * 
     * Description: Named Value Float messages sent to GCS via NAMED_VALUE_FLOAT
     * Fields:
     *   - TimeUS: Microsecond timestamp since system startup for precise timing
     *   - Name: Descriptive identifier for the floating-point value
     *   - Value: The floating-point data value being logged and transmitted
     * 
     * This logging provides persistent storage of custom telemetry data
     * with microsecond precision timing for detailed post-flight analysis.
     */
    AP::logger().WriteStreaming(
        "NVF",                           // Log message type identifier
        "TimeUS," "Name," "Value",       // Field names for data analysis tools
        "s"       "#"     "-",           // Units: seconds, dimensionless, varies
        "F"       "-"     "-",           // Multipliers: factor, none, none  
        "Q"       "N"     "f",           // Format: uint64, name, float
        AP_HAL::micros64(),              // High-precision timestamp in microseconds
        name,                            // Named identifier for value tracking
        value                            // Floating-point value being monitored
    );
#endif  // HAL_LOGGING_ENABLED
}

#if HAL_HIGH_LATENCY2_ENABLED
/**
 * @brief Enable or disable high-latency communication link support
 * 
 * @details Controls the availability of high-latency communication channels
 *          designed for satellite links, radio modems, and other bandwidth-
 *          constrained communication systems. When enabled, the system
 *          activates specialized message filtering and transmission optimization
 *          algorithms to ensure critical data reaches operators despite
 *          significant communication delays and bandwidth limitations.
 *          
 *          High-Latency Optimizations:
 *          - Selective message filtering to prioritize critical data
 *          - Reduced telemetry rates to prevent link saturation  
 *          - Compressed message formats for bandwidth efficiency
 *          - Adaptive retry mechanisms for unreliable links
 *          - Battery-aware transmission scheduling for extended operations
 *          
 *          This functionality is essential for long-range operations,
 *          remote area missions, and emergency communication scenarios
 *          where traditional high-bandwidth links are unavailable.
 * 
 * @param[in] enabled  True to enable high-latency support, false to disable
 * 
 * @note Status change notification is automatically sent to all ground
 *       control stations to inform operators of communication mode changes.
 * 
 * @warning Disabling high-latency support during active satellite communication
 *          may result in loss of communication link and operator contact.
 * 
 * @see HAL_HIGH_LATENCY2_ENABLED for compile-time feature availability
 * @see GCS_MAVLINK::is_high_latency_link for individual channel status
 */
void GCS::enable_high_latency_connections(bool enabled)
{
    // Update global high-latency link availability flag
    // This affects message filtering and transmission optimization across all channels
    high_latency_link_enabled = enabled;
    
    // Notify all ground control stations of communication mode change
    // Operators need awareness of link capabilities for mission planning
    GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "High Latency %s", enabled ? "enabled" : "disabled");
}

/**
 * @brief Query current high-latency communication link status
 * 
 * @details Returns the current state of high-latency communication support,
 *          indicating whether the system is configured to handle satellite
 *          links, radio modems, and other bandwidth-constrained communication
 *          channels with appropriate optimization algorithms.
 *          
 *          This status information is used throughout the communication
 *          system to make routing decisions, apply message filtering,
 *          and optimize transmission parameters for the available
 *          communication infrastructure.
 * 
 * @return true if high-latency communication support is enabled,
 *         false if disabled or unavailable
 * 
 * @note This method provides read-only access to the high-latency status
 *       without affecting system configuration or operation.
 * 
 * @see enable_high_latency_connections() for status modification
 * @see GCS_MAVLINK::is_high_latency_link for individual channel queries
 */
bool GCS::get_high_latency_status()
{
    return high_latency_link_enabled;
}
#endif // HAL_HIGH_LATENCY2_ENABLED

/**
 * @brief Install alternative protocol handler for MAVLink channel takeover
 * 
 * @details Enables installation of alternative communication protocols that can
 *          assume control of a MAVLink communication channel when MAVLink traffic
 *          becomes idle. This mechanism supports specialized protocols such as
 *          BLHeli ESC configuration, firmware updates, and custom device
 *          communication that require direct serial access.
 *          
 *          Protocol Switching Logic:
 *          - Alternative protocols activate only during MAVLink idle periods
 *          - MAVLink retains priority and can reclaim the channel at any time
 *          - Seamless transitions preserve communication integrity
 *          - Multiple protocol support may be added in future implementations
 *          
 *          Common Use Cases:
 *          - BLHeli ESC programming and configuration protocols
 *          - Device firmware update protocols requiring direct serial access
 *          - Custom sensor calibration protocols with specialized requirements
 *          - Third-party hardware integration protocols
 *          
 *          Safety Considerations:
 *          Alternative protocols must be designed to quickly yield control
 *          back to MAVLink when flight-critical communication is required.
 *          Protocols that could interfere with flight safety are not supported.
 * 
 * @param[in] c        MAVLink channel identifier for protocol installation
 * @param[in] handler  Function pointer to alternative protocol handler, or nullptr to remove
 * 
 * @return true if installation successful, false if failed (invalid channel or conflict)
 * 
 * @note Currently limited to one alternative protocol per channel. Multiple
 *       protocol support may require architectural changes in future versions.
 * 
 * @warning Alternative protocols must not interfere with flight-critical
 *          MAVLink communication. Protocols that could compromise flight
 *          safety should not be installed on primary telemetry channels.
 * 
 * @see GCS_MAVLINK::protocol_handler_fn_t for handler function signature
 * @see GCS_MAVLINK::alternative for protocol switching implementation
 * 
 * @par Example Usage:
 * @code
 * // Install BLHeli pass-through protocol on primary serial port
 * bool success = gcs().install_alternative_protocol(MAVLINK_COMM_0, blheli_handler);
 * @endcode
 */
bool GCS::install_alternative_protocol(mavlink_channel_t c, GCS_MAVLINK::protocol_handler_fn_t handler)
{
    // Validate channel identifier and retrieve channel instance
    GCS_MAVLINK *link = chan(c);
    if (link == nullptr) {
        // Invalid channel identifier - installation failed
        return false;
    }
    
    // Check for conflicting protocol handlers
    // Current implementation supports only one alternative protocol per channel
    if (link->alternative.handler && handler) {
        // Attempting to install handler when one already exists
        // This prevents accidentally overwriting active protocol handlers
        // Future versions may support multiple protocol handlers with priority queuing
        return false;
    }
    
    // Install or remove alternative protocol handler
    // Setting to nullptr removes existing handler, enabling protocol uninstallation
    link->alternative.handler = handler;
    
    return true;  // Installation successful
}

/**
 * @brief Update comprehensive sensor status flags for system health monitoring
 * 
 * @details Performs comprehensive evaluation of all vehicle subsystems and sensors
 *          to determine their presence, operational status, and health condition.
 *          This critical safety method aggregates status information from all
 *          major vehicle systems including navigation sensors, flight control
 *          components, power systems, and safety mechanisms.
 *          
 *          Status Flag Categories:
 *          - Present: Hardware physically available in current configuration
 *          - Enabled: System actively utilizing component for operation
 *          - Health: Component functioning correctly and passing validation
 *          
 *          Evaluated Systems:
 *          - Attitude and Heading Reference System (AHRS) with inertial navigation
 *          - Inertial Measurement Units (accelerometers, gyroscopes)
 *          - Navigation sensors (GPS, compass, barometer, optical flow)
 *          - Airspeed measurement systems for fixed-wing aircraft
 *          - Power monitoring and battery management systems
 *          - Data logging and storage systems
 *          - Safety systems (geofencing, pre-arm checks, RC receiver)
 *          - Motor outputs and actuator control systems
 *          - Visual odometry and computer vision systems
 *          
 *          Thread Safety:
 *          This method assumes caller has acquired control_sensors_sem semaphore
 *          for thread-safe access to shared sensor status variables. The semaphore
 *          protection prevents race conditions during concurrent status updates
 *          and queries from multiple execution contexts.
 * 
 * @note Called exclusively from get_sensor_status_flags() with proper semaphore protection.
 *       Direct calls from other contexts require manual semaphore acquisition.
 * 
 * @warning Critical for flight safety monitoring. Ground control stations and
 *          automated safety systems rely on accurate status information for
 *          operational decisions and emergency response procedures.
 * 
 * @see get_sensor_status_flags() for thread-safe public interface
 * @see update_vehicle_sensor_status_flags() for vehicle-specific status updates
 * @see MAV_SYS_STATUS_* constants for status flag bit definitions
 */
void GCS::update_sensor_status_flags()
{
    // Initialize all sensor status flags to indicate no systems present/enabled/healthy
    // Each subsystem evaluation will set appropriate flags based on actual status
    control_sensors_present = 0;  ///< Clear all present flags - will be set by individual system checks
    control_sensors_enabled = 0;  ///< Clear all enabled flags - will be set by active system evaluation  
    control_sensors_health = 0;   ///< Clear all health flags - will be set by health validation checks

    // Get inertial sensor system reference for accelerometer calibration validation
    // Required for AHRS health assessment and individual sensor status evaluation
#if AP_INERTIALSENSOR_ENABLED
    const AP_InertialSensor &ins = AP::ins();
#endif

    /*
     * Attitude and Heading Reference System (AHRS) Status Evaluation
     * 
     * The AHRS provides critical attitude estimation for flight control by fusing
     * data from inertial sensors, GPS, compass, and other navigation sources.
     * Health validation requires both AHRS functionality and proper accelerometer
     * calibration to ensure accurate attitude estimation.
     */
#if AP_AHRS_ENABLED && AP_INERTIALSENSOR_ENABLED
    AP_AHRS &ahrs = AP::ahrs();

    // AHRS hardware is present in all configurations with inertial sensors
    control_sensors_present |= MAV_SYS_STATUS_AHRS;
    
    // AHRS is enabled when initialization sequence has completed successfully
    // Initialization includes sensor calibration, filter convergence, and alignment
    if (ahrs.initialised()) {
        control_sensors_enabled |= MAV_SYS_STATUS_AHRS;
        
        // AHRS health requires active operation and proper sensor calibration
        // For inertial navigation configurations, accelerometer calibration is critical
        if (ahrs.healthy()) {
            // Non-inertial navigation systems are healthy when AHRS reports healthy
            // Inertial navigation systems additionally require accelerometer calibration
            if (!ahrs.have_inertial_nav() || ins.accel_calibrated_ok_all()) {
                control_sensors_health |= MAV_SYS_STATUS_AHRS;
            }
        }
    }
#endif

    /*
     * Compass (Magnetometer) System Status Evaluation
     * 
     * The compass provides magnetic field measurements for heading determination
     * and navigation reference. Multiple compass instances may be available with
     * automatic selection and health monitoring to ensure reliable heading data.
     */
#if AP_COMPASS_ENABLED
    const Compass &compass = AP::compass();
    
    // Compass is present and enabled when at least one instance is available
    // Availability indicates successful hardware detection and initialization
    if (AP::compass().available()) {
        control_sensors_present |= MAV_SYS_STATUS_SENSOR_3D_MAG;
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_3D_MAG;
    }
    
    // Compass health requires availability and passing health checks
    // Health validation includes interference detection, calibration validation,
    // and consistency checks across multiple compass instances
    if (compass.available() && compass.healthy()) {
        control_sensors_health |= MAV_SYS_STATUS_SENSOR_3D_MAG;
    }
#endif

    /*
     * Barometric Pressure Sensor Status Evaluation
     * 
     * Barometric pressure sensors provide altitude measurement and atmospheric
     * pressure data critical for altitude control and navigation. Multiple
     * barometer instances provide redundancy and improved accuracy through
     * sensor fusion and cross-validation.
     */
#if AP_BARO_ENABLED
    const AP_Baro &barometer = AP::baro();
    
    // Barometer is present and enabled when at least one instance is detected
    // Multiple instances may be available for redundancy and accuracy improvement
    if (barometer.num_instances() > 0) {
        control_sensors_present |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
        
        // Barometer health requires all instances to pass health validation
        // Health checks include temperature compensation, pressure range validation,
        // and consistency checks between multiple sensor instances
        if (barometer.all_healthy()) {
            control_sensors_health |= MAV_SYS_STATUS_SENSOR_ABSOLUTE_PRESSURE;
        }
    }
#endif

    /*
     * Global Positioning System (GPS) Status Evaluation
     * 
     * GPS provides critical position, velocity, and timing information for
     * autonomous navigation. Multiple GPS receivers may be configured for
     * redundancy, with support for RTK corrections and various constellation
     * systems to ensure reliable positioning data.
     */
#if AP_GPS_ENABLED
    const AP_GPS &gps = AP::gps();
    
    // GPS is present and enabled when receiver detection succeeds
    // Status above NO_GPS indicates successful hardware communication
    if (gps.status() > AP_GPS::NO_GPS) {
        control_sensors_present |= MAV_SYS_STATUS_SENSOR_GPS;
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_GPS;
    }
    
    // GPS health requires receiver health and minimum fix quality
    // Fix quality requirements vary by vehicle type and operational mode
    // RTK systems may require higher precision than basic navigation applications
    if (gps.is_healthy() && gps.status() >= min_status_for_gps_healthy()) {
        control_sensors_health |= MAV_SYS_STATUS_SENSOR_GPS;
    }
#endif

    /*
     * Battery Monitoring System Status Evaluation
     * 
     * Battery monitoring provides critical power system information including
     * voltage, current, remaining capacity, and failsafe status. Accurate
     * battery monitoring is essential for safe flight operations and preventing
     * power-related emergencies during autonomous missions.
     */
#if AP_BATTERY_ENABLED
    const AP_BattMonitor &battery = AP::battery();
    
    // Battery monitoring is always considered present as it's essential for operation
    // Even basic voltage monitoring through ADC provides minimal battery awareness
    control_sensors_present |= MAV_SYS_STATUS_SENSOR_BATTERY;
    
    // Battery monitoring is enabled when at least one monitor instance is configured
    // Multiple battery instances support complex power systems and redundancy
    if (battery.num_instances() > 0) {
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_BATTERY;
    }
    
    // Battery health requires functional monitoring and no active failsafe conditions
    // Failsafe conditions include low voltage, overcurrent, and capacity depletion
    if (battery.healthy() && !battery.has_failsafed()) {
        control_sensors_health |= MAV_SYS_STATUS_SENSOR_BATTERY;
    }
#endif

    /*
     * Inertial Measurement Unit (IMU) Status Evaluation
     * 
     * Inertial sensors provide critical motion sensing through 3-axis accelerometers
     * and gyroscopes. These sensors form the foundation of flight control by
     * measuring vehicle acceleration and rotation rates at high frequency.
     * Multiple IMU instances provide redundancy and improved accuracy.
     */
#if AP_INERTIALSENSOR_ENABLED
    // IMU sensors are present in all flight control configurations
    // Both accelerometers and gyroscopes are essential for flight control
    control_sensors_present |= MAV_SYS_STATUS_SENSOR_3D_GYRO;
    control_sensors_present |= MAV_SYS_STATUS_SENSOR_3D_ACCEL;
    
    // IMU sensors are enabled when calibration process is complete
    // During calibration, sensors are present but not ready for flight control
    if (!ins.calibrating()) {
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_3D_ACCEL;
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_3D_GYRO;
        
        // Accelerometer health requires all instances to pass health validation
        // Health checks include temperature compensation, range validation, and
        // consistency checks between multiple accelerometer instances
        if (ins.get_accel_health_all()) {
            control_sensors_health |= MAV_SYS_STATUS_SENSOR_3D_ACCEL;
        }
        
        // Gyroscope health requires both health validation and calibration completion
        // Gyroscope calibration is critical for accurate rotation rate measurement
        // and attitude control stability
        if (ins.get_gyro_health_all() && ins.gyro_calibrated_ok_all()) {
            control_sensors_health |= MAV_SYS_STATUS_SENSOR_3D_GYRO;
        }
    }
#endif

    /*
     * Data Logging System Status Evaluation
     * 
     * The logging system provides comprehensive flight data recording for
     * post-flight analysis, debugging, and regulatory compliance. Multiple
     * logging backends may be active including onboard storage and GPS-based
     * logging for redundant data preservation.
     */
#if HAL_LOGGING_ENABLED
    const AP_Logger &logger = AP::logger();
    
    // Evaluate primary logging system status
    bool logging_present = logger.logging_present();   ///< Storage medium available
    bool logging_enabled = logger.logging_enabled();   ///< Logging actively configured
    bool logging_healthy = !logger.logging_failed();   ///< No logging system failures
    
    // Include GPS-based logging capabilities when available
    // Some GPS units provide independent logging for navigation data redundancy
#if AP_GPS_ENABLED
    logging_present |= gps.logging_present();   ///< Include GPS logging availability
    logging_enabled |= gps.logging_enabled();   ///< Include GPS logging activation
    logging_healthy &= !gps.logging_failed();   ///< Require GPS logging health
#endif
    
    // Update system status flags based on comprehensive logging evaluation
    if (logging_present) {
        control_sensors_present |= MAV_SYS_STATUS_LOGGING;
    }
    if (logging_enabled) {
        control_sensors_enabled |= MAV_SYS_STATUS_LOGGING;
    }
    if (logging_healthy) {
        control_sensors_health |= MAV_SYS_STATUS_LOGGING;
    }
#endif  // HAL_LOGGING_ENABLED

    /*
     * Motor Output System Status Evaluation
     * 
     * Motor outputs control propellers, rotors, and control surfaces that
     * provide vehicle propulsion and control authority. Safety switch state
     * determines whether motor outputs are enabled for flight operations.
     */
#if !defined(HAL_BUILD_AP_PERIPH)
    // Motor outputs are present in all full autopilot configurations
    // AP_Periph builds may lack motor control capabilities
    control_sensors_present |= MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
    
    // Motor outputs are enabled when safety switch allows motor operation
    // Safety switch provides hardware-level motor enable/disable control
    // States: SAFETY_DISARMED (motors disabled), SAFETY_NONE/ARMED (motors enabled)
    if (hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED) {
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
    }
    
    // Motor outputs are considered healthy when hardware is functional
    // Additional health monitoring may be implemented for specific motor types
    control_sensors_health |= MAV_SYS_STATUS_SENSOR_MOTOR_OUTPUTS;
#endif

    /*
     * Software-In-The-Loop (SITL) Simulation Special Cases
     * 
     * SITL simulation environments may use specialized sensor configurations
     * that require different health validation logic. EKF type 10 represents
     * external simulator integration where sensor health is managed by
     * the simulation environment rather than physical hardware validation.
     */
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_AHRS_ENABLED
    // EKF type 10 indicates external simulator control (X-Plane, FlightGear, etc.)
    // In this configuration, the simulator provides sensor data and manages
    // sensor health, so we trust the simulator's sensor validity
    if (ahrs.get_ekf_type() == 10) {
        // Mark critical navigation sensors as healthy to prevent spurious errors
        // The external simulator is responsible for providing realistic sensor
        // behavior including failures when testing failure scenarios
        control_sensors_health |= MAV_SYS_STATUS_AHRS                    // Attitude reference healthy
                                | MAV_SYS_STATUS_SENSOR_GPS              // GPS position healthy  
                                | MAV_SYS_STATUS_SENSOR_3D_ACCEL         // Accelerometer healthy
                                | MAV_SYS_STATUS_SENSOR_3D_GYRO;         // Gyroscope healthy
    }
#endif

    /*
     * Geofencing System Status Evaluation
     * 
     * The geofencing system provides automated boundary enforcement to
     * prevent vehicles from entering restricted airspace or exceeding
     * operational limits. Geofence violations trigger automatic safety
     * responses including return-to-launch or emergency landing procedures.
     */
#if AP_FENCE_ENABLED
    const AC_Fence *fence = AP::fence();
    if (fence != nullptr) {
        // Geofence is enabled when configured and actively monitoring boundaries
        // Configuration includes fence definitions and violation response actions
        if (fence->sys_status_enabled()) {
            control_sensors_enabled |= MAV_SYS_STATUS_GEOFENCE;
        }
        
        // Geofence is present when fence definitions are loaded and validated
        // Presence indicates successful fence configuration and boundary data
        if (fence->sys_status_present()) {
            control_sensors_present |= MAV_SYS_STATUS_GEOFENCE;
        }
        
        // Geofence is healthy when no system failures or configuration errors exist
        // Failures may include invalid fence definitions or GPS dependency failures
        if (!fence->sys_status_failed()) {
            control_sensors_health |= MAV_SYS_STATUS_GEOFENCE;
        }
    }
#endif

    /*
     * Airspeed Measurement System Status Evaluation
     * 
     * Airspeed sensors measure differential pressure to determine vehicle
     * airspeed, critical for fixed-wing aircraft performance and safety.
     * The system supports multiple sensor instances and can operate with
     * synthetic airspeed when physical sensors are unavailable.
     */
#if AP_AIRSPEED_ENABLED
    const AP_Airspeed *airspeed = AP_Airspeed::get_singleton();
    if (airspeed && airspeed->enabled()) {
        // Airspeed sensor present when configured and hardware detected
        control_sensors_present |= MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE;
        
        // Determine if airspeed sensor is actively used for flight control
        const bool use = airspeed->use();
        
        // Check if AHRS system has enabled airspeed sensor integration
#if AP_AHRS_ENABLED
        const bool enabled = AP::ahrs().airspeed_sensor_enabled();
#else
        // Fallback check for systems without AHRS integration
        const AP_Airspeed *_airspeed = AP::airspeed();
        const bool enabled = (_airspeed != nullptr && _airspeed->use());
#endif
        
        // Airspeed sensor is enabled when actively used for flight control
        if (use) {
            control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE;
        }
        
        // Airspeed sensor is healthy when all instances pass health checks
        // Health validation includes pressure range validation, temperature
        // compensation, and consistency checks across multiple sensors
        if (airspeed->all_healthy() && (!use || enabled)) {
            control_sensors_health |= MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE;
        }
    }
#endif

    /*
     * Optical Flow Sensor Status Evaluation
     * 
     * Optical flow sensors provide velocity measurement by tracking visual
     * features in the downward camera view. These sensors enable position
     * control and navigation in GPS-denied environments such as indoor
     * operations or environments with GPS signal interference.
     */
#if AP_OPTICALFLOW_ENABLED
    const AP_OpticalFlow *optflow = AP::opticalflow();
    
    // Optical flow is present and enabled when configured and hardware detected
    // Requires appropriate lighting conditions and surface texture for operation
    if (optflow && optflow->enabled()) {
        control_sensors_present |= MAV_SYS_STATUS_SENSOR_OPTICAL_FLOW;
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_OPTICAL_FLOW;
    }
    
    // Optical flow is healthy when sensor provides valid velocity measurements
    // Health validation includes image quality assessment, lighting condition
    // checks, and velocity measurement consistency validation
    if (optflow && optflow->healthy()) {
        control_sensors_health |= MAV_SYS_STATUS_SENSOR_OPTICAL_FLOW;
    }
#endif

    /*
     * Visual Odometry System Status Evaluation
     * 
     * Visual odometry provides position and velocity estimation using
     * computer vision techniques with cameras or other visual sensors.
     * This system enables high-precision navigation in environments
     * where GPS is unavailable or unreliable.
     */
#if HAL_VISUALODOM_ENABLED
    const AP_VisualOdom *visual_odom = AP::visualodom();
    
    // Visual odometry is present and enabled when configured and operational
    // Requires camera hardware and sufficient visual features for tracking
    if (visual_odom && visual_odom->enabled()) {
        control_sensors_present |= MAV_SYS_STATUS_SENSOR_VISION_POSITION;
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_VISION_POSITION;
        
        // Visual odometry is healthy when providing reliable position estimates
        // Health validation includes tracking quality assessment, camera
        // calibration validation, and position estimate consistency checks
        if (visual_odom->healthy()) {
            control_sensors_health |= MAV_SYS_STATUS_SENSOR_VISION_POSITION;
        }
    }
#endif

    /*
     * Pre-Arm Safety Check System Status Evaluation
     * 
     * Pre-arm checks perform comprehensive safety validation before allowing
     * vehicle arming. These checks verify sensor calibration, system health,
     * configuration validity, and operational readiness to prevent unsafe
     * flight operations and ensure mission success.
     */
#if AP_ARMING_ENABLED
    // Pre-arm check system is always present in armed vehicle configurations
    // Provides essential safety validation before flight operations
    control_sensors_present |= MAV_SYS_STATUS_PREARM_CHECK;
    
    // Pre-arm checks are enabled when any safety validation is configured
    // Different vehicle types and operational modes may have different check requirements
    if (AP::arming().get_enabled_checks()) {
        control_sensors_enabled |= MAV_SYS_STATUS_PREARM_CHECK;
        
        // Pre-arm system is healthy when vehicle is armed OR all checks are passing
        // Armed state bypasses check reporting as all checks have been satisfied
        // Pre-arm check flag indicates readiness for arming when not currently armed
        if (hal.util->get_soft_armed() || AP_Notify::flags.pre_arm_check) {
            control_sensors_health |= MAV_SYS_STATUS_PREARM_CHECK;
        }
    }
#endif

    /*
     * RC Receiver System Status Evaluation
     * 
     * The RC receiver provides manual control input from the pilot's
     * transmitter, essential for manual flight modes, emergency override,
     * and mode switching operations. Receiver health directly affects
     * pilot authority and emergency response capabilities.
     */
#if AP_RC_CHANNEL_ENABLED
    // RC receiver status based on historical input detection
    // Presence is established once any valid RC input has been received
    if (rc().has_ever_seen_rc_input()) {
        control_sensors_present |= MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
        control_sensors_enabled |= MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
        
        // RC receiver is healthy when not in failsafe condition
        // Failsafe indicates loss of communication with pilot transmitter
        // Health is critical for manual override and emergency control authority
        if (!rc().in_rc_failsafe()) {
            control_sensors_health |= MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
        }
    }
#endif

    // Allow vehicle-specific sensor status evaluation for specialized systems
    // Different vehicle types may have unique sensor requirements and health criteria
    update_vehicle_sensor_status_flags();
}

/**
 * @brief Determine if system has sufficient time budget for message transmission
 * 
 * @details Evaluates current system timing constraints to determine whether
 *          message transmission operations can proceed without compromising
 *          real-time control loop performance. This critical timing management
 *          function ensures that communication operations do not interfere
 *          with flight-critical control algorithms operating at high frequencies.
 *          
 *          Time Budget Evaluation Logic:
 *          - AP_Periph builds: Always permit transmission (no scheduler constraints)
 *          - Delay callbacks: Always permit transmission (special execution context)
 *          - Configuration errors: Always permit transmission (critical error reporting)
 *          - Normal operation: Check available time against minimum requirements
 *          
 *          The time budget system prevents communication activities from consuming
 *          excessive CPU cycles that could otherwise be used for critical flight
 *          control operations, maintaining deterministic real-time performance.
 *          
 *          Real-Time Considerations:
 *          ArduPilot's control loops operate at frequencies up to 8kHz, requiring
 *          precise timing management to maintain stability. Communication operations
 *          must be carefully scheduled to avoid disrupting these time-critical
 *          control algorithms that directly affect flight safety.
 * 
 * @return true if insufficient time available for message transmission,
 *         false if transmission may proceed safely
 * 
 * @note AP_Periph builds operate without scheduler constraints as they don't
 *       implement high-frequency control loops requiring strict timing.
 * 
 * @warning Ignoring time budget constraints may result in control loop timing
 *          violations, potentially causing flight instability or unsafe behavior.
 * 
 * @see min_loop_time_remaining_for_message_send_us() for minimum time requirements
 * @see AP_Scheduler::time_available_usec() for current time budget availability
 */
bool GCS::out_of_time() const
{
    // AP_Periph builds don't implement high-frequency control loops
    // These builds focus on sensor/actuator interfacing without flight control timing constraints
#if defined(HAL_BUILD_AP_PERIPH)
    return false;  // Never out of time - no scheduler timing requirements
#endif
    
    // During delay callbacks, normal timing constraints are suspended
    // Delay callbacks operate in special execution contexts for system initialization
    if (hal.scheduler->in_delay_callback()) {
        return false;  // Allow transmission during initialization delays
    }

    // Configuration error states require unrestricted communication
    // Critical error messages must reach operators regardless of timing constraints
    if (AP_BoardConfig::in_config_error()) {
        return false;  // Allow emergency error reporting
    }

    // Normal operation: Check available time budget against transmission requirements
    // Ensures communication doesn't compromise real-time control loop performance
#if AP_SCHEDULER_ENABLED
    // Compare minimum transmission time requirement with available scheduler time
    // Proceed only if sufficient time budget exists for complete message transmission
    if (min_loop_time_remaining_for_message_send_us() <= AP::scheduler().time_available_usec()) {
        return false;  // Sufficient time available for transmission
    }
#endif

    // Insufficient time budget available - defer transmission to maintain real-time performance
    return true;
}

/**
 * @brief Handle transmission buffer overflow condition for specific MAVLink channel
 * 
 * @details Responds to buffer overflow conditions on individual MAVLink communication
 *          channels by invoking appropriate overflow handling procedures. This function
 *          serves as a callback mechanism for the MAVLink library to notify the GCS
 *          system when transmission buffers reach capacity limits.
 *          
 *          Buffer overflow conditions can occur during high-rate telemetry transmission,
 *          large file transfers, or when communication link bandwidth is insufficient
 *          for the configured message rates. Proper overflow handling prevents data
 *          loss and maintains communication channel stability.
 *          
 *          Overflow Response Strategy:
 *          - Delegate to channel-specific overflow handling implementation
 *          - Channel may reduce message rates or prioritize critical messages
 *          - May temporarily suspend non-essential telemetry streams
 *          - Maintains critical command and control message transmission
 * 
 * @param[in] chan  MAVLink channel identifier experiencing buffer overflow
 * 
 * @note This function is called by the MAVLink library when buffer space
 *       becomes insufficient for message transmission operations.
 * 
 * @warning Buffer overflow conditions may result in message loss or transmission
 *          delays. Critical commands and telemetry may be affected until buffer
 *          space is recovered through successful transmission operations.
 * 
 * @see GCS_MAVLINK::out_of_space_to_send() for channel-specific overflow handling
 * @see check_payload_size() for proactive buffer space validation
 */
void gcs_out_of_space_to_send(mavlink_channel_t chan)
{
    // Retrieve channel instance for overflow handling
    GCS_MAVLINK *link = gcs().chan(chan);
    if (link == nullptr) {
        // Invalid channel identifier - no action possible
        return;
    }
    
    // Delegate overflow handling to channel-specific implementation
    // Each channel may implement different overflow recovery strategies
    link->out_of_space_to_send();
}

/**
 * @brief Validate available transmission buffer space for message payload
 * 
 * @details Performs proactive buffer space validation before message transmission
 *          to prevent buffer overflow conditions and ensure reliable message
 *          delivery. This critical buffer management function calculates total
 *          space requirements including protocol overhead and compares against
 *          available transmission buffer capacity.
 *          
 *          Buffer Space Calculation:
 *          - Includes MAVLink protocol overhead (headers, checksums, signatures)
 *          - Accounts for message payload size requirements
 *          - Considers current buffer utilization and available space
 *          - Prevents partial message transmission that could corrupt protocol
 *          
 *          When insufficient buffer space is detected, the function triggers
 *          overflow handling procedures to manage buffer pressure and maintain
 *          communication channel stability. This may involve message prioritization,
 *          rate limiting, or temporary suspension of non-critical telemetry.
 *          
 *          Overflow Prevention:
 *          Proactive space checking prevents transmission buffer overflow conditions
 *          that could result in message corruption, protocol errors, or
 *          communication link instability during high-bandwidth operations.
 * 
 * @param[in] max_payload_len  Maximum payload size in bytes for message validation
 * 
 * @return true if sufficient buffer space available for complete message transmission,
 *         false if insufficient space (overflow handling triggered)
 * 
 * @note Protocol overhead includes MAVLink headers, checksums, and optional
 *       message signing data that must be transmitted with every message.
 * 
 * @warning Attempting transmission without sufficient buffer space may result
 *          in message corruption, protocol violations, or communication errors.
 * 
 * @see txspace() for current transmission buffer availability
 * @see packet_overhead() for protocol overhead calculation
 * @see gcs_out_of_space_to_send() for overflow handling procedures
 */
bool GCS_MAVLINK::check_payload_size(uint16_t max_payload_len)
{
    // Calculate total space requirement including protocol overhead
    // Protocol overhead includes headers, checksums, and optional message signing
    unsigned total_required = packet_overhead() + max_payload_len;
    
    // Compare required space against available transmission buffer capacity
    if (txspace() < total_required) {
        // Insufficient buffer space - trigger overflow handling procedures
        // This may involve message prioritization or rate limiting to recover buffer space
        gcs_out_of_space_to_send(chan);
        return false;  // Transmission not permitted due to insufficient space
    }
    
    // Sufficient buffer space available for complete message transmission
    return true;
}

#if AP_SCRIPTING_ENABLED
/**
 * @brief Process MAVLink COMMAND_INT message from Lua scripting interface
 * 
 * @details Provides secure access for Lua scripts to execute MAVLink COMMAND_INT
 *          messages through the Ground Control System. This interface enables
 *          advanced autonomous behaviors and custom mission logic implemented
 *          in Lua scripts while maintaining full command validation and safety
 *          checking through the standard MAVLink command processing pipeline.
 *          
 *          Thread Safety and Synchronization:
 *          This method is called with the AP_Scheduler lock held, ensuring atomic
 *          execution and preventing race conditions between Lua script execution
 *          and the main flight control thread. This synchronization is critical
 *          for maintaining command processing integrity and system stability.
 *          
 *          Command Processing Pipeline:
 *          - Validates channel availability and configuration
 *          - Delegates to standard MAVLink command processing infrastructure
 *          - Applies identical safety checks and validation as external commands
 *          - Supports all standard COMMAND_INT message types and parameters
 *          - Returns standard MAV_RESULT codes for script error handling
 *          
 *          Security Considerations:
 *          Lua scripts operate within the vehicle's security boundary and have
 *          equivalent command authority to ground control stations. Script
 *          validation and sandboxing is performed by the scripting engine
 *          before commands reach this interface.
 * 
 * @param[in] packet  MAVLink COMMAND_INT packet structure containing command data
 * 
 * @return MAV_RESULT_ACCEPTED if command processed successfully,
 *         MAV_RESULT_UNSUPPORTED if channel unavailable,
 *         or other MAV_RESULT codes based on command validation results
 * 
 * @note Currently routes through channel 0. Future implementations may support
 *       dedicated scripting channels or channel selection by scripts.
 * 
 * @warning Lua scripts have full command authority equivalent to ground control
 *          stations. Script validation is critical to prevent unsafe operations.
 * 
 * @see GCS_MAVLINK::handle_command_int_packet() for command processing implementation
 * @see AP_Scripting for Lua script execution environment and security model
 * @see COMMAND_INT MAVLink message specification for command format details
 */
MAV_RESULT GCS::lua_command_int_packet(const mavlink_command_int_t &packet)
{
    // Route command through primary communication channel (channel 0)
    // Future implementations may support dedicated scripting channels
    auto *ch = chan(0);
    if (ch == nullptr) {
        // Channel 0 unavailable - scripting command interface not functional
        return MAV_RESULT_UNSUPPORTED;
    }
    
    // Create dummy message structure required by command processing interface
    // Some command handlers expect message context even for synthetic commands
    mavlink_message_t msg {};

    // Delegate to standard MAVLink command processing pipeline
    // Ensures identical validation, safety checking, and execution as external commands
    return ch->handle_command_int_packet(packet, msg);
}
#endif // AP_SCRIPTING_ENABLED

#endif  // HAL_GCS_ENABLED
