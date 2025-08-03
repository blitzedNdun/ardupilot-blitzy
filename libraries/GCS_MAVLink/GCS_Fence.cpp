/**
 * @file GCS_Fence.cpp
 * @brief GeofenMAVLink protocol integration for ArduPilot geofence systems
 * 
 * @details This file implements the MAVLink protocol integration for ArduPilot's
 *          comprehensive geofence system, providing bidirectional communication
 *          between ground control stations and the autopilot for fence management,
 *          status reporting, and safety enforcement.
 * 
 *          The geofence system provides critical safety boundaries to prevent
 *          autonomous vehicles from operating outside designated areas, with
 *          multiple fence types including circular, polygonal, and altitude limits.
 * 
 * @warning Geofence operations are safety-critical. Improper configuration or
 *          bypassing of fence restrictions can result in vehicle loss, property
 *          damage, or injury. Always validate fence parameters before flight.
 * 
 * @note Integration with Mission Planning: Geofence boundaries are integrated
 *       with the autonomous navigation system and can trigger failsafe actions
 *       including Return-to-Launch (RTL), emergency landing, or velocity limiting.
 * 
 * Source: libraries/AC_Fence/AC_Fence.h - Core fence implementation
 * Source: libraries/AC_Avoidance/AC_Avoid.h - Fence breach mitigation
 * Source: libraries/GCS_MAVLink/GCS.h - MAVLink command interface
 */

#include "GCS_config.h"
#include <AC_Fence/AC_Fence_config.h>

#if HAL_GCS_ENABLED && AP_FENCE_ENABLED

#include "GCS.h"

#include <AC_Fence/AC_Fence.h>
#include <AC_Avoidance/AC_Avoid.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>

/**
 * @brief Handle MAV_CMD_DO_FENCE_ENABLE command for geofence control via MAVLink
 * 
 * @details Processes MAVLink commands to enable, disable, or modify geofence 
 *          boundaries through the standardized DO_FENCE_ENABLE command interface.
 *          This function provides real-time fence control capabilities for ground
 *          control stations and autonomous mission execution.
 * 
 *          Supported fence types include:
 *          - Circular boundary fences (horizontal containment)
 *          - Polygonal boundary fences (complex shaped boundaries)
 *          - Maximum altitude fences (ceiling enforcement)
 *          - Minimum altitude fences (floor enforcement)
 * 
 * @param[in] packet MAVLink command_int packet containing fence enable/disable parameters
 *                   - param1: Action type (DISABLE_FENCE=0, ENABLE_FENCE=1, DISABLE_ALT_MIN_FENCE=2)
 *                   - param2: Fence type bitmask (0=all fences, or specific AC_FENCE_TYPE_* bits)
 * 
 * @return MAV_RESULT Command execution result
 *         - MAV_RESULT_ACCEPTED: Fence state successfully changed
 *         - MAV_RESULT_FAILED: Invalid parameters or fence not configured
 *         - MAV_RESULT_UNSUPPORTED: Fence subsystem not available
 * 
 * @warning Disabling geofences removes critical safety boundaries. Only disable
 *          fences when operating in controlled environments or during testing.
 *          Vehicle may operate outside safe areas when fences are disabled.
 * 
 * @warning Enabling fences without proper validation can cause immediate failsafe
 *          activation if vehicle is currently outside fence boundaries.
 * 
 * @note Integration Point: This command integrates with the autonomous navigation
 *       system and can trigger immediate flight mode changes if fence violations
 *       are detected upon activation.
 * 
 * @note Safety Mechanism: Fence enable commands are logged for audit purposes
 *       and operator accountability in safety-critical applications.
 * 
 * Source: libraries/AC_Fence/AC_Fence.h:enable() - Core fence enable/disable
 * Source: libraries/AC_Fence/AC_Fence.h:present() - Fence configuration validation
 */
MAV_RESULT GCS_MAVLINK::handle_command_do_fence_enable(const mavlink_command_int_t &packet)
{
    // Retrieve the global fence singleton instance for this vehicle
    AC_Fence *fence = AP::fence();
    if (fence == nullptr) {
        // Fence subsystem not configured or not available on this vehicle type
        return MAV_RESULT_UNSUPPORTED;
    }

    // Default to all fence types if no specific type bitmask provided
    // AC_FENCE_ALL_FENCES includes all configured fence types
    uint8_t fences = AC_FENCE_ALL_FENCES;
    if (uint8_t(packet.param2)) {
        // Use specific fence type bitmask from param2
        // Allows selective enabling/disabling of individual fence types
        fences = uint8_t(packet.param2);
    }

    // Process fence action based on param1 command type
    switch (AC_Fence::MavlinkFenceActions(packet.param1)) {
    case AC_Fence::MavlinkFenceActions::DISABLE_FENCE:
        // Disable specified fence types - removes safety boundaries
        // WARNING: Vehicle may operate outside designated safe areas
        fence->enable(false, fences);
        return MAV_RESULT_ACCEPTED;
        
    case AC_Fence::MavlinkFenceActions::ENABLE_FENCE:
        // Validate that requested fence types are properly configured
        if (!(fence->present() & fences)) {
            // Cannot enable fences that are not configured or invalid
            // This prevents enabling non-existent fence boundaries
            return MAV_RESULT_FAILED;
        }

        // Enable specified fence types - activates safety boundaries
        // May trigger immediate failsafe if vehicle outside boundaries
        fence->enable(true, fences);
        return MAV_RESULT_ACCEPTED;
        
    case AC_Fence::MavlinkFenceActions::DISABLE_ALT_MIN_FENCE:
        // Special case: disable only minimum altitude fence
        // Useful for landing operations or low-altitude missions
        fence->enable(false, AC_FENCE_TYPE_ALT_MIN);
        return MAV_RESULT_ACCEPTED;
        
    default:
        // Invalid or unsupported fence action requested
        return MAV_RESULT_FAILED;
    }
}

#if AC_POLYFENCE_FENCE_POINT_PROTOCOL_SUPPORT
/**
 * @brief Handle polygon fence point messages for fence boundary definition
 * 
 * @details Processes MAVLink messages for uploading and downloading polygon fence
 *          points, enabling ground control stations to define complex shaped
 *          geofence boundaries. This function supports bidirectional communication
 *          for fence point management using the standardized MAVLink fence protocol.
 * 
 *          Polygon fences provide sophisticated boundary definitions beyond simple
 *          circular fences, allowing for complex operational areas that match
 *          real-world geographical constraints and regulatory requirements.
 * 
 * @param[in] msg MAVLink message containing fence point data
 *                Supported message types:
 *                - FENCE_POINT: Upload fence vertex coordinates to vehicle
 *                - FENCE_FETCH_POINT: Download fence vertex from vehicle to GCS
 * 
 * @note Fence Point Protocol: Implements the MAVLink fence point protocol for
 *       reliable transfer of polygon fence vertices with sequence number tracking
 *       and error detection. Points are validated for geographical validity.
 * 
 * @note Memory Management: Polygon fence points are stored in persistent memory
 *       and preserved across power cycles. Large polygons may consume significant
 *       memory resources on resource-constrained flight controllers.
 * 
 * @warning Boundary Validation: Polygon fence points must form a valid closed
 *          polygon. Invalid polygons (self-intersecting, open boundaries) may
 *          cause unpredictable fence behavior and compromise vehicle safety.
 * 
 * @warning Geographic Limits: Fence points must be within reasonable geographic
 *          coordinates. Points at extreme latitudes or with invalid coordinates
 *          may cause navigation errors or fence system failures.
 * 
 * @note Integration with Mission Planning: Polygon fences integrate with the
 *       mission planning system and can define inclusion zones (areas where
 *       vehicle must remain) or exclusion zones (areas to avoid).
 * 
 * Source: libraries/AC_Fence/AC_PolyFence_loader.cpp - Polygon fence point management
 * Source: MAVLink specification - FENCE_POINT and FENCE_FETCH_POINT message definitions
 */
void GCS_MAVLINK::handle_fence_message(const mavlink_message_t &msg)
{
    // Retrieve the global fence singleton for fence point operations
    AC_Fence *fence = AP::fence();
    if (fence == nullptr) {
        // Fence subsystem not available - ignore fence messages
        return;
    }
    
    // Route fence point messages to polygon fence handler
    // Supports bidirectional fence point transfer protocol
    switch (msg.msgid) {
    case MAVLINK_MSG_ID_FENCE_POINT:
        // Ground control station uploading fence point to vehicle
        // Contains: index, count, lat, lng for polygon vertex definition
        fence->polyfence().handle_msg(*this, msg);
        break;
        
    case MAVLINK_MSG_ID_FENCE_FETCH_POINT:
        // Ground control station requesting fence point from vehicle
        // Vehicle responds with FENCE_POINT message containing coordinates
        fence->polyfence().handle_msg(*this, msg);
        break;
        
    default:
        // Unexpected fence message type - only occurs in development/testing
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        // Debug assertion for unhandled fence messages in simulation
        AP_HAL::panic("Unhandled common fence message");
#endif
        break;
    }
}
#endif  // AC_POLYFENCE_FENCE_POINT_PROTOCOL_SUPPORT

/**
 * @brief Send comprehensive geofence status information to ground control station
 * 
 * @details Transmits real-time fence status via MAVLink FENCE_STATUS message,
 *          providing ground control stations with critical safety boundary
 *          information including breach detection, mitigation actions, and
 *          system health status. This telemetry enables operators to monitor
 *          fence system effectiveness and respond to boundary violations.
 * 
 *          Status reporting includes multiple fence types (circular, polygon,
 *          altitude) with breach classification and active mitigation measures
 *          to provide comprehensive situational awareness for safety-critical
 *          autonomous vehicle operations.
 * 
 * @note Telemetry Integration: Fence status is integrated with the vehicle's
 *       telemetry stream and transmitted at configurable intervals based on
 *       ground control station requirements and link bandwidth constraints.
 * 
 * @note Safety Monitoring: Continuous fence status monitoring enables ground
 *       operators to detect fence system failures, boundary definition errors,
 *       or unexpected vehicle behavior near safety boundaries.
 * 
 * @warning Breach Notification: Fence breach status provides critical safety
 *          alerts. Ground control stations should implement appropriate alarm
 *          systems and emergency procedures when fence violations are reported.
 * 
 * @note Mission Planning Integration: Fence status information can be used by
 *       ground control stations to modify mission parameters or trigger
 *       emergency procedures when fence violations are detected.
 * 
 * Source: libraries/AC_Fence/AC_Fence.h:get_breaches() - Breach status detection
 * Source: libraries/AC_Avoidance/AC_Avoid.h - Velocity limiting mitigation
 * Source: MAVLink FENCE_STATUS message specification
 */
void GCS_MAVLINK::send_fence_status() const
{
    // Retrieve the global fence singleton for status reporting
    const AC_Fence *fence = AP::fence();
    if (fence == nullptr) {
        // Fence subsystem not configured - no status to report
        return;
    }
    if (!fence->enabled()) {
        // Fence system disabled - no active boundaries to monitor
        return;
    }

    // Translate internal fence breach types to standardized MAVLink breach types
    // This mapping ensures consistent breach reporting across different vehicle types
    uint8_t mavlink_breach_type = FENCE_BREACH_NONE;
    const uint8_t breaches = fence->get_breaches();
    
    // Check for minimum altitude fence breach (below floor limit)
    if ((breaches & AC_FENCE_TYPE_ALT_MIN) != 0) {
        mavlink_breach_type = FENCE_BREACH_MINALT;
    }
    
    // Check for maximum altitude fence breach (above ceiling limit)
    if ((breaches & AC_FENCE_TYPE_ALT_MAX) != 0) {
        mavlink_breach_type = FENCE_BREACH_MAXALT;
    }
    
    // Check for horizontal boundary breach (circular or polygon fence)
    if ((breaches & (AC_FENCE_TYPE_CIRCLE | AC_FENCE_TYPE_POLYGON)) != 0) {
        mavlink_breach_type = FENCE_BREACH_BOUNDARY;
    }

    // Determine active breach mitigation measures for operator awareness
    // Provides information about automatic safety responses to fence violations
    uint8_t breach_mitigation = FENCE_MITIGATE_UNKNOWN;
    
#if AP_AVOIDANCE_ENABLED && !APM_BUILD_TYPE(APM_BUILD_ArduPlane)
    // Query the avoidance system for active mitigation measures
    // Note: Avoidance-based mitigation not available on ArduPlane
    const AC_Avoid* avoid = AC_Avoid::get_singleton();
    if (avoid != nullptr) {
        if (avoid->limits_active()) {
            // Vehicle velocity is being limited to prevent fence breach
            breach_mitigation = FENCE_MITIGATE_VEL_LIMIT;
        } else {
            // No active avoidance measures - fence breaches trigger failsafe actions
            breach_mitigation = FENCE_MITIGATE_NONE;
        }
    }
#endif

    // Transmit comprehensive fence status message to ground control station
    // Provides real-time safety boundary monitoring and breach notification
    mavlink_msg_fence_status_send(chan,
                                  static_cast<int8_t>(fence->get_breaches() != 0),  // breach_status: 0=no breach, 1=breach active
                                  fence->get_breach_count(),                        // breach_count: cumulative breach events
                                  mavlink_breach_type,                              // breach_type: specific boundary type violated
                                  fence->get_breach_time(),                         // breach_time: timestamp of most recent breach (ms)
                                  breach_mitigation);                               // breach_mitigation: active countermeasures
}

/**
 * @note Geofence Safety Architecture Integration
 * 
 * The geofence MAVLink integration provides comprehensive safety boundary
 * management through standardized protocols. Key safety features include:
 * 
 * - Real-time fence enable/disable via MAVLink commands
 * - Bidirectional fence point upload/download for polygon boundaries  
 * - Continuous fence status monitoring and breach notification
 * - Integration with autonomous navigation and failsafe systems
 * - Multi-layer fence types (circular, polygon, altitude limits)
 * - Velocity limiting and avoidance-based breach mitigation
 * 
 * @warning Safety-Critical Operation
 * 
 * Geofence systems are safety-critical components that prevent autonomous
 * vehicles from operating outside designated boundaries. Proper configuration,
 * testing, and validation are essential for safe operation:
 * 
 * - Always validate fence boundaries before flight operations
 * - Ensure fence parameters match operational requirements and regulations
 * - Test fence responses in controlled environments before deployment
 * - Monitor fence status continuously during autonomous operations
 * - Implement appropriate emergency procedures for fence violations
 * 
 * @note Regulatory Compliance
 * 
 * Geofence systems support compliance with aviation regulations and operational
 * restrictions by providing automated boundary enforcement. Users must ensure
 * fence configurations meet applicable regulatory requirements for their
 * specific operational environment and jurisdiction.
 * 
 * @note Performance Considerations
 * 
 * Geofence processing occurs in real-time at high frequencies (typically 10-50Hz)
 * to provide responsive boundary monitoring. Complex polygon fences with many
 * vertices may increase computational load on resource-constrained flight
 * controllers. Consider fence complexity when designing operational boundaries.
 */

#endif  // HAL_GCS_ENABLED && AP_FENCE_ENABLED
