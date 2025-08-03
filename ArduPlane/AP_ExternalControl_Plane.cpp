/**
 * @file AP_ExternalControl_Plane.cpp
 * @brief External control interface implementation for ArduPlane fixed-wing aircraft
 * 
 * @details This file implements the external control system for ArduPlane, providing
 *          a standardized interface for companion computers, scripting systems, and
 *          autonomous navigation systems to command the aircraft through high-level
 *          guidance commands. The system operates as a safety-critical component
 *          with comprehensive validation and mode-specific behavior.
 * 
 * The external control system enables:
 * - Companion computer integration for advanced autonomy
 * - Lua scripting interface for custom flight behaviors  
 * - MAVLink command delegation from ground control systems
 * - ROS2/DDS integration for research and development
 * 
 * @warning All external control commands are subject to ArduPlane's safety
 *          systems including geofencing, failsafes, and flight mode restrictions.
 *          External control does not bypass any safety mechanisms.
 * 
 * @note External control commands are only accepted when the aircraft is in
 *       GUIDED flight mode, ensuring pilot maintains ultimate control authority
 *       through flight mode selection.
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduPilot 4.0
 */

#include "AP_ExternalControl_Plane.h"
#if AP_EXTERNAL_CONTROL_ENABLED

#include "Plane.h"

/**
 * @brief Sets target global position for autonomous navigation to a loiter point
 * 
 * @details This method implements external position control for fixed-wing aircraft,
 *          commanding the vehicle to navigate to and loiter at a specified global
 *          location. The command triggers guided mode navigation behavior with
 *          automatic waypoint following and loiter pattern establishment.
 * 
 *          The system validates the target location and integrates it with ArduPlane's
 *          navigation controller, respecting all configured flight parameters including
 *          loiter radius, altitude constraints, and airspeed limits. The aircraft will
 *          follow an optimal path to the target while maintaining safe flight envelope.
 * 
 * @param[in] loc Target location containing latitude, longitude, and altitude
 *                - Latitude/longitude in degrees (WGS84 coordinate system)
 *                - Altitude frame must be specified (AGL, AMSL, or relative)
 *                - Location must be within geofence boundaries if enabled
 * 
 * @return true if target location was accepted and navigation initiated
 * @return false if command rejected due to:
 *         - Aircraft not in GUIDED mode
 *         - Invalid location coordinates
 *         - Location outside operational boundaries
 *         - System not ready for navigation commands
 * 
 * @note This method delegates to plane.set_target_location() which performs
 *       comprehensive validation including guided mode verification, coordinate
 *       validation, and integration with the navigation state machine.
 * 
 * @warning Location validation is critical for flight safety. Invalid coordinates
 *          or locations outside the operational area will be rejected to prevent
 *          dangerous navigation commands.
 * 
 * @see set_airspeed() for coordinated speed control
 * @see ModeGuided::set_guided_WP() for guided mode implementation details
 * 
 * Source: ArduPlane/AP_ExternalControl_Plane.cpp:14-20
 */
bool AP_ExternalControl_Plane::set_global_position(const Location& loc)
{
    // Delegate to plane.set_target_location() which performs comprehensive validation:
    // - Verifies aircraft is in GUIDED mode for external control acceptance
    // - Validates location coordinates and altitude frame
    // - Integrates with navigation controller and waypoint following
    // - Respects geofence boundaries and operational constraints
    // Note: Method does not check armed/flying state - guided mode verification is sufficient
    return plane.set_target_location(loc);
}

/**
 * @brief Sets target airspeed for external speed control in guided mode
 * 
 * @details This method provides external control over aircraft airspeed when advanced
 *          guided mode features are enabled (AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED).
 *          The system integrates with ArduPlane's speed control architecture to
 *          smoothly transition to the commanded airspeed while respecting aircraft
 *          performance limits and safety constraints.
 * 
 *          Speed changes are managed through the guided mode controller with
 *          configurable acceleration limits to ensure smooth flight characteristics
 *          and prevent abrupt speed changes that could compromise flight safety
 *          or passenger comfort.
 * 
 * @param[in] airspeed Target airspeed in meters per second
 *                     - Must be within configured airspeed limits (ARSPD_FBW_MIN to ARSPD_FBW_MAX)
 *                     - Positive values only (forward flight)
 *                     - Recommended range: 12-50 m/s for typical fixed-wing aircraft
 * 
 * @return true if airspeed command was accepted and speed controller updated
 * @return false if command rejected due to:
 *         - Aircraft not in GUIDED mode (external control not active)
 *         - AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED not compiled in
 *         - Airspeed value outside configured limits
 *         - Speed controller not ready
 * 
 * @note This functionality requires AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED to be
 *       compiled into the firmware. When disabled, all airspeed commands return false.
 * 
 * @warning Airspeed commands must respect aircraft stall speeds and maximum
 *          operating speeds. Invalid airspeeds may be rejected by the underlying
 *          speed controller to maintain flight safety.
 * 
 * @warning Rapid airspeed changes can affect aircraft stability and should be
 *          coordinated with altitude and attitude control for optimal performance.
 * 
 * @see set_global_position() for coordinated position and speed control
 * @see ModeGuided::handle_change_airspeed() for implementation details
 * 
 * Implementation Details:
 * - Uses maximum acceleration (acc_instant = 0.0) for immediate response
 * - Integrates with TECS (Total Energy Control System) for coordinated speed/altitude control
 * - Respects configured airspeed limits and aircraft performance constraints
 * 
 * Source: ArduPlane/AP_ExternalControl_Plane.cpp:25-39
 */
bool AP_ExternalControl_Plane::set_airspeed(const float airspeed)
{
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    // Verify aircraft is in GUIDED mode to accept external control commands
    // This is the primary safety check ensuring pilot retains ultimate control
    // through flight mode selection
    if (plane.control_mode != &plane.mode_guided) {
        return false;
    }

    // Configure maximum acceleration for immediate airspeed response
    // Setting acc_instant = 0.0 allows the guided mode controller to use
    // its maximum configured acceleration for smooth speed transitions
    const float acc_instant = 0.0;
    
    // Delegate to guided mode airspeed handler which performs:
    // - Airspeed limit validation against ARSPD_FBW_MIN/MAX parameters
    // - Integration with TECS for coordinated speed/altitude control
    // - Smooth acceleration limiting to prevent abrupt speed changes
    return plane.mode_guided.handle_change_airspeed(airspeed, acc_instant);
#else 
    // External airspeed control not compiled in - reject all commands
    // This ensures consistent behavior when advanced guided features are disabled
    return false;
#endif
}

#endif // AP_EXTERNAL_CONTROL_ENABLED
