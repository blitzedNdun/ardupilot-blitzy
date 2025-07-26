
/**
 * @file AP_ExternalControl_Plane.h
 * @brief External control library interface for fixed-wing aircraft
 * 
 * This file defines the plane-specific implementation of the external control
 * interface, enabling companion computers and external systems to command
 * flight operations with proper safety validation and integration.
 */

#pragma once

#include <AP_ExternalControl/AP_ExternalControl.h>

#if AP_EXTERNAL_CONTROL_ENABLED

#include <AP_Common/Location.h>

/**
 * @class AP_ExternalControl_Plane
 * @brief External control interface for ArduPlane fixed-wing aircraft
 * 
 * @details This class provides a safe interface for external systems (such as 
 *          companion computers running computer vision or AI algorithms) to 
 *          command basic flight operations on fixed-wing aircraft. The interface
 *          implements vehicle-specific validation and safety checks appropriate
 *          for plane operations, including airspeed management and position control.
 * 
 *          The external control system operates with the following safety model:
 *          - Commands are validated against current flight envelope
 *          - Timeouts prevent runaway external control
 *          - Pilot override capability is always maintained
 *          - Integration with ArduPlane's existing safety systems
 * 
 * @note This interface requires AP_EXTERNAL_CONTROL_ENABLED to be defined
 * @warning External control commands can affect flight safety - proper validation
 *          and testing is essential before operational use
 * 
 * @see AP_ExternalControl Base class for common external control functionality
 * @see libraries/AP_ExternalControl/ Core external control implementation
 */
class AP_ExternalControl_Plane : public AP_ExternalControl {
public:
    /**
     * @brief Set target global position for external control navigation
     * 
     * @details Commands the aircraft to navigate to and loiter at the specified
     *          global position. This method integrates with ArduPlane's navigation
     *          system to provide smooth waypoint transitions while maintaining
     *          safe flight parameters. The aircraft will transition to the target
     *          location using L1 guidance algorithms and establish a loiter pattern
     *          at the specified coordinates.
     * 
     *          The position command is validated against:
     *          - Current geofence boundaries (if enabled)
     *          - Maximum range limitations from home position
     *          - Terrain elevation data for safe altitude clearance
     *          - Current flight envelope and performance limits
     * 
     * @param[in] loc Target location containing latitude, longitude, and altitude
     *                Must be a valid global position with altitude reference
     *                (either relative to home or absolute MSL)
     * 
     * @return true if position command accepted and navigation initiated
     * @return false if command rejected due to validation failure or system state
     * 
     * @note This command requires the aircraft to be in an appropriate flight mode
     *       that supports external position control (typically GUIDED mode)
     * @note The altitude component will be respected according to the location's
     *       altitude reference frame (relative or absolute)
     * @note Navigation to the target uses ArduPlane's standard L1 controller
     * 
     * @warning Ensure target position is within safe operational boundaries
     * @warning Verify adequate fuel/battery for navigation to target location
     * @warning Target altitude must provide adequate terrain clearance
     * 
     * Source: ArduPlane/AP_ExternalControl_Plane.cpp:set_global_position()
     */
    bool set_global_position(const Location& loc) override WARN_IF_UNUSED;

    /**
     * @brief Set target airspeed for external control flight operations
     * 
     * @details Commands the aircraft to maintain the specified target airspeed
     *          during external control operations. This method integrates with 
     *          ArduPlane's Total Energy Control System (TECS) to manage the
     *          relationship between altitude, airspeed, and throttle/elevator
     *          control. The airspeed controller will adjust throttle and pitch
     *          attitude to achieve and maintain the requested airspeed.
     * 
     *          Airspeed validation includes:
     *          - Minimum safe airspeed (typically 1.2x stall speed)
     *          - Maximum airspeed limits based on aircraft configuration
     *          - Current atmospheric conditions and density altitude
     *          - Integration with existing TECS energy management
     * 
     * @param[in] airspeed Target airspeed in meters per second (m/s)
     *                     Must be within configured minimum and maximum limits
     *                     Typically range: 12-60 m/s depending on aircraft type
     * 
     * @return true if airspeed command accepted and controller updated
     * @return false if command rejected due to validation failure or unsafe value
     * 
     * @note Airspeed changes are implemented gradually to maintain flight stability
     * @note The TECS controller will balance airspeed and altitude control
     * @note Integration with existing speed control modes and limitations
     * @note Airspeed sensor calibration affects accuracy of control response
     * 
     * @warning Airspeed below stall speed can cause loss of control
     * @warning Excessive airspeed may exceed structural or regulatory limits  
     * @warning Consider wind conditions when setting target airspeed
     * @warning Monitor battery/fuel consumption at different airspeeds
     * 
     * Source: ArduPlane/AP_ExternalControl_Plane.cpp:set_airspeed()
     */
    bool set_airspeed(const float airspeed) override WARN_IF_UNUSED;

private:
    /**
     * @brief Private implementation details for external control validation
     * 
     * @details The external control system integrates deeply with ArduPlane's
     *          core flight control architecture to ensure safe operation:
     * 
     *          Control Authority Flow:
     *          1. External commands received via MAVLink or companion interface
     *          2. Vehicle-specific validation in AP_ExternalControl_Plane
     *          3. Integration with flight mode state machine
     *          4. Execution through standard navigation and control systems
     * 
     *          Safety Integration Points:
     *          - Geofence system: All position commands checked against boundaries
     *          - Failsafe systems: External control disabled during emergencies
     *          - Flight mode integration: Commands only accepted in compatible modes
     *          - Pilot override: RC inputs always take precedence over external control
     * 
     *          Timeout and Validation Mechanisms:
     *          - Command timeouts prevent runaway external control
     *          - Parameter validation ensures commands within safe envelope
     *          - State machine integration maintains system consistency
     *          - Error handling and graceful degradation on validation failures
     * 
     * @note External control operates as an input source to existing control systems
     * @note All standard ArduPlane safety systems remain active during external control
     * @note Integration testing required before operational deployment
     * 
     * @warning External control authority requires careful system integration
     * @warning Timeout handling critical for preventing control authority conflicts
     */

    // Additional private methods for validation and safety checks would be declared here
    // as the implementation evolves to include more sophisticated control capabilities

};

/**
 * @example External Control Integration Example
 * @brief Example usage of AP_ExternalControl_Plane interface
 * 
 * @code{.cpp}
 * // Example: External system commanding position and airspeed
 * AP_ExternalControl_Plane* ext_control = get_external_control();
 * 
 * // Set target position for autonomous navigation
 * Location target_position;
 * target_position.lat = -35.363261 * 1e7;  // Latitude in degrees * 1e7
 * target_position.lng = 149.165230 * 1e7;  // Longitude in degrees * 1e7  
 * target_position.alt = 100 * 100;         // Altitude in cm (100m)
 * target_position.flags.relative_alt = 1;  // Relative to home altitude
 * 
 * if (ext_control->set_global_position(target_position)) {
 *     // Position command accepted, aircraft will navigate to target
 *     gcs().send_text(MAV_SEVERITY_INFO, "External position command accepted");
 * } else {
 *     // Command rejected - check system state and validation
 *     gcs().send_text(MAV_SEVERITY_WARNING, "External position command rejected");
 * }
 * 
 * // Set target airspeed for efficient cruise
 * float target_airspeed = 22.0f;  // 22 m/s (approximately 50 mph)
 * if (ext_control->set_airspeed(target_airspeed)) {
 *     // Airspeed command accepted, TECS will adjust throttle/pitch
 *     gcs().send_text(MAV_SEVERITY_INFO, "External airspeed command accepted");
 * } else {
 *     // Command rejected - likely outside safe airspeed range
 *     gcs().send_text(MAV_SEVERITY_WARNING, "External airspeed command rejected");
 * }
 * @endcode
 * 
 * @section integration_requirements Integration Requirements
 * 
 * Before using external control interfaces, ensure:
 * 1. **System Configuration**: Enable AP_EXTERNAL_CONTROL_ENABLED in build
 * 2. **Flight Mode Setup**: Configure GUIDED mode for external control acceptance
 * 3. **Safety Parameters**: Set appropriate geofence, altitude, and airspeed limits
 * 4. **Communication**: Establish reliable MAVLink or companion computer interface
 * 5. **Testing**: Validate all external control commands in simulation (SITL)
 * 
 * @section safety_considerations Critical Safety Considerations
 * 
 * - **Pilot Authority**: RC pilot inputs override external control at all times
 * - **Failsafe Integration**: External control disabled during failsafe conditions
 * - **Parameter Validation**: All commands validated against safe flight envelope
 * - **Timeout Protection**: Commands expire if not refreshed within timeout period
 * - **Mode Compatibility**: External control only accepted in compatible flight modes
 * - **Geofence Respect**: Position commands must respect configured boundaries
 * - **Energy Management**: Consider battery/fuel limitations for commanded operations
 * 
 * @section performance_characteristics Performance Characteristics
 * 
 * - **Command Latency**: Typically <50ms from receipt to control system integration
 * - **Update Rate**: External control accepts commands up to 50Hz update rate
 * - **Navigation Accuracy**: Depends on GPS accuracy and L1 controller tuning
 * - **Airspeed Response**: TECS controller response time typically 2-5 seconds
 * - **Position Hold**: Loiter radius configured by LOITER_RAD parameter
 * 
 * @warning Always perform thorough ground and flight testing before operational use
 * @warning External control authority represents significant flight safety responsibility
 * @warning Ensure robust error handling and fallback procedures in external systems
 */

#endif // AP_EXTERNAL_CONTROL_ENABLED
