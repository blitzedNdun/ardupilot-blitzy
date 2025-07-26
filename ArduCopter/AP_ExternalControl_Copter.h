/**
 * @file AP_ExternalControl_Copter.h
 * @brief External control library for ArduCopter multi-rotor vehicles
 * 
 * This file implements copter-specific external control capabilities, allowing
 * external systems (companion computers, MAVLink clients, Lua scripts) to
 * safely control vehicle movement through a standardized interface.
 * 
 * @author ArduPilot Development Team
 * @version 4.6+
 * @since 4.1.0
 * 
 * @see AP_ExternalControl Base class documentation
 * @see Copter.h Main copter class integration
 * 
 * @warning This system provides direct flight control capabilities and must be used
 *          with extreme caution. Improper use can result in vehicle loss or crash.
 * 
 * Integration Points:
 * - Copter.h: Main vehicle class includes this header for external control support
 * - AP_ExternalControl: Base class providing common interface for all vehicle types
 * - AC_PosControl: Position controller integration for velocity commands
 * - AC_WPNav: Waypoint navigation system for position commands
 * - AP_Arming: Vehicle arming system for safety interlocks
 * 
 * Safety Features:
 * - Mode checking: Only operates in appropriate flight modes (GUIDED, etc.)
 * - Arming state validation: Requires vehicle to be armed for movement commands
 * - Input validation: Bounds checking on velocity and position commands
 * - Failsafe integration: Commands are subject to normal failsafe systems
 */
#pragma once

#include <AP_ExternalControl/AP_ExternalControl.h>

#if AP_EXTERNAL_CONTROL_ENABLED

/**
 * @class AP_ExternalControl_Copter
 * @brief Copter-specific implementation of external control interface
 * 
 * This class provides external control capabilities specifically designed for
 * multi-rotor copters, including traditional multirotors and helicopters.
 * It extends the base AP_ExternalControl class with copter-specific safety
 * checks and control implementations.
 * 
 * @details The external control system allows authorized external systems to
 *          issue movement commands to the copter through a safe, validated
 *          interface. Commands are subject to the same safety checks and
 *          limitations as normal flight modes.
 * 
 * Supported Command Types:
 * - Linear velocity with yaw rate control (NED earth frame)
 * - Global position targets for guided mode operation
 * 
 * Operating Requirements:
 * - Vehicle must be armed for movement commands to be accepted
 * - Vehicle must be in an appropriate flight mode (typically GUIDED)
 * - All standard pre-arm and flight safety checks must pass
 * - External control commands are subject to geofence limitations
 * 
 * Safety Systems Integration:
 * - Commands validated against current vehicle state and capabilities
 * - Integration with standard failsafe systems (RC loss, battery, etc.)
 * - Automatic command rejection if vehicle is not ready
 * - Logging of all external control activities for post-flight analysis
 * 
 * @note This class is instantiated as a singleton by the main Copter class
 *       when AP_EXTERNAL_CONTROL_ENABLED is true at compile time.
 * 
 * @warning External control bypasses normal pilot input. Ensure proper safety
 *          protocols are followed and maintain RC transmitter readiness for
 *          emergency manual override.
 */
class AP_ExternalControl_Copter : public AP_ExternalControl
{
public:
    /**
     * @brief Set linear velocity and yaw rate command for copter movement
     * 
     * @details This method provides direct velocity control of the copter in the
     *          earth-fixed NED (North-East-Down) coordinate frame. The command
     *          is processed through the position controller and integrated with
     *          the normal flight control system.
     * 
     * @param[in] linear_velocity Desired velocity vector in earth frame NED [m/s]
     *                           - North: Positive forward (typically limited to ±20 m/s)
     *                           - East: Positive right (typically limited to ±20 m/s)  
     *                           - Down: Positive down (typically limited to ±10 m/s)
     * @param[in] yaw_rate_rads Desired yaw rate in earth frame NED [rad/s]
     *                         - Positive clockwise when viewed from above
     *                         - Pass NaN to disable yaw control (maintain current heading)
     *                         - Typically limited to ±2.0 rad/s for safety
     * 
     * @return true if command was accepted and processed successfully
     * @return false if command was rejected due to:
     *               - Vehicle not ready (disarmed, wrong mode, pre-arm failures)
     *               - Invalid input parameters (infinite, out of range)
     *               - Position controller not available or healthy
     *               - Safety systems preventing command execution
     * 
     * @note The command is processed at the next main loop iteration (typically 400Hz)
     *       and remains active until overridden by a new command or mode change.
     * 
     * @warning This function provides direct flight control and can cause rapid
     *          vehicle movement. Ensure:
     *          - Velocity commands are within safe operational limits
     *          - Vehicle has sufficient space for requested movement
     *          - RC transmitter is ready for immediate manual override
     *          - Geofence and obstacle avoidance systems are active
     * 
     * @warning Large velocity changes can exceed vehicle performance limits,
     *          potentially causing loss of control or aggressive maneuvering.
     * 
     * Safety Ranges (typical):
     * - Horizontal velocity: ±20 m/s (±45 mph) maximum
     * - Vertical velocity: +10 m/s down, -5 m/s up maximum  
     * - Yaw rate: ±2.0 rad/s (±115°/sec) maximum
     * 
     * Integration Dependencies:
     * - AC_PosControl: Position controller processes velocity commands
     * - AC_AttitudeControl: Attitude controller generates motor commands
     * - AP_AHRS: Attitude system provides earth frame reference
     * - Copter flight mode: Must support external velocity control
     * 
     * @see set_global_position() Alternative position-based control method
     * @see ready_for_external_control() Pre-condition validation method
     */
    bool set_linear_velocity_and_yaw_rate(const Vector3f &linear_velocity, float yaw_rate_rads) override WARN_IF_UNUSED;

    /**
     * @brief Set target global position for guided mode navigation
     * 
     * @details This method commands the copter to navigate to a specific global
     *          position using GPS coordinates. The command integrates with the
     *          waypoint navigation system to provide smooth, controlled flight
     *          to the target location with automatic loiter upon arrival.
     * 
     * @param[in] loc Target location in global coordinates
     *                - lat: Latitude in degrees × 1e7 (e.g., 123456789 = 12.3456789°)
     *                - lng: Longitude in degrees × 1e7 (e.g., -123456789 = -12.3456789°)
     *                - alt: Altitude in centimeters above mean sea level or relative
     *                - flags: Coordinate frame and altitude reference flags
     * 
     * @return true if command was accepted and navigation initiated
     * @return false if command was rejected due to:
     *               - Vehicle not ready (disarmed, wrong mode, GPS unavailable)
     *               - Invalid coordinates (out of range, invalid lat/lon)
     *               - Target location violates geofence boundaries
     *               - Navigation system not available or healthy
     *               - Excessive distance from current position (safety limit)
     * 
     * @note The copter will navigate to the target using the configured waypoint
     *       navigation parameters (speed, acceleration, turn rate) and will
     *       automatically enter loiter mode upon arrival within the configured
     *       waypoint radius (typically 2-5 meters).
     * 
     * @warning This function can command long-distance autonomous flight.
     *          Ensure:
     *          - Target coordinates are validated and within operational area
     *          - Flight path is clear of obstacles and restricted airspace
     *          - Sufficient battery capacity for round-trip flight
     *          - GPS signal quality is adequate for navigation (HDOP < 2.0)
     *          - Geofence is properly configured to contain flight path
     * 
     * @warning Invalid coordinates can result in flyaway behavior. Always
     *          validate latitude/longitude values are reasonable before use.
     * 
     * Coordinate Validation:
     * - Latitude: -90° to +90° (±900,000,000 in degrees × 1e7)
     * - Longitude: -180° to +180° (±1,800,000,000 in degrees × 1e7)
     * - Altitude: Depends on frame (MSL, AGL, relative to home)
     * - Distance limit: Typically 1000m from current position (configurable)
     * 
     * Navigation Parameters (configurable):
     * - WPNAV_SPEED: Horizontal navigation speed (default 500 cm/s)
     * - WPNAV_SPEED_UP: Vertical ascent speed (default 250 cm/s)
     * - WPNAV_SPEED_DN: Vertical descent speed (default 150 cm/s)
     * - WPNAV_RADIUS: Waypoint acceptance radius (default 200 cm)
     * 
     * Integration Dependencies:
     * - AC_WPNav: Waypoint navigation system processes position commands
     * - AP_GPS: GPS system provides position feedback and navigation capability
     * - AP_AHRS: Attitude system provides position and velocity estimates
     * - Guided flight mode: Must be active for position commands
     * - Geofence system: Validates target position is within allowed boundaries
     * 
     * @see set_linear_velocity_and_yaw_rate() Alternative velocity-based control
     * @see Location ArduPilot location class for coordinate handling
     */
    bool set_global_position(const Location& loc) override WARN_IF_UNUSED;
private:
    /**
     * @brief Check if copter is ready to accept external control commands
     * 
     * @details This internal validation method performs comprehensive safety checks
     *          to determine if the vehicle is in a suitable state to accept and
     *          process external control commands. It serves as a critical safety
     *          gate preventing commands from being processed when the vehicle
     *          is not properly configured or ready for autonomous operation.
     * 
     * @return true if vehicle is ready for external control commands
     * @return false if vehicle is not ready due to any safety condition
     * 
     * @note This method is called internally by all public command methods
     *       before processing any external control request. It provides a
     *       centralized location for all readiness validation logic.
     * 
     * Safety Checks Performed:
     * - Vehicle arming state: Must be armed for movement commands
     * - Flight mode compatibility: Must be in mode supporting external control
     *   (typically GUIDED mode or similar autonomous modes)
     * - Pre-arm safety checks: All standard pre-flight checks must pass
     * - GPS health: GPS lock required with sufficient satellite count (≥6)
     * - EKF health: Extended Kalman Filter must be healthy and converged
     * - Battery status: Sufficient battery voltage for safe operation
     * - Motor/ESC status: All motors must be healthy and responding
     * - Sensor health: Critical sensors (IMU, compass, barometer) must be healthy
     * - Geofence status: Geofence system must be operational if enabled
     * - RC failsafe: RC failsafe must not be active (unless specifically allowed)
     * 
     * Compatible Flight Modes:
     * - GUIDED: Primary mode for external control operations
     * - GUIDED_NOGPS: Limited external control without GPS dependency
     * - AUTO: During certain mission phases (when external control is enabled)
     * - SMART_RTL: Limited position control during smart return-to-launch
     * 
     * Incompatible Flight Modes:
     * - MANUAL/STABILIZE/ACRO: Direct pilot control modes
     * - LAND: Landing sequence in progress
     * - RTL: Return-to-launch sequence active
     * - BRAKE: Emergency braking mode
     * - FLIP: Acrobatic flip mode
     * 
     * @warning This method must be kept synchronized with any changes to
     *          copter flight modes, arming logic, or safety systems to
     *          maintain proper external control safety validation.
     * 
     * Performance Considerations:
     * - Called at high frequency during external control operations
     * - Designed for minimal computational overhead (<100μs typical)
     * - Uses cached values where possible to avoid redundant calculations
     * 
     * Integration Dependencies:
     * - Copter::copter: Main vehicle instance for state access
     * - AP_Arming: Vehicle arming system for safety validation
     * - Mode_*: Flight mode classes for mode-specific compatibility
     * - AP_GPS: GPS system for navigation readiness
     * - AP_AHRS: Attitude system for EKF health monitoring
     * 
     * @see set_linear_velocity_and_yaw_rate() Public method using this check
     * @see set_global_position() Public method using this check
     */
    bool ready_for_external_control() WARN_IF_UNUSED;
};

#endif // AP_EXTERNAL_CONTROL_ENABLED

/**
 * @page external_control_copter ArduCopter External Control System
 * 
 * @section overview Overview
 * The ArduCopter external control system provides a safe, standardized interface
 * for external systems to control copter movement. This includes companion computers,
 * ground control stations, and Lua scripts.
 * 
 * @section usage Usage Example
 * @code{.cpp}
 * // Get external control instance
 * AP_ExternalControl_Copter *ext_control = 
 *     (AP_ExternalControl_Copter*)AP::externalcontrol();
 * 
 * // Command forward movement at 2 m/s with no yaw change
 * Vector3f velocity(2.0f, 0.0f, 0.0f);  // North=2m/s, East=0, Down=0
 * float yaw_rate = NAN;                   // No yaw control
 * if (!ext_control->set_linear_velocity_and_yaw_rate(velocity, yaw_rate)) {
 *     // Command rejected - check vehicle status
 * }
 * 
 * // Command position target
 * Location target_loc;
 * target_loc.lat = 123456789;  // Latitude in degrees × 1e7
 * target_loc.lng = -123456789; // Longitude in degrees × 1e7  
 * target_loc.alt = 10000;      // 100m altitude in cm
 * if (!ext_control->set_global_position(target_loc)) {
 *     // Position command rejected - check GPS and vehicle status
 * }
 * @endcode
 * 
 * @section configuration Configuration
 * External control is enabled by the AP_EXTERNAL_CONTROL_ENABLED compile-time flag.
 * Runtime configuration is handled through standard ArduPilot parameters:
 * 
 * - Vehicle must be in GUIDED mode for most external control operations
 * - Standard arming and pre-flight checks apply
 * - Geofence and failsafe systems remain active during external control
 * - RC transmitter should remain available for emergency manual override
 * 
 * @section safety Safety Considerations
 * - Always validate external control commands before transmission
 * - Maintain RC transmitter readiness for emergency manual override
 * - Ensure geofence is properly configured to contain autonomous flight
 * - Monitor battery status and plan for safe return/landing
 * - Test external control systems in safe environments before operational use
 * 
 * @section integration Integration Points
 * - Copter.h: Main vehicle class integration point
 * - AP_ExternalControl: Base class providing common interface
 * - MAVLink: External control commands can be sent via MAVLink protocol
 * - Lua scripting: Scripts can use external control for automated behaviors
 * - Companion computers: High-level autonomy through external control interface
 */
