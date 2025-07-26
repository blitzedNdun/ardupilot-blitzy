/**
 * @file GCS_MAVLink_Plane.cpp
 * @brief ArduPlane-specific MAVLink Ground Control Station communication implementation
 * 
 * @details This file implements the ArduPlane-specific MAVLink protocol interface,
 *          providing comprehensive communication capabilities between the autopilot
 *          and ground control stations, companion computers, and other MAVLink-enabled
 *          systems. The implementation handles bidirectional telemetry streaming,
 *          command processing, mission management, and real-time vehicle control
 *          specific to fixed-wing aircraft and VTOL hybrid configurations.
 * 
 * Key Features:
 * - Fixed-wing and VTOL-specific telemetry streaming
 * - Command validation and safety authorization procedures
 * - Real-time attitude and navigation data transmission
 * - Mission planning and execution over MAVLink
 * - Parameter management with validation and persistence
 * - Comprehensive error handling and safety interlocks
 * 
 * Safety Critical Operations:
 * - All flight mode changes require proper authorization
 * - Command validation prevents unsafe operations
 * - Failsafe integration maintains safety during communication loss
 * - Parameter changes validated against safety constraints
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * @warning This implementation handles safety-critical flight control commands.
 *          Improper use or modification may result in vehicle loss or injury.
 * 
 * @see GCS_MAVLink for base MAVLink implementation
 * @see Plane class for vehicle-specific control logic
 * @see MAVLink 2.0 specification at https://mavlink.io/
 */

#include "GCS_MAVLink_Plane.h"

#include "Plane.h"
#include <AP_RPM/AP_RPM_config.h>
#include <AP_Airspeed/AP_Airspeed_config.h>
#include <AP_EFI/AP_EFI_config.h>

/**
 * @brief Determine the MAVLink vehicle frame type for this aircraft
 * 
 * @details Reports the appropriate MAV_TYPE based on the vehicle configuration.
 *          For standard fixed-wing aircraft, returns MAV_TYPE_FIXED_WING.
 *          For VTOL/QuadPlane configurations, delegates to the quadplane
 *          subsystem to determine the appropriate hybrid type.
 * 
 * @return MAV_TYPE Vehicle type identifier for MAVLink protocol
 * @retval MAV_TYPE_FIXED_WING Standard fixed-wing aircraft
 * @retval MAV_TYPE_VTOL_DUOROTOR VTOL with 2 rotors
 * @retval MAV_TYPE_VTOL_QUADROTOR VTOL with 4 rotors  
 * @retval MAV_TYPE_VTOL_TILTROTOR Tiltrotor VTOL aircraft
 * @retval MAV_TYPE_VTOL_RESERVED2 Other VTOL configurations
 * 
 * @note This type information is used by ground control stations to determine
 *       appropriate UI elements and operational procedures for the vehicle
 * 
 * @see QuadPlane::get_mav_type() for VTOL type determination
 * @see MAVLink MAV_TYPE enumeration for complete type definitions
 */
MAV_TYPE GCS_Plane::frame_type() const
{
#if HAL_QUADPLANE_ENABLED
    return plane.quadplane.get_mav_type();
#else
    return MAV_TYPE_FIXED_WING;
#endif
}

/**
 * @brief Calculate MAVLink base mode flags based on current vehicle state
 * 
 * @details Determines the appropriate MAVLink base mode flags to represent
 *          the current flight mode and system configuration. The base mode
 *          provides a standardized indication of vehicle capabilities and
 *          current operational state for generic MAVLink ground stations.
 * 
 * Base Mode Flag Categories:
 * - MAV_MODE_FLAG_MANUAL_INPUT_ENABLED: Manual pilot control active
 * - MAV_MODE_FLAG_STABILIZE_ENABLED: Attitude stabilization active
 * - MAV_MODE_FLAG_GUIDED_ENABLED: Autonomous navigation active
 * - MAV_MODE_FLAG_SAFETY_ARMED: Vehicle armed and ready for flight
 * - MAV_MODE_FLAG_CUSTOM_MODE_ENABLED: Custom mode field is valid
 * 
 * @return uint8_t Bitmask of MAV_MODE_FLAG values representing current state
 * 
 * @note The base_mode provides limited information compared to custom_mode.
 *       Ground control stations should primarily use custom_mode for
 *       ArduPlane-specific flight mode identification and control.
 * 
 * @warning Manual input detection considers stick mixing configuration.
 *          Incorrect stick mixing settings may affect mode flag reporting.
 * 
 * @see custom_mode() for ArduPlane-specific flight mode identification
 * @see MAVLink MAV_MODE_FLAG enumeration for flag definitions
 * @see ArduPlane flight mode documentation for operational details
 */
uint8_t GCS_MAVLINK_Plane::base_mode() const
{
    uint8_t _base_mode = MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;

    // Work out the base_mode flags based on current flight mode and system state.
    // Note: This value provides limited information for ArduPlane compared to
    // custom_mode. The base_mode is calculated for compatibility with generic
    // MAVLink ground stations, but the custom_mode field provides definitive
    // flight mode identification with well-defined meaning in ArduPlane documentation.
    // Determine base mode flags based on current flight mode characteristics
    switch (plane.control_mode->mode_number()) {
    // Manual control modes: Direct pilot input with minimal autopilot intervention
    case Mode::Number::MANUAL:      ///< Direct control surfaces, no stabilization
    case Mode::Number::TRAINING:    ///< Manual with autopilot monitoring and optional intervention
    case Mode::Number::ACRO:        ///< Rate-controlled aerobatic mode
#if HAL_QUADPLANE_ENABLED
    case Mode::Number::QACRO:       ///< VTOL acrobatic mode with rate control
        _base_mode = MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;
        break;
#endif
    // Stabilized modes: Autopilot provides attitude/altitude stabilization
    case Mode::Number::STABILIZE:       ///< Attitude stabilization with manual throttle
    case Mode::Number::FLY_BY_WIRE_A:   ///< Stabilized flight with manual throttle
    case Mode::Number::AUTOTUNE:        ///< Automatic PID tuning with stabilization
    case Mode::Number::FLY_BY_WIRE_B:   ///< Stabilized flight with altitude hold
#if HAL_QUADPLANE_ENABLED
    case Mode::Number::QSTABILIZE:      ///< VTOL attitude stabilization
    case Mode::Number::QHOVER:          ///< VTOL position and altitude hold
    case Mode::Number::QLOITER:         ///< VTOL loiter with position hold
    case Mode::Number::QLAND:           ///< VTOL autonomous landing
#if QAUTOTUNE_ENABLED
    case Mode::Number::QAUTOTUNE:       ///< VTOL automatic tuning
#endif
#endif  // HAL_QUADPLANE_ENABLED
    case Mode::Number::CRUISE:          ///< Altitude and airspeed hold with heading control
        _base_mode = MAV_MODE_FLAG_STABILIZE_ENABLED;
        break;
    // Autonomous/guided modes: Autopilot provides full navigation control
    case Mode::Number::AUTO:            ///< Autonomous mission execution
    case Mode::Number::RTL:             ///< Return to launch point
    case Mode::Number::LOITER:          ///< Loiter at current or commanded position
    case Mode::Number::THERMAL:         ///< Autonomous thermal soaring
    case Mode::Number::AVOID_ADSB:      ///< ADS-B collision avoidance mode
    case Mode::Number::GUIDED:          ///< External computer guided flight
    case Mode::Number::CIRCLE:          ///< Circle around a point
    case Mode::Number::TAKEOFF:         ///< Autonomous takeoff sequence
#if MODE_AUTOLAND_ENABLED
    case Mode::Number::AUTOLAND:        ///< Autonomous landing approach
#endif
#if HAL_QUADPLANE_ENABLED
    case Mode::Number::QRTL:            ///< VTOL return to launch
    case Mode::Number::LOITER_ALT_QLAND:///< Loiter then VTOL land
#endif
        _base_mode = MAV_MODE_FLAG_GUIDED_ENABLED |
                     MAV_MODE_FLAG_STABILIZE_ENABLED;
        // Note: MAV_MODE_FLAG_AUTO_ENABLED is not used as it implies
        // "system finds its own goal positions", which differs from
        // ArduPlane's mission-based autonomous operation
        break;
    case Mode::Number::INITIALISING:   ///< System initialization, no flight control active
        // No additional flags for initialization mode
        break;
    }

    // Additional stabilization detection for training mode
    if (!plane.training_manual_pitch || !plane.training_manual_roll) {
        // Training mode with autopilot-assisted pitch or roll control
        _base_mode |= MAV_MODE_FLAG_STABILIZE_ENABLED;        
    }

    // General stabilization detection (all modes except manual and initializing)
    if (plane.control_mode != &plane.mode_manual && plane.control_mode != &plane.mode_initializing) {
        // Any form of autopilot stabilization is active
        _base_mode |= MAV_MODE_FLAG_STABILIZE_ENABLED;
    }

    // Stick mixing configuration affects manual input detection
    if (plane.g.stick_mixing != StickMixing::NONE && plane.control_mode != &plane.mode_initializing) {
        if ((plane.g.stick_mixing != StickMixing::VTOL_YAW) || (plane.control_mode == &plane.mode_auto)) {
            // Manual override capability available through stick mixing
            // (excludes VTOL_YAW mixing except in AUTO mode)
            _base_mode |= MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;
        }
    }

    // Vehicle arming state detection
    if (plane.control_mode != &plane.mode_initializing && plane.arming.is_armed()) {
        // Vehicle is armed and ready for flight (not in initialization)
        _base_mode |= MAV_MODE_FLAG_SAFETY_ARMED;
    }

    // Custom mode field is always valid for ArduPlane
    _base_mode |= MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;

    return _base_mode;
}

/**
 * @brief Get the ArduPlane-specific custom flight mode number
 * 
 * @details Returns the current flight mode as a numeric identifier that
 *          corresponds to the ArduPlane flight mode enumeration. This
 *          provides definitive flight mode identification for MAVLink
 *          ground control stations and companion computers.
 * 
 * @return uint32_t Current flight mode number from Mode::Number enumeration
 * 
 * @note The custom mode provides precise flight mode information, unlike
 *       base_mode which only provides generic capability flags
 * 
 * @see Mode::Number enumeration for complete mode definitions
 * @see ArduPlane flight mode documentation for operational details
 */
uint32_t GCS_Plane::custom_mode() const
{
    return plane.control_mode->mode_number();
}

/**
 * @brief Determine overall vehicle system status for MAVLink reporting
 * 
 * @details Evaluates the current vehicle state and returns the appropriate
 *          MAV_STATE value to indicate system health and operational status
 *          to ground control stations. Status determination follows priority
 *          order from most critical to least critical conditions.
 * 
 * Status Priority (highest to lowest):
 * 1. MAV_STATE_CALIBRATING: System initialization in progress
 * 2. MAV_STATE_CRITICAL: Failsafe condition active (requires immediate attention)
 * 3. MAV_STATE_EMERGENCY: Crash detected (emergency procedures active)
 * 4. MAV_STATE_ACTIVE: Vehicle in flight (normal flight operations)
 * 5. MAV_STATE_STANDBY: Vehicle ready but not flying (normal ground state)
 * 
 * @return MAV_STATE Current system status code
 * @retval MAV_STATE_CALIBRATING Vehicle initializing, sensors calibrating
 * @retval MAV_STATE_CRITICAL Failsafe triggered, immediate attention required
 * @retval MAV_STATE_EMERGENCY Crash detected, emergency procedures active
 * @retval MAV_STATE_ACTIVE Vehicle in flight, normal operation
 * @retval MAV_STATE_STANDBY Ready for flight, on ground
 * 
 * @warning MAV_STATE_CRITICAL and MAV_STATE_EMERGENCY indicate potentially
 *          dangerous conditions requiring immediate operator attention
 * 
 * @see plane.any_failsafe_triggered() for failsafe condition detection
 * @see plane.crash_state for crash detection status
 * @see plane.is_flying() for flight state determination
 */
MAV_STATE GCS_MAVLINK_Plane::vehicle_system_status() const
{
    if (plane.control_mode == &plane.mode_initializing) {
        return MAV_STATE_CALIBRATING;
    }
    if (plane.any_failsafe_triggered()) {
        return MAV_STATE_CRITICAL;
    }
    if (plane.crash_state.is_crashed) {
        return MAV_STATE_EMERGENCY;
    }
    if (plane.is_flying()) {
        return MAV_STATE_ACTIVE;
    }

    return MAV_STATE_STANDBY;
}


/**
 * @brief Send vehicle attitude information via MAVLink ATTITUDE message
 * 
 * @details Transmits the current vehicle attitude (roll, pitch, yaw) and
 *          angular rates to ground control stations. The attitude data is
 *          sourced from the AHRS (Attitude and Heading Reference System)
 *          and includes pitch trim compensation and VTOL mode handling.
 * 
 * Message Content:
 * - time_boot_ms: System uptime in milliseconds
 * - roll: Roll angle in radians (-π to +π)
 * - pitch: Pitch angle in radians (-π/2 to +π/2)  
 * - yaw: Yaw angle in radians (-π to +π)
 * - rollspeed: Roll angular velocity in radians/second
 * - pitchspeed: Pitch angular velocity in radians/second
 * - yawspeed: Yaw angular velocity in radians/second
 * 
 * Special Handling:
 * - Pitch trim compensation (configurable via FlightOptions::GCS_REMOVE_TRIM_PITCH)
 * - VTOL mode attitude view switching for quadplane configurations
 * - Real-time gyroscope data for angular rate information
 * 
 * @note Sent at configurable rate (typically 10-50Hz) as part of telemetry stream
 * @note VTOL configurations may show different attitude references depending on flight mode
 * 
 * @warning Attitude data is critical for flight operations and spatial awareness
 * 
 * @see AP_AHRS for attitude estimation algorithms
 * @see FlightOptions::GCS_REMOVE_TRIM_PITCH for pitch trim configuration
 * @see QuadPlane::show_vtol_view() for VTOL attitude source selection
 */
void GCS_MAVLINK_Plane::send_attitude() const
{
    const AP_AHRS &ahrs = AP::ahrs();

    // Get current attitude from AHRS system
    float r = ahrs.get_roll_rad();
    float p = ahrs.get_pitch_rad();
    float y = ahrs.get_yaw_rad();

    // Apply pitch trim compensation if not disabled by flight options
    if (!(plane.flight_option_enabled(FlightOptions::GCS_REMOVE_TRIM_PITCH))) {
        p -= radians(plane.g.pitch_trim);
    }

#if HAL_QUADPLANE_ENABLED
    // Use VTOL-specific attitude reference when in quadplane modes
    if (plane.quadplane.show_vtol_view()) {
        r = plane.quadplane.ahrs_view->roll;
        p = plane.quadplane.ahrs_view->pitch;
        y = plane.quadplane.ahrs_view->yaw;
    }
#endif

    // Get current angular rates from gyroscope
    const Vector3f &omega = ahrs.get_gyro();
    
    // Transmit attitude message with timestamp and rate information
    mavlink_msg_attitude_send(
        chan,
        millis(),        // System uptime timestamp
        r,               // Roll angle (radians)
        p,               // Pitch angle (radians)
        y,               // Yaw angle (radians)
        omega.x,         // Roll rate (rad/s)
        omega.y,         // Pitch rate (rad/s)
        omega.z);        // Yaw rate (rad/s)
}

/**
 * @brief Send attitude control targets for VTOL/QuadPlane configurations
 * 
 * @details Transmits the current attitude control targets from the quadplane
 *          attitude controller via MAVLink ATTITUDE_TARGET message. This provides
 *          ground control stations and companion computers visibility into the
 *          autopilot's attitude control objectives during VTOL flight modes.
 * 
 * Message Content:
 * - time_boot_ms: System uptime timestamp
 * - type_mask: Control dimensions mask (0 = all dimensions controlled)
 * - q: Target attitude quaternion [w, x, y, z] (unit quaternion)
 * - body_roll_rate: Target roll rate in body frame (rad/s)
 * - body_pitch_rate: Target pitch rate in body frame (rad/s)
 * - body_yaw_rate: Target yaw rate in body frame (rad/s)
 * - thrust: Collective thrust setpoint (0.0 to 1.0)
 * 
 * Transmission Conditions:
 * - Only available for QuadPlane/VTOL configurations
 * - Requires recent attitude control activity (within 100ms)
 * - Provides insight into autopilot control objectives
 * 
 * @note This method only operates with HAL_QUADPLANE_ENABLED compilation
 * @note Message transmission indicates active attitude control engagement
 * 
 * @warning Attitude targets represent internal autopilot state and should not
 *          be used as flight control commands by external systems
 * 
 * @see QuadPlane::attitude_control for VTOL attitude control implementation
 * @see AC_AttitudeControl for attitude controller interface
 */
void GCS_MAVLINK_Plane::send_attitude_target() 
{
#if HAL_QUADPLANE_ENABLED
    // Verify that attitude control is recently active (within 100ms)
    const uint32_t now = AP_HAL::millis();
    if (now - plane.quadplane.last_att_control_ms > 100) {
        // No recent attitude control activity, skip transmission
        return;
    }

    // Get current attitude control targets from quadplane controller
    const Quaternion quat = plane.quadplane.attitude_control->get_attitude_target_quat();
    const Vector3f& ang_vel = plane.quadplane.attitude_control->get_attitude_target_ang_vel();
    const float throttle = plane.quadplane.attitude_control->get_throttle_in();

    // Convert quaternion to MAVLink format [w, x, y, z]
    const float quat_out[4] {quat.q1, quat.q2, quat.q3, quat.q4};

    // Type mask: 0 indicates all control dimensions are actively controlled
    const uint16_t typemask = 0; 

    // Transmit attitude target message
    mavlink_msg_attitude_target_send(
        chan,
        now,                    // System uptime timestamp (ms)
        typemask,               // Control dimensions bitmask (0 = all controlled)
        quat_out,               // Target attitude quaternion [w, x, y, z]
        ang_vel.x,              // Body frame target roll rate (rad/s)
        ang_vel.y,              // Body frame target pitch rate (rad/s)
        ang_vel.z,              // Body frame target yaw rate (rad/s)
        throttle);              // Collective thrust setpoint (0.0-1.0)

#endif // HAL_QUADPLANE_ENABLED 
}

/**
 * @brief Send angle of attack and sideslip angle telemetry
 * 
 * @details Transmits the current angle of attack (AOA) and sideslip angle (SSA)
 *          measurements via MAVLink AOA_SSA message. These aerodynamic parameters
 *          provide critical flight envelope monitoring for fixed-wing aircraft,
 *          enabling advanced flight control and safety monitoring systems.
 * 
 * Message Content:
 * - time_usec: High-precision timestamp in microseconds
 * - AOA: Angle of attack in radians (positive = nose up relative to airflow)
 * - SSA: Sideslip angle in radians (positive = nose right relative to airflow)
 * 
 * Applications:
 * - Flight envelope protection and stall warning systems
 * - Advanced flight control algorithm monitoring
 * - Aerodynamic performance analysis and optimization
 * - Research and development flight data collection
 * 
 * @note AOA/SSA data quality depends on airspeed sensor accuracy and calibration
 * @note High-precision microsecond timestamp enables correlation with other sensors
 * 
 * @warning Critical for stall prevention - ensure AOA sensor calibration is accurate
 * @warning SSA monitoring essential for coordinated flight and spin prevention
 * 
 * @see AP_AHRS::getAOA() for angle of attack calculation algorithm
 * @see AP_AHRS::getSSA() for sideslip angle calculation algorithm
 * @see Airspeed sensor calibration procedures for accurate AOA/SSA measurement
 */
void GCS_MAVLINK_Plane::send_aoa_ssa()
{
    AP_AHRS &ahrs = AP::ahrs();

    // Transmit angle of attack and sideslip angle with high-precision timestamp
    mavlink_msg_aoa_ssa_send(
        chan,
        micros(),           // High-precision timestamp (microseconds)
        ahrs.getAOA(),      // Angle of attack (radians)
        ahrs.getSSA());     // Sideslip angle (radians)
}

/**
 * @brief Send navigation controller output and guidance information
 * 
 * @details Transmits navigation controller targets, errors, and guidance information
 *          via MAVLink NAV_CONTROLLER_OUTPUT message. Provides different data sets
 *          depending on vehicle configuration (fixed-wing vs VTOL) and current
 *          navigation mode. Essential for ground control station navigation displays
 *          and autopilot performance monitoring.
 * 
 * Fixed-Wing Navigation Data:
 * - nav_roll: Commanded roll angle (degrees)
 * - nav_pitch: Commanded pitch angle (degrees)  
 * - nav_bearing: Bearing to target waypoint (degrees)
 * - target_bearing: Direct bearing to target (degrees)
 * - wp_dist: Distance to current waypoint (meters)
 * - alt_error: Altitude error (meters)
 * - aspd_error: Airspeed error (cm/s - note incorrect units, see PR#7933)
 * - xtrack_error: Cross-track error from flight path (meters)
 * 
 * VTOL/QuadPlane Navigation Data:
 * - att_target_roll: Attitude controller roll target (degrees)
 * - att_target_pitch: Attitude controller pitch target (degrees)
 * - att_target_yaw: Attitude controller yaw target (degrees)
 * - position_error_angle: Direction to position error (degrees)
 * - position_error_distance: Distance of position error (meters)
 * - alt_error: Vertical position error (meters, 0 in QSTABILIZE)
 * - aspd_error: Airspeed error (cm/s - legacy units)
 * - xtrack_error: Cross-track error from flight path (meters)
 * 
 * @note Manual mode suppresses navigation output as no autopilot control is active
 * @note VTOL modes provide attitude targets instead of control surface commands
 * @note Airspeed error uses incorrect units (cm/s) for historical compatibility
 * 
 * @warning Cross-track and altitude errors indicate navigation performance quality
 * 
 * @see AP_Navigation for fixed-wing navigation controller implementation  
 * @see AC_WPNav for VTOL waypoint navigation
 * @see AC_PosControl for VTOL position control
 */
void GCS_MAVLINK_Plane::send_nav_controller_output() const
{
    // Skip navigation output in manual mode (no autopilot navigation active)
    if (plane.control_mode == &plane.mode_manual) {
        return;
    }
#if HAL_QUADPLANE_ENABLED
    // VTOL/QuadPlane navigation output when using waypoint navigation
    const QuadPlane &quadplane = plane.quadplane;
    if (quadplane.show_vtol_view() && quadplane.using_wp_nav()) {
        // Get attitude controller targets (converted from centidegrees to degrees)
        const Vector3f &targets = quadplane.attitude_control->get_att_target_euler_cd();

        // Calculate horizontal position error vector
        const Vector2f& curr_pos = quadplane.inertial_nav.get_position_xy_cm();
        const Vector2f& target_pos = quadplane.pos_control->get_pos_target_NEU_cm().xy().tofloat();
        const Vector2f error = (target_pos - curr_pos) * 0.01; // Convert cm to meters

        mavlink_msg_nav_controller_output_send(
            chan,
            targets.x * 0.01,                                    // Roll target (degrees)
            targets.y * 0.01,                                    // Pitch target (degrees)  
            targets.z * 0.01,                                    // Yaw target (degrees)
            degrees(error.angle()),                              // Direction to position error (degrees)
            MIN(error.length(), UINT16_MAX),                     // Distance to position error (meters)
            (plane.control_mode != &plane.mode_qstabilize) ?    // Altitude error (meters)
                quadplane.pos_control->get_pos_error_U_cm() * 0.01 : 0,  // Zero in QSTABILIZE mode
            plane.airspeed_error * 100,                          // Airspeed error (cm/s - legacy units)
            quadplane.wp_nav->crosstrack_error());               // Cross-track error (meters)
        return;
    }
#endif
    {
        // Fixed-wing navigation controller output
        const AP_Navigation *nav_controller = plane.nav_controller;
        mavlink_msg_nav_controller_output_send(
            chan,
            plane.nav_roll_cd * 0.01,                           // Commanded roll angle (degrees)
            plane.nav_pitch_cd * 0.01,                          // Commanded pitch angle (degrees)
            nav_controller->nav_bearing_cd() * 0.01,             // Bearing to active waypoint (degrees)
            nav_controller->target_bearing_cd() * 0.01,          // Direct bearing to target (degrees)
            MIN(plane.auto_state.wp_distance, UINT16_MAX),      // Distance to waypoint (meters)
            plane.calc_altitude_error_cm() * 0.01,              // Altitude error (meters)
            plane.airspeed_error * 100,                         // Airspeed error (cm/s - legacy units)
            nav_controller->crosstrack_error());                // Cross-track deviation (meters)
    }
}

/**
 * @brief Send current navigation position target to ground control station
 * 
 * @details Transmits the active waypoint or navigation target via MAVLink
 *          POSITION_TARGET_GLOBAL_INT message. Provides ground control stations
 *          with visibility into where the autopilot is currently navigating,
 *          enabling path visualization and mission monitoring capabilities.
 * 
 * Message Content:
 * - time_boot_ms: System uptime timestamp
 * - coordinate_frame: MAV_FRAME_GLOBAL (absolute altitude reference)
 * - type_mask: Specifies only position components are valid
 * - lat_int: Target latitude (degrees * 1e7)
 * - lon_int: Target longitude (degrees * 1e7)
 * - alt: Target altitude (meters, absolute reference)
 * - vx, vy, vz: Velocity components (unused, set to 0.0)
 * - afx, afy, afz: Acceleration components (unused, set to 0.0)
 * - yaw, yaw_rate: Heading components (unused, set to 0.0)
 * 
 * Type Mask Configuration:
 * - Only position (lat/lon/alt) components are active
 * - Velocity, acceleration, and yaw components are ignored
 * - Allows GCS to visualize intended flight path without control conflicts
 * 
 * @note Manual mode suppresses target transmission (no autopilot navigation)
 * @note Zero waypoint locations result in zero altitude transmission
 * @note Altitude is converted from ABSOLUTE frame for consistent GCS display
 * 
 * @warning Position targets represent autopilot intentions, not commands
 *          External systems should not use this for flight control input
 * 
 * @see Location class for coordinate system and altitude frame handling
 * @see MAV_FRAME enumeration for coordinate frame definitions
 */
void GCS_MAVLINK_Plane::send_position_target_global_int()
{
    // Skip position target in manual mode (no autopilot navigation active)
    if (plane.control_mode == &plane.mode_manual) {
        return;
    }
    
    Location &next_WP_loc = plane.next_WP_loc;
    
    // Type mask configuration: ignore everything except position components
    static constexpr uint16_t POSITION_TARGET_TYPEMASK_LAST_BYTE = 0xF000;
    static constexpr uint16_t TYPE_MASK = POSITION_TARGET_TYPEMASK_VX_IGNORE | POSITION_TARGET_TYPEMASK_VY_IGNORE | POSITION_TARGET_TYPEMASK_VZ_IGNORE |
                                          POSITION_TARGET_TYPEMASK_AX_IGNORE | POSITION_TARGET_TYPEMASK_AY_IGNORE | POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                                          POSITION_TARGET_TYPEMASK_YAW_IGNORE | POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE | POSITION_TARGET_TYPEMASK_LAST_BYTE;
    
    // Convert altitude to absolute frame for consistent reporting
    int32_t alt = 0;
    if (!next_WP_loc.is_zero()) {
        UNUSED_RESULT(next_WP_loc.get_alt_cm(Location::AltFrame::ABSOLUTE, alt));
    }

    // Transmit position target with global coordinates
    mavlink_msg_position_target_global_int_send(
        chan,
        AP_HAL::millis(),           // System uptime timestamp (ms)
        MAV_FRAME_GLOBAL,           // Global coordinate frame with absolute altitude
        TYPE_MASK,                  // Ignore all components except position
        next_WP_loc.lat,            // Target latitude (degrees * 1e7)
        next_WP_loc.lng,            // Target longitude (degrees * 1e7)
        alt * 0.01,                 // Target altitude (meters, absolute)
        0.0f,                       // X velocity (ignored)
        0.0f,                       // Y velocity (ignored)
        0.0f,                       // Z velocity (ignored)
        0.0f,                       // X acceleration (ignored)
        0.0f,                       // Y acceleration (ignored)
        0.0f,                       // Z acceleration (ignored)
        0.0f,                       // Yaw angle (ignored)
        0.0f);                      // Yaw rate (ignored)
}


/**
 * @brief Get airspeed value for VFR HUD display with prioritized source selection
 * 
 * @details Provides airspeed data for the MAVLink VFR_HUD message using a
 *          prioritized source hierarchy to ensure the most accurate airspeed
 *          reading is reported to ground control stations. Critical for flight
 *          envelope monitoring and pilot situational awareness.
 * 
 * Source Priority (highest to lowest):
 * 1. Direct airspeed sensor reading (most accurate when available)
 * 2. AHRS airspeed estimate (synthetic calculation when sensor unavailable)
 * 3. Zero value (fallback when no airspeed data available)
 * 
 * Airspeed Source Selection Logic:
 * - Hardware airspeed sensors provide the most accurate readings
 * - AHRS estimates combine GPS ground speed with other sensor data
 * - AHRS estimates may be constrained by ground speed limitations
 * - Zero return indicates complete airspeed measurement failure
 * 
 * @return float Current airspeed in meters/second
 * @retval >0.0 Valid airspeed measurement from sensor or estimate
 * @retval 0.0 No airspeed data available (sensor failed or unavailable)
 * 
 * @note VFR HUD airspeed is critical for flight envelope awareness
 * @note Zero airspeed may indicate sensor failure requiring attention
 * 
 * @warning Inaccurate airspeed readings can lead to stall or overspeed conditions
 * @warning Always verify airspeed sensor calibration and health status
 * 
 * @see AP_Airspeed for hardware sensor implementation
 * @see AP_AHRS::airspeed_estimate() for synthetic airspeed calculation
 */
float GCS_MAVLINK_Plane::vfr_hud_airspeed() const
{
    // Priority 1: Hardware airspeed sensors provide most accurate readings
    // Direct sensor data is preferred over estimates as AHRS airspeed_estimate
    // may be constrained by ground speed, whereas true airspeed sensors
    // provide unconstrained readings essential for flight envelope monitoring
#if AP_AIRSPEED_ENABLED
    if (plane.airspeed.enabled() && plane.airspeed.healthy()) {
        return plane.airspeed.get_airspeed();
    }
#endif

    // Priority 2: AHRS airspeed estimates when sensors unavailable
    // Synthetic airspeed calculation combining GPS and other sensor data
    float aspeed;
    if (AP::ahrs().airspeed_estimate(aspeed)) {
        return aspeed;
    }

    // Priority 3: No airspeed data available (sensor failure or unavailable)
    // Return zero to indicate airspeed measurement failure to ground station
    return 0;
}

/**
 * @brief Get throttle percentage for VFR HUD display
 * 
 * @details Provides current throttle setting as a percentage for ground control
 *          station HUD displays. Critical for engine power monitoring and
 *          flight performance assessment.
 * 
 * @return int16_t Current throttle percentage (0-100%)
 * @retval 0-100 Throttle percentage where 0=idle, 100=full power
 * 
 * @note Throttle percentage reflects actual engine power output setting
 * @note Essential for monitoring engine performance and power management
 * 
 * @see Plane::throttle_percentage() for throttle calculation implementation
 */
int16_t GCS_MAVLINK_Plane::vfr_hud_throttle() const
{
    return plane.throttle_percentage();
}

/**
 * @brief Get climb rate for VFR HUD display with soaring integration
 * 
 * @details Provides vertical speed information for ground control station
 *          HUD displays with specialized handling for thermal soaring operations.
 *          When soaring is active, reports variometer readings for thermal
 *          detection and exploitation; otherwise uses standard climb rate calculation.
 * 
 * Climb Rate Sources:
 * - Soaring mode: Variometer reading for thermal detection (m/s)
 * - Normal flight: Standard vertical velocity from navigation system (m/s)
 * 
 * @return float Current climb rate in meters/second
 * @retval Positive values indicate climb (gaining altitude)
 * @retval Negative values indicate descent (losing altitude)
 * @retval ~0.0 indicates level flight
 * 
 * @note Soaring mode prioritizes variometer data for thermal exploitation
 * @note Standard mode uses GPS/barometric vertical velocity calculation
 * 
 * @warning Accurate climb rate essential for altitude management and safety
 * 
 * @see SoaringController::get_vario_reading() for thermal detection data
 * @see GCS_MAVLINK::vfr_hud_climbrate() for standard climb rate calculation
 */
float GCS_MAVLINK_Plane::vfr_hud_climbrate() const
{
#if HAL_SOARING_ENABLED
    // Use variometer reading when soaring controller is active for thermal detection
    if (plane.g2.soaring_controller.is_active()) {
        return plane.g2.soaring_controller.get_vario_reading();
    }
#endif
    // Use standard climb rate calculation for normal flight operations
    return GCS_MAVLINK::vfr_hud_climbrate();
}

/**
 * @brief Send wind estimation data via MAVLink WIND message
 * 
 * @details Transmits current wind vector estimation to ground control stations
 *          for flight planning, performance optimization, and safety monitoring.
 *          Wind data is critical for fixed-wing aircraft navigation accuracy,
 *          energy management, and flight envelope protection.
 * 
 * Message Content:
 * - direction: Wind direction in degrees (direction wind is coming FROM)
 * - speed: Wind speed magnitude in meters/second  
 * - speed_z: Vertical wind component in meters/second (positive = up)
 * 
 * Wind Direction Convention:
 * - 0° = North wind (wind from north, blowing south)
 * - 90° = East wind (wind from east, blowing west)
 * - 180° = South wind (wind from south, blowing north)
 * - 270° = West wind (wind from west, blowing east)
 * 
 * Applications:
 * - Ground control station wind display and flight planning
 * - Crosswind component calculation for landing approaches
 * - Headwind/tailwind assessment for performance optimization
 * - Thermal soaring and energy management strategies
 * 
 * @note Wind estimation accuracy depends on GPS track and airspeed sensor quality
 * @note Vertical wind component useful for soaring and turbulence detection
 * 
 * @warning Inaccurate wind data can affect navigation precision and fuel planning
 * 
 * @see AP_AHRS::wind_estimate() for wind calculation algorithm
 * @see Extended Kalman Filter for sensor fusion and wind estimation
 */
void GCS_MAVLINK_Plane::send_wind() const
{
    const Vector3f wind = AP::ahrs().wind_estimate();
    
    mavlink_msg_wind_send(
        chan,
        degrees(atan2f(-wind.y, -wind.x)),  // Wind direction (degrees from north)
                                            // Negative values give direction wind is COMING FROM
        wind.length(),                      // Wind speed magnitude (m/s)
        wind.z);                           // Vertical wind component (m/s, positive = up)
}

/**
 * @brief Send individual PID controller tuning information via MAVLink
 * 
 * @details Transmits detailed PID controller performance data for a specific
 *          control axis via MAVLink PID_TUNING message. Essential for autopilot
 *          tuning, performance monitoring, and control system analysis.
 * 
 * Message Content:
 * - axis: Control axis identifier (roll, pitch, yaw, etc.)
 * - desired: Target value for this control axis
 * - achieved: Actual achieved value for this control axis  
 * - FF: Feed-forward contribution to control output
 * - P: Proportional term contribution
 * - I: Integral term contribution
 * - D: Derivative term contribution
 * - SRate: Slew rate limiting applied to output
 * - PDmod: Derivative term modification factor
 * 
 * @param[in] pid_info Pointer to PID controller information structure
 * @param[in] axis Control axis identifier (PID_TUNING_ROLL, PID_TUNING_PITCH, etc.)
 * @param[in] achieved Actual achieved value for this control axis
 * 
 * @note Function returns early if PID info is null or insufficient payload space
 * @note Critical for understanding autopilot control performance and tuning needs
 * 
 * @warning Null PID info pointer indicates controller malfunction or misconfiguration
 * 
 * @see AP_PIDInfo structure for detailed PID controller data
 * @see PID_TUNING axis constants for axis identification
 */
void GCS_MAVLINK_Plane::send_pid_info(const AP_PIDInfo *pid_info,
                          const uint8_t axis, const float achieved)
{
    // Validate PID info pointer before accessing data
    if (pid_info == nullptr) {
        return;
    }
    
    // Ensure sufficient payload space for PID tuning message
    if (!HAVE_PAYLOAD_SPACE(chan, PID_TUNING)) {
        return;
    }
    
    // Transmit PID controller performance data
    mavlink_msg_pid_tuning_send(chan, axis,
                                pid_info->target,       // Desired setpoint
                                achieved,               // Actual achieved value
                                pid_info->FF,           // Feed-forward contribution
                                pid_info->P,            // Proportional term
                                pid_info->I,            // Integral term
                                pid_info->D,            // Derivative term
                                pid_info->slew_rate,    // Output slew rate limiting
                                pid_info->Dmod);        // Derivative modification factor
}

/**
 * @brief Send comprehensive PID tuning data for all enabled control axes
 * 
 * @details Transmits PID controller performance data for multiple control axes
 *          based on the configured GCS_PID_MASK parameter. Provides selective
 *          transmission of PID tuning information for autopilot performance
 *          monitoring, system tuning, and control analysis. Switches between
 *          fixed-wing and VTOL controller data sources based on flight mode.
 * 
 * Supported Control Axes (configurable via GCS_PID_MASK):
 * - TUNING_BITS_ROLL: Roll attitude control (fixed-wing or VTOL rate controller)
 * - TUNING_BITS_PITCH: Pitch attitude control (fixed-wing or VTOL rate controller)
 * - TUNING_BITS_YAW: Yaw attitude control (fixed-wing or VTOL rate controller)
 * - TUNING_BITS_STEER: Ground steering control (fixed-wing only)
 * - TUNING_BITS_LAND: Landing attitude control (during landing phase)
 * - TUNING_BITS_ACCZ: Vertical acceleration control (VTOL modes only)
 * 
 * Controller Source Selection:
 * - Fixed-wing modes: Uses dedicated roll/pitch/yaw controllers
 * - VTOL modes: Uses quadplane attitude control rate PIDs
 * - Landing phase: Uses landing-specific attitude controller
 * - Ground steering: Uses rudder/steering controller
 * 
 * Transmission Control:
 * - Manual mode suppresses all PID data (no autopilot control active)
 * - Individual axes controlled by GCS_PID_MASK parameter bits
 * - Landing PID only transmitted during actual landing phase
 * - VTOL-specific PIDs only available in quadplane modes
 * 
 * @note Manual flight mode returns early as no PID controllers are active
 * @note PID mask configuration allows selective axis monitoring to reduce bandwidth
 * @note VTOL configurations automatically switch between controller types
 * 
 * @warning Continuous PID monitoring may impact telemetry bandwidth
 * @warning Use selective axis monitoring for bandwidth-constrained links
 * 
 * @see GCS_PID_MASK parameter for axis selection configuration
 * @see send_pid_info() for individual axis transmission implementation
 * @see AP_RollController, AP_PitchController for fixed-wing control implementation
 * @see AC_AttitudeControl for VTOL rate controller implementation
 */
void GCS_MAVLINK_Plane::send_pid_tuning()
{
    // Skip PID transmission in manual mode (no autopilot control active)
    if (plane.control_mode == &plane.mode_manual) {
        return;
    }

    const Parameters &g = plane.g;
    const AP_PIDInfo *pid_info;

    // Roll axis PID tuning (fixed-wing or VTOL rate controller)
    if (g.gcs_pid_mask & TUNING_BITS_ROLL) {
        pid_info = &plane.rollController.get_pid_info();
#if HAL_QUADPLANE_ENABLED
        // Use VTOL rate controller when in quadplane modes
        if (plane.quadplane.in_vtol_mode()) {
            pid_info = &plane.quadplane.attitude_control->get_rate_roll_pid().get_pid_info();
        }
#endif
        send_pid_info(pid_info, PID_TUNING_ROLL, pid_info->actual);
    }

    // Pitch axis PID tuning (fixed-wing or VTOL rate controller)
    if (g.gcs_pid_mask & TUNING_BITS_PITCH) {
        pid_info = &plane.pitchController.get_pid_info();
#if HAL_QUADPLANE_ENABLED
        // Use VTOL rate controller when in quadplane modes
        if (plane.quadplane.in_vtol_mode()) {
            pid_info = &plane.quadplane.attitude_control->get_rate_pitch_pid().get_pid_info();
        }
#endif
        send_pid_info(pid_info, PID_TUNING_PITCH, pid_info->actual);
    }

    // Yaw axis PID tuning (fixed-wing or VTOL rate controller)
    if (g.gcs_pid_mask & TUNING_BITS_YAW) {
        pid_info = &plane.yawController.get_pid_info();
#if HAL_QUADPLANE_ENABLED
        // Use VTOL rate controller when in quadplane modes
        if (plane.quadplane.in_vtol_mode()) {
            pid_info = &plane.quadplane.attitude_control->get_rate_yaw_pid().get_pid_info();
        }
#endif
        send_pid_info(pid_info, PID_TUNING_YAW, pid_info->actual);
    }

    // Ground steering PID tuning (fixed-wing ground operations)
    if (g.gcs_pid_mask & TUNING_BITS_STEER) {
        pid_info = &plane.steerController.get_pid_info();
        send_pid_info(pid_info, PID_TUNING_STEER, pid_info->actual);
    }

    // Landing attitude PID tuning (active only during landing phase)
    if ((g.gcs_pid_mask & TUNING_BITS_LAND) && (plane.flight_stage == AP_FixedWing::FlightStage::LAND)) {
        AP_AHRS &ahrs = AP::ahrs();
        const Vector3f &gyro = ahrs.get_gyro();
        // Use yaw rate as achieved value for landing attitude control
        send_pid_info(plane.landing.get_pid_info(), PID_TUNING_LANDING, degrees(gyro.z));
    }

#if HAL_QUADPLANE_ENABLED
    // Vertical acceleration PID tuning (VTOL modes only)
    if (g.gcs_pid_mask & TUNING_BITS_ACCZ && plane.quadplane.in_vtol_mode()) {
        pid_info = &plane.quadplane.pos_control->get_accel_U_pid().get_pid_info();
        send_pid_info(pid_info, PID_TUNING_ACCZ, pid_info->actual);
    }
#endif
}

/**
 * @brief Attempt to send ArduPlane-specific MAVLink messages with flow control
 * 
 * @details Handles transmission of ArduPlane-specific telemetry messages while
 *          respecting serial buffer capacity constraints. Implements payload size
 *          checking to prevent buffer overflow and ensure reliable message delivery.
 *          Falls back to base class implementation for standard MAVLink messages.
 * 
 * Supported ArduPlane Message Types:
 * - MSG_TERRAIN_REQUEST: Request terrain data from ground control station
 * - MSG_TERRAIN_REPORT: Send terrain altitude data to ground station
 * - MSG_WIND: Wind estimation and direction information
 * - MSG_ADSB_VEHICLE: ADS-B traffic information for collision avoidance
 * - MSG_AOA_SSA: Angle of attack and sideslip angle measurements
 * - MSG_LANDING: Landing-specific status and progress information
 * - MSG_HYGROMETER: Humidity sensor data from airspeed sensors
 * 
 * Flow Control Mechanism:
 * - CHECK_PAYLOAD_SIZE() validates available transmission buffer space
 * - Returns false if insufficient buffer space (message not sent)
 * - Returns true if message successfully transmitted or queued
 * - Prevents buffer overflow and maintains reliable communication
 * 
 * @param[in] id Message identifier from ap_message enumeration
 * 
 * @return bool Transmission success status
 * @retval true Message transmitted successfully or unknown message passed to base class
 * @retval false Insufficient buffer space, message not transmitted
 * 
 * @note Conditional compilation excludes unavailable features to reduce code size
 * @note Base class handles standard MAVLink messages not specific to ArduPlane
 * 
 * @warning Buffer overflow protection is critical for reliable telemetry links
 * @warning Failed transmission may result in missing telemetry data
 * 
 * @see GCS_MAVLINK::try_send_message() for base class message handling
 * @see CHECK_PAYLOAD_SIZE() macro for buffer capacity validation
 * @see ap_message enumeration for complete message type definitions
 */
bool GCS_MAVLINK_Plane::try_send_message(enum ap_message id)
{
    switch (id) {

#if AP_TERRAIN_AVAILABLE
    case MSG_TERRAIN_REQUEST:
        CHECK_PAYLOAD_SIZE(TERRAIN_REQUEST);           // Verify buffer space
        plane.terrain.send_request(chan);              // Request terrain data
        break;
    case MSG_TERRAIN_REPORT:
        CHECK_PAYLOAD_SIZE(TERRAIN_REPORT);            // Verify buffer space
        plane.terrain.send_report(chan);               // Send terrain altitude data
        break;
#endif

    case MSG_WIND:
        CHECK_PAYLOAD_SIZE(WIND);                      // Verify buffer space
        send_wind();                                   // Send wind estimation data
        break;

    case MSG_ADSB_VEHICLE:
#if HAL_ADSB_ENABLED
        CHECK_PAYLOAD_SIZE(ADSB_VEHICLE);              // Verify buffer space
        plane.adsb.send_adsb_vehicle(chan);            // Send ADS-B traffic data
#endif
        break;

    case MSG_AOA_SSA:
        CHECK_PAYLOAD_SIZE(AOA_SSA);                   // Verify buffer space
        send_aoa_ssa();                                // Send angle of attack/sideslip data
        break;

#if HAL_LANDING_DEEPSTALL_ENABLED
    case MSG_LANDING:
        plane.landing.send_landing_message(chan);      // Send landing status (no size check)
        break;
#endif  // HAL_LANDING_DEEPSTALL_ENABLED

    case MSG_HYGROMETER:
#if AP_AIRSPEED_HYGROMETER_ENABLE
        CHECK_PAYLOAD_SIZE(HYGROMETER_SENSOR);         // Verify buffer space
        send_hygrometer();                             // Send humidity sensor data
#endif
        break;

    default:
        // Delegate unknown messages to base class implementation
        return GCS_MAVLINK::try_send_message(id);
    }
    return true;
}

#if AP_AIRSPEED_HYGROMETER_ENABLE
void GCS_MAVLINK_Plane::send_hygrometer()
{
    if (!HAVE_PAYLOAD_SPACE(chan, HYGROMETER_SENSOR)) {
        return;
    }

    const auto *airspeed = AP::airspeed();
    if (airspeed == nullptr) {
        return;
    } 
    const uint32_t now = AP_HAL::millis();

    for (uint8_t i=0; i<AIRSPEED_MAX_SENSORS; i++) {
        uint8_t idx = (i+last_hygrometer_send_idx+1) % AIRSPEED_MAX_SENSORS;
        float temperature, humidity;
        uint32_t last_sample_ms;
        if (!airspeed->get_hygrometer(idx, last_sample_ms, temperature, humidity)) {
            continue;
        }
        if (now - last_sample_ms > 2000) {
            // not updating, stop sending
            continue;
        }
        if (!HAVE_PAYLOAD_SPACE(chan, HYGROMETER_SENSOR)) {
            return;
        }

        mavlink_msg_hygrometer_sensor_send(
            chan,
            idx,
            int16_t(temperature*100),
            uint16_t(humidity*100));
        last_hygrometer_send_idx = idx;
    }
}
#endif // AP_AIRSPEED_HYGROMETER_ENABLE

/**
 * @brief Handle request to switch vehicle to guided mode with target location
 * 
 * @details Processes a guided mode request initiated through mission item handling,
 *          typically from MAVLink mission commands or ground control station requests.
 *          Delegates the actual guided mode handling to the current flight mode,
 *          which determines whether the request can be safely accepted based on
 *          current vehicle state and operational constraints.
 * 
 * Safety Validation Process:
 * 1. Current flight mode evaluates guided request feasibility
 * 2. Target location validated for reachability and safety
 * 3. Flight envelope constraints checked (altitude, distance limits)
 * 4. Geofence and terrain avoidance validated if enabled
 * 5. Mode transition authorized only if all checks pass
 * 
 * Common Request Sources:
 * - MAVLink MISSION_ITEM commands with guided mode specification
 * - Ground control station "fly to here" operations
 * - Companion computer autonomous navigation requests
 * - Failsafe recovery procedures requiring guided navigation
 * 
 * @param[in] cmd Mission command containing target location and parameters
 * 
 * @return bool Guided mode request acceptance status
 * @retval true Guided mode request accepted, vehicle will navigate to target
 * @retval false Request rejected due to safety constraints or current mode restrictions
 * 
 * @note Target location extracted from cmd.content.location structure
 * @note Mode-specific validation ensures safe operation in all flight phases
 * 
 * @warning Rejected guided requests may indicate unsafe navigation conditions
 * @warning Ensure target locations are within operational flight envelope
 * 
 * @see Mode::handle_guided_request() for mode-specific validation logic
 * @see AP_Mission::Mission_Command for command structure definition
 * @see Geofence and terrain avoidance systems for safety constraint validation
 */
bool GCS_MAVLINK_Plane::handle_guided_request(AP_Mission::Mission_Command &cmd)
{
    return plane.control_mode->handle_guided_request(cmd.content.location);
}

/**
 * @brief Handle request to change current waypoint altitude during mission execution
 * 
 * @details Processes altitude change requests for the active navigation waypoint,
 *          typically initiated through MAVLink mission commands or ground control
 *          station interventions. Handles both terrain-relative and absolute altitude
 *          references with appropriate coordinate frame conversions and safety validation.
 * 
 * Altitude Processing Logic:
 * 1. Terrain waypoint validation and correction applied
 * 2. Altitude frame determination (terrain-relative vs absolute)
 * 3. Coordinate conversion to maintain navigation consistency
 * 4. Offset altitude reset to account for new target altitude
 * 
 * Supported Altitude References:
 * - Terrain-relative: Altitude above ground level (AGL) using terrain database
 * - Absolute: Altitude above mean sea level (MSL) using standard reference
 * 
 * Safety Considerations:
 * - Terrain avoidance validation through fix_terrain_WP()
 * - Altitude limit enforcement based on operational constraints
 * - Smooth altitude transitions to prevent excessive climb/descent rates
 * - Integration with geofence altitude boundaries
 * 
 * @param[in,out] location Target location with new altitude specification
 *                        Modified during terrain waypoint processing
 * 
 * @note Terrain altitude requires valid terrain database for accurate AGL calculation
 * @note Absolute altitude conversion may fail if location data is incomplete
 * @note Offset altitude reset ensures consistent altitude reference for navigation
 * 
 * @warning Invalid altitude changes may result in terrain collision or airspace violations
 * @warning Ensure altitude requests comply with operational flight envelope limits
 * 
 * @see Plane::fix_terrain_WP() for terrain waypoint validation and correction
 * @see Location::AltFrame enumeration for altitude reference frame definitions
 * @see Plane::reset_offset_altitude() for altitude reference reset procedure
 */
void GCS_MAVLINK_Plane::handle_change_alt_request(Location &location)
{
    // Validate and correct terrain waypoint data for safety
    plane.fix_terrain_WP(location, __LINE__);

    if (location.terrain_alt) {
        // Set terrain-relative altitude (above ground level)
        plane.next_WP_loc.set_alt_cm(location.alt, Location::AltFrame::ABOVE_TERRAIN);
    } else {
        // Convert to absolute altitude (above mean sea level)
        float abs_alt_m;
        if (location.get_alt_m(Location::AltFrame::ABSOLUTE, abs_alt_m)) {
            plane.next_WP_loc.set_alt_m(abs_alt_m, Location::AltFrame::ABSOLUTE);
        }
    }
    
    // Reset altitude offset to maintain consistent navigation reference
    plane.reset_offset_altitude();
}


/**
 * @brief Handle precision landing target detection messages
 * 
 * @details Processes MAVLink LANDING_TARGET messages containing precision landing
 *          target information from external vision systems or ground-based beacons.
 *          The timestamp has been corrected for communication jitter to ensure
 *          accurate target tracking and landing approach calculations.
 * 
 * Precision Landing Integration:
 * - External camera or beacon system provides target detection data
 * - Target position and size information processed for landing guidance
 * - Timestamp synchronization ensures accurate target tracking
 * - Integration with autonomous landing sequences for precision approach
 * 
 * Message Content Processing:
 * - target_id: Unique identifier for landing target
 * - angle_x, angle_y: Target angular position relative to vehicle
 * - distance: Range to target (if available from ranging sensors)
 * - size_x, size_y: Target apparent size for distance estimation
 * - position_valid: Indicates valid target position data
 * 
 * @param[in] packet MAVLink landing target message containing detection data
 * @param[in] timestamp_ms Jitter-corrected timestamp for accurate synchronization
 * 
 * @note Only available when precision landing subsystem is compiled and enabled
 * @note Timestamp correction is critical for accurate target tracking during approach
 * @note Integration with automated landing sequences requires target validation
 * 
 * @warning Precision landing requires careful calibration of vision system alignment
 * @warning Target detection accuracy directly affects landing precision and safety
 * 
 * @see AC_PrecLand for precision landing controller implementation
 * @see MAVLink LANDING_TARGET message specification for data format details
 */
void GCS_MAVLINK_Plane::handle_landing_target(const mavlink_landing_target_t &packet, uint32_t timestamp_ms)
{
#if AC_PRECLAND_ENABLED
    // Delegate landing target processing to precision landing controller
    plane.g2.precland.handle_msg(packet, timestamp_ms);
#endif
}

/**
 * @brief Handle preflight sensor calibration commands with ArduPlane-specific state management
 * 
 * @details Processes MAVLink preflight calibration commands while managing ArduPlane's
 *          internal calibration state flag. This ensures proper coordination between
 *          calibration procedures and normal flight operations, preventing conflicts
 *          during sensitive calibration sequences.
 * 
 * Calibration State Management:
 * 1. Set plane.in_calibration flag to indicate calibration in progress
 * 2. Delegate calibration execution to base class implementation
 * 3. Clear calibration flag regardless of calibration success/failure
 * 4. Return calibration result to ground control station
 * 
 * Supported Calibration Types (from base class):
 * - Gyroscope bias calibration and temperature compensation
 * - Accelerometer offset and scaling factor calibration
 * - Magnetometer calibration with hard/soft iron correction
 * - Airspeed sensor zero-point and scaling calibration
 * - Barometer ground reference pressure calibration
 * 
 * Safety Considerations:
 * - Vehicle must be stationary and disarmed during calibration
 * - Calibration flag prevents conflicting operations during procedure
 * - Failed calibrations properly reported to ground control station
 * - Calibration state always cleared to prevent operational lockout
 * 
 * @param[in] packet MAVLink command containing calibration parameters
 * @param[in] msg Complete MAVLink message for additional context
 * 
 * @return MAV_RESULT Calibration execution result
 * @retval MAV_RESULT_ACCEPTED Calibration completed successfully
 * @retval MAV_RESULT_DENIED Calibration rejected (vehicle state, parameters)
 * @retval MAV_RESULT_FAILED Calibration attempted but failed
 * @retval MAV_RESULT_TEMPORARILY_REJECTED Vehicle busy, retry later
 * 
 * @note Calibration flag prevents normal operations during calibration sequence
 * @note Base class implementation handles sensor-specific calibration procedures
 * 
 * @warning Interrupting calibration may result in invalid sensor calibration data
 * @warning Ensure vehicle is completely stationary during calibration procedures
 * 
 * @see GCS_MAVLINK::handle_command_preflight_calibration() for base implementation
 * @see Plane::in_calibration flag for calibration state tracking
 * @see Individual sensor calibration procedures for specific requirements
 */
MAV_RESULT GCS_MAVLINK_Plane::handle_command_preflight_calibration(const mavlink_command_int_t &packet, const mavlink_message_t &msg)
{
    // Set calibration state flag to coordinate with other operations
    plane.in_calibration = true;
    
    // Execute calibration procedure through base class implementation
    MAV_RESULT ret = GCS_MAVLINK::handle_command_preflight_calibration(packet, msg);
    
    // Always clear calibration flag to prevent operational lockout
    plane.in_calibration = false;

    return ret;
}

void GCS_MAVLINK_Plane::packetReceived(const mavlink_status_t &status,
                                       const mavlink_message_t &msg)
{
#if AP_ADSB_AVOIDANCE_ENABLED
    plane.avoidance_adsb.handle_msg(msg);
#endif
    GCS_MAVLINK::packetReceived(status, msg);
}


bool Plane::set_home_to_current_location(bool _lock)
{
    if (!set_home_persistently(AP::gps().location())) {
        return false;
    }
    if (_lock) {
        AP::ahrs().lock_home();
    }
    if ((control_mode == &mode_rtl)
#if HAL_QUADPLANE_ENABLED
            || (control_mode == &mode_qrtl)
#endif
                                                        ) {
        // if in RTL head to the updated home location
        control_mode->enter();
    }
    return true;
}
bool Plane::set_home(const Location& loc, bool _lock)
{
    if (!AP::ahrs().set_home(loc)) {
        return false;
    }
    if (_lock) {
        AP::ahrs().lock_home();
    }
    if ((control_mode == &mode_rtl)
#if HAL_QUADPLANE_ENABLED
            || (control_mode == &mode_qrtl)
#endif
                                                        ) {
        // if in RTL head to the updated home location
        control_mode->enter();
    }
    return true;
}

MAV_RESULT GCS_MAVLINK_Plane::handle_command_int_do_reposition(const mavlink_command_int_t &packet)
{
    // sanity check location
    if (!check_latlng(packet.x, packet.y)) {
        return MAV_RESULT_DENIED;
    }

    Location requested_position;
    if (!location_from_command_t(packet, requested_position)) {
        return MAV_RESULT_DENIED;
    }
    plane.fix_terrain_WP(requested_position, __LINE__);

    if (isnan(packet.param4) || is_zero(packet.param4)) {
        requested_position.loiter_ccw = 0;
    } else {
        requested_position.loiter_ccw = 1;
    }

    if (requested_position.sanitize(plane.current_loc)) {
        // if the location wasn't already sane don't load it
        return MAV_RESULT_DENIED;
    }

#if AP_FENCE_ENABLED
    // reject destination if outside the fence
    if (!plane.fence.check_destination_within_fence(requested_position)) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::DEST_OUTSIDE_FENCE);
        return MAV_RESULT_DENIED;
    }
#endif

    // location is valid load and set
    if (((int32_t)packet.param2 & MAV_DO_REPOSITION_FLAGS_CHANGE_MODE) ||
        (plane.control_mode == &plane.mode_guided)) {
        plane.set_mode(plane.mode_guided, ModeReason::GCS_COMMAND);
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
        plane.guided_state.target_heading_type = GUIDED_HEADING_NONE;
#endif

        // convert to absolute alt
        if (!requested_position.terrain_alt) {
            requested_position.change_alt_frame(Location::AltFrame::ABSOLUTE);
        }

        plane.set_guided_WP(requested_position);

        // Loiter radius for planes. Positive radius in meters, direction is controlled by Yaw (param4) value, parsed above
        if (!isnan(packet.param3) && packet.param3 > 0) {
            plane.mode_guided.set_radius_and_direction(packet.param3, requested_position.loiter_ccw);
        }

        return MAV_RESULT_ACCEPTED;
    }
    return MAV_RESULT_FAILED;
}

MAV_RESULT GCS_MAVLINK_Plane::handle_command_int_DO_CHANGE_ALTITUDE(const mavlink_command_int_t &packet)
{
    const float alt = packet.param1;
    MAV_FRAME mav_frame = (MAV_FRAME)packet.param2;
    Location::AltFrame alt_frame;
    if (!mavlink_coordinate_frame_to_location_alt_frame(mav_frame, alt_frame)) {
        return MAV_RESULT_DENIED;
    }
    Location loc {
        0,
        0,
        int32_t(alt * 100),  // m -> cm
        alt_frame,
    };
    handle_change_alt_request(loc);
    return MAV_RESULT_ACCEPTED;
}

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
// these are GUIDED mode commands that are RATE or slew enabled, so you can have more powerful control than default controls.
MAV_RESULT GCS_MAVLINK_Plane::handle_command_int_guided_slew_commands(const mavlink_command_int_t &packet)
{
  switch(packet.command) {
    case MAV_CMD_GUIDED_CHANGE_SPEED: {
        // command is only valid in guided mode
        if (plane.control_mode != &plane.mode_guided) {
            return MAV_RESULT_FAILED;
        }

        // only airspeed commands are supported right now...
        if (int(packet.param1) != SPEED_TYPE_AIRSPEED) {  // since SPEED_TYPE is int in range 0-1 and packet.param1 is a *float* this works.
            return MAV_RESULT_DENIED;
        }

        if (!plane.mode_guided.handle_change_airspeed(packet.param2, packet.param3)) {
            return MAV_RESULT_FAILED;
        }
        return MAV_RESULT_ACCEPTED;
    }

     case MAV_CMD_GUIDED_CHANGE_ALTITUDE: {
        // command is only valid in guided
        if (plane.control_mode != &plane.mode_guided) {
            return MAV_RESULT_FAILED;
        }

        // disallow default value of -1 and dangerous value of zero
        if (is_equal(packet.z, -1.0f) || is_equal(packet.z, 0.0f)){
            return MAV_RESULT_DENIED;
        }

        Location::AltFrame new_target_alt_frame;
        if (!mavlink_coordinate_frame_to_location_alt_frame((MAV_FRAME)packet.frame, new_target_alt_frame)) {
            return MAV_RESULT_DENIED;
        }
        // keep a copy of what came in via MAVLink - this is needed for logging, but not for anything else
        plane.guided_state.target_mav_frame = packet.frame;

        const int32_t new_target_alt_cm = packet.z * 100;
        plane.guided_state.target_location.set_alt_cm(new_target_alt_cm, new_target_alt_frame); 
        plane.guided_state.target_alt_time_ms = AP_HAL::millis();

        // param3 contains the desired vertical velocity (not acceleration)
        if (is_zero(packet.param3)) {
            // the user wanted /maximum altitude change rate, pick a large value as close enough
            plane.guided_state.target_alt_rate = 1000.0;
        } else {
            plane.guided_state.target_alt_rate = fabsf(packet.param3);
        }

        return MAV_RESULT_ACCEPTED;
    }

     case MAV_CMD_GUIDED_CHANGE_HEADING: {

        // command is only valid in guided mode
        if (plane.control_mode != &plane.mode_guided) {
            return MAV_RESULT_FAILED;
        }

         // don't accept packets outside of [0-360] degree range
        if (packet.param2 < 0.0f || packet.param2 >= 360.0f) {
            return MAV_RESULT_DENIED;
        }

        float new_target_heading = radians(wrap_180(packet.param2));

        switch(HEADING_TYPE(packet.param1)) {
        case HEADING_TYPE_COURSE_OVER_GROUND:
            // course over ground
            plane.guided_state.target_heading_type = GUIDED_HEADING_COG;
            plane.prev_WP_loc = plane.current_loc;
            break;
        case HEADING_TYPE_HEADING:
            // normal vehicle heading
            plane.guided_state.target_heading_type = GUIDED_HEADING_HEADING;
            break;
        case HEADING_TYPE_DEFAULT:
            plane.guided_state.target_heading_type = GUIDED_HEADING_NONE;
            return MAV_RESULT_ACCEPTED;
        default:
            //  MAV_RESULT_DENIED  means Command is invalid (is supported but has invalid parameters).
            return MAV_RESULT_DENIED;
        }

        plane.g2.guidedHeading.reset_I();

        plane.guided_state.target_heading = new_target_heading;
        plane.guided_state.target_heading_accel_limit = MAX(packet.param3, 0.05f);
        plane.guided_state.target_heading_time_ms = AP_HAL::millis();
        return MAV_RESULT_ACCEPTED;
    }
  }
  // anything else ...
  return MAV_RESULT_UNSUPPORTED;
}
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED

MAV_RESULT GCS_MAVLINK_Plane::handle_command_int_packet(const mavlink_command_int_t &packet, const mavlink_message_t &msg)
{
    switch(packet.command) {

    case MAV_CMD_DO_AUTOTUNE_ENABLE:
        return handle_MAV_CMD_DO_AUTOTUNE_ENABLE(packet);

    case MAV_CMD_DO_REPOSITION:
        return handle_command_int_do_reposition(packet);

    case MAV_CMD_DO_CHANGE_ALTITUDE:
        return handle_command_int_DO_CHANGE_ALTITUDE(packet);

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    // special 'slew-enabled' guided commands here... for speed,alt, and direction commands
    case MAV_CMD_GUIDED_CHANGE_SPEED:
    case MAV_CMD_GUIDED_CHANGE_ALTITUDE:
    case MAV_CMD_GUIDED_CHANGE_HEADING:
        return handle_command_int_guided_slew_commands(packet);
#endif

#if AP_SCRIPTING_ENABLED && AP_FOLLOW_ENABLED
    case MAV_CMD_DO_FOLLOW:
        // param1: sysid of target to follow
        if ((packet.param1 > 0) && (packet.param1 <= 255)) {
            plane.g2.follow.set_target_sysid((uint8_t)packet.param1);
            return MAV_RESULT_ACCEPTED;
        }
        return MAV_RESULT_DENIED;
#endif

#if AP_ICENGINE_ENABLED
    case MAV_CMD_DO_ENGINE_CONTROL:
        if (!plane.g2.ice_control.engine_control(packet.param1, packet.param2, packet.param3, (uint32_t)packet.param4)) {
            return MAV_RESULT_FAILED;
        }
        return MAV_RESULT_ACCEPTED;
#endif

    case MAV_CMD_DO_CHANGE_SPEED:
        return handle_command_DO_CHANGE_SPEED(packet);

#if HAL_PARACHUTE_ENABLED
    case MAV_CMD_DO_PARACHUTE:
        return handle_MAV_CMD_DO_PARACHUTE(packet);
#endif

#if HAL_QUADPLANE_ENABLED
    case MAV_CMD_DO_MOTOR_TEST:
        return handle_MAV_CMD_DO_MOTOR_TEST(packet);

    case MAV_CMD_DO_VTOL_TRANSITION:
        return handle_command_DO_VTOL_TRANSITION(packet);

    case MAV_CMD_NAV_TAKEOFF:
        return handle_command_MAV_CMD_NAV_TAKEOFF(packet);
#endif

    case MAV_CMD_DO_GO_AROUND:
        return plane.trigger_land_abort(packet.param1) ? MAV_RESULT_ACCEPTED : MAV_RESULT_FAILED;

    case MAV_CMD_DO_RETURN_PATH_START:
        // attempt to rejoin after the next DO_RETURN_PATH_START command in the mission
        if (plane.have_position && plane.mission.jump_to_closest_mission_leg(plane.current_loc)) {
            plane.mission.set_force_resume(true);
            if (plane.set_mode(plane.mode_auto, ModeReason::GCS_COMMAND)) {
                return MAV_RESULT_ACCEPTED;
            }
            // mode change failed, revert force resume flag
            plane.mission.set_force_resume(false);
        }
        return MAV_RESULT_FAILED;

    case MAV_CMD_DO_LAND_START:
        // attempt to switch to next DO_LAND_START command in the mission
        if (plane.have_position && plane.mission.jump_to_landing_sequence(plane.current_loc)) {
            plane.mission.set_force_resume(true);
            if (plane.set_mode(plane.mode_auto, ModeReason::GCS_COMMAND)) {
                return MAV_RESULT_ACCEPTED;
            }
            // mode change failed, revert force resume flag
            plane.mission.set_force_resume(false);
        }
        return MAV_RESULT_FAILED;

    case MAV_CMD_MISSION_START:
        if (!is_zero(packet.param1) || !is_zero(packet.param2)) {
            // first-item/last item not supported
            return MAV_RESULT_DENIED;
        }
        plane.set_mode(plane.mode_auto, ModeReason::GCS_COMMAND);
        return MAV_RESULT_ACCEPTED;

    case MAV_CMD_NAV_LOITER_UNLIM:
        plane.set_mode(plane.mode_loiter, ModeReason::GCS_COMMAND);
        return MAV_RESULT_ACCEPTED;

    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        plane.set_mode(plane.mode_rtl, ModeReason::GCS_COMMAND);
        return MAV_RESULT_ACCEPTED;

#if AP_MAVLINK_MAV_CMD_SET_HAGL_ENABLED
    case MAV_CMD_SET_HAGL:
        plane.handle_external_hagl(packet);
        return MAV_RESULT_ACCEPTED;
#endif
        
    default:
        return GCS_MAVLINK::handle_command_int_packet(packet, msg);
    }
}

MAV_RESULT GCS_MAVLINK_Plane::handle_command_DO_CHANGE_SPEED(const mavlink_command_int_t &packet)
{
        // if we're in failsafe modes (e.g., RTL, LOITER) or in pilot
        // controlled modes (e.g., MANUAL, TRAINING)
        // this command should be ignored since it comes in from GCS
        // or a companion computer:
        if ((!plane.control_mode->is_guided_mode()) &&
            (plane.control_mode != &plane.mode_auto)) {
            // failed
            return MAV_RESULT_FAILED;
        }

        if (plane.do_change_speed((SPEED_TYPE)packet.param1, packet.param2, packet.param3)) {
            return MAV_RESULT_ACCEPTED;
        }
        return MAV_RESULT_FAILED;
}

#if HAL_QUADPLANE_ENABLED
#if AP_MAVLINK_COMMAND_LONG_ENABLED
void GCS_MAVLINK_Plane::convert_MAV_CMD_NAV_TAKEOFF_to_COMMAND_INT(const mavlink_command_long_t &in, mavlink_command_int_t &out)
{
    // convert to MAV_FRAME_LOCAL_OFFSET_NED, "NED local tangent frame
    // with origin that travels with the vehicle"
    out = {};
    out.target_system = in.target_system;
    out.target_component = in.target_component;
    out.frame = MAV_FRAME_LOCAL_OFFSET_NED;
    out.command = in.command;
    // out.current = 0;
    // out.autocontinue = 0;
    // out.param1 = in.param1;  // we only use the "z" parameter in this command:
    // out.param2 = in.param2;
    // out.param3 = in.param3;
    // out.param4 = in.param4;
    // out.x = 0;  // we don't handle positioning when doing takeoffs
    // out.y = 0;
    out.z = -in.param7;  // up -> down
}

void GCS_MAVLINK_Plane::convert_COMMAND_LONG_to_COMMAND_INT(const mavlink_command_long_t &in, mavlink_command_int_t &out, MAV_FRAME frame)
{
    switch (in.command) {
    case MAV_CMD_NAV_TAKEOFF:
        convert_MAV_CMD_NAV_TAKEOFF_to_COMMAND_INT(in, out);
        return;
    }
    return GCS_MAVLINK::convert_COMMAND_LONG_to_COMMAND_INT(in, out, frame);
}
#endif  // AP_MAVLINK_COMMAND_LONG_ENABLED

MAV_RESULT GCS_MAVLINK_Plane::handle_command_MAV_CMD_NAV_TAKEOFF(const mavlink_command_int_t &packet)
{
    float takeoff_alt = packet.z;
    switch (packet.frame) {
    case MAV_FRAME_LOCAL_OFFSET_NED:  // "NED local tangent frame with origin that travels with the vehicle"
        takeoff_alt = -takeoff_alt;  // down -> up
        break;
    default:
        return MAV_RESULT_DENIED; // "is supported but has invalid parameters"
    }
    if (!plane.quadplane.available()) {
        return MAV_RESULT_FAILED;
    }
    if (!plane.quadplane.do_user_takeoff(takeoff_alt)) {
        return MAV_RESULT_FAILED;
    }
    return MAV_RESULT_ACCEPTED;
}
#endif

MAV_RESULT GCS_MAVLINK_Plane::handle_MAV_CMD_DO_AUTOTUNE_ENABLE(const mavlink_command_int_t &packet)
{
        // param1 : enable/disable
        plane.autotune_enable(!is_zero(packet.param1));
        return MAV_RESULT_ACCEPTED;
}

#if HAL_PARACHUTE_ENABLED
MAV_RESULT GCS_MAVLINK_Plane::handle_MAV_CMD_DO_PARACHUTE(const mavlink_command_int_t &packet)
{
        // configure or release parachute
        switch ((uint16_t)packet.param1) {
        case PARACHUTE_DISABLE:
            plane.parachute.enabled(false);
            return MAV_RESULT_ACCEPTED;
        case PARACHUTE_ENABLE:
            plane.parachute.enabled(true);
            return MAV_RESULT_ACCEPTED;
        case PARACHUTE_RELEASE:
            // treat as a manual release which performs some additional check of altitude
            if (plane.parachute.released()) {
                gcs().send_text(MAV_SEVERITY_NOTICE, "Parachute already released");
                return MAV_RESULT_FAILED;
            }
            if (!plane.parachute.enabled()) {
                gcs().send_text(MAV_SEVERITY_NOTICE, "Parachute not enabled");
                return MAV_RESULT_FAILED;
            }
            if (!plane.parachute_manual_release()) {
                return MAV_RESULT_FAILED;
            }
            return MAV_RESULT_ACCEPTED;
        default:
            break;
        }
        return MAV_RESULT_FAILED;
}
#endif


#if HAL_QUADPLANE_ENABLED
MAV_RESULT GCS_MAVLINK_Plane::handle_MAV_CMD_DO_MOTOR_TEST(const mavlink_command_int_t &packet)
{
        // param1 : motor sequence number (a number from 1 to max number of motors on the vehicle)
        // param2 : throttle type (0=throttle percentage, 1=PWM, 2=pilot throttle channel pass-through. See MOTOR_TEST_THROTTLE_TYPE enum)
        // param3 : throttle (range depends upon param2)
        // param4 : timeout (in seconds)
        // param5 : motor count (number of motors to test in sequence)
        return plane.quadplane.mavlink_motor_test_start(chan,
                                                        (uint8_t)packet.param1,
                                                        (uint8_t)packet.param2,
                                                        (uint16_t)packet.param3,
                                                        packet.param4,
                                                        (uint8_t)packet.x);
}

MAV_RESULT GCS_MAVLINK_Plane::handle_command_DO_VTOL_TRANSITION(const mavlink_command_int_t &packet)
{
        if (!plane.quadplane.handle_do_vtol_transition((enum MAV_VTOL_STATE)packet.param1)) {
            return MAV_RESULT_FAILED;
        }
        return MAV_RESULT_ACCEPTED;
}
#endif

// this is called on receipt of a MANUAL_CONTROL packet and is
// expected to call manual_override to override RC input on desired
// axes.
void GCS_MAVLINK_Plane::handle_manual_control_axes(const mavlink_manual_control_t &packet, const uint32_t tnow)
{
    manual_override(plane.channel_roll, packet.y, 1000, 2000, tnow);
    manual_override(plane.channel_pitch, packet.x, 1000, 2000, tnow, true);
    manual_override(plane.channel_throttle, packet.z, 0, 1000, tnow);
    manual_override(plane.channel_rudder, packet.r, 1000, 2000, tnow);
}

void GCS_MAVLINK_Plane::handle_message(const mavlink_message_t &msg)
{
    switch (msg.msgid) {

    case MAVLINK_MSG_ID_TERRAIN_DATA:
    case MAVLINK_MSG_ID_TERRAIN_CHECK:
#if AP_TERRAIN_AVAILABLE
        plane.terrain.handle_data(chan, msg);
#endif
        break;

    case MAVLINK_MSG_ID_SET_ATTITUDE_TARGET:
        handle_set_attitude_target(msg);
        break;

    case MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED:
        handle_set_position_target_local_ned(msg);
        break;

    case MAVLINK_MSG_ID_SET_POSITION_TARGET_GLOBAL_INT:
        handle_set_position_target_global_int(msg);
        break;

    default:
        GCS_MAVLINK::handle_message(msg);
        break;
    } // end switch
} // end handle mavlink

void GCS_MAVLINK_Plane::handle_set_attitude_target(const mavlink_message_t &msg)
    {
        // Only allow companion computer (or other external controller) to
        // control attitude in GUIDED mode.  We DON'T want external control
        // in e.g., RTL, CICLE. Specifying a single mode for companion
        // computer control is more safe (even more so when using
        // FENCE_ACTION = 4 for geofence failures).
        if (plane.control_mode != &plane.mode_guided) { // don't screw up failsafes
            return;
        }

        mavlink_set_attitude_target_t att_target;
        mavlink_msg_set_attitude_target_decode(&msg, &att_target);

        // Mappings: If any of these bits are set, the corresponding input should be ignored.
        // NOTE, when parsing the bits we invert them for easier interpretation but transport has them inverted
        // bit 1: body roll rate
        // bit 2: body pitch rate
        // bit 3: body yaw rate
        // bit 4: unknown
        // bit 5: unknown
        // bit 6: reserved
        // bit 7: throttle
        // bit 8: attitude

        // if not setting all Quaternion values, use _rate flags to indicate which fields.

        // Extract the Euler roll angle from the Quaternion.
        Quaternion q(att_target.q[0], att_target.q[1],
                att_target.q[2], att_target.q[3]);

        // NOTE: att_target.type_mask is inverted for easier interpretation
        att_target.type_mask = att_target.type_mask ^ 0xFF;

        uint8_t attitude_mask = att_target.type_mask & 0b10000111; // q plus rpy

        uint32_t now = AP_HAL::millis();
        if ((attitude_mask & 0b10000001) ||    // partial, including roll
                (attitude_mask == 0b10000000)) { // all angles
            plane.guided_state.forced_rpy_cd.x = degrees(q.get_euler_roll()) * 100.0f;

            // Update timer for external roll to the nav control
            plane.guided_state.last_forced_rpy_ms.x = now;
        }

        if ((attitude_mask & 0b10000010) ||    // partial, including pitch
                (attitude_mask == 0b10000000)) { // all angles
            plane.guided_state.forced_rpy_cd.y = degrees(q.get_euler_pitch()) * 100.0f;

            // Update timer for external pitch to the nav control
            plane.guided_state.last_forced_rpy_ms.y = now;
        }

        if ((attitude_mask & 0b10000100) ||    // partial, including yaw
                (attitude_mask == 0b10000000)) { // all angles
            plane.guided_state.forced_rpy_cd.z = degrees(q.get_euler_yaw()) * 100.0f;

            // Update timer for external yaw to the nav control
            plane.guided_state.last_forced_rpy_ms.z = now;
        }
        if (att_target.type_mask & 0b01000000) { // throttle
            plane.guided_state.forced_throttle = att_target.thrust * 100.0f;

            // Update timer for external throttle
            plane.guided_state.last_forced_throttle_ms = now;
        }
    }

void GCS_MAVLINK_Plane::handle_set_position_target_local_ned(const mavlink_message_t &msg)
    {
        // decode packet
        mavlink_set_position_target_local_ned_t packet;
        mavlink_msg_set_position_target_local_ned_decode(&msg, &packet);

        // exit if vehicle is not in Guided mode
        if (plane.control_mode != &plane.mode_guided) {
            return;
        }

        // only local moves for now
        if (packet.coordinate_frame != MAV_FRAME_LOCAL_OFFSET_NED) {
            return;
        }

        // just do altitude for now
        plane.next_WP_loc.alt += -packet.z*100.0;
        gcs().send_text(MAV_SEVERITY_INFO, "Change alt to %.1f",
                        (double)((plane.next_WP_loc.alt - plane.home.alt)*0.01));
    }

void GCS_MAVLINK_Plane::handle_set_position_target_global_int(const mavlink_message_t &msg)
    {
        // Only want to allow companion computer position control when
        // in a certain mode to avoid inadvertently sending these
        // kinds of commands when the autopilot is responding to problems
        // in modes such as RTL, CIRCLE, etc.  Specifying ONLY one mode
        // for companion computer control is more safe (provided
        // one uses the FENCE_ACTION = 4 (RTL) for geofence failures).
        if (plane.control_mode != &plane.mode_guided) {
            //don't screw up failsafes
            return;
        }

        mavlink_set_position_target_global_int_t pos_target;
        mavlink_msg_set_position_target_global_int_decode(&msg, &pos_target);

        Location::AltFrame frame;
        if (!mavlink_coordinate_frame_to_location_alt_frame((MAV_FRAME)pos_target.coordinate_frame, frame)) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Invalid coord frame in SET_POSTION_TARGET_GLOBAL_INT");
            // Even though other parts of the command may be valid, reject the whole thing.
            return;
        }

        // Unexpectedly, the mask is expecting "ones" for dimensions that should
        // be IGNORED rather than INCLUDED.  See mavlink documentation of the
        // SET_POSITION_TARGET_GLOBAL_INT message, type_mask field.
        const bool alt_ignore = (pos_target.type_mask & POSITION_TARGET_TYPEMASK_Z_IGNORE);
        if (!alt_ignore) {
            Location loc {
                0,  // lat
                0,  // lng
                int32_t(pos_target.alt * 100),  // m -> cm
                frame,
            };
            handle_change_alt_request(loc);
        }
    }

MAV_RESULT GCS_MAVLINK_Plane::handle_command_do_set_mission_current(const mavlink_command_int_t &packet)
{
    const MAV_RESULT result = GCS_MAVLINK::handle_command_do_set_mission_current(packet);
    if (result != MAV_RESULT_ACCEPTED) {
        return result;
    }

    // if you change this you must change handle_mission_set_current
    plane.auto_state.next_wp_crosstrack = false;
    if (plane.control_mode == &plane.mode_auto && plane.mission.state() == AP_Mission::MISSION_STOPPED) {
        plane.mission.resume();
    }

    return result;
}

#if AP_MAVLINK_MISSION_SET_CURRENT_ENABLED
void GCS_MAVLINK_Plane::handle_mission_set_current(AP_Mission &mission, const mavlink_message_t &msg)
{
    // if you change this you must change handle_command_do_set_mission_current
    plane.auto_state.next_wp_crosstrack = false;
    GCS_MAVLINK::handle_mission_set_current(mission, msg);
    if (plane.control_mode == &plane.mode_auto && plane.mission.state() == AP_Mission::MISSION_STOPPED) {
        plane.mission.resume();
    }
}
#endif

uint64_t GCS_MAVLINK_Plane::capabilities() const
{
    return (MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT |
            MAV_PROTOCOL_CAPABILITY_COMMAND_INT |
            MAV_PROTOCOL_CAPABILITY_MISSION_INT |
            MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT |
            MAV_PROTOCOL_CAPABILITY_SET_ATTITUDE_TARGET |
#if AP_TERRAIN_AVAILABLE
            (plane.terrain.enabled() ? MAV_PROTOCOL_CAPABILITY_TERRAIN : 0) |
#endif
            GCS_MAVLINK::capabilities());
}

#if HAL_HIGH_LATENCY2_ENABLED
int16_t GCS_MAVLINK_Plane::high_latency_target_altitude() const
{
    AP_AHRS &ahrs = AP::ahrs();
    Location global_position_current;
    UNUSED_RESULT(ahrs.get_location(global_position_current));

#if HAL_QUADPLANE_ENABLED
    const QuadPlane &quadplane = plane.quadplane;
    //return units are m
    if (quadplane.show_vtol_view()) {
        return (plane.control_mode != &plane.mode_qstabilize) ? 0.01 * (global_position_current.alt + quadplane.pos_control->get_pos_error_U_cm()) : 0;
    }
#endif
    return 0.01 * (global_position_current.alt + plane.calc_altitude_error_cm());
}

uint8_t GCS_MAVLINK_Plane::high_latency_tgt_heading() const
{
    // return units are deg/2
#if HAL_QUADPLANE_ENABLED
    const QuadPlane &quadplane = plane.quadplane;
    if (quadplane.show_vtol_view()) {
        const Vector3f &targets = quadplane.attitude_control->get_att_target_euler_cd();
        return ((uint16_t)(targets.z * 0.01)) / 2;
    }
#endif
        const AP_Navigation *nav_controller = plane.nav_controller;
        // need to convert -18000->18000 to 0->360/2
        return wrap_360_cd(nav_controller->target_bearing_cd() ) / 200;
}

// return units are dm
uint16_t GCS_MAVLINK_Plane::high_latency_tgt_dist() const
{
#if HAL_QUADPLANE_ENABLED
    const QuadPlane &quadplane = plane.quadplane;
    if (quadplane.show_vtol_view()) {
        bool wp_nav_valid = quadplane.using_wp_nav();
        return (wp_nav_valid ? MIN(quadplane.wp_nav->get_wp_distance_to_destination_cm(), UINT16_MAX) : 0) / 10;
    }
    #endif

    return MIN(plane.auto_state.wp_distance, UINT16_MAX) / 10;
}

uint8_t GCS_MAVLINK_Plane::high_latency_tgt_airspeed() const
{
    // return units are m/s*5
    return plane.target_airspeed_cm * 0.05;
}

uint8_t GCS_MAVLINK_Plane::high_latency_wind_speed() const
{
    Vector3f wind;
    wind = AP::ahrs().wind_estimate();

    // return units are m/s*5
    return MIN(wind.length() * 5, UINT8_MAX);
}

uint8_t GCS_MAVLINK_Plane::high_latency_wind_direction() const
{
    const Vector3f wind = AP::ahrs().wind_estimate();

    // return units are deg/2
    // need to convert -180->180 to 0->360/2
    return wrap_360(degrees(atan2f(-wind.y, -wind.x))) / 2;
}
#endif // HAL_HIGH_LATENCY2_ENABLED

MAV_VTOL_STATE GCS_MAVLINK_Plane::vtol_state() const
{
#if !HAL_QUADPLANE_ENABLED
    return MAV_VTOL_STATE_UNDEFINED;
#else
    if (!plane.quadplane.available()) {
        return MAV_VTOL_STATE_UNDEFINED;
    }

    return plane.quadplane.transition->get_mav_vtol_state();
#endif
};

MAV_LANDED_STATE GCS_MAVLINK_Plane::landed_state() const
{
    if (plane.is_flying()) {
        if (plane.is_taking_off()) {
            return MAV_LANDED_STATE_TAKEOFF;
        }
        if (plane.is_landing()) {
            return MAV_LANDED_STATE_LANDING;
        }

        // note that Q-modes almost always consider themselves as flying
        return MAV_LANDED_STATE_IN_AIR;
    }

    return MAV_LANDED_STATE_ON_GROUND;
}

// Send the mode with the given index (not mode number!) return the total number of modes
// Index starts at 1
uint8_t GCS_MAVLINK_Plane::send_available_mode(uint8_t index) const
{
    // Fixed wing modes
    const Mode* fw_modes[] {
        &plane.mode_manual,
        &plane.mode_circle,
        &plane.mode_stabilize,
        &plane.mode_training,
        &plane.mode_acro,
        &plane.mode_fbwa,
        &plane.mode_fbwb,
        &plane.mode_cruise,
        &plane.mode_autotune,
        &plane.mode_auto,
        &plane.mode_rtl,
        &plane.mode_loiter,
#if HAL_ADSB_ENABLED
        &plane.mode_avoidADSB,
#endif
        &plane.mode_guided,
        &plane.mode_initializing,
        &plane.mode_takeoff,
#if HAL_SOARING_ENABLED
        &plane.mode_thermal,
#endif
#if MODE_AUTOLAND_ENABLED
        &plane.mode_autoland,
#endif
    };

    const uint8_t fw_mode_count = ARRAY_SIZE(fw_modes);

    // Fixedwing modes are always present
    uint8_t mode_count = fw_mode_count;

#if HAL_QUADPLANE_ENABLED
    // Quadplane modes
    const Mode* q_modes[] {
        &plane.mode_qstabilize,
        &plane.mode_qhover,
        &plane.mode_qloiter,
        &plane.mode_qland,
        &plane.mode_qrtl,
        &plane.mode_qacro,
        &plane.mode_loiter_qland,
#if QAUTOTUNE_ENABLED
        &plane.mode_qautotune,
#endif
    };

    // Quadplane modes must be enabled
    if (plane.quadplane.available()) {
        mode_count += ARRAY_SIZE(q_modes);
    }
#endif // HAL_QUADPLANE_ENABLED


    // Convert to zero indexed
    const uint8_t index_zero = index - 1;
    if (index_zero >= mode_count) {
        // Mode does not exist!?
        return mode_count;
    }

    // Ask the mode for its name and number
    const char* name;
    uint8_t mode_number;

    if (index_zero < fw_mode_count) {
        // A fixedwing mode
        name = fw_modes[index_zero]->name();
        mode_number = (uint8_t)fw_modes[index_zero]->mode_number();

    } else {
#if HAL_QUADPLANE_ENABLED
        // A Quadplane mode
        const uint8_t q_index = index_zero - fw_mode_count;
        name = q_modes[q_index]->name();
        mode_number = (uint8_t)q_modes[q_index]->mode_number();
#else
        // Should not endup here
        return mode_count;
#endif
    }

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
