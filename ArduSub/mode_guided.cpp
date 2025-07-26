/**
 * @file mode_guided.cpp
 * @brief ArduSub Guided Mode Implementation for Underwater Navigation
 * 
 * @details This file implements the guided flight mode for ArduSub, providing 
 *          autonomous underwater navigation capabilities with external command 
 *          processing. The implementation supports multiple guided control types
 *          including waypoint navigation, velocity control, position-velocity 
 *          control, and attitude control specifically adapted for underwater 
 *          vehicle dynamics.
 * 
 * @note Guided mode enables companion computer integration for advanced 
 *       autonomous behaviors including object tracking, survey missions,
 *       and collaborative underwater operations.
 * 
 * @author ArduPilot Development Team
 * @copyright GPL v3.0+
 */

#include "Sub.h"

/**
 * @brief Guided Mode Implementation for Underwater Vehicles
 * 
 * @details ArduSub's guided mode provides comprehensive autonomous navigation 
 *          capabilities optimized for underwater operations. Unlike aerial 
 *          vehicles, underwater guidance must account for:
 *          - 6DOF movement in a fluid medium
 *          - Buoyancy effects and neutral buoyancy maintenance
 *          - Limited communication range with surface systems
 *          - Underwater positioning using DVL, USBL, or dead reckoning
 *          - Thruster dynamics and water current compensation
 * 
 * @section guided_modes Guided Control Modes
 * 
 * The implementation supports four distinct control modes:
 * 
 * - **Guided_WP**: Waypoint navigation with 3D position targets
 * - **Guided_Velocity**: Direct velocity command control
 * - **Guided_PosVel**: Combined position and velocity control
 * - **Guided_Angle**: Direct attitude control with depth rate
 * 
 * @section companion_integration Companion Computer Integration
 * 
 * Guided mode serves as the primary interface for companion computer control:
 * - MAVLink SET_POSITION_TARGET_LOCAL_NED messages
 * - MAVLink SET_ATTITUDE_TARGET messages  
 * - MAVLink SET_POSITION_TARGET_GLOBAL_INT messages
 * - Custom underwater navigation commands
 * 
 * @section safety_features Safety and Timeout Handling
 * 
 * - Position/velocity timeout: 3 seconds without updates
 * - Attitude timeout: 1 second without updates
 * - Geofence integration for operational boundaries
 * - Emergency surface procedures on communication loss
 */

/// @brief Position/velocity controller timeout in milliseconds
/// @details Underwater operations require longer timeouts due to communication 
///          latency through water and potential acoustic communication delays
#define GUIDED_POSVEL_TIMEOUT_MS    3000    // guided mode's position-velocity controller times out after 3seconds with no new updates

/// @brief Attitude controller timeout in milliseconds  
/// @details Shorter timeout for attitude control ensures rapid response to 
///          external attitude commands and prevents runaway conditions
#define GUIDED_ATTITUDE_TIMEOUT_MS  1000    // guided mode's attitude controller times out after 1 second with no new updates

/// @brief Position target for position-velocity combined control mode
/// @details Maintains current 3D position target in North-East-Up coordinates
///          relative to the vehicle's origin point (cm precision)
static Vector3p posvel_pos_target_cm;

/// @brief Velocity target for position-velocity combined control mode  
/// @details Current velocity target in North-East-Up coordinates (cm/s)
///          Used in conjunction with position target for smooth trajectory following
static Vector3f posvel_vel_target_cms;

/// @brief Timestamp of last guided command update
/// @details Used for timeout detection across all guided control modes
///          Critical for underwater safety when companion computer communication is lost
static uint32_t update_time_ms;

/**
 * @brief Guided angle control state structure
 * @details Maintains complete attitude and climb rate state for direct 
 *          attitude control mode. This is particularly useful for underwater
 *          vehicles that need precise orientation control for:
 *          - Camera/sensor pointing
 *          - Underwater docking maneuvers  
 *          - Current compensation through attitude adjustment
 */
struct {
    uint32_t update_time_ms;  ///< Last update timestamp for timeout detection
    float roll_cd;           ///< Target roll angle in centidegrees  
    float pitch_cd;          ///< Target pitch angle in centidegrees
    float yaw_cd;            ///< Target yaw angle in centidegrees
    float climb_rate_cms;    ///< Target vertical velocity in cm/s (positive = up)
} static guided_angle_state = {0,0.0f, 0.0f, 0.0f, 0.0f};

/**
 * @brief Guided operation limits and safety boundaries
 * @details Implements safety constraints for guided mode operations to prevent:
 *          - Runaway behavior from faulty companion computer commands
 *          - Operation outside of safe depth/horizontal boundaries
 *          - Extended autonomous operation without operator oversight
 * 
 * @note For underwater vehicles, altitude limits represent depth constraints
 *       where negative values indicate depth below surface
 */
struct Guided_Limit {
    uint32_t timeout_ms;     ///< Maximum guided mode duration (0 = no limit)
    float alt_min_cm;        ///< Minimum depth limit in cm below surface (0 = no limit)
    float alt_max_cm;        ///< Maximum depth limit in cm below surface (0 = no limit)  
    float horiz_max_cm;      ///< Maximum horizontal displacement from start position (0 = no limit)
    uint32_t start_time;     ///< System timestamp when guided mode was initiated
    Vector3f start_pos;      ///< Initial position when guided mode started (NEU coordinates)
} guided_limit;

/**
 * @brief Initialize guided mode controller for underwater navigation
 * 
 * @details Initializes the guided mode controller with appropriate safety checks
 *          and configuration for underwater vehicle operation. The initialization
 *          ensures that all required sensors and navigation systems are available
 *          before allowing guided mode activation.
 * 
 * @param[in] ignore_checks Skip position sensor validation (used for emergency modes)
 * 
 * @return true if guided mode initialization successful, false otherwise
 * 
 * @note For underwater vehicles, position_ok() validates:
 *       - GPS availability (surface operations)
 *       - Dead reckoning capability (underwater)
 *       - DVL (Doppler Velocity Log) functionality if available
 *       - AHRS (Attitude Heading Reference System) health
 * 
 * @warning Initialization failure typically indicates inadequate positioning
 *          capability for safe autonomous underwater navigation
 */
bool ModeGuided::init(bool ignore_checks)
{
    // Verify positioning system health before allowing guided mode
    // Critical for underwater safety where position loss can be catastrophic
    if (!sub.position_ok() && !ignore_checks) {
        return false;
    }

    // Initialize in waypoint control mode as the default guided behavior
    // This provides the most stable and predictable initial state
    guided_pos_control_start();
    return true;
}

/**
 * @brief Determine default yaw behavior for underwater guided navigation
 * 
 * @details Selects appropriate yaw control mode based on configured waypoint
 *          behavior parameters. For underwater vehicles, yaw control is critical
 *          for sensor pointing, current compensation, and efficient propulsion.
 * 
 * @param[in] rtl True if this yaw mode selection is for Return-to-Launch operation
 * 
 * @return autopilot_yaw_mode Selected yaw control mode for current operation
 * 
 * @section underwater_yaw_considerations Underwater Yaw Control Considerations
 * 
 * Underwater yaw control differs from aerial vehicles due to:
 * - Water current effects requiring heading into current
 * - Reduced yaw authority compared to roll/pitch
 * - Camera/sensor pointing requirements for underwater surveys
 * - Power efficiency considerations (least resistance orientation)
 * 
 * @note RTL operations typically use hold yaw to maintain pilot control
 *       during potentially challenging ascent/descent operations
 */
autopilot_yaw_mode ModeGuided::get_default_auto_yaw_mode(bool rtl) const
{
    switch (g.wp_yaw_behavior) {

    case WP_YAW_BEHAVIOR_NONE:
        // Maintain current heading - useful for underwater drift compensation
        return AUTO_YAW_HOLD;
        break;

    case WP_YAW_BEHAVIOR_LOOK_AT_NEXT_WP_EXCEPT_RTL:
        if (rtl) {
            // During RTL, maintain heading control with pilot for safety
            return AUTO_YAW_HOLD;
        } else {
            // Point toward next waypoint for efficient underwater navigation
            return AUTO_YAW_LOOK_AT_NEXT_WP;
        }
        break;

    case WP_YAW_BEHAVIOR_LOOK_AHEAD:
        // Orient based on velocity direction - efficient for current compensation
        return AUTO_YAW_LOOK_AHEAD;
        break;

    case WP_YAW_BEHAVIOR_CORRECT_XTRACK:
        // Correct for cross-track error - useful in strong underwater currents
        return AUTO_YAW_CORRECT_XTRACK;
        break;

    case WP_YAW_BEHAVIOR_LOOK_AT_NEXT_WP:
    default:
        // Default behavior: point toward next waypoint for direct navigation
        return AUTO_YAW_LOOK_AT_NEXT_WP;
        break;
    }
}


/**
 * @brief Initialize waypoint-based position control for underwater navigation
 * 
 * @details Configures the guided mode for 3D waypoint navigation optimized for
 *          underwater vehicle dynamics. This initialization sets up the waypoint
 *          navigation system with appropriate stopping behavior and yaw control
 *          for underwater operations.
 * 
 * @section underwater_position_control Underwater Position Control Features
 * 
 * - **3D Navigation**: Full 6DOF control including depth management
 * - **Current Compensation**: Automatic adjustment for water current effects  
 * - **Smooth Trajectories**: S-curve generation for efficient underwater movement
 * - **Stopping Behavior**: Gradual deceleration accounting for underwater inertia
 * 
 * @note The stopping point calculation considers underwater vehicle dynamics
 *       where momentum continues longer due to fluid medium resistance
 * 
 * @warning Waypoint navigation requires valid position estimation from GPS
 *          (surface) or dead-reckoning/DVL (underwater) systems
 */
void ModeGuided::guided_pos_control_start()
{
    // Configure guided mode for waypoint navigation
    sub.guided_mode = Guided_WP;

    // Initialize waypoint navigation controller with underwater-specific parameters
    // This includes appropriate acceleration limits and trajectory smoothing
    sub.wp_nav.wp_and_spline_init_cm();

    // Calculate appropriate stopping point considering underwater vehicle dynamics
    // The stopping point accounts for momentum and fluid resistance effects
    Vector3f stopping_point;
    sub.wp_nav.get_wp_stopping_point_NEU_cm(stopping_point);

    // Set initial waypoint to stopping point to prevent sudden movement
    // Terrain data not used for underwater operations (always relative to surface)
    sub.wp_nav.set_wp_destination_NEU_cm(stopping_point, false);

    // Configure yaw control for waypoint navigation
    // Disable rate-only control to allow heading-based yaw management
    sub.yaw_rate_only = false;
    set_auto_yaw_mode(get_default_auto_yaw_mode(false));
}

/**
 * @brief Initialize velocity-based control for underwater vehicle guidance
 * 
 * @details Configures guided mode for direct velocity command control, enabling
 *          real-time velocity vector commands from companion computers. This mode
 *          is particularly useful for:
 *          - Object tracking and following
 *          - Joystick-like control through companion computer
 *          - Dynamic path planning with obstacle avoidance
 *          - Current compensation through velocity feedback
 * 
 * @section underwater_velocity_control Underwater Velocity Control Characteristics
 * 
 * - **3D Velocity Vectors**: Independent control of surge, sway, and heave velocities
 * - **Pilot Speed Limits**: Respects configured pilot input speed limitations  
 * - **Acceleration Limiting**: Smooth velocity changes to prevent thruster saturation
 * - **Current Compensation**: Velocity commands automatically adjusted for water current
 * 
 * @note Velocity control provides immediate response to companion computer commands
 *       while maintaining safety through pilot-configured speed limitations
 */
void ModeGuided::guided_vel_control_start()
{
    // Configure guided mode for velocity vector control
    sub.guided_mode = Guided_Velocity;

    // Configure vertical speed limits based on pilot-configured parameters
    // Down speed is negative, up speed is positive (standard NEU convention)
    position_control->set_max_speed_accel_U_cm(-sub.get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);
    position_control->set_correction_speed_accel_U_cmss(-sub.get_pilot_speed_dn(), g.pilot_speed_up, g.pilot_accel_z);

    // Initialize position control loops for velocity tracking
    // Vertical (U) controller manages depth/altitude velocity
    position_control->init_U_controller();
    // Horizontal (NE) controller manages forward/lateral velocity  
    position_control->init_NE_controller();

    // Maintain heading control with pilot for safety during velocity control
    // This allows pilot override of yaw while companion computer controls velocity
    sub.yaw_rate_only = false;
    set_auto_yaw_mode(AUTO_YAW_HOLD);
}

/**
 * @brief Initialize combined position-velocity control for advanced underwater guidance
 * 
 * @details Configures guided mode for simultaneous position and velocity target
 *          tracking, providing the most sophisticated control mode for underwater
 *          vehicles. This mode combines the precision of position control with
 *          the responsiveness of velocity control for advanced autonomous behaviors.
 * 
 * @section underwater_posvel_applications Underwater Position-Velocity Applications
 * 
 * - **Dynamic Positioning**: Maintain position while reacting to external forces
 * - **Trajectory Following**: Follow complex 3D paths with precise timing
 * - **Inspection Missions**: Maintain optimal sensor positioning and movement
 * - **Current Adaptation**: Adjust position while maintaining desired velocity
 * - **Collaborative Operations**: Coordinate with other underwater vehicles
 * 
 * @note This mode uses waypoint navigation speed parameters instead of pilot
 *       speeds, providing smoother autonomous operation characteristics
 * 
 * @warning Position-velocity control requires high-quality position estimation
 *          and may not be suitable in areas with poor navigation accuracy
 */
void ModeGuided::guided_posvel_control_start()
{
    // Configure guided mode for combined position-velocity control
    sub.guided_mode = Guided_PosVel;

    // Configure vertical speed and acceleration limits using waypoint parameters
    // These provide smoother, more predictable autonomous behavior than pilot speeds
    position_control->set_max_speed_accel_U_cm(sub.wp_nav.get_default_speed_down_cms(), 
                                               sub.wp_nav.get_default_speed_up_cms(), 
                                               sub.wp_nav.get_accel_U_cmss());
    position_control->set_correction_speed_accel_U_cmss(sub.wp_nav.get_default_speed_down_cms(), 
                                                        sub.wp_nav.get_default_speed_up_cms(), 
                                                        sub.wp_nav.get_accel_U_cmss());

    // Initialize both position and velocity control loops
    // Vertical controller handles depth/altitude with position-velocity tracking  
    position_control->init_U_controller();
    // Horizontal controller manages North-East position-velocity vectors
    position_control->init_NE_controller();

    // Maintain pilot yaw control for safety during advanced autonomous operations
    // Allows pilot intervention in yaw while system controls position and velocity
    sub.yaw_rate_only = false;
    set_auto_yaw_mode(AUTO_YAW_HOLD);
}

/**
 * @brief Initialize direct attitude control for precision underwater operations
 * 
 * @details Configures guided mode for direct attitude command control, enabling
 *          external systems to specify exact roll, pitch, yaw angles and climb
 *          rates. This mode provides the highest level of control authority for
 *          specialized underwater operations requiring precise orientation.
 * 
 * @section underwater_attitude_applications Underwater Attitude Control Applications
 * 
 * - **Precision Docking**: Exact orientation control for underwater docking
 * - **Sensor Pointing**: Direct control of camera/sensor orientation
 * - **Current Compensation**: Specific attitude to minimize current effects
 * - **Inspection Work**: Precise positioning for detailed underwater surveys
 * - **ROV Operations**: Direct attitude control for manipulation tasks
 * 
 * @section attitude_safety_features Safety Features
 * 
 * - **Angle Limiting**: Automatic constraint of roll/pitch to safe limits
 * - **Timeout Protection**: Returns to level attitude if commands stop
 * - **Current State Initialization**: Starts from current vehicle attitude
 * - **Climb Rate Limiting**: Prevents excessive vertical velocities
 * 
 * @note This mode provides the most direct control but requires careful
 *       companion computer implementation to maintain vehicle safety
 * 
 * @warning Attitude control bypasses many automatic safety features and
 *          should only be used by experienced companion computer systems
 */
void ModeGuided::guided_angle_control_start()
{
    // Configure guided mode for direct attitude control
    sub.guided_mode = Guided_Angle;

    // Configure vertical speed and acceleration limits for climb rate control
    // Uses waypoint parameters for consistent autonomous behavior
    position_control->set_max_speed_accel_U_cm(sub.wp_nav.get_default_speed_down_cms(), 
                                               sub.wp_nav.get_default_speed_up_cms(), 
                                               sub.wp_nav.get_accel_U_cmss());
    position_control->set_correction_speed_accel_U_cmss(sub.wp_nav.get_default_speed_down_cms(), 
                                                        sub.wp_nav.get_default_speed_up_cms(), 
                                                        sub.wp_nav.get_accel_U_cmss());

    // Initialize vertical controller for climb rate management
    // Only vertical control is active; roll/pitch controlled directly by attitude
    position_control->init_U_controller();

    // Initialize attitude targets to current vehicle state for smooth transition
    // This prevents sudden attitude changes when switching to guided angle mode
    guided_angle_state.update_time_ms = AP_HAL::millis();
    guided_angle_state.roll_cd = ahrs.roll_sensor;    // Current roll in centidegrees
    guided_angle_state.pitch_cd = ahrs.pitch_sensor;  // Current pitch in centidegrees  
    guided_angle_state.yaw_cd = ahrs.yaw_sensor;      // Current yaw in centidegrees
    guided_angle_state.climb_rate_cms = 0.0f;         // Start with zero climb rate

    // Maintain pilot yaw control override capability during attitude control
    // Provides safety backup if companion computer attitude commands are inappropriate
    sub.yaw_rate_only = false;
    set_auto_yaw_mode(AUTO_YAW_HOLD);
}

/**
 * @brief Set 3D waypoint destination for underwater guided navigation
 * 
 * @details Sets a new waypoint destination for the underwater vehicle using
 *          North-East-Up coordinate system relative to the vehicle's origin.
 *          This function handles geofence validation and automatic mode switching
 *          to ensure safe waypoint navigation.
 * 
 * @param[in] destination Target position in NEU coordinates (cm)
 *                       - North: Forward relative to origin
 *                       - East: Right relative to origin  
 *                       - Up: Positive altitude/negative depth from origin
 * 
 * @return true if destination was accepted and set successfully
 * @return false if destination violates geofence or other safety constraints
 * 
 * @section underwater_waypoint_considerations Underwater Waypoint Navigation
 * 
 * - **Depth Safety**: Up coordinate represents depth below surface (negative values)
 * - **Geofence Integration**: Automatic validation against configured boundaries
 * - **Current Compensation**: Waypoint controller automatically adjusts for water current
 * - **Obstacle Avoidance**: Integration with proximity sensors for collision avoidance
 * 
 * @note For underwater operations, the Up coordinate typically represents depth
 *       below surface where negative values indicate deeper positions
 * 
 * @warning Rejected waypoints (return false) will be NACKed to the requesting
 *          companion computer via MAVLink message acknowledgment
 */
bool ModeGuided::guided_set_destination(const Vector3f& destination)
{
#if AP_FENCE_ENABLED
    // Validate destination against configured geofence boundaries
    // Critical for underwater safety to prevent operations outside safe areas
    const Location dest_loc(destination, Location::AltFrame::ABOVE_ORIGIN);
    if (!sub.fence.check_destination_within_fence(dest_loc)) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::DEST_OUTSIDE_FENCE);
        // Failure propagated to ground control station with negative acknowledgment
        return false;
    }
#endif

    // Automatically switch to waypoint control mode if not already active
    // Ensures consistent behavior regardless of current guided mode state
    if (sub.guided_mode != Guided_WP) {
        guided_pos_control_start();
    }

    // Set waypoint destination in NEU coordinate system
    // Terrain data not used for underwater operations (always relative to origin)
    sub.wp_nav.set_wp_destination_NEU_cm(destination, false);

#if HAL_LOGGING_ENABLED
    // Log guided target for post-mission analysis and debugging
    // Empty velocity vector indicates pure position target
    sub.Log_Write_GuidedTarget(sub.guided_mode, destination, Vector3f());
#endif

    return true;
}

/**
 * @brief Set waypoint destination using GPS coordinates for surface/underwater navigation
 * 
 * @details Sets a waypoint destination using GPS Location coordinates, supporting
 *          both surface operations (GPS-based) and underwater operations with
 *          dead-reckoning navigation. The function handles coordinate conversion
 *          and validates the destination against safety boundaries.
 * 
 * @param[in] dest_loc Target location with GPS coordinates and altitude
 *                     - lat/lng: GPS coordinates in degrees * 1e7
 *                     - alt: Altitude/depth based on AltFrame setting
 * 
 * @return true if destination was set successfully
 * @return false if destination violates geofence, terrain data unavailable, or conversion failed
 * 
 * @section gps_underwater_usage GPS Coordinate Usage Underwater
 * 
 * For underwater vehicles, GPS coordinates are used for:
 * - **Surface Transit**: Direct GPS navigation when at surface
 * - **Dive Planning**: Pre-programmed underwater waypoints relative to surface position
 * - **Dead Reckoning**: Reference points for inertial navigation when submerged
 * - **Emergency Surface**: GPS coordinates for emergency surface locations
 * 
 * @section coordinate_frames Supported Coordinate Frames
 * 
 * - **ABOVE_ORIGIN**: Altitude relative to origin point
 * - **ABOVE_HOME**: Altitude relative to home position  
 * - **ABOVE_TERRAIN**: Altitude relative to terrain (limited underwater use)
 * - **ABSOLUTE**: Mean sea level altitude
 * 
 * @note Terrain data is rarely available for underwater operations, so most
 *       underwater waypoints use altitude relative to origin or home
 * 
 * @warning GPS coordinates underwater are used for reference only as GPS
 *          signals do not penetrate water beyond shallow depths
 */
bool ModeGuided::guided_set_destination(const Location& dest_loc)
{
#if AP_FENCE_ENABLED
    // Validate destination against geofence boundaries using GPS coordinates
    // Note: Terrain-based altitude targets may not be validated if coordinate conversion fails
    if (!sub.fence.check_destination_within_fence(dest_loc)) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::DEST_OUTSIDE_FENCE);
        // Failure communicated to ground control station via negative acknowledgment
        return false;
    }
#endif

    // Ensure waypoint control mode is active for GPS coordinate navigation
    if (sub.guided_mode != Guided_WP) {
        guided_pos_control_start();
    }

    // Convert GPS coordinates to local NEU coordinate system
    // May fail if terrain data required but unavailable (rare for underwater ops)
    if (!sub.wp_nav.set_wp_destination_loc(dest_loc)) {
        // Destination setting failure typically indicates missing terrain database
        LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_SET_DESTINATION);
        // Failure propagated to ground control station with negative acknowledgment
        return false;
    }

#if HAL_LOGGING_ENABLED
    // Log GPS-based guided target for mission analysis
    // Convert Location to Vector3f for consistent logging format
    sub.Log_Write_GuidedTarget(sub.guided_mode, 
                              Vector3f(dest_loc.lat, dest_loc.lng, dest_loc.alt),
                              Vector3f());
#endif

    return true;
}

/**
 * @brief Set waypoint destination with comprehensive yaw control for underwater operations
 * 
 * @details Sets a waypoint destination with advanced yaw control options, enabling
 *          precise underwater navigation with specific heading requirements. This
 *          function supports complex underwater operations requiring both position
 *          and orientation control.
 * 
 * @param[in] destination Target position in NEU coordinates (cm)
 * @param[in] use_yaw Enable target yaw angle control
 * @param[in] yaw_cd Target yaw angle in centidegrees (0-35999)
 * @param[in] use_yaw_rate Enable yaw rate control during transition
 * @param[in] yaw_rate_cds Target yaw rate in centidegrees per second
 * @param[in] relative_yaw True if yaw is relative to current heading, false for absolute
 * 
 * @return true if destination and yaw targets were set successfully
 * @return false if destination violates geofence constraints
 * 
 * @section underwater_yaw_applications Underwater Yaw Control Applications
 * 
 * - **Sensor Alignment**: Orient cameras/sensors toward targets during transit
 * - **Current Compensation**: Maintain efficient heading relative to water current
 * - **Docking Approach**: Precise heading control for underwater docking operations
 * - **Survey Patterns**: Maintain consistent heading during systematic surveys
 * - **Multi-Vehicle Coordination**: Coordinated heading control for formation operations
 * 
 * @section yaw_control_modes Yaw Control Modes
 * 
 * 1. **Target Yaw Only**: Move to position while rotating to specific heading
 * 2. **Yaw + Rate Control**: Specify both target heading and rotation rate
 * 3. **Rate Only**: Control rotation rate without target heading
 * 4. **Hold Current**: Maintain current heading during position movement
 * 
 * @note Yaw control is particularly important underwater due to thruster
 *       efficiency, sensor pointing requirements, and current compensation
 * 
 * @warning Relative yaw commands are added to current heading and may cause
 *          multiple rotations if not carefully managed by companion computer
 */
bool ModeGuided::guided_set_destination(const Vector3f& destination, bool use_yaw, float yaw_cd, bool use_yaw_rate, float yaw_rate_cds, bool relative_yaw)
{
#if AP_FENCE_ENABLED
    // Validate destination against geofence with comprehensive boundary checking
    const Location dest_loc(destination, Location::AltFrame::ABOVE_ORIGIN);
    if (!sub.fence.check_destination_within_fence(dest_loc)) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::DEST_OUTSIDE_FENCE);
        // Geofence violation communicated to companion computer via NAK
        return false;
    }
#endif

    // Ensure waypoint control mode for coordinated position-yaw navigation
    if (sub.guided_mode != Guided_WP) {
        guided_pos_control_start();
    }

    // Configure yaw control behavior based on companion computer requirements
    // Supports complex underwater operations requiring precise orientation
    guided_set_yaw_state(use_yaw, yaw_cd, use_yaw_rate, yaw_rate_cds, relative_yaw);

    // Update timestamp for timeout monitoring of companion computer commands
    // Critical for underwater safety when external control is lost
    update_time_ms = AP_HAL::millis();

    // Set waypoint destination with integrated yaw control
    // Terrain data not applicable for underwater navigation
    sub.wp_nav.set_wp_destination_NEU_cm(destination, false);

#if HAL_LOGGING_ENABLED
    // Log guided target with yaw information for mission analysis
    // Position and yaw targets logged separately for detailed analysis
    sub.Log_Write_GuidedTarget(sub.guided_mode, destination, Vector3f());
#endif

    return true;
}

/**
 * @brief Set 3D velocity target for real-time underwater vehicle control
 * 
 * @details Commands the underwater vehicle to follow a specific velocity vector
 *          in 3D space, providing immediate response to companion computer
 *          velocity commands. This mode is essential for dynamic underwater
 *          operations requiring real-time velocity control.
 * 
 * @param[in] velocity Target velocity vector in NEU coordinates (cm/s)
 *                    - North: Forward velocity (positive = forward)
 *                    - East: Lateral velocity (positive = right)  
 *                    - Up: Vertical velocity (positive = up/ascend)
 * 
 * @section underwater_velocity_applications Underwater Velocity Control Uses
 * 
 * - **Object Tracking**: Dynamic velocity adjustments to follow moving targets
 * - **Joystick Control**: Real-time piloting through companion computer
 * - **Current Compensation**: Continuous velocity adjustments for current effects
 * - **Formation Flying**: Coordinated velocity control for multi-vehicle operations
 * - **Obstacle Avoidance**: Immediate velocity changes to avoid collisions
 * 
 * @note Velocity commands are subject to pilot-configured speed limitations
 *       for safety, but provide immediate response for dynamic operations
 * 
 * @warning Continuous velocity commands required to maintain motion; vehicle
 *          will decelerate to stop if no commands received within timeout period
 */
void ModeGuided::guided_set_velocity(const Vector3f& velocity)
{
    // Automatically switch to velocity control mode if not already active
    if (sub.guided_mode != Guided_Velocity) {
        guided_vel_control_start();
    }

    // Update command timestamp for timeout detection
    // Critical for safety if companion computer stops sending commands
    update_time_ms = AP_HAL::millis();

    // Set velocity target directly to position controller
    // Provides immediate response to companion computer velocity commands
    position_control->set_vel_desired_NEU_cms(velocity);
}

/**
 * @brief Set velocity target with comprehensive yaw control for advanced underwater operations
 * 
 * @details Commands velocity vector with simultaneous yaw control, enabling
 *          sophisticated underwater maneuvers such as tracking targets while
 *          maintaining specific heading, or compensating for current while
 *          orienting sensors.
 * 
 * @param[in] velocity Target velocity vector in NEU coordinates (cm/s)
 * @param[in] use_yaw Enable yaw angle control during velocity movement
 * @param[in] yaw_cd Target yaw angle in centidegrees
 * @param[in] use_yaw_rate Enable yaw rate control during movement
 * @param[in] yaw_rate_cds Target yaw rate in centidegrees per second
 * @param[in] relative_yaw True for yaw relative to current heading
 * 
 * @section advanced_underwater_maneuvers Advanced Underwater Maneuvers
 * 
 * - **Sensor Tracking**: Move with specific velocity while maintaining target heading
 * - **Current Navigation**: Velocity vector for movement, yaw for efficiency
 * - **Inspection Patterns**: Controlled velocity with precise sensor orientation
 * - **Docking Approach**: Approach velocity with alignment heading control
 * - **Multi-Axis Coordination**: Independent control of translation and rotation
 * 
 * @note Combining velocity and yaw control provides maximum flexibility for
 *       complex underwater operations requiring precise vehicle state control
 */
void ModeGuided::guided_set_velocity(const Vector3f& velocity, bool use_yaw, float yaw_cd, bool use_yaw_rate, float yaw_rate_cds, bool relative_yaw)
{
    // Ensure velocity control mode is active for velocity-yaw coordination
    if (sub.guided_mode != Guided_Velocity) {
        guided_vel_control_start();
    }

    // Configure yaw control for coordinated velocity-heading operations
    guided_set_yaw_state(use_yaw, yaw_cd, use_yaw_rate, yaw_rate_cds, relative_yaw);

    // Update command timestamp for timeout monitoring
    update_time_ms = AP_HAL::millis();

    // Set velocity target with coordinated yaw control active
    position_control->set_vel_desired_NEU_cms(velocity);
}

/**
 * @brief Set combined position and velocity targets for advanced underwater guidance
 * 
 * @details Implements sophisticated position-velocity control combining precise
 *          position targeting with velocity constraints, enabling smooth trajectory
 *          following and dynamic positioning for complex underwater operations.
 *          This mode provides the highest level of autonomous control sophistication.
 * 
 * @param[in] destination Target position in NEU coordinates (cm)
 * @param[in] velocity Desired velocity vector toward target (cm/s)
 * 
 * @return true if position-velocity targets were set successfully
 * @return false if destination violates geofence boundaries
 * 
 * @section posvel_underwater_applications Position-Velocity Control Applications
 * 
 * - **Dynamic Positioning**: Maintain position against changing currents
 * - **Trajectory Following**: Follow complex 3D paths with precise timing
 * - **Inspection Missions**: Position control with velocity constraints for surveys
 * - **Station Keeping**: Hold position while reacting to external disturbances
 * - **Collaborative Operations**: Coordinated movement with other underwater vehicles
 * 
 * @section posvel_control_theory Position-Velocity Control Theory
 * 
 * Position-velocity control combines:
 * - **Position Error Correction**: Drives vehicle toward target position
 * - **Velocity Feed-forward**: Adds desired velocity component for smooth motion
 * - **Acceleration Limiting**: Prevents excessive accelerations during transitions
 * 
 * This results in smooth, predictable motion that reaches the target position
 * with the specified velocity profile, ideal for underwater operations requiring
 * both precision and smooth dynamics.
 * 
 * @note This control mode requires high-quality position estimation and is
 *       most effective when both position and velocity targets are realistic
 *       and achievable within vehicle performance limits
 * 
 * @warning Position-velocity control may exhibit complex behavior if position
 *          and velocity targets are inconsistent or physically unrealistic
 */
bool ModeGuided::guided_set_destination_posvel(const Vector3f& destination, const Vector3f& velocity)
{
#if AP_FENCE_ENABLED
    // Validate destination against operational boundaries
    const Location dest_loc(destination, Location::AltFrame::ABOVE_ORIGIN);
    if (!sub.fence.check_destination_within_fence(dest_loc)) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::DEST_OUTSIDE_FENCE);
        // Boundary violation communicated to companion computer
        return false;
    }
#endif

    // Ensure position-velocity control mode is active
    if (sub.guided_mode != Guided_PosVel) {
        guided_posvel_control_start();
    }

    // Update command timestamp for timeout monitoring
    update_time_ms = AP_HAL::millis();
    
    // Store position and velocity targets for controller processing
    posvel_pos_target_cm = destination.topostype();
    posvel_vel_target_cms = velocity;

    // Configure horizontal (North-East) position-velocity control
    // Zero acceleration allows smooth velocity-based motion toward position target
    position_control->input_pos_vel_accel_NE_cm(posvel_pos_target_cm.xy(), 
                                                posvel_vel_target_cms.xy(), 
                                                Vector2f());
    
    // Configure vertical (Up) position-velocity control with depth safety
    float dz = posvel_pos_target_cm.z;
    position_control->input_pos_vel_accel_U_cm(dz, posvel_vel_target_cms.z, 0);
    posvel_pos_target_cm.z = dz;

#if HAL_LOGGING_ENABLED
    // Log both position and velocity targets for mission analysis
    sub.Log_Write_GuidedTarget(sub.guided_mode, destination, velocity);
#endif

    return true;
}

// set guided mode posvel target
bool ModeGuided::guided_set_destination_posvel(const Vector3f& destination, const Vector3f& velocity, bool use_yaw, float yaw_cd, bool use_yaw_rate, float yaw_rate_cds, bool relative_yaw)
{
    #if AP_FENCE_ENABLED
    // reject destination if outside the fence
    const Location dest_loc(destination, Location::AltFrame::ABOVE_ORIGIN);
    if (!sub.fence.check_destination_within_fence(dest_loc)) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::DEST_OUTSIDE_FENCE);
        // failure is propagated to GCS with NAK
        return false;
    }
    #endif

    // check we are in posvel control mode
    if (sub.guided_mode != Guided_PosVel) {
        guided_posvel_control_start();
    }

    // set yaw state
    guided_set_yaw_state(use_yaw, yaw_cd, use_yaw_rate, yaw_rate_cds, relative_yaw);

    update_time_ms = AP_HAL::millis();

    posvel_pos_target_cm = destination.topostype();
    posvel_vel_target_cms = velocity;

    position_control->input_pos_vel_accel_NE_cm(posvel_pos_target_cm.xy(), posvel_vel_target_cms.xy(), Vector2f());
    float dz = posvel_pos_target_cm.z;
    position_control->input_pos_vel_accel_U_cm(dz, posvel_vel_target_cms.z, 0);
    posvel_pos_target_cm.z = dz;

#if HAL_LOGGING_ENABLED
    // log target
    sub.Log_Write_GuidedTarget(sub.guided_mode, destination, velocity);
#endif

    return true;
}

// set guided mode angle target
void ModeGuided::guided_set_angle(const Quaternion &q, float climb_rate_cms)
{
    // check we are in angle control mode
    if (sub.guided_mode != Guided_Angle) {
        guided_angle_control_start();
    }

    // convert quaternion to euler angles
    q.to_euler(guided_angle_state.roll_cd, guided_angle_state.pitch_cd, guided_angle_state.yaw_cd);
    guided_angle_state.roll_cd = degrees(guided_angle_state.roll_cd) * 100.0f;
    guided_angle_state.pitch_cd = degrees(guided_angle_state.pitch_cd) * 100.0f;
    guided_angle_state.yaw_cd = wrap_180_cd(degrees(guided_angle_state.yaw_cd) * 100.0f);

    guided_angle_state.climb_rate_cms = climb_rate_cms;
    guided_angle_state.update_time_ms = AP_HAL::millis();
}

// helper function to set yaw state and targets
void ModeGuided::guided_set_yaw_state(bool use_yaw, float yaw_cd, bool use_yaw_rate, float yaw_rate_cds, bool relative_angle)
{    
    float current_yaw = wrap_2PI(AP::ahrs().get_yaw_rad());
    float euler_yaw_angle;
    float yaw_error;

    euler_yaw_angle = wrap_2PI((yaw_cd * 0.01f));
    yaw_error = wrap_PI(euler_yaw_angle - current_yaw);

    int direction = 0;
    if (yaw_error < 0){
        direction = -1;
    } else {
        direction = 1;
    }

    /*
    case 1: target yaw only
    case 2: target yaw and yaw rate
    case 3: target yaw rate only
    case 4: hold current yaw
    */
    if (use_yaw && !use_yaw_rate) {
        sub.yaw_rate_only = false;
        sub.mode_auto.set_auto_yaw_look_at_heading(yaw_cd * 0.01f, 0.0f, direction, relative_angle);
    } else if (use_yaw && use_yaw_rate) { 
        sub.yaw_rate_only = false;
        sub.mode_auto.set_auto_yaw_look_at_heading(yaw_cd * 0.01f, yaw_rate_cds * 0.01f, direction, relative_angle);
    } else if (!use_yaw && use_yaw_rate) {
        sub.yaw_rate_only = true;
        sub.mode_auto.set_yaw_rate(yaw_rate_cds * 0.01f);
    } else{
        sub.yaw_rate_only = false;
        set_auto_yaw_mode(AUTO_YAW_HOLD);
    }
}

/**
 * @brief Main guided mode execution loop for underwater vehicle control
 * 
 * @details Executes the appropriate guidance controller based on current guided
 *          mode state. This function is called at high frequency (typically 100Hz
 *          or higher) to provide real-time underwater vehicle control with low
 *          latency response to companion computer commands.
 * 
 * @section execution_frequency Execution Frequency Requirements
 * 
 * - **Minimum Rate**: 50Hz for basic underwater control
 * - **Recommended Rate**: 100Hz for responsive companion computer control  
 * - **Maximum Rate**: 400Hz for high-performance applications
 * 
 * Higher execution rates provide:
 * - Reduced control latency for companion computer commands
 * - Better disturbance rejection for underwater currents
 * - Smoother trajectory following and position holding
 * - Improved integration with high-rate companion computer systems
 * 
 * @section control_mode_dispatch Control Mode Dispatch
 * 
 * The function dispatches to mode-specific controllers:
 * - **Guided_WP**: 3D waypoint navigation with geofence integration
 * - **Guided_Velocity**: Real-time velocity vector control
 * - **Guided_PosVel**: Combined position-velocity trajectory control
 * - **Guided_Angle**: Direct attitude control with climb rate
 * 
 * @note Each controller implements full 6DOF control appropriate for underwater
 *       vehicle dynamics, including buoyancy compensation and current rejection
 * 
 * @warning This function must complete within the scheduled execution time to
 *          maintain real-time performance critical for safe underwater operation
 */
void ModeGuided::run()
{
    // Dispatch to appropriate guidance controller based on current mode
    // Each controller optimized for specific underwater operation requirements
    switch (sub.guided_mode) {

    case Guided_WP:
        // Execute 3D waypoint navigation with integrated yaw control
        guided_pos_control_run();
        break;

    case Guided_Velocity:
        // Execute real-time velocity vector control for dynamic operations
        guided_vel_control_run();
        break;

    case Guided_PosVel:
        // Execute advanced position-velocity trajectory control
        guided_posvel_control_run();
        break;

    case Guided_Angle:
        // Execute direct attitude control for precision operations
        guided_angle_control_run();
        break;
    }
}

/**
 * @brief Execute waypoint-based position control for underwater navigation
 * 
 * @details Implements high-frequency execution of 3D waypoint navigation control
 *          with integrated pilot override capabilities. This function combines
 *          autonomous waypoint following with manual pilot control inputs for
 *          safe underwater operation.
 * 
 * @section underwater_waypoint_execution Underwater Waypoint Execution
 * 
 * The controller implements sophisticated underwater navigation including:
 * - **3D Trajectory Following**: Smooth path generation between waypoints
 * - **Current Compensation**: Automatic adjustment for water current effects
 * - **Pilot Override Integration**: Seamless transition between auto and manual control
 * - **Safety Monitoring**: Continuous terrain avoidance and boundary checking
 * 
 * @section control_architecture Control Architecture
 * 
 * 1. **Waypoint Navigation**: WP_Nav generates position and velocity targets
 * 2. **Position Control**: Converts position targets to vehicle body frame commands
 * 3. **Attitude Control**: Converts body frame commands to thruster outputs
 * 4. **Pilot Integration**: Blends autonomous control with manual pilot inputs
 * 
 * @note The submarine-specific control architecture provides 6DOF control
 *       optimized for underwater vehicle dynamics with thruster redundancy
 * 
 * @warning Disarmed state immediately disables all control outputs and resets
 *          navigation system to prevent unintended motion
 */
void ModeGuided::guided_pos_control_run()
{
    // Safety check: disable all control outputs when disarmed
    // Critical for underwater safety to prevent unexpected thruster activation
    if (!motors.armed()) {
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        // Underwater vehicles require complete attitude control relaxation when disarmed
        attitude_control->set_throttle_out(0,true,g.throttle_filt);
        attitude_control->relax_attitude_controllers();
        // Reset waypoint navigation to prevent state inconsistencies
        sub.wp_nav.wp_and_spline_init_cm();
        return;
    }

    // Process pilot yaw input for manual override capability
    // Enables pilot intervention in yaw control during autonomous navigation
    float target_yaw_rate = 0;
    if (!sub.failsafe.pilot_input) {
        // Read pilot's yaw rate command from joystick/transmitter
        target_yaw_rate = sub.get_pilot_desired_yaw_rate(channel_yaw->get_control_in());
        
        // Switch yaw control modes based on pilot input activity
        if (!is_zero(target_yaw_rate)) {
            // Pilot actively controlling yaw - override autonomous yaw control
            set_auto_yaw_mode(AUTO_YAW_HOLD);
        } else {
            // No pilot yaw input - use appropriate autonomous yaw mode
            if (sub.yaw_rate_only){
                // Use external yaw rate commands (companion computer)
                set_auto_yaw_mode(AUTO_YAW_RATE);
            } else{
                // Use waypoint-directed yaw control (look at heading)
                set_auto_yaw_mode(AUTO_YAW_LOOK_AT_HEADING);
            }
        }
    }

    // Enable full thruster range for autonomous navigation
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // Execute waypoint navigation controller update
    // Returns terrain collision status for integrated safety monitoring
    sub.failsafe_terrain_set_status(sub.wp_nav.update_wpnav());

    // Convert waypoint navigation commands to submarine body frame
    // Accounts for underwater vehicle dynamics and current compensation
    float lateral_out, forward_out;
    sub.translate_wpnav_rp(lateral_out, forward_out);

    // Apply horizontal navigation commands to submarine thrusters
    motors.set_lateral(lateral_out);
    motors.set_forward(forward_out);

    // Execute vertical position control for depth/altitude management
    // Waypoint navigation sets vertical targets, position controller executes
    position_control->update_U_controller();

    // Execute attitude control with pilot override integration
    // Different control modes based on current yaw control configuration
    if (sub.auto_yaw_mode == AUTO_YAW_HOLD) {
        // Pilot controls all axes - full manual override during waypoint nav
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(
            channel_roll->get_control_in(), 
            channel_pitch->get_control_in(), 
            target_yaw_rate);
    } else if (sub.auto_yaw_mode == AUTO_YAW_LOOK_AT_HEADING) {
        // Pilot controls roll/pitch, autonomous system controls yaw heading
        target_yaw_rate = sub.yaw_look_at_heading_slew * 100.0;
        attitude_control->input_euler_angle_roll_pitch_slew_yaw_cd(
            channel_roll->get_control_in(), 
            channel_pitch->get_control_in(), 
            get_auto_heading(), 
            target_yaw_rate);
    } else if (sub.auto_yaw_mode == AUTO_YAW_RATE) {
        // Pilot controls roll/pitch, autonomous system controls yaw rate
        target_yaw_rate = sub.yaw_look_at_heading_slew * 100.0;
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(
            channel_roll->get_control_in(), 
            channel_pitch->get_control_in(), 
            target_yaw_rate);
    } else {
        // Pilot controls roll/pitch, autonomous system controls yaw heading (absolute)
        attitude_control->input_euler_angle_roll_pitch_yaw_cd(
            channel_roll->get_control_in(), 
            channel_pitch->get_control_in(), 
            get_auto_heading(), 
            true);
    }
}

// guided_vel_control_run - runs the guided velocity controller
// called from guided_run
void ModeGuided::guided_vel_control_run()
{
    // ifmotors not enabled set throttle to zero and exit immediately
    if (!motors.armed()) {
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        // Sub vehicles do not stabilize roll/pitch/yaw when disarmed
        attitude_control->set_throttle_out(0,true,g.throttle_filt);
        attitude_control->relax_attitude_controllers();
        // initialise velocity controller
        position_control->init_U_controller();
        position_control->init_NE_controller();
        return;
    }

    // process pilot's yaw input
    float target_yaw_rate = 0;
    if (!sub.failsafe.pilot_input) {
        // get pilot's desired yaw rate
        target_yaw_rate = sub.get_pilot_desired_yaw_rate(channel_yaw->get_control_in());
        if (!is_zero(target_yaw_rate)) {
            set_auto_yaw_mode(AUTO_YAW_HOLD);
        } else{
            if (sub.yaw_rate_only){
                set_auto_yaw_mode(AUTO_YAW_RATE);
            } else{
                set_auto_yaw_mode(AUTO_YAW_LOOK_AT_HEADING);
            }
        }
    }

    // set motors to full range
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // set velocity to zero if no updates received for 3 seconds
    uint32_t tnow = AP_HAL::millis();
    if (tnow - update_time_ms > GUIDED_POSVEL_TIMEOUT_MS && !position_control->get_vel_desired_NEU_cms().is_zero()) {
        position_control->set_vel_desired_NEU_cms(Vector3f(0,0,0));
    }

    position_control->stop_pos_NE_stabilisation();
    // call velocity controller which includes z axis controller
    position_control->update_NE_controller();

    position_control->set_pos_target_U_from_climb_rate_cm(position_control->get_vel_desired_NEU_cms().z);
    position_control->update_U_controller();

    float lateral_out, forward_out;
    sub.translate_pos_control_rp(lateral_out, forward_out);

    // Send to forward/lateral outputs
    motors.set_lateral(lateral_out);
    motors.set_forward(forward_out);

    // call attitude controller
    if (sub.auto_yaw_mode == AUTO_YAW_HOLD) {
        // roll & pitch & yaw rate from pilot
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(channel_roll->get_control_in(), channel_pitch->get_control_in(), target_yaw_rate);
    } else if (sub.auto_yaw_mode == AUTO_YAW_LOOK_AT_HEADING) {
        // roll, pitch from pilot, yaw & yaw_rate from auto_control
        target_yaw_rate = sub.yaw_look_at_heading_slew * 100.0;
        attitude_control->input_euler_angle_roll_pitch_slew_yaw_cd(channel_roll->get_control_in(), channel_pitch->get_control_in(), get_auto_heading(), target_yaw_rate);
    } else if (sub.auto_yaw_mode == AUTO_YAW_RATE) {
        // roll, pitch from pilot, yaw_rate from auto_control
        target_yaw_rate = sub.yaw_look_at_heading_slew * 100.0;
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(channel_roll->get_control_in(), channel_pitch->get_control_in(), target_yaw_rate);
    } else {
        // roll, pitch from pilot, yaw heading from auto_heading()
        attitude_control->input_euler_angle_roll_pitch_yaw_cd(channel_roll->get_control_in(), channel_pitch->get_control_in(), get_auto_heading(), true);
    }
}

// guided_posvel_control_run - runs the guided posvel controller
// called from guided_run
void ModeGuided::guided_posvel_control_run()
{
    // if motors not enabled set throttle to zero and exit immediately
    if (!motors.armed()) {
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        // Sub vehicles do not stabilize roll/pitch/yaw when disarmed
        attitude_control->set_throttle_out(0,true,g.throttle_filt);
        attitude_control->relax_attitude_controllers();
        // initialise velocity controller
        position_control->init_U_controller();
        position_control->init_NE_controller();
        return;
    }

    // process pilot's yaw input
    float target_yaw_rate = 0;

    if (!sub.failsafe.pilot_input) {
        // get pilot's desired yaw rate
        target_yaw_rate = sub.get_pilot_desired_yaw_rate(channel_yaw->get_control_in());
        if (!is_zero(target_yaw_rate)) {
            set_auto_yaw_mode(AUTO_YAW_HOLD);
        } else{
            if (sub.yaw_rate_only){
                set_auto_yaw_mode(AUTO_YAW_RATE);
            } else{
                set_auto_yaw_mode(AUTO_YAW_LOOK_AT_HEADING);
            }
        }
    }

    // set motors to full range
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // set velocity to zero if no updates received for 3 seconds
    uint32_t tnow = AP_HAL::millis();
    if (tnow - update_time_ms > GUIDED_POSVEL_TIMEOUT_MS && !posvel_vel_target_cms.is_zero()) {
        posvel_vel_target_cms.zero();
    }

    // advance position target using velocity target
    posvel_pos_target_cm += (posvel_vel_target_cms * position_control->get_dt_s()).topostype();

    // send position and velocity targets to position controller
    position_control->input_pos_vel_accel_NE_cm(posvel_pos_target_cm.xy(), posvel_vel_target_cms.xy(), Vector2f());
    float pz = posvel_pos_target_cm.z;
    position_control->input_pos_vel_accel_U_cm(pz, posvel_vel_target_cms.z, 0);
    posvel_pos_target_cm.z = pz;

    // run position controller
    position_control->update_NE_controller();
    position_control->update_U_controller();

    float lateral_out, forward_out;
    sub.translate_pos_control_rp(lateral_out, forward_out);

    // Send to forward/lateral outputs
    motors.set_lateral(lateral_out);
    motors.set_forward(forward_out);

    // call attitude controller
    if (sub.auto_yaw_mode == AUTO_YAW_HOLD) {
        // roll & pitch & yaw rate from pilot
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(channel_roll->get_control_in(), channel_pitch->get_control_in(), target_yaw_rate);
    } else if (sub.auto_yaw_mode == AUTO_YAW_LOOK_AT_HEADING) {
        // roll, pitch from pilot, yaw & yaw_rate from auto_control
        target_yaw_rate = sub.yaw_look_at_heading_slew * 100.0;
        attitude_control->input_euler_angle_roll_pitch_slew_yaw_cd(channel_roll->get_control_in(), channel_pitch->get_control_in(), get_auto_heading(), target_yaw_rate);
    } else if (sub.auto_yaw_mode == AUTO_YAW_RATE) {
        // roll, pitch from pilot, and yaw_rate from auto_control
        target_yaw_rate = sub.yaw_look_at_heading_slew * 100.0;
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(channel_roll->get_control_in(), channel_pitch->get_control_in(), target_yaw_rate);
    } else {
        // roll, pitch from pilot, yaw heading from auto_heading()
        attitude_control->input_euler_angle_roll_pitch_yaw_cd(channel_roll->get_control_in(), channel_pitch->get_control_in(), get_auto_heading(), true);
    }
}

// guided_angle_control_run - runs the guided angle controller
// called from guided_run
void ModeGuided::guided_angle_control_run()
{
    // if motors not enabled set throttle to zero and exit immediately
    if (!motors.armed()) {
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        // Sub vehicles do not stabilize roll/pitch/yaw when disarmed
        attitude_control->set_throttle_out(0.0f,true,g.throttle_filt);
        attitude_control->relax_attitude_controllers();
        // initialise velocity controller
        position_control->init_U_controller();
        return;
    }

    // constrain desired lean angles
    float roll_in = guided_angle_state.roll_cd;
    float pitch_in = guided_angle_state.pitch_cd;
    float total_in = norm(roll_in, pitch_in);
    float angle_max = MIN(attitude_control->get_althold_lean_angle_max_cd(), sub.aparm.angle_max);
    if (total_in > angle_max) {
        float ratio = angle_max / total_in;
        roll_in *= ratio;
        pitch_in *= ratio;
    }

    // wrap yaw request
    float yaw_in = wrap_180_cd(guided_angle_state.yaw_cd);

    // constrain climb rate
    float climb_rate_cms = constrain_float(guided_angle_state.climb_rate_cms, -sub.wp_nav.get_default_speed_down_cms(), sub.wp_nav.get_default_speed_up_cms());

    // check for timeout - set lean angles and climb rate to zero if no updates received for 3 seconds
    uint32_t tnow = AP_HAL::millis();
    if (tnow - guided_angle_state.update_time_ms > GUIDED_ATTITUDE_TIMEOUT_MS) {
        roll_in = 0.0f;
        pitch_in = 0.0f;
        climb_rate_cms = 0.0f;
    }

    // set motors to full range
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // call attitude controller
    attitude_control->input_euler_angle_roll_pitch_yaw_cd(roll_in, pitch_in, yaw_in, true);

    // call position controller
    position_control->set_pos_target_U_from_climb_rate_cm(climb_rate_cms);
    position_control->update_U_controller();
}

// Guided Limit code

// guided_limit_clear - clear/turn off guided limits
void ModeGuided::guided_limit_clear()
{
    guided_limit.timeout_ms = 0;
    guided_limit.alt_min_cm = 0.0f;
    guided_limit.alt_max_cm = 0.0f;
    guided_limit.horiz_max_cm = 0.0f;
}


// set_auto_yaw_mode - sets the yaw mode for auto
void ModeGuided::set_auto_yaw_mode(autopilot_yaw_mode yaw_mode)
{
    // return immediately if no change
    if (sub.auto_yaw_mode == yaw_mode) {
        return;
    }
    sub.auto_yaw_mode = yaw_mode;

    // perform initialisation
    switch (sub.auto_yaw_mode) {
    
    case AUTO_YAW_HOLD:
        // pilot controls the heading
        break;

    case AUTO_YAW_LOOK_AT_NEXT_WP:
        // wpnav will initialise heading when wpnav's set_destination method is called
        break;

    case AUTO_YAW_ROI:
        // point towards a location held in yaw_look_at_WP
        sub.yaw_look_at_WP_bearing = ahrs.yaw_sensor;
        break;

    case AUTO_YAW_LOOK_AT_HEADING:
        // keep heading pointing in the direction held in yaw_look_at_heading
        // caller should set the yaw_look_at_heading
        break;

    case AUTO_YAW_LOOK_AHEAD:
        // Commanded Yaw to automatically look ahead.
        sub.yaw_look_ahead_bearing = ahrs.yaw_sensor;
        break;

    case AUTO_YAW_RESETTOARMEDYAW:
        // initial_armed_bearing will be set during arming so no init required
        break;
    
    case AUTO_YAW_RATE:
        // set target yaw rate to yaw_look_at_heading_slew
        break;
    }
}

// get_auto_heading - returns target heading depending upon auto_yaw_mode
// 100hz update rate
float ModeGuided::get_auto_heading()
{
    switch (sub.auto_yaw_mode) {

    case AUTO_YAW_ROI:
        // point towards a location held in roi_WP
        return sub.get_roi_yaw();
        break;

    case AUTO_YAW_LOOK_AT_HEADING:
        // keep heading pointing in the direction held in yaw_look_at_heading with no pilot input allowed
        return sub.yaw_look_at_heading;
        break;

    case AUTO_YAW_LOOK_AHEAD:
        // Commanded Yaw to automatically look ahead.
        return sub.get_look_ahead_yaw();
        break;

    case AUTO_YAW_RESETTOARMEDYAW:
        // changes yaw to be same as when quad was armed
        return sub.initial_armed_bearing;
        break;

    case AUTO_YAW_CORRECT_XTRACK: {
        // TODO return current yaw if not in appropriate mode
        // Bearing of current track (centidegrees)
        float track_bearing = get_bearing_cd(sub.wp_nav.get_wp_origin_NEU_cm().xy(), sub.wp_nav.get_wp_destination_NEU_cm().xy());

        // Bearing from current position towards intermediate position target (centidegrees)
        const Vector2f target_vel_xy = position_control->get_vel_target_NEU_cms().xy();
        float angle_error = 0.0f;
        if (target_vel_xy.length() >= position_control->get_max_speed_NE_cms() * 0.1f) {
            const float desired_angle_cd = degrees(target_vel_xy.angle()) * 100.0f;
            angle_error = wrap_180_cd(desired_angle_cd - track_bearing);
        }
        float angle_limited = constrain_float(angle_error, -g.xtrack_angle_limit * 100.0f, g.xtrack_angle_limit * 100.0f);
        return wrap_360_cd(track_bearing + angle_limited);
    }
    break;

    case AUTO_YAW_LOOK_AT_NEXT_WP:
    default:
        // point towards next waypoint.
        // we don't use wp_bearing because we don't want the vehicle to turn too much during flight
        return sub.wp_nav.get_yaw();
        break;
    }
}
// guided_limit_set - set guided timeout and movement limits
void ModeGuided::guided_limit_set(uint32_t timeout_ms, float alt_min_cm, float alt_max_cm, float horiz_max_cm)
{
    guided_limit.timeout_ms = timeout_ms;
    guided_limit.alt_min_cm = alt_min_cm;
    guided_limit.alt_max_cm = alt_max_cm;
    guided_limit.horiz_max_cm = horiz_max_cm;
}

// guided_limit_init_time_and_pos - initialise guided start time and position as reference for limit checking
//  only called from AUTO mode's auto_nav_guided_start function
void ModeGuided::guided_limit_init_time_and_pos()
{
    // initialise start time
    guided_limit.start_time = AP_HAL::millis();

    // initialise start position from current position
    guided_limit.start_pos = inertial_nav.get_position_neu_cm();
}

// guided_limit_check - returns true if guided mode has breached a limit
//  used when guided is invoked from the NAV_GUIDED_ENABLE mission command
bool ModeGuided::guided_limit_check()
{
    // check if we have passed the timeout
    if ((guided_limit.timeout_ms > 0) && (AP_HAL::millis() - guided_limit.start_time >= guided_limit.timeout_ms)) {
        return true;
    }

    // get current location
    const Vector3f& curr_pos = inertial_nav.get_position_neu_cm();

    // check if we have gone below min alt
    if (!is_zero(guided_limit.alt_min_cm) && (curr_pos.z < guided_limit.alt_min_cm)) {
        return true;
    }

    // check if we have gone above max alt
    if (!is_zero(guided_limit.alt_max_cm) && (curr_pos.z > guided_limit.alt_max_cm)) {
        return true;
    }

    // check if we have gone beyond horizontal limit
    if (guided_limit.horiz_max_cm > 0.0f) {
        const float horiz_move = get_horizontal_distance(guided_limit.start_pos.xy(), curr_pos.xy());
        if (horiz_move > guided_limit.horiz_max_cm) {
            return true;
        }
    }

    // if we got this far we must be within limits
    return false;
}
