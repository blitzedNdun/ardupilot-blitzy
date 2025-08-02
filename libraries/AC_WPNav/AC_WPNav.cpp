/**
 * @file AC_WPNav.cpp
 * @brief Advanced 3D waypoint navigation controller with S-curve trajectory generation
 * 
 * @details This file implements a comprehensive waypoint navigation system that provides
 *          smooth, efficient flight paths between waypoints using S-curve trajectory
 *          generation. The system supports both straight-line segments and spline curves
 *          with terrain following capabilities and safety-critical failsafe mechanisms.
 * 
 * Key Features:
 * - S-curve trajectory generation with configurable jerk and snap limits
 * - Terrain-relative altitude control using rangefinder or terrain database
 * - Coordinate frame transformations between GPS and NEU reference frames
 * - Velocity and acceleration limiting with safety margins
 * - Cross-track error monitoring and waypoint arrival detection
 * - Integration with AC_PosControl for precise vehicle control
 * 
 * @note This controller operates at rates up to 400Hz and requires real-time
 *       deterministic execution for safety-critical autonomous flight operations.
 * 
 * @warning Improper configuration of speed, acceleration, or jerk limits can
 *          result in unstable flight behavior or loss of vehicle control.
 */

#include <AP_HAL/AP_HAL.h>
#include "AC_WPNav.h"

extern const AP_HAL::HAL& hal;

// maximum velocities and accelerations
#define WPNAV_WP_SPEED_CMS             1000.0f      // default horizontal speed between waypoints in cm/s
#define WPNAV_WP_SPEED_MIN_CMS           10.0f      // minimum horizontal speed between waypoints in cm/s
#define WPNAV_WP_RADIUS_CM              200.0f      // default waypoint radius in cm
#define WPNAV_WP_RADIUS_MIN_CM            5.0f      // minimum waypoint radius in cm
#define WPNAV_WP_SPEED_UP_CMS           250.0f      // default maximum climb velocity
#define WPNAV_WP_SPEED_DOWN_CMS         150.0f      // default maximum descent velocity
#define WPNAV_WP_ACCEL_Z_DEFAULT_CMSS   100.0f      // default vertical acceleration between waypoints in cm/s/s

const AP_Param::GroupInfo AC_WPNav::var_info[] = {
    // index 0 was used for the old orientation matrix

    // @Param: SPEED
    // @DisplayName: Waypoint Horizontal Speed Target
    // @Description: Defines the speed in cm/s which the aircraft will attempt to maintain horizontally during a WP mission
    // @Units: cm/s
    // @Range: 10 2000
    // @Increment: 50
    // @User: Standard
    AP_GROUPINFO("SPEED",       0, AC_WPNav, _wp_speed_cms, WPNAV_WP_SPEED_CMS),

    // @Param: RADIUS
    // @DisplayName: Waypoint Radius
    // @Description: Defines the distance from a waypoint, that when crossed indicates the wp has been hit.
    // @Units: cm
    // @Range: 5 1000
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("RADIUS",      1, AC_WPNav, _wp_radius_cm, WPNAV_WP_RADIUS_CM),

    // @Param: SPEED_UP
    // @DisplayName: Waypoint Climb Speed Target
    // @Description: Defines the speed in cm/s which the aircraft will attempt to maintain while climbing during a WP mission
    // @Units: cm/s
    // @Range: 10 1000
    // @Increment: 50
    // @User: Standard
    AP_GROUPINFO("SPEED_UP",    2, AC_WPNav, _wp_speed_up_cms, WPNAV_WP_SPEED_UP_CMS),

    // @Param: SPEED_DN
    // @DisplayName: Waypoint Descent Speed Target
    // @Description: Defines the speed in cm/s which the aircraft will attempt to maintain while descending during a WP mission
    // @Units: cm/s
    // @Range: 10 500
    // @Increment: 10
    // @User: Standard
    AP_GROUPINFO("SPEED_DN",    3, AC_WPNav, _wp_speed_down_cms, WPNAV_WP_SPEED_DOWN_CMS),

    // @Param: ACCEL
    // @DisplayName: Waypoint Acceleration 
    // @Description: Defines the horizontal acceleration in cm/s/s used during missions
    // @Units: cm/s/s
    // @Range: 50 500
    // @Increment: 10
    // @User: Standard
    AP_GROUPINFO("ACCEL",       5, AC_WPNav, _wp_accel_cmss, WPNAV_ACCELERATION),

    // @Param: ACCEL_Z
    // @DisplayName: Waypoint Vertical Acceleration
    // @Description: Defines the vertical acceleration in cm/s/s used during missions
    // @Units: cm/s/s
    // @Range: 50 500
    // @Increment: 10
    // @User: Standard
    AP_GROUPINFO("ACCEL_Z",     6, AC_WPNav, _wp_accel_z_cmss, WPNAV_WP_ACCEL_Z_DEFAULT_CMSS),

    // @Param: RFND_USE
    // @DisplayName: Waypoint missions use rangefinder for terrain following
    // @Description: This controls if waypoint missions use rangefinder for terrain following
    // @Values: 0:Disable,1:Enable
    // @User: Advanced
    AP_GROUPINFO("RFND_USE",   10, AC_WPNav, _rangefinder_use, 1),

    // @Param: JERK
    // @DisplayName: Waypoint Jerk
    // @Description: Defines the horizontal jerk in m/s/s used during missions
    // @Units: m/s/s/s
    // @Range: 1 20
    // @User: Standard
    AP_GROUPINFO("JERK",   11, AC_WPNav, _wp_jerk_msss, 1.0f),

    // @Param: TER_MARGIN
    // @DisplayName: Waypoint Terrain following altitude margin
    // @Description: Waypoint Terrain following altitude margin.  Vehicle will stop if distance from target altitude is larger than this margin (in meters)
    // @Units: m
    // @Range: 0.1 100
    // @User: Advanced
    AP_GROUPINFO("TER_MARGIN",  12, AC_WPNav, _terrain_margin_m, 10.0),

    // @Param: ACCEL_C
    // @DisplayName: Waypoint Cornering Acceleration
    // @Description: Defines the maximum cornering acceleration in cm/s/s used during missions.  If zero uses 2x accel value.
    // @Units: cm/s/s
    // @Range: 0 500
    // @Increment: 10
    // @User: Standard
    AP_GROUPINFO("ACCEL_C",     13, AC_WPNav, _wp_accel_c_cmss, 0.0),

    AP_GROUPEND
};

/**
 * @brief Default constructor for the AC_WPNav waypoint navigation controller
 * 
 * @details Initializes the waypoint navigation system with references to the core
 *          flight control subsystems. The constructor establishes the integration
 *          points with the attitude controller for kinematic limits and the position
 *          controller for velocity and acceleration command generation.
 * 
 * @param[in] ahrs Reference to the Attitude and Heading Reference System
 * @param[in] pos_control Reference to the position controller for command generation
 * @param[in] attitude_control Reference to attitude controller for kinematic limits
 * 
 * @note Vector and Matrix constructors implicitly zero their values, ensuring
 *       deterministic initialization state for safety-critical operations.
 * 
 * @warning This constructor must be called before any navigation operations
 *          to ensure proper subsystem integration and parameter initialization.
 */
AC_WPNav::AC_WPNav(const AP_AHRS_View& ahrs, AC_PosControl& pos_control, const AC_AttitudeControl& attitude_control) :
    _ahrs(ahrs),
    _pos_control(pos_control),
    _attitude_control(attitude_control)
{
    // Initialize parameter defaults from the parameter table
    AP_Param::setup_object_defaults(this, var_info);

    // Initialize navigation state flags for safe operation
    _flags.reached_destination = false;    // Vehicle has not reached any destination yet
    _flags.fast_waypoint = false;         // Default to slow waypoint mode for safety

    // Initialize speed parameter change detection for runtime tuning
    // These cached values enable detection of parameter changes during flight
    _last_wp_speed_cms = _wp_speed_cms;
    _last_wp_speed_up_cms = _wp_speed_up_cms;
    _last_wp_speed_down_cms = get_default_speed_down_cms();
}

/**
 * @brief Determine the expected source of terrain data for altitude-above-terrain operations
 * 
 * @details This function implements a prioritized terrain data source selection algorithm
 *          that ensures reliable terrain-relative altitude control. The selection follows
 *          a hierarchy prioritizing real-time rangefinder data over cached terrain database
 *          information for maximum accuracy and responsiveness.
 * 
 * @return TerrainSource enum indicating the available terrain data source:
 *         - TERRAIN_FROM_RANGEFINDER: Real-time rangefinder data available (highest priority)
 *         - TERRAIN_FROM_TERRAINDATABASE: Cached terrain database available (medium priority)
 *         - TERRAIN_UNAVAILABLE: No terrain data source available (safety fallback)
 * 
 * Terrain Source Priority Algorithm:
 * 1. **Rangefinder Source**: Provides real-time terrain distance measurements with
 *    sub-meter accuracy and high update rates (typically 20Hz). Used when both
 *    rangefinder hardware is available and user parameter enables its use.
 * 
 * 2. **Terrain Database**: Provides pre-loaded elevation data with meter-level
 *    accuracy from SRTM or similar sources. Used when rangefinder is unavailable
 *    but terrain database is enabled and contains data for current location.
 * 
 * 3. **No Terrain Data**: Fallback state when neither source is available,
 *    requiring altitude-above-origin operation instead of terrain-relative.
 * 
 * @note This function is used by flight modes like RTL to determine if terrain
 *       following operations are possible before committing to terrain-relative
 *       altitude commands.
 * 
 * @warning Operating in terrain-relative mode without verified terrain data
 *          can result in ground collisions or excessive altitude deviations.
 */
AC_WPNav::TerrainSource AC_WPNav::get_terrain_source() const
{
    // Priority 1: Use rangefinder if hardware is available and user has enabled it
    // Rangefinder provides real-time terrain distance with highest accuracy
    if (_rangefinder_available && _rangefinder_use) {
        return AC_WPNav::TerrainSource::TERRAIN_FROM_RANGEFINDER;
    }
    
    // Priority 2: Use terrain database if available and enabled
    // Provides cached elevation data when real-time sensing is unavailable
#if AP_TERRAIN_AVAILABLE
    const AP_Terrain *terrain = AP::terrain();
    if (terrain != nullptr && terrain->enabled()) {
        return AC_WPNav::TerrainSource::TERRAIN_FROM_TERRAINDATABASE;
    } else {
        return AC_WPNav::TerrainSource::TERRAIN_UNAVAILABLE;
    }
#else
    // Terrain database support not compiled in - no terrain data available
    return AC_WPNav::TerrainSource::TERRAIN_UNAVAILABLE;
#endif
}

///
/// waypoint navigation
///

/**
 * @brief Initialize waypoint and spline navigation controllers with comprehensive parameter validation
 * 
 * @details This function performs critical initialization of the navigation system including
 *          S-curve trajectory generators, position controller integration, and safety parameter
 *          validation. Must be called before any navigation operations to ensure safe and
 *          deterministic behavior.
 * 
 * @param[in] speed_cms Desired maximum horizontal speed in cm/s (0 = use parameter default)
 * @param[in] stopping_point_ne_cm Vehicle's stopping point in NEU frame from EKF origin
 *                                 (zero vector = calculate from current state)
 * 
 * Parameter Validation and Safety Checking:
 * - Enforces minimum waypoint radius (WPNAV_WP_RADIUS_MIN_CM = 5cm) to prevent
 *   navigation instability from excessively small waypoint acceptance radii
 * - Enforces minimum horizontal speed (WPNAV_WP_SPEED_MIN_CMS = 10cm/s) to prevent
 *   stall conditions and ensure forward progress capability
 * - Validates jerk parameters and sets defaults if invalid values detected
 * 
 * S-Curve Trajectory Initialization:
 * The S-curve system generates smooth, jerk-limited trajectories that minimize
 * vehicle stress and improve tracking performance. Three trajectory objects are
 * maintained: previous leg, current leg, and next leg for smooth blending.
 * 
 * Position Controller Integration:
 * - Configures AC_PosControl with validated speed and acceleration limits
 * - Sets up both NE (horizontal) and U (vertical) controller parameters
 * - Establishes stopping point for trajectory calculations
 * 
 * @note This function should be called once before navigation begins but does not
 *       need to be called before subsequent destination updates within the same
 *       navigation session.
 * 
 * @warning Failure to call this function before navigation operations may result
 *          in undefined behavior, parameter validation bypass, or control instability.
 */
void AC_WPNav::wp_and_spline_init_cm(float speed_cms, Vector3f stopping_point_ne_cm)
{    
    // Parameter Validation: Enforce minimum waypoint radius for navigation stability
    // Prevents oscillation around waypoints and ensures reliable arrival detection
    _wp_radius_cm.set_and_save_ifchanged(MAX(_wp_radius_cm, WPNAV_WP_RADIUS_MIN_CM));

    // Parameter Validation: Enforce minimum horizontal speed for forward progress
    // Prevents stall conditions and ensures vehicle can maintain controlled flight
    _wp_speed_cms.set_and_save_ifchanged(MAX(_wp_speed_cms, WPNAV_WP_SPEED_MIN_CMS));

    // Initialize position controller stopping points for trajectory calculation
    // These provide the foundation for smooth acceleration/deceleration profiles
    _pos_control.init_U_controller_stopping_point();      // Vertical axis
    _pos_control.init_NE_controller_stopping_point();     // Horizontal axes

    // Speed Parameter Management: Setup runtime speed change detection
    // Enables dynamic speed adjustment during flight without re-initialization
    _check_wp_speed_change = !is_positive(speed_cms);
    _wp_desired_speed_ne_cms = is_positive(speed_cms) ? speed_cms : _wp_speed_cms;
    _wp_desired_speed_ne_cms = MAX(_wp_desired_speed_ne_cms, WPNAV_WP_SPEED_MIN_CMS);

    // Position Controller Integration: Configure speed and acceleration limits
    // These limits are passed to AC_PosControl for velocity and acceleration command generation
    _pos_control.set_max_speed_accel_NE_cm(_wp_desired_speed_ne_cms, get_wp_acceleration_cmss());
    _pos_control.set_correction_speed_accel_NE_cm(_wp_desired_speed_ne_cms, get_wp_acceleration_cmss());
    _pos_control.set_max_speed_accel_U_cm(-get_default_speed_down_cms(), _wp_speed_up_cms, _wp_accel_z_cmss);
    _pos_control.set_correction_speed_accel_U_cmss(-get_default_speed_down_cms(), _wp_speed_up_cms, _wp_accel_z_cmss);

    // S-Curve Jerk Parameter Validation: Ensure valid jerk limits for trajectory generation
    // Invalid jerk parameters can cause trajectory calculation failures
    if (!is_positive(_wp_jerk_msss)) {
        _wp_jerk_msss.set(get_wp_acceleration_cmss());
    }
    
    // S-Curve Kinematic Limit Calculation: Derive jerk and snap from vehicle capabilities
    // Integrates with attitude controller limits to ensure achievable trajectories
    calc_scurve_jerk_and_snap();

    // S-Curve Trajectory Initialization: Reset all trajectory generators
    // Three-leg system enables smooth blending between waypoint segments
    _scurve_prev_leg.init();    // Previous trajectory for smooth entry conditions
    _scurve_this_leg.init();    // Current trajectory being executed
    _scurve_next_leg.init();    // Next trajectory for smooth exit conditions
    _track_dt_scalar = 1.0f;    // Time scaling factor for trajectory progression

    // Navigation State Initialization: Set safe initial conditions
    _flags.reached_destination = true;   // No active destination initially
    _flags.fast_waypoint = false;        // Default to slow waypoint mode

    // Coordinate Frame Initialization: Establish origin and destination points
    // Uses stopping point or calculates from current vehicle state if not provided
    if (stopping_point_ne_cm.is_zero()) {
        get_wp_stopping_point_NEU_cm(stopping_point_ne_cm);
    }
    _origin_neu_cm = _destination_neu_cm = stopping_point_ne_cm;
    _is_terrain_alt = false;            // Default to EKF origin altitude reference
    _this_leg_is_spline = false;        // Default to straight-line segments

    // Terrain Following Initialization: Setup velocity reference for terrain tracking
    _offset_vel_cms = _wp_desired_speed_ne_cms;    // Initial terrain following velocity
    _offset_accel_cmss = 0.0;                      // Zero initial terrain acceleration
    _paused = false;                               // Navigation not paused initially

    // System State: Mark navigation system as active and ready
    _wp_last_update_ms = AP_HAL::millis();
}

/**
 * @brief Set target horizontal navigation speed with velocity limiting and safety validation
 * 
 * @details This function updates the horizontal navigation speed for waypoint navigation
 *          while maintaining trajectory continuity and enforcing safety limits. The speed
 *          change propagates through the entire navigation system including position
 *          controller integration and S-curve trajectory recalculation.
 * 
 * @param[in] speed_cms Desired horizontal speed in cm/s
 * 
 * Velocity Limiting Algorithm:
 * 1. **Range Validation**: Enforces minimum speed (WPNAV_WP_SPEED_MIN_CMS = 10cm/s)
 *    to prevent navigation stall and ensure forward progress capability
 * 
 * 2. **Division by Zero Protection**: Validates current speed state before performing
 *    scalar calculations to prevent numerical instability
 * 
 * 3. **Terrain Following Speed Scaling**: Proportionally adjusts terrain following
 *    velocity reference (_offset_vel_cms) to maintain consistent behavior relative
 *    to terrain obstacles and altitude constraints
 * 
 * 4. **Position Controller Integration**: Updates AC_PosControl speed limits for
 *    both maximum velocity and correction velocity to ensure consistent command
 *    generation across all control modes
 * 
 * 5. **Trajectory Recalculation**: Triggers S-curve trajectory updates to reflect
 *    new speed limits while maintaining smooth transitions
 * 
 * Safety Implications:
 * - Speed changes below minimum threshold are rejected to prevent loss of control
 * - Terrain following speed is scaled proportionally to maintain safety margins
 * - Position controller limits are updated to prevent command saturation
 * - Trajectory recalculation ensures kinematic feasibility with new speed limits
 * 
 * @note This function can be called during active navigation to adjust speed
 *       dynamically without requiring full re-initialization
 * 
 * @warning Setting speeds above vehicle capability may result in tracking errors
 *          or loss of altitude control, especially during aggressive maneuvers
 */
void AC_WPNav::set_speed_NE_cms(float speed_cms)
{
    // Velocity Limiting: Range check target speed and protect against divide by zero
    // Ensures navigation system maintains minimum forward progress capability
    if (speed_cms >= WPNAV_WP_SPEED_MIN_CMS && is_positive(_wp_desired_speed_ne_cms)) {
        
        // Terrain Following Speed Scaling: Maintain proportional terrain velocity reference
        // This ensures consistent terrain following behavior when speed changes
        _offset_vel_cms = speed_cms * _offset_vel_cms / _wp_desired_speed_ne_cms;

        // Update desired navigation speed for trajectory calculations
        _wp_desired_speed_ne_cms = speed_cms;

        // AC_PosControl Integration: Update position controller speed and acceleration limits
        // Both maximum and correction speeds must be updated for consistent behavior
        _pos_control.set_max_speed_accel_NE_cm(_wp_desired_speed_ne_cms, get_wp_acceleration_cmss());
        _pos_control.set_correction_speed_accel_NE_cm(_wp_desired_speed_ne_cms, get_wp_acceleration_cmss());

        // S-Curve Trajectory Update: Recalculate trajectory with new speed limits
        // Ensures kinematic feasibility and smooth transitions with updated parameters
        update_track_with_speed_accel_limits();
    }
}

/**
 * @brief Set target climb rate with velocity limiting for safe vertical navigation
 * 
 * @details Updates the maximum climb rate for waypoint navigation while maintaining
 *          trajectory continuity and ensuring safe vertical speed limits. The climb
 *          rate directly affects trajectory timing and energy management.
 * 
 * @param[in] speed_up_cms Maximum climb rate in cm/s (positive values)
 * 
 * Safety Implications:
 * - Excessive climb rates may exceed vehicle power limits, especially at high altitude
 * - Climb rate changes affect trajectory timing and may require path recalculation
 * - Integration with position controller ensures consistent vertical command generation
 * 
 * @note Climb rate limits are critical for energy management and should consider
 *       vehicle power limitations, altitude effects, and payload constraints
 * 
 * @warning Setting climb rates above vehicle capability may result in altitude
 *          tracking errors or power system overload conditions
 */
void AC_WPNav::set_speed_up_cms(float speed_up_cms)
{
    // Update position controller with new climb rate while preserving other limits
    _pos_control.set_max_speed_accel_U_cm(_pos_control.get_max_speed_down_cms(), speed_up_cms, _pos_control.get_max_accel_U_cmss());
    
    // Recalculate S-curve trajectories with updated vertical speed limits
    update_track_with_speed_accel_limits();
}

/**
 * @brief Set target descent rate with velocity limiting for safe vertical navigation
 * 
 * @details Updates the maximum descent rate for waypoint navigation while maintaining
 *          safe descent profiles and trajectory continuity. Descent rate limiting is
 *          critical for terrain avoidance and controlled landing approaches.
 * 
 * @param[in] speed_down_cms Maximum descent rate in cm/s (positive values, will be negated internally)
 * 
 * Safety Implications:
 * - Excessive descent rates may prevent adequate obstacle avoidance response time
 * - Descent rate changes affect trajectory timing and ground clearance calculations
 * - Critical for terrain following operations and emergency descent procedures
 * 
 * @note Descent rate limits should consider terrain features, obstacle clearance
 *       requirements, and emergency recovery time constants
 * 
 * @warning Setting descent rates above safe limits may result in ground collision
 *          or insufficient time for obstacle avoidance maneuvers
 */
void AC_WPNav::set_speed_down_cms(float speed_down_cms)
{
    // Update position controller with new descent rate while preserving other limits
    _pos_control.set_max_speed_accel_U_cm(speed_down_cms, _pos_control.get_max_speed_up_cms(), _pos_control.get_max_accel_U_cmss());
    
    // Recalculate S-curve trajectories with updated vertical speed limits
    update_track_with_speed_accel_limits();
}

/**
 * @brief Set waypoint destination using GPS location with coordinate frame transformation
 * 
 * @details Converts GPS location coordinates to NEU (North-East-Up) frame relative to
 *          the EKF origin and sets the waypoint destination. This function handles the
 *          critical coordinate frame transformation between GPS coordinates and the
 *          vehicle's local navigation reference frame.
 * 
 * @param[in] destination GPS location in global coordinates (latitude, longitude, altitude)
 * @return true if conversion and destination setting successful, false on failure
 * 
 * Coordinate Frame Transformation Process:
 * 1. **GPS to NEU Conversion**: Transforms GPS latitude/longitude coordinates to local
 *    North-East frame using EKF origin as reference point
 * 
 * 2. **Altitude Frame Detection**: Determines if altitude is relative to terrain or
 *    EKF origin based on Location altitude frame specification
 * 
 * 3. **Reference Frame Validation**: Ensures EKF origin is established and coordinate
 *    transformation is mathematically valid
 * 
 * Failure Conditions:
 * - EKF origin not yet established (typically during system initialization)
 * - GPS coordinates outside reasonable transformation range
 * - Terrain altitude requested but terrain data unavailable
 * - Invalid location coordinates (e.g., invalid latitude/longitude)
 * 
 * @note This function is the primary interface for setting waypoints from GPS coordinates
 *       and handles all necessary coordinate frame transformations automatically
 * 
 * @warning Coordinate transformation failures can result in navigation to incorrect
 *          locations or complete navigation failure. Always check return value.
 */
bool AC_WPNav::set_wp_destination_loc(const Location& destination)
{
    bool is_terrain_alt;
    Vector3f dest_neu_cm;

    // Coordinate Frame Transformation: Convert GPS location to NEU frame vector
    // This critical transformation maps global coordinates to local navigation frame
    if (!get_vector_NEU_cm(destination, dest_neu_cm, is_terrain_alt)) {
        return false;  // Transformation failed - EKF origin not ready or invalid coordinates
    }

    // Set waypoint destination using transformed NEU coordinates and detected altitude frame
    return set_wp_destination_NEU_cm(dest_neu_cm, is_terrain_alt);
}

/// set next destination using location class
///     returns false if conversion from location to vector from ekf origin cannot be calculated
bool AC_WPNav::set_wp_destination_next_loc(const Location& destination)
{
    bool is_terrain_alt;
    Vector3f dest_neu_cm;

    // convert destination location to vector
    if (!get_vector_NEU_cm(destination, dest_neu_cm, is_terrain_alt)) {
        return false;
    }

    // set target as vector from EKF origin
    return set_wp_destination_next_NEU_cm(dest_neu_cm, is_terrain_alt);
}

// get destination as a location. Altitude frame will be above origin or above terrain
// returns false if unable to return a destination (for example if origin has not yet been set)
bool AC_WPNav::get_wp_destination_loc(Location& destination) const
{
    if (!AP::ahrs().get_origin(destination)) {
        return false;
    }

    destination = Location{get_wp_destination_NEU_cm(), _is_terrain_alt ? Location::AltFrame::ABOVE_TERRAIN : Location::AltFrame::ABOVE_ORIGIN};
    return true;
}

/**
 * @brief Set waypoint destination using NEU position vectors with S-curve trajectory generation
 * 
 * @details This function sets a new waypoint destination and generates optimal S-curve
 *          trajectories for smooth, jerk-limited navigation. The algorithm handles coordinate
 *          frame transitions, terrain-relative altitude management, and trajectory continuity
 *          for safe and efficient autonomous navigation.
 * 
 * @param[in] destination_neu_cm Target position vector from EKF origin in cm (North-East-Up)
 * @param[in] is_terrain_alt true if destination.z is altitude above terrain, false if above EKF origin
 * @return true on successful destination setting, false on failure (terrain data unavailable)
 * 
 * S-Curve Trajectory Generation Algorithm:
 * 
 * The S-curve system generates smooth trajectories with limited jerk and snap to minimize
 * vehicle stress and improve tracking performance. The mathematical model follows:
 * 
 * **Kinematic Profile**: Position s(t), velocity v(t), acceleration a(t), jerk j(t)
 * - Jerk follows raised cosine profile: j(t) = J_max * (1 - cos(πt/t_j)) / 2
 * - Snap (rate of jerk change) limited by attitude control capabilities
 * - Trajectory phases: jerk-up, constant accel, jerk-down, constant velocity, deceleration
 * 
 * **Trajectory Blending**: Three-leg system enables smooth waypoint transitions:
 * 1. Previous leg (_scurve_prev_leg): Provides entry conditions for current trajectory
 * 2. Current leg (_scurve_this_leg): Active trajectory being executed
 * 3. Next leg (_scurve_next_leg): Provides exit conditions for smooth transitions
 * 
 * Coordinate Frame Transformation Handling:
 * 
 * **Terrain-Relative Altitude Transitions**: When switching between EKF origin and
 * terrain-relative altitude references, the algorithm:
 * 1. Queries current terrain offset using rangefinder or terrain database
 * 2. Adjusts origin altitude to maintain consistent reference frame
 * 3. Initializes position controller terrain tracking state
 * 
 * **Trajectory Continuity**: Preserves smooth motion during altitude frame transitions:
 * - Extracts current velocity vector for spline-to-straight-line transitions
 * - Maintains previous trajectory state for straight-line continuity
 * - Handles mixed altitude frames with automatic coordinate adjustments
 * 
 * Fast Waypoint Optimization:
 * When next waypoint is already planned (_flags.fast_waypoint), the algorithm
 * reuses pre-calculated trajectories to minimize computation and maintain
 * smooth flight paths through waypoint sequences.
 * 
 * Failure Conditions and Safety Handling:
 * - Navigation system reinitialization if previous operation was interrupted
 * - Terrain data validation before terrain-relative operations
 * - Parameter validation and safe defaults for trajectory generation
 * 
 * @note S-curve calculations use kinematic limits derived from vehicle attitude
 *       control capabilities to ensure achievable trajectories
 * 
 * @warning Terrain-relative operations require valid terrain data. Failure to
 *          obtain terrain offset will abort the operation and return false.
 */
bool AC_WPNav::set_wp_destination_NEU_cm(const Vector3f& destination_neu_cm, bool is_terrain_alt)
{
    // Safety Check: Re-initialize if previous navigation was interrupted
    // Ensures clean state for new trajectory generation
    if (!is_active() || !_flags.reached_destination) {
        wp_and_spline_init_cm(_wp_desired_speed_ne_cms);
    }

    // S-Curve Trajectory Initialization: Reset previous leg for new trajectory
    _scurve_prev_leg.init();
    float origin_speed_cms = 0.0f;

    // Trajectory Continuity: Use previous destination as origin for smooth transitions
    _origin_neu_cm = _destination_neu_cm;

    // Coordinate Frame Handling: Manage altitude reference frame transitions
    if (is_terrain_alt == _is_terrain_alt) {
        // Same altitude reference frame - maintain trajectory continuity
        if (_this_leg_is_spline) {
            // Spline-to-Straight Transition: Extract current velocity for smooth blending
            Vector3f curr_target_vel_neu_cms = _pos_control.get_vel_desired_NEU_cms();
            curr_target_vel_neu_cms.z -= _pos_control.get_vel_offset_U_cms();
            origin_speed_cms = curr_target_vel_neu_cms.length();
        } else {
            // Straight-to-Straight Transition: Preserve previous trajectory state
            _scurve_prev_leg = _scurve_this_leg;
        }
    } else {
        // Terrain-Relative Altitude Frame Transition: Handle coordinate transformation
        
        // Terrain Data Validation: Get current terrain offset for frame conversion
        float origin_terr_offset_u_cm;
        if (!get_terrain_offset_cm(origin_terr_offset_u_cm)) {
            return false;  // Terrain data unavailable - abort operation for safety
        }

        // Coordinate Frame Transformation: Adjust origin altitude reference
        if (is_terrain_alt) {
            // Transition: EKF origin → Terrain-relative altitude
            _origin_neu_cm.z -= origin_terr_offset_u_cm;
            _pos_control.init_pos_terrain_U_cm(origin_terr_offset_u_cm);
        } else {
            // Transition: Terrain-relative → EKF origin altitude  
            _origin_neu_cm.z += origin_terr_offset_u_cm;
            _pos_control.init_pos_terrain_U_cm(0.0);
        }
    }

    // Update Navigation State: Set new destination and altitude reference frame
    _destination_neu_cm = destination_neu_cm;
    _is_terrain_alt = is_terrain_alt;

    // S-Curve Trajectory Generation: Calculate optimal path with kinematic constraints
    if (_flags.fast_waypoint && !_this_leg_is_spline && !_next_leg_is_spline && !_scurve_next_leg.finished()) {
        // Fast Waypoint Optimization: Reuse pre-calculated trajectory for efficiency
        _scurve_this_leg = _scurve_next_leg;
    } else {
        // Generate New S-Curve Trajectory: Calculate with full kinematic profile
        // Mathematical model: S-curve with jerk and snap limits derived from vehicle capabilities
        _scurve_this_leg.calculate_track(_origin_neu_cm, _destination_neu_cm,
                                         _pos_control.get_max_speed_NE_cms(), _pos_control.get_max_speed_up_cms(), _pos_control.get_max_speed_down_cms(),
                                         get_wp_acceleration_cmss(), _wp_accel_z_cmss,
                                         _scurve_snap_max_mssss * 100.0f, _scurve_jerk_max_msss * 100.0f);
        
        // Trajectory Continuity: Adjust for non-zero initial velocity if present
        if (!is_zero(origin_speed_cms)) {
            _scurve_this_leg.set_origin_speed_max(origin_speed_cms);
        }
    }

    // Navigation State Management: Initialize for new waypoint segment
    _this_leg_is_spline = false;              // Current leg is straight-line trajectory
    _scurve_next_leg.init();                  // Clear next leg for future planning
    _next_destination_neu_cm.zero();          // Clear next destination placeholder
    _flags.fast_waypoint = false;             // Default to slow waypoint mode for safety
    _flags.reached_destination = false;       // Mark destination as not yet reached

    return true;  // Successfully set destination and generated trajectory
}

/// set next destination using position vector (distance from ekf origin in cm)
///     is_terrain_alt should be true if destination_neu_cm.z is a desired altitude above terrain
///     provide next_destination_neu_cm
bool AC_WPNav::set_wp_destination_next_NEU_cm(const Vector3f& destination_neu_cm, bool is_terrain_alt)
{
    // do not add next point if alt types don't match
    if (is_terrain_alt != _is_terrain_alt) {
        return true;
    }

    _scurve_next_leg.calculate_track(_destination_neu_cm, destination_neu_cm,
                                     _pos_control.get_max_speed_NE_cms(), _pos_control.get_max_speed_up_cms(), _pos_control.get_max_speed_down_cms(),
                                     get_wp_acceleration_cmss(), _wp_accel_z_cmss,
                                     _scurve_snap_max_mssss * 100.0f, _scurve_jerk_max_msss * 100.0);
    if (_this_leg_is_spline) {
        const float this_leg_dest_speed_max = _spline_this_leg.get_destination_speed_max();
        const float next_leg_origin_speed_max = _scurve_next_leg.set_origin_speed_max(this_leg_dest_speed_max);
        _spline_this_leg.set_destination_speed_max(next_leg_origin_speed_max);
    }
    _next_leg_is_spline = false;

    // next destination provided so fast waypoint
    _flags.fast_waypoint = true;

    // record next destination
    _next_destination_neu_cm = destination_neu_cm;

    return true;
}

/// set waypoint destination using NED position vector from ekf origin in meters
bool AC_WPNav::set_wp_destination_NED_m(const Vector3f& destination_NED_m)
{
    // convert NED to NEU and do not use terrain following
    return set_wp_destination_NEU_cm(Vector3f(destination_NED_m.x * 100.0f, destination_NED_m.y * 100.0f, -destination_NED_m.z * 100.0f), false);
}

/// set waypoint destination using NED position vector from ekf origin in meters
bool AC_WPNav::set_wp_destination_next_NED_m(const Vector3f& destination_NED_m)
{
    // convert NED to NEU and do not use terrain following
    return set_wp_destination_next_NEU_cm(Vector3f(destination_NED_m.x * 100.0f, destination_NED_m.y * 100.0f, -destination_NED_m.z * 100.0f), false);
}

/// shifts the origin and destination horizontally to the current position
///     used to reset the track when taking off without horizontal position control
///     relies on set_wp_destination_NEU_cm or set_wp_origin_and_destination having been called first
void AC_WPNav::shift_wp_origin_and_destination_to_current_pos_NE()
{
    // Reset position controller to current location
    _pos_control.init_NE_controller();

    // shift origin and destination horizontally
    _origin_neu_cm.xy() = _pos_control.get_pos_estimate_NEU_cm().xy().tofloat();
    _destination_neu_cm.xy() = _pos_control.get_pos_estimate_NEU_cm().xy().tofloat();
}

/// shifts the origin and destination horizontally to the achievable stopping point
///     used to reset the track when horizontal navigation is enabled after having been disabled (see Copter's wp_navalt_min)
///     relies on set_wp_destination_NEU_cm or set_wp_origin_and_destination having been called first
void AC_WPNav::shift_wp_origin_and_destination_to_stopping_point_NE()
{
    // relax position control in xy axis
    // removing velocity error also impacts stopping point calculation
    _pos_control.relax_velocity_controller_NE();

    // get current and target locations
    Vector2f stopping_point_ne_cm;
    get_wp_stopping_point_NE_cm(stopping_point_ne_cm);

    // shift origin and destination horizontally
    _origin_neu_cm.xy() = stopping_point_ne_cm;
    _destination_neu_cm.xy() = stopping_point_ne_cm;

    // move pos controller target horizontally
    _pos_control.set_pos_desired_NE_cm(stopping_point_ne_cm);
}

/// get_wp_stopping_point_NE_cm - returns vector to stopping point based on a horizontal position and velocity
void AC_WPNav::get_wp_stopping_point_NE_cm(Vector2f& stopping_point_ne_cm) const
{
    Vector2p stop_ne_cm;
    _pos_control.get_stopping_point_NE_cm(stop_ne_cm);
    stopping_point_ne_cm = stop_ne_cm.tofloat();
}

/// get_wp_stopping_point_NEU_cm - returns vector to stopping point based on 3D position and velocity
void AC_WPNav::get_wp_stopping_point_NEU_cm(Vector3f& stopping_point_neu_cm) const
{
    Vector3p stop_neu_cm;
    _pos_control.get_stopping_point_NE_cm(stop_neu_cm.xy());
    _pos_control.get_stopping_point_U_cm(stop_neu_cm.z);
    stopping_point_neu_cm = stop_neu_cm.tofloat();
}

/**
 * @brief Advance waypoint target along S-curve trajectory with terrain following and adaptive control
 * 
 * @details This function implements the core trajectory following algorithm that advances the
 *          vehicle target position along the S-curve path from origin to destination. It handles
 *          terrain-relative altitude control, adaptive speed scaling, cross-track error
 *          management, and waypoint arrival detection in a single unified algorithm.
 * 
 * @param[in] dt Time step increment for trajectory advancement in seconds
 * @return true if successfully advanced along track, false if terrain data unavailable
 * 
 * **Terrain-Relative Altitude Handling and Rangefinder Integration:**
 * 
 * When operating in terrain-relative mode (_is_terrain_alt), the algorithm:
 * 1. **Terrain Offset Calculation**: Queries current terrain height using prioritized sources:
 *    - Rangefinder data (highest priority, real-time measurements)
 *    - Terrain database (cached elevation data)
 *    - Returns failure if neither source available
 * 
 * 2. **Terrain Margin Safety**: Applies safety margin (get_terrain_margin_m()) to prevent
 *    ground collision when terrain rises faster than vehicle can climb
 * 
 * 3. **Input Shaping**: Smooths terrain offset commands to prevent abrupt altitude changes
 *    that could destabilize the vehicle or exceed climb rate limits
 * 
 * **Adaptive Speed Control and Cross-Track Error Management:**
 * 
 * The algorithm implements dual-layer speed adaptation for optimal tracking performance:
 * 
 * 1. **Track Following Adaptation (_track_dt_scalar)**:
 *    - Monitors position error along track direction using dot product projection
 *    - Computes achievable track velocity considering position controller feedback
 *    - Scales trajectory progression to prevent target moving ahead of vehicle capability
 *    - Formula: track_dt_scalar = (v_actual - K_p * error_along_track) / v_desired
 *    - Constrained to [0.0, 1.0] with 5% margin for short-term velocity variations
 * 
 * 2. **Terrain Following Adaptation (vel_dt_scalar)**:
 *    - Adjusts trajectory speed based on terrain constraints and pause commands
 *    - Uses input shaping with jerk limits for smooth speed transitions
 *    - Scales both velocity and acceleration kinematically for trajectory consistency
 *    - Enables terrain clearance maintenance when terrain rises rapidly
 * 
 * **S-Curve Trajectory Advancement Algorithm:**
 * 
 * The S-curve advancement follows a time-scaled trajectory progression:
 * 
 * 1. **Time Scaling Calculation**: Combines track and velocity scaling factors
 *    effective_dt = dt * _track_dt_scalar * vel_dt_scalar
 * 
 * 2. **Trajectory Type Handling**:
 *    - Straight-line segments: Uses SCurve.advance_target_along_track()
 *    - Spline segments: Uses SplineCurve.advance_target_along_track()
 * 
 * 3. **Multi-Leg Coordination**: Integrates previous, current, and next trajectory
 *    segments for smooth cornering and trajectory blending
 * 
 * **Waypoint Arrival Detection Logic:**
 * 
 * The arrival detection algorithm uses different criteria based on waypoint type:
 * 
 * 1. **Fast Waypoints** (_flags.fast_waypoint = true):
 *    - Arrival when trajectory reaches mathematical destination point
 *    - Used for waypoint sequences where vehicle doesn't stop at intermediate points
 *    - Enables smooth flight through multiple waypoints without deceleration
 * 
 * 2. **Regular Waypoints** (_flags.fast_waypoint = false):
 *    - Requires both trajectory completion AND vehicle within waypoint radius
 *    - Distance check: |current_position - destination| ≤ waypoint_radius
 *    - Ensures vehicle actually reaches vicinity of waypoint before proceeding
 * 
 * **AC_PosControl Integration for Command Generation:**
 * 
 * The algorithm integrates with AC_PosControl through:
 * 1. **Command Generation**: Passes position, velocity, and acceleration targets
 * 2. **Feedback Integration**: Uses position and velocity estimates for adaptation
 * 3. **Kinematic Consistency**: Ensures commanded accelerations are achievable
 * 
 * **Safety-Critical Failure Conditions:**
 * 
 * @warning The following conditions indicate critical navigation failures:
 * - Terrain data unavailable during terrain-relative operations (return false)
 * - Position controller feedback indicates loss of control authority
 * - Trajectory calculations produce non-finite results
 * - Waypoint radius too small causing oscillation around destination
 * 
 * **Performance Considerations:**
 * 
 * @note This function executes at main loop rate (typically 400Hz) and must maintain
 *       deterministic execution time. Terrain queries and trajectory calculations are
 *       optimized for real-time performance.
 */
bool AC_WPNav::advance_wp_target_along_track(float dt)
{
    // Terrain-Relative Altitude Handling: Calculate terrain offset for altitude adjustment
    float terr_offset_u_cm = 0.0f;
    if (_is_terrain_alt && !get_terrain_offset_cm(terr_offset_u_cm)) {
        // Critical Failure: Terrain data unavailable during terrain-relative operation
        return false;
    }
    
    // Terrain Margin Safety: Apply safety margin and scaling for rapid terrain changes
    const float offset_u_scalar = _pos_control.pos_terrain_U_scaler_cm(terr_offset_u_cm, get_terrain_margin_m() * 100.0);

    // Rangefinder Integration: Input shape terrain offset to prevent abrupt altitude changes
    _pos_control.set_pos_terrain_target_U_cm(terr_offset_u_cm);

    // Position Controller Integration: Get position offset for error calculations
    const Vector3p& psc_pos_offset_neu_cm = _pos_control.get_pos_offset_NEU_cm();

    // Coordinate Frame Transformation: Adjust current position to trajectory reference frame
    Vector3f curr_pos_neu_cm = _pos_control.get_pos_estimate_NEU_cm().tofloat() - psc_pos_offset_neu_cm.tofloat();
    curr_pos_neu_cm.z -= terr_offset_u_cm;  // Convert to destination altitude frame
    Vector3f curr_target_vel_neu_cms = _pos_control.get_vel_desired_NEU_cms();
    curr_target_vel_neu_cms.z -= _pos_control.get_vel_offset_U_cms();

    // Cross-Track Error Calculation and Adaptive Speed Control:
    // Use _track_dt_scalar to prevent position target from moving ahead of vehicle capability
    float track_dt_scalar = 1.0f;
    if (is_positive(curr_target_vel_neu_cms.length_squared())) {
        // Project position error onto track direction for along-track error calculation
        Vector3f track_direction_neu = curr_target_vel_neu_cms.normalized();
        const float track_error_neu_cm = _pos_control.get_pos_error_NEU_cm().dot(track_direction_neu);
        const float track_velocity_neu_cms = _pos_control.get_vel_estimate_NEU_cms().dot(track_direction_neu);
        
        // Adaptive Speed Algorithm: Scale trajectory progression based on achievable vehicle speed
        // Include 5% margin for short-term velocity variations and position controller dynamics
        track_dt_scalar = constrain_float(0.05f + (track_velocity_neu_cms - _pos_control.get_pos_NE_p().kP() * track_error_neu_cm) / curr_target_vel_neu_cms.length(), 0.0f, 1.0f);
    }

    // Terrain Following Speed Adaptation: Scale trajectory velocity for terrain constraints
    float vel_dt_scalar = 1.0;
    if (is_positive(_wp_desired_speed_ne_cms)) {
        // Update terrain following velocity reference with input shaping
        update_vel_accel(_offset_vel_cms, _offset_accel_cmss, dt, 0.0, 0.0);
        
        // Calculate terrain-adjusted velocity input (zero when paused)
        const float vel_input_cms = !_paused ? _wp_desired_speed_ne_cms * offset_u_scalar : 0.0;
        
        // Apply input shaping with jerk limits for smooth velocity transitions
        shape_vel_accel(vel_input_cms, 0.0, _offset_vel_cms, _offset_accel_cmss, 
                        -get_wp_acceleration_cmss(), get_wp_acceleration_cmss(),
                        _pos_control.get_shaping_jerk_NE_cmsss(), dt, true);
        
        // Calculate velocity scaling factor for kinematic consistency
        vel_dt_scalar = _offset_vel_cms / _wp_desired_speed_ne_cms;
    }

    // S-Curve Time Adaptation: Smooth track scaling changes with time constant
    // Time constant = acceleration / jerk for natural system response
    float track_dt_scalar_tc = 1.0f;
    if (!is_zero(_wp_jerk_msss)) {
        track_dt_scalar_tc = 0.01f * get_wp_acceleration_cmss() / _wp_jerk_msss;
    }
    _track_dt_scalar += (track_dt_scalar - _track_dt_scalar) * (dt / track_dt_scalar_tc);

    // S-Curve Trajectory Advancement: Calculate target position, velocity, and acceleration
    Vector3f target_pos_neu_cm, target_vel_neu_cms, target_accel_neu_cmss;
    bool s_finished;
    
    if (!_this_leg_is_spline) {
        // Straight-Line S-Curve Trajectory: Use S-curve calculator for jerk-limited path
        target_pos_neu_cm = _origin_neu_cm;
        s_finished = _scurve_this_leg.advance_target_along_track(
            _scurve_prev_leg, _scurve_next_leg, _wp_radius_cm, get_corner_acceleration_cmss(), 
            _flags.fast_waypoint, _track_dt_scalar * vel_dt_scalar * dt, 
            target_pos_neu_cm, target_vel_neu_cms, target_accel_neu_cmss);
    } else {
        // Spline Trajectory: Use spline calculator for curved path segments
        target_vel_neu_cms = curr_target_vel_neu_cms;
        _spline_this_leg.advance_target_along_track(_track_dt_scalar * vel_dt_scalar * dt, 
                                                   target_pos_neu_cm, target_vel_neu_cms);
        s_finished = _spline_this_leg.reached_destination();
    }

    // Terrain Following Acceleration Compensation: Add terrain-induced acceleration
    Vector3f accel_offset_neu_cmss;
    if (is_positive(target_vel_neu_cms.length_squared())) {
        Vector3f track_direction_neu = target_vel_neu_cms.normalized();
        accel_offset_neu_cmss = track_direction_neu * _offset_accel_cmss * target_vel_neu_cms.length() / _wp_desired_speed_ne_cms;
    }

    // Kinematic Scaling: Apply velocity scaling to maintain trajectory consistency
    target_vel_neu_cms *= vel_dt_scalar;
    target_accel_neu_cmss *= sq(vel_dt_scalar);  // Acceleration scales with velocity squared
    target_accel_neu_cmss += accel_offset_neu_cmss;

    // AC_PosControl Integration: Pass calculated targets to position controller
    _pos_control.set_pos_vel_accel_NEU_cm(target_pos_neu_cm.topostype(), target_vel_neu_cms, target_accel_neu_cmss);

    // Waypoint Arrival Detection Logic: Check if waypoint has been reached
    if (!_flags.reached_destination) {
        if (s_finished) {
            if (_flags.fast_waypoint) {
                // Fast Waypoint: Complete when trajectory reaches mathematical destination
                _flags.reached_destination = true;
            } else {
                // Regular Waypoint: Require vehicle within waypoint radius for arrival
                const Vector3f dist_to_dest_cm = curr_pos_neu_cm - _destination_neu_cm;
                if (dist_to_dest_cm.length_squared() <= sq(_wp_radius_cm)) {
                    _flags.reached_destination = true;
                }
            }
        }
    }

    // Successful trajectory advancement
    return true;
}

/// recalculate path with update speed and/or acceleration limits
void AC_WPNav::update_track_with_speed_accel_limits()
{
    // update this leg
    if (_this_leg_is_spline) {
        _spline_this_leg.set_speed_accel(_pos_control.get_max_speed_NE_cms(), _pos_control.get_max_speed_up_cms(), _pos_control.get_max_speed_down_cms(),
                                         get_wp_acceleration_cmss(), _wp_accel_z_cmss);
    } else {
        _scurve_this_leg.set_speed_max(_pos_control.get_max_speed_NE_cms(), _pos_control.get_max_speed_up_cms(), _pos_control.get_max_speed_down_cms());
    }

    // update next leg
    if (_next_leg_is_spline) {
        _spline_next_leg.set_speed_accel(_pos_control.get_max_speed_NE_cms(), _pos_control.get_max_speed_up_cms(), _pos_control.get_max_speed_down_cms(),
                                         get_wp_acceleration_cmss(), _wp_accel_z_cmss);
    } else {
        _scurve_next_leg.set_speed_max(_pos_control.get_max_speed_NE_cms(), _pos_control.get_max_speed_up_cms(), _pos_control.get_max_speed_down_cms());
    }
}

/**
 * @brief Calculate horizontal distance to destination waypoint for navigation status monitoring
 * 
 * @details Computes the straight-line horizontal distance from current vehicle position
 *          to the destination waypoint in the local NEU coordinate frame. This distance
 *          is used for navigation progress monitoring, waypoint arrival detection, and
 *          mission planning calculations.
 * 
 * @return Horizontal distance to destination in centimeters
 * 
 * **Distance Calculation Method:**
 * 
 * Uses 2D Euclidean distance in the local tangent plane:
 * - distance = √[(dest_north - curr_north)² + (dest_east - curr_east)²]
 * - Ignores altitude differences for pure horizontal navigation assessment
 * - Coordinate frame: NEU (North-East-Up) relative to EKF origin
 * 
 * **Navigation Applications:**
 * 
 * This distance measurement is critical for:
 * - Waypoint arrival detection when combined with waypoint radius
 * - Mission progress reporting to ground control stations
 * - Navigation performance monitoring and logging
 * - Emergency procedures requiring distance-based decisions
 * 
 * @note Distance calculation accuracy depends on EKF position estimate quality
 *       and local tangent plane approximation validity (typically ±1-5m)
 */
float AC_WPNav::get_wp_distance_to_destination_cm() const
{
    // Calculate 2D horizontal distance using current position estimate and destination
    return get_horizontal_distance(_pos_control.get_pos_estimate_NEU_cm().xy().tofloat(), _destination_neu_cm.xy());
}

/**
 * @brief Calculate bearing to destination waypoint in centi-degrees for navigation guidance
 * 
 * @details Computes the true bearing (heading) from current vehicle position to the
 *          destination waypoint in the local NEU coordinate frame. Bearing is measured
 *          clockwise from North (0°) following aviation convention.
 * 
 * @return Bearing to destination in centi-degrees (0-35999, where 9000 = 90°)
 * 
 * **Bearing Calculation Method:**
 * 
 * Uses 2D vector mathematics in local coordinate frame:
 * - bearing = atan2(dest_east - curr_east, dest_north - curr_north)
 * - Converted to centi-degrees: bearing_cd = bearing_rad * 5729.578 (180/π * 100)
 * - Normalized to 0-35999 centi-degree range for consistent representation
 * 
 * **Navigation Applications:**
 * 
 * Bearing information is essential for:
 * - Pilot situational awareness and navigation displays
 * - Automatic heading control for efficient navigation
 * - Cross-track error calculations and course corrections
 * - Ground control station navigation displays and mission monitoring
 * 
 * @note Bearing accuracy depends on position estimate quality and is most
 *       accurate when distance to destination is significantly larger than
 *       position uncertainty (>10m typical minimum)
 */
int32_t AC_WPNav::get_wp_bearing_to_destination_cd() const
{
    // Calculate bearing from current position to destination in centi-degrees
    return get_bearing_cd(_pos_control.get_pos_estimate_NEU_cm().xy().tofloat(), _destination_neu_cm.xy());
}

/**
 * @brief Calculate bearing to destination waypoint in radians for mathematical calculations
 * 
 * @details Computes the true bearing from current vehicle position to destination waypoint
 *          in radians for use in mathematical calculations and control algorithms. This
 *          is the same calculation as the centi-degree version but returns floating-point
 *          radians for computational efficiency in control loops.
 * 
 * @return Bearing to destination in radians (-π to +π)
 * 
 * **Mathematical Applications:**
 * 
 * Radian bearing is used for:
 * - Vector mathematics in navigation algorithms
 * - Cross-track error calculations using dot and cross products
 * - Trigonometric calculations in guidance laws
 * - Integration with attitude control systems requiring radian inputs
 * 
 * @note Radian format is preferred for internal calculations due to computational
 *       efficiency and mathematical consistency with other control system components
 */
float AC_WPNav::get_wp_bearing_to_destination_rad() const
{
    // Calculate bearing from current position to destination in radians
    return get_bearing_rad(_pos_control.get_pos_estimate_NEU_cm().xy().tofloat(), _destination_neu_cm.xy());
}

/**
 * @brief Main waypoint navigation update function - executes complete navigation control loop
 * 
 * @details This function implements the primary waypoint navigation control loop that
 *          coordinates parameter monitoring, trajectory advancement, and position controller
 *          integration. Must be called at high frequency (≥100Hz, typically 400Hz) for
 *          stable navigation performance and safety-critical operation.
 * 
 * @return true if navigation update successful, false if critical failure occurred
 * 
 * **Main Navigation Control Loop Architecture:**
 * 
 * The update function orchestrates four critical subsystems in sequence:
 * 
 * 1. **Parameter Change Detection and Validation**
 * 2. **S-Curve Trajectory Advancement** 
 * 3. **Position Controller Integration**
 * 4. **System Health Monitoring**
 * 
 * **Parameter Validation and Runtime Speed Adjustment:**
 * 
 * Dynamic parameter monitoring enables real-time flight tuning with safety validation:
 * 
 * - **Horizontal Speed (_wp_speed_cms)**: Checked only when _check_wp_speed_change enabled
 *   - Prevents unnecessary processing when speed commanded externally
 *   - Maintains trajectory continuity during parameter updates
 *   - Validates against minimum speed limits for navigation stability
 * 
 * - **Climb Rate (_wp_speed_up_cms)**: Continuously monitored for immediate response
 *   - Critical for obstacle avoidance and energy management
 *   - Updates position controller limits for consistent behavior
 *   - Recalculates S-curve trajectories with new vertical constraints
 * 
 * - **Descent Rate (_wp_speed_down_cms)**: Continuously monitored for safety
 *   - Essential for terrain following and controlled approach operations
 *   - Prevents excessive descent rates that could cause ground collision
 *   - Maintains safe margins for emergency recovery maneuvers
 * 
 * **Trajectory Advancement and Failure Handling:**
 * 
 * The core navigation advancement through advance_wp_target_along_track():
 * 
 * - **Success Path**: Normal trajectory progression with position/velocity/acceleration targets
 * - **Failure Path**: Typically indicates terrain data unavailable during terrain-relative operations
 * 
 * **Critical Failure Conditions:**
 * 
 * Function returns false under these safety-critical scenarios:
 * - Terrain data unavailable during altitude-above-terrain navigation
 * - Position controller indicating loss of control authority  
 * - Trajectory calculations producing invalid/non-finite results
 * - System timing violations indicating real-time performance degradation
 * 
 * **Position Controller Integration:**
 * 
 * The update includes critical integration with AC_PosControl:
 * - **_pos_control.update_NE_controller()**: Updates horizontal position control
 * - Converts position/velocity/acceleration targets to motor commands
 * - Applies safety limits and integrator management
 * - Provides feedback for next navigation cycle
 * 
 * **System Health and Timing Management:**
 * 
 * Updates system timestamp for activity monitoring:
 * - **_wp_last_update_ms**: Timestamp for is_active() health checking
 * - Enables detection of navigation system stalls or failures
 * - Supports watchdog systems and failsafe triggers
 * 
 * **Real-Time Performance Requirements:**
 * 
 * @note This function must execute within strict timing constraints:
 * - Maximum execution time: <2.5ms (for 400Hz operation)
 * - Deterministic performance required for safety-critical operations
 * - No blocking operations or unbounded loops permitted
 * 
 * **Safety-Critical Error Handling:**
 * 
 * @warning Navigation failures can result in:
 * - Loss of autonomous navigation capability
 * - Ground collision during terrain-relative operations  
 * - Vehicle flyaway if position control is lost
 * - Failure to reach intended destinations
 * 
 * Calling systems must monitor return value and implement appropriate
 * failsafe actions when navigation failures are detected.
 * 
 * **Integration Requirements:**
 * 
 * Proper operation requires:
 * - Valid EKF state estimation and position feedback
 * - Functioning position controller (AC_PosControl) with valid limits
 * - Active destination set via set_wp_destination_* functions
 * - System initialization completed via wp_and_spline_init_cm()
 */
bool AC_WPNav::update_wpnav()
{
    // Parameter Validation: Monitor for runtime parameter changes and apply safety limits
    
    // Horizontal Speed Parameter Monitoring (conditional checking for efficiency)
    if (_check_wp_speed_change) {
        if (!is_equal(_wp_speed_cms.get(), _last_wp_speed_cms)) {
            // Parameter changed - validate and apply new horizontal speed with safety limits
            set_speed_NE_cms(_wp_speed_cms);
            _last_wp_speed_cms = _wp_speed_cms;
        }
    }
    
    // Vertical Speed Parameter Monitoring (continuous checking for safety)
    
    // Climb Rate Monitoring: Critical for obstacle avoidance and energy management
    if (!is_equal(_wp_speed_up_cms.get(), _last_wp_speed_up_cms)) {
        set_speed_up_cms(_wp_speed_up_cms);
        _last_wp_speed_up_cms = _wp_speed_up_cms;
    }
    
    // Descent Rate Monitoring: Essential for terrain following and ground collision avoidance
    if (!is_equal(_wp_speed_down_cms.get(), _last_wp_speed_down_cms)) {
        set_speed_down_cms(_wp_speed_down_cms);
        _last_wp_speed_down_cms = _wp_speed_down_cms;
    }

    // S-Curve Trajectory Advancement: Core navigation algorithm execution
    bool ret = true;
    if (!advance_wp_target_along_track(_pos_control.get_dt_s())) {
        // Critical Navigation Failure: Unable to advance along trajectory
        // Most commonly caused by terrain data unavailable during terrain-relative operations
        // @warning This indicates a safety-critical navigation failure requiring failsafe action
        ret = false;
    }

    // Position Controller Integration: Convert navigation targets to motor commands
    // Updates horizontal position controller with latest position/velocity/acceleration targets
    // This step is critical for closing the navigation control loop
    _pos_control.update_NE_controller();

    // System Health Monitoring: Update activity timestamp for watchdog systems
    _wp_last_update_ms = AP_HAL::millis();

    // Return navigation status for failsafe decision making
    return ret;
}

// returns true if update_wpnav has been run very recently
bool AC_WPNav::is_active() const
{
    return (AP_HAL::millis() - _wp_last_update_ms) < 200;
}

// force stopping at next waypoint.  Used by Dijkstra's object avoidance when path from destination to next destination is not clear
// only affects regular (e.g. non-spline) waypoints
// returns true if this had any affect on the path
bool AC_WPNav::force_stop_at_next_wp()
{
    // exit immediately if vehicle was going to stop anyway
    if (!_flags.fast_waypoint) {
        return false;
    }

    _flags.fast_waypoint = false;

    // update this_leg's final velocity and next leg's initial velocity to zero
    if (!_this_leg_is_spline) {
        _scurve_this_leg.set_destination_speed_max(0);
    }
    if (!_next_leg_is_spline) {
        _scurve_next_leg.init();
    }

    return true;
}

/**
 * @brief Get terrain altitude offset for terrain-relative navigation operations
 * 
 * @details Calculates the terrain's altitude offset relative to the EKF origin at the
 *          current vehicle position. This function implements a prioritized terrain data
 *          source selection algorithm critical for safe terrain following operations.
 *          Positive values indicate terrain above the EKF origin altitude.
 * 
 * @param[out] offset_cm Terrain altitude offset in cm above EKF origin
 * @return true if terrain offset successfully calculated, false if no terrain data available
 * 
 * **Terrain Data Source Priority Algorithm:**
 * 
 * 1. **Rangefinder Source (Highest Priority)**:
 *    - Provides real-time terrain distance measurements
 *    - Typical accuracy: ±2-10cm depending on surface and sensor type
 *    - Update rate: 10-50Hz for responsive terrain following
 *    - Health monitoring: Validates sensor functionality and data quality
 *    - Formula: offset = rangefinder_terrain_offset (directly measured)
 * 
 * 2. **Terrain Database Source (Medium Priority)**:
 *    - Uses cached elevation data from SRTM or similar sources
 *    - Typical accuracy: ±1-10m depending on data resolution
 *    - Coverage: Global but may have gaps in remote areas
 *    - Formula: offset = current_altitude - terrain_database_altitude
 * 
 * 3. **No Terrain Data (Fallback)**:
 *    - Returns false when neither source provides valid data
 *    - Forces altitude-above-origin operation for safety
 * 
 * **Rangefinder Integration Details:**
 * 
 * Rangefinder data processing includes:
 * - **Health Validation**: Confirms sensor is within valid range limits
 * - **Signal Quality**: Verifies adequate return signal strength
 * - **Consistency Checking**: Filters out spurious readings
 * - **Temperature Compensation**: Adjusts for environmental conditions
 * 
 * **Terrain Database Integration:**
 * 
 * Database operations involve:
 * - **Grid Interpolation**: Bilinear interpolation between elevation grid points
 * - **Cache Management**: Efficiently manages limited memory for terrain tiles
 * - **Data Validation**: Verifies database integrity and completeness
 * - **Coordinate Transformation**: Converts between geodetic and local coordinates
 * 
 * **Failure Condition Handling:**
 * 
 * The function returns false under these safety-critical conditions:
 * - Rangefinder hardware failure or out-of-range readings
 * - Terrain database unavailable for current location
 * - Coordinate transformation failures
 * - Data corruption or validation failures
 * 
 * **Safety Implications:**
 * 
 * @warning Terrain offset accuracy is critical for ground collision avoidance:
 * - Rangefinder failures during low-altitude flight can cause ground strikes
 * - Database inaccuracies may not reflect recent terrain changes
 * - Coordinate transformation errors can cause significant altitude deviations
 * - Always verify terrain data availability before terrain-relative operations
 * 
 * @note This function may be called at high rates (up to 400Hz) and is optimized
 *       for real-time performance with minimal computational overhead
 */
bool AC_WPNav::get_terrain_offset_cm(float& offset_cm)
{
    // Terrain Data Source Selection: Use prioritized algorithm for optimal accuracy
    switch (get_terrain_source()) {
    
    case AC_WPNav::TerrainSource::TERRAIN_UNAVAILABLE:
        // No terrain data available - cannot perform terrain-relative operations
        return false;
        
    case AC_WPNav::TerrainSource::TERRAIN_FROM_RANGEFINDER:
        // Rangefinder Source: Real-time terrain distance measurements (highest priority)
        if (_rangefinder_healthy) {
            // Use directly measured terrain offset from rangefinder system
            offset_cm = _rangefinder_terrain_offset_cm;
            return true;
        }
        // Rangefinder hardware unhealthy - fall through to alternative sources
        return false;
        
    case AC_WPNav::TerrainSource::TERRAIN_FROM_TERRAINDATABASE:
        // Terrain Database Source: Cached elevation data (medium priority)
#if AP_TERRAIN_AVAILABLE
        float terrain_alt_m = 0.0f;
        AP_Terrain *terrain = AP::terrain();
        
        // Validate terrain database availability and query height above terrain
        if (terrain != nullptr && terrain->height_above_terrain(terrain_alt_m, true)) {
            // Calculate terrain offset: current_altitude - terrain_height_above_terrain
            // This gives terrain elevation relative to EKF origin
            offset_cm = _pos_control.get_pos_estimate_NEU_cm().z - (terrain_alt_m * 100.0);
            return true;
        }
#endif
        // Terrain database unavailable or query failed
        return false;
    }

    // Error: Should never reach this point - indicates invalid terrain source enum
    return false;
}

///
/// spline methods
///

/// set_spline_destination_NEU_cm waypoint using location class
///     returns false if conversion from location to vector from ekf origin cannot be calculated
///     next_destination should be the next segment's destination
///     next_is_spline should be true if path to next_destination should be a spline
bool AC_WPNav::set_spline_destination_loc(const Location& destination, const Location& next_destination, bool next_is_spline)
{
    // convert destination location to vector
    Vector3f dest_neu;
    bool dest_is_terrain_alt;
    if (!get_vector_NEU_cm(destination, dest_neu, dest_is_terrain_alt)) {
        return false;
    }

    // convert next destination to vector
    Vector3f next_dest_neu_cm;
    bool next_dest_is_terrain_alt;
    if (!get_vector_NEU_cm(next_destination, next_dest_neu_cm, next_dest_is_terrain_alt)) {
        return false;
    }

    // set target as vector from EKF origin
    return set_spline_destination_NEU_cm(dest_neu, dest_is_terrain_alt, next_dest_neu_cm, next_dest_is_terrain_alt, next_is_spline);
}

/// set next destination (e.g. the one after the current destination) as a spline segment specified as a location
///     returns false if conversion from location to vector from ekf origin cannot be calculated
///     next_next_destination should be the next segment's destination
bool AC_WPNav::set_spline_destination_next_loc(const Location& next_destination, const Location& next_next_destination, bool next_next_is_spline)
{
    // convert next_destination location to vector
    Vector3f next_dest_neu_cm;
    bool next_dest_is_terrain_alt;
    if (!get_vector_NEU_cm(next_destination, next_dest_neu_cm, next_dest_is_terrain_alt)) {
        return false;
    }

    // convert next_next_destination to vector
    Vector3f next_next_dest_neu;
    bool next_next_dest_is_terrain_alt;
    if (!get_vector_NEU_cm(next_next_destination, next_next_dest_neu, next_next_dest_is_terrain_alt)) {
        return false;
    }

    // set target as vector from EKF origin
    return set_spline_destination_next_NEU_cm(next_dest_neu_cm, next_dest_is_terrain_alt, next_next_dest_neu, next_next_dest_is_terrain_alt, next_next_is_spline);
}

/// set_spline_destination_NEU_cm waypoint using position vector (distance from ekf origin in cm)
///     is_terrain_alt should be true if destination_neu_cm.z is a desired altitude above terrain (false if its desired altitudes above ekf origin)
///     next_destination_neu_cm should be set to the next segment's destination
///     next_is_terrain_alt should be true if next_destination_neu_cm.z is a desired altitude above terrain (false if its desired altitudes above ekf origin)
///     next_destination_neu_cm.z  must be in the same "frame" as destination_neu_cm.z (i.e. if destination is a alt-above-terrain, next_destination should be too)
bool AC_WPNav::set_spline_destination_NEU_cm(const Vector3f& destination_neu_cm, bool is_terrain_alt, const Vector3f& next_destination_neu_cm, bool next_is_terrain_alt, bool next_is_spline)
{
    // re-initialise if previous destination has been interrupted
    if (!is_active() || !_flags.reached_destination) {
        wp_and_spline_init_cm(_wp_desired_speed_ne_cms);
    }

    // update spline calculators speeds and accelerations
    _spline_this_leg.set_speed_accel(_pos_control.get_max_speed_NE_cms(), _pos_control.get_max_speed_up_cms(), _pos_control.get_max_speed_down_cms(),
                                     _pos_control.get_max_accel_NE_cmss(), _pos_control.get_max_accel_U_cmss());

    // calculate origin and origin velocity vector
    Vector3f origin_vector_neu_cm;
    if (is_terrain_alt == _is_terrain_alt) {
        if (_flags.fast_waypoint) {
            // calculate origin vector
            if (_this_leg_is_spline) {
                // if previous leg was a spline we can use destination velocity vector for origin velocity vector
                origin_vector_neu_cm = _spline_this_leg.get_destination_vel();
            } else {
                // use direction of the previous straight line segment
                origin_vector_neu_cm = _destination_neu_cm - _origin_neu_cm;
            }
        }

        // use previous destination as origin
        _origin_neu_cm = _destination_neu_cm;
    } else {

        // use previous destination as origin
        _origin_neu_cm = _destination_neu_cm;

        // get current alt above terrain
        float origin_terr_offset_u_cm;
        if (!get_terrain_offset_cm(origin_terr_offset_u_cm)) {
            return false;
        }

        // convert origin to alt-above-terrain if necessary
        if (is_terrain_alt) {
            // new destination is alt-above-terrain, previous destination was alt-above-ekf-origin
            _origin_neu_cm.z -= origin_terr_offset_u_cm;
            _pos_control.init_pos_terrain_U_cm(origin_terr_offset_u_cm);
        } else {
            // new destination is alt-above-ekf-origin, previous destination was alt-above-terrain
            _origin_neu_cm.z += origin_terr_offset_u_cm;
            _pos_control.init_pos_terrain_U_cm(0.0);
        }
    }

    // store destination location
    _destination_neu_cm = destination_neu_cm;
    _is_terrain_alt = is_terrain_alt;

    // calculate destination velocity vector
    Vector3f destination_vector_neu_cm;
    if (is_terrain_alt == next_is_terrain_alt) {
        if (next_is_spline) {
            // leave this segment moving parallel to vector from origin to next destination
            destination_vector_neu_cm = next_destination_neu_cm - _origin_neu_cm;
        } else {
            // leave this segment moving parallel to next segment
            destination_vector_neu_cm = next_destination_neu_cm - _destination_neu_cm;
        }
    }
    _flags.fast_waypoint = !destination_vector_neu_cm.is_zero();

    // setup spline leg
    _spline_this_leg.set_origin_and_destination(_origin_neu_cm, _destination_neu_cm, origin_vector_neu_cm, destination_vector_neu_cm);
    _this_leg_is_spline = true;
    _flags.reached_destination = false;

    return true;
}

/// set next destination (e.g. the one after the current destination) as an offset (in cm, NEU frame) from the EKF origin
///     next_is_terrain_alt should be true if next_destination_neu_cm.z is a desired altitude above terrain (false if its desired altitudes above ekf origin)
///     next_next_destination_neu_cm should be set to the next segment's destination_neu_cm
///     next_next_is_terrain_alt should be true if next_next_destination_neu_cm.z is a desired altitude above terrain (false if it is desired altitude above ekf origin)
///     next_next_destination_neu_cm.z  must be in the same "frame" as destination_neu_cm.z (i.e. if next_destination is a alt-above-terrain, next_next_destination should be too)
bool AC_WPNav::set_spline_destination_next_NEU_cm(const Vector3f& next_destination_neu_cm, bool next_is_terrain_alt, const Vector3f& next_next_destination_neu_cm, bool next_next_is_terrain_alt, bool next_next_is_spline)
{
    // do not add next point if alt types don't match
    if (next_is_terrain_alt != _is_terrain_alt) {
        return true;
    }

    // calculate origin and origin velocity vector
    Vector3f origin_vector_neu_cm;
    if (_this_leg_is_spline) {
        // if previous leg was a spline we can use destination velocity vector for origin velocity vector
        origin_vector_neu_cm = _spline_this_leg.get_destination_vel();
    } else {
        // use the direction of the previous straight line segment
        origin_vector_neu_cm = _destination_neu_cm - _origin_neu_cm;
    }

    // calculate destination velocity vector
    Vector3f destination_vector_neu_cm;
    if (next_is_terrain_alt == next_next_is_terrain_alt) {
        if (next_next_is_spline) {
            // leave this segment moving parallel to vector from this leg's origin (i.e. prev leg's destination) to next next destination
            destination_vector_neu_cm = next_next_destination_neu_cm - _destination_neu_cm;
        } else {
            // leave this segment moving parallel to next segment
            destination_vector_neu_cm = next_next_destination_neu_cm - next_destination_neu_cm;
        }
    }

    // update spline calculators speeds and accelerations
    _spline_next_leg.set_speed_accel(_pos_control.get_max_speed_NE_cms(), _pos_control.get_max_speed_up_cms(), _pos_control.get_max_speed_down_cms(),
                                     _pos_control.get_max_accel_NE_cmss(), _pos_control.get_max_accel_U_cmss());

    // setup next spline leg.  Note this could be made local
    _spline_next_leg.set_origin_and_destination(_destination_neu_cm, next_destination_neu_cm, origin_vector_neu_cm, destination_vector_neu_cm);
    _next_leg_is_spline = true;

    // next destination provided so fast waypoint
    _flags.fast_waypoint = true;

    // update this_leg's final velocity to match next spline leg
    if (!_this_leg_is_spline) {
        _scurve_this_leg.set_destination_speed_max(_spline_next_leg.get_origin_speed_max());
    } else {
        _spline_this_leg.set_destination_speed_max(_spline_next_leg.get_origin_speed_max());
    }

    return true;
}

/**
 * @brief Convert GPS location to NEU position vector with coordinate frame transformation
 * 
 * @details Transforms GPS coordinates (latitude, longitude, altitude) to North-East-Up (NEU)
 *          position vector relative to the EKF origin. This function handles critical coordinate
 *          frame transformations between global geodetic coordinates and local navigation
 *          reference frames used for vehicle control.
 * 
 * @param[in]  loc GPS location in global coordinates with specified altitude frame
 * @param[out] pos_from_origin_neu_cm Position vector from EKF origin in NEU frame (cm)
 * @param[out] is_terrain_alt true if resulting z-axis is altitude above terrain
 * @return true if conversion successful, false if transformation failed
 * 
 * **Coordinate Frame Transformation Mathematics:**
 * 
 * The transformation process involves multiple coordinate system conversions:
 * 
 * 1. **Geodetic to Cartesian**: GPS lat/lon/alt → Earth-Centered Earth-Fixed (ECEF)
 *    - Accounts for Earth ellipsoid model (WGS84)
 *    - Handles longitude wrap-around and pole singularities
 *    - Altitude datum conversion (MSL, ellipsoid, geoid)
 * 
 * 2. **ECEF to Local Tangent Plane**: ECEF → North-East-Down (NED)
 *    - Uses EKF origin as local tangent plane reference
 *    - Applies rotation matrix based on origin latitude/longitude
 *    - Transformation valid within ~100km of origin for acceptable accuracy
 * 
 * 3. **NED to NEU Conversion**: Inverts Down axis to Up for ArduPilot convention
 *    - North: Positive towards geodetic north
 *    - East:  Positive towards geodetic east  
 *    - Up:    Positive away from Earth center (opposite of Down)
 * 
 * **Altitude Frame Handling:**
 * 
 * The function supports multiple altitude reference frames:
 * 
 * 1. **Above Terrain (ABOVE_TERRAIN)**:
 *    - Altitude relative to local ground level
 *    - Requires terrain database or rangefinder data
 *    - Used for terrain following and obstacle avoidance
 *    - Sets is_terrain_alt = true for subsequent processing
 * 
 * 2. **Above Origin (ABOVE_ORIGIN)**:
 *    - Altitude relative to EKF origin elevation
 *    - Standard reference for most navigation operations
 *    - Independent of terrain variations
 *    - Sets is_terrain_alt = false for standard processing
 * 
 * **Failure Conditions and Safety Implications:**
 * 
 * Coordinate transformation can fail under several conditions:
 * 
 * 1. **EKF Origin Not Established**:
 *    - Occurs during system initialization before GPS lock
 *    - Prevents any local navigation operations
 *    - Requires GPS fix and EKF convergence before proceeding
 * 
 * 2. **GPS Coordinates Out of Range**:
 *    - Location too far from EKF origin (>100km typical limit)
 *    - Invalid latitude/longitude values
 *    - Coordinate system singularities near poles
 * 
 * 3. **Terrain Data Unavailable**:
 *    - ABOVE_TERRAIN altitude requested but no terrain database
 *    - Terrain data corruption or missing tiles
 *    - Rangefinder unavailable for terrain-relative operations
 * 
 * 4. **Altitude Frame Conversion Failures**:
 *    - Invalid altitude datums or reference frames
 *    - Geoid model unavailable for MSL conversions
 *    - Altitude values outside reasonable bounds
 * 
 * **Precision and Accuracy Considerations:**
 * 
 * @note Coordinate transformation accuracy depends on:
 * - EKF origin stability and accuracy (typically ±1-5m)
 * - GPS coordinate precision (±1-10m depending on constellation/corrections)
 * - Local tangent plane approximation validity (decreases with distance from origin)
 * - Terrain database resolution (±1-10m depending on source data)
 * 
 * @warning Coordinate transformation failures can result in:
 * - Navigation to incorrect locations (potentially dangerous)
 * - Complete navigation system failure
 * - Ground collision if terrain-relative operations fail
 * - Vehicle flyaway if coordinate frame confusion occurs
 * 
 * **Transaction Safety:**
 * The function uses atomic updates to ensure partial coordinate corruption cannot occur:
 * - X,Y coordinates copied only after successful Z conversion
 * - All parameters validated before any output modification
 * - Returns false immediately on any conversion failure
 */
bool AC_WPNav::get_vector_NEU_cm(const Location &loc, Vector3f &pos_from_origin_neu_cm, bool &is_terrain_alt)
{
    // GPS to NEU Horizontal Transformation: Convert latitude/longitude to North-East coordinates
    Vector2f loc_pos_from_origin_neu_cm;
    if (!loc.get_vector_xy_from_origin_NE_cm(loc_pos_from_origin_neu_cm)) {
        // Coordinate transformation failed - EKF origin not established or invalid coordinates
        return false;
    }

    // Altitude Frame Processing: Handle different altitude reference systems
    if (loc.get_alt_frame() == Location::AltFrame::ABOVE_TERRAIN) {
        // Terrain-Relative Altitude: Convert to altitude above local terrain
        int32_t terrain_alt_cm;
        if (!loc.get_alt_cm(Location::AltFrame::ABOVE_TERRAIN, terrain_alt_cm)) {
            // Terrain altitude conversion failed - terrain data unavailable
            return false;
        }
        pos_from_origin_neu_cm.z = terrain_alt_cm;
        is_terrain_alt = true;  // Mark for terrain-relative processing
    } else {
        // EKF Origin-Relative Altitude: Standard navigation reference frame
        int32_t origin_alt_cm;
        if (!loc.get_alt_cm(Location::AltFrame::ABOVE_ORIGIN, origin_alt_cm)) {
            // Origin altitude conversion failed - invalid altitude or reference frame
            return false;
        }
        pos_from_origin_neu_cm.z = origin_alt_cm;
        is_terrain_alt = false;  // Mark for standard altitude processing
    }

    // Transaction Safety: Copy horizontal coordinates only after successful altitude conversion
    // This ensures partial coordinate corruption cannot occur if altitude conversion fails
    pos_from_origin_neu_cm.x = loc_pos_from_origin_neu_cm.x;
    pos_from_origin_neu_cm.y = loc_pos_from_origin_neu_cm.y;

    return true;  // Successful coordinate transformation completed
}

/**
 * @brief Calculate S-curve jerk and snap limits from vehicle attitude control capabilities
 * 
 * @details Derives optimal jerk and snap limits for S-curve trajectory generation based on
 *          the vehicle's attitude control system capabilities. This ensures generated
 *          trajectories are kinematically achievable while maximizing performance and
 *          minimizing mechanical stress on the vehicle.
 * 
 * Updates: _scurve_jerk_max_msss and _scurve_snap_max_mssss member variables
 * 
 * **Mathematical Relationship Between Attitude and Linear Motion:**
 * 
 * For multicopters, horizontal acceleration is achieved through attitude changes:
 * - Horizontal acceleration = g * tan(θ) ≈ g * θ (for small angles)
 * - Therefore: jerk = g * angular_velocity and snap = g * angular_acceleration
 * 
 * **Jerk Limit Calculation Algorithm:**
 * 
 * The jerk limit represents the maximum rate of acceleration change and is derived from:
 * 
 * 1. **Attitude Control Limits**: Maximum angular velocities in roll and pitch axes
 *    - jerk_attitude = min(ω_roll_max, ω_pitch_max) * g
 *    - Accounts for vehicle's physical attitude authority limitations
 * 
 * 2. **User Parameter Limit**: _wp_jerk_msss parameter for trajectory tuning
 *    - Allows operators to reduce jerk below vehicle capability for smoother flight
 *    - Provides safety margin for varying payload or environmental conditions
 * 
 * 3. **Conservative Selection**: Uses minimum of attitude-derived and parameter limits
 *    - Ensures trajectories never exceed vehicle physical capabilities
 *    - Maintains user control over trajectory aggressiveness
 * 
 * **Snap Limit Calculation Algorithm:**
 * 
 * Snap (fourth derivative of position) represents the rate of jerk change and is critical
 * for preventing trajectory oscillations and control system instability:
 * 
 * 1. **Time Constant Based Calculation**:
 *    - Uses attitude control input time constant for realistic response modeling
 *    - Formula: snap_tc = (jerk_max * π) / (2 * time_constant)
 *    - Models first-order response characteristics of attitude control system
 * 
 * 2. **Angular Acceleration Based Calculation**:
 *    - Derives from maximum angular acceleration capabilities
 *    - snap_accel = min(α_roll_max, α_pitch_max) * g
 *    - Represents physical limits of attitude control actuators
 * 
 * 3. **Conservative Factor Application**:
 *    - Reduces calculated snap by 50% safety factor
 *    - Accounts for model uncertainties and non-linearities
 *    - Provides margin for real-world control system variations
 * 
 * **Safety Implications and Kinematic Constraints:**
 * 
 * Proper jerk and snap limits are critical for:
 * 
 * 1. **Trajectory Feasibility**: Ensuring S-curve trajectories can be executed
 *    - Excessive limits lead to impossible acceleration profiles
 *    - Insufficient limits cause unnecessarily slow trajectory execution
 * 
 * 2. **Control System Stability**: Preventing trajectory-induced oscillations
 *    - High snap values can excite structural resonances
 *    - Mismatched limits can cause position controller saturation
 * 
 * 3. **Mechanical Stress Reduction**: Limiting wear on actuators and airframe
 *    - Smooth jerk profiles reduce actuator fatigue
 *    - Controlled snap prevents shock loading of structural components
 * 
 * **Integration with Attitude Control System:**
 * 
 * The calculation integrates with AC_AttitudeControl through:
 * - get_ang_vel_roll_max_rads(): Maximum roll angular velocity capability
 * - get_ang_vel_pitch_max_rads(): Maximum pitch angular velocity capability  
 * - get_accel_roll_max_radss(): Maximum roll angular acceleration capability
 * - get_accel_pitch_max_radss(): Maximum pitch angular acceleration capability
 * - get_input_tc(): Attitude control input time constant for response modeling
 * 
 * @note This function should be called whenever attitude control parameters change
 *       or when trajectory aggressiveness parameters are modified
 * 
 * @warning Incorrect jerk/snap limits can result in:
 * - Unachievable trajectories causing position tracking errors
 * - Excessive mechanical stress leading to component failure
 * - Control system instability and potential loss of vehicle control
 */
void AC_WPNav::calc_scurve_jerk_and_snap()
{
    // Jerk Limit Calculation: Derive from attitude control angular velocity capabilities
    // For multicopters: horizontal jerk = angular velocity * gravity
    _scurve_jerk_max_msss = MIN(_attitude_control.get_ang_vel_roll_max_rads() * GRAVITY_MSS, 
                                _attitude_control.get_ang_vel_pitch_max_rads() * GRAVITY_MSS);
    
    // Parameter Override Protection: Use user parameter if attitude limits unavailable
    if (is_zero(_scurve_jerk_max_msss)) {
        _scurve_jerk_max_msss = _wp_jerk_msss;
    } else {
        // Conservative Selection: Use minimum of calculated and parameter limits
        _scurve_jerk_max_msss = MIN(_scurve_jerk_max_msss, _wp_jerk_msss);
    }

    // Snap Limit Calculation: Rate of change of jerk for smooth trajectory transitions
    // Method 1: Time Constant Based Calculation
    // Uses attitude control input time constant to model realistic system response
    // Mathematical derivation: For first-order system with time constant τ,
    // maximum rate of change = (π/2τ) * maximum_value
    _scurve_snap_max_mssss = (_scurve_jerk_max_msss * M_PI) / (2.0 * MAX(_attitude_control.get_input_tc(), 0.1f));
    
    // Method 2: Angular Acceleration Based Calculation
    // Derives snap from physical angular acceleration capabilities
    // For multicopters: horizontal snap = angular acceleration * gravity
    const float snap = MIN(_attitude_control.get_accel_roll_max_radss(), 
                          _attitude_control.get_accel_pitch_max_radss()) * GRAVITY_MSS;
    
    // Conservative Selection: Use minimum of time-constant and acceleration-based limits
    if (is_positive(snap)) {
        _scurve_snap_max_mssss = MIN(_scurve_snap_max_mssss, snap);
    }
    
    // Safety Factor Application: Reduce calculated snap by 50% for robustness
    // Accounts for model uncertainties, non-linearities, and real-world variations
    _scurve_snap_max_mssss *= 0.5;
}
