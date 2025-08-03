#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_Terrain/AP_Terrain.h>
#include "AC_Circle.h"

#include <AP_Logger/AP_Logger.h>

extern const AP_HAL::HAL& hal;

const AP_Param::GroupInfo AC_Circle::var_info[] = {
    // @Param: RADIUS
    // @DisplayName: Circle Radius
    // @Description: Defines the radius of the circle the vehicle will fly when in Circle flight mode
    // @Units: cm
    // @Range: 0 200000
    // @Increment: 100
    // @User: Standard
    AP_GROUPINFO("RADIUS",  0,  AC_Circle, _radius_parm_cm, AC_CIRCLE_RADIUS_DEFAULT),

    // @Param: RATE
    // @DisplayName: Circle rate
    // @Description: Circle mode's turn rate in deg/sec.  Positive to turn clockwise, negative for counter clockwise. Circle rate must be less than ATC_SLEW_YAW parameter.
    // @Units: deg/s
    // @Range: -90 90
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("RATE",    1, AC_Circle, _rate_parm_degs,    AC_CIRCLE_RATE_DEFAULT),

    // @Param: OPTIONS
    // @DisplayName: Circle options
    // @Description: 0:Enable or disable using the pitch/roll stick control circle mode's radius and rate
    // @Bitmask: 0:manual control, 1:face direction of travel, 2:Start at center rather than on perimeter, 3:Make Mount ROI the center of the circle
    // @User: Standard
    AP_GROUPINFO("OPTIONS", 2, AC_Circle, _options, 1),

    AP_GROUPEND
};

// Default constructor.
// Note that the Vector/Matrix constructors already implicitly zero
// their values.
//
AC_Circle::AC_Circle(const AP_AHRS_View& ahrs, AC_PosControl& pos_control) :
    _ahrs(ahrs),
    _pos_control(pos_control)
{
    AP_Param::setup_object_defaults(this, var_info);

    // init flags
    _flags.panorama = false;
    _rate_degs = _rate_parm_degs;
}

/**
 * @brief Initialize circle controller with explicit center position
 * 
 * @details This function initializes the circle navigation system by setting up the circle center
 *          coordinates, terrain altitude interpretation mode, and rotation rate. The initialization
 *          process includes:
 *          1. Circle center coordinate storage and terrain altitude flag setup
 *          2. Position controller initialization using current vehicle state as stopping point
 *          3. Angular velocity and acceleration calculation based on radius and rate constraints
 *          4. Starting angular position calculation using vehicle's current position relative to center
 * 
 * @param[in] center_neu_cm   Circle center position in cm relative to EKF origin (North-East-Up frame)
 * @param[in] is_terrain_alt  If true, center_neu_cm.z is interpreted as altitude above terrain;
 *                           if false, interpreted as altitude above EKF origin
 * @param[in] rate_degs       Target rotation rate in degrees per second (positive for clockwise rotation)
 * 
 * @note Caller must configure position controller's maximum speeds and accelerations before calling
 * @note The starting angle is calculated from the vehicle's current position relative to circle center
 * @note Angular velocity is initialized to zero and will ramp up according to calculated acceleration
 * 
 * @warning Vehicle position must be known and valid before calling this function
 */
void AC_Circle::init_NEU_cm(const Vector3p& center_neu_cm, bool is_terrain_alt, float rate_degs)
{
    // Store circle center coordinates in NEU (North-East-Up) frame relative to EKF origin
    _center_neu_cm = center_neu_cm;
    
    // Configure terrain altitude interpretation mode for circle center Z coordinate
    // True: center.z represents altitude above terrain (requires terrain database or rangefinder)
    // False: center.z represents altitude above EKF origin (barometric/GPS altitude)
    _is_terrain_alt = is_terrain_alt;
    
    // Set target angular rate in degrees per second (positive = clockwise, negative = counter-clockwise)
    _rate_degs = rate_degs;

    // Initialize position controller using current vehicle attitude and position as baseline
    // This sets target roll/pitch angles and integral terms based on current lean angles
    // to ensure smooth transition into circle mode without attitude discontinuities
    _pos_control.init_NE_controller_stopping_point();  // North-East position controller initialization
    _pos_control.init_U_controller_stopping_point();   // Up (altitude) position controller initialization

    // Calculate maximum angular velocity and acceleration constraints based on:
    // - Circle radius and desired rotation rate
    // - Position controller speed and acceleration limits
    // - Vehicle dynamic constraints and safety margins
    calc_velocities(true);  // true = initialize angular velocity to zero

    // Calculate starting angular position around circle perimeter based on current vehicle position
    // relative to circle center (rather than vehicle heading direction)
    init_start_angle(false);  // false = use position-based angle calculation
}

/**
 * @brief Initialize circle controller using vehicle's current position and heading
 * 
 * @details This function initializes circle navigation by automatically determining the circle center
 *          based on the vehicle's current stopping point and heading direction. The initialization
 *          algorithm implements two distinct center calculation modes:
 *          
 *          Standard Mode (INIT_AT_CENTER = false):
 *          - Circle center = stopping_point + radius * [cos(yaw), sin(yaw), 0]
 *          - Vehicle starts on circle perimeter, will fly tangentially to begin orbit
 *          
 *          Center Start Mode (INIT_AT_CENTER = true):
 *          - Circle center = stopping_point (vehicle starts at center)
 *          - Vehicle will move outward to perimeter before beginning circular motion
 * 
 * @note Caller must configure position controller's maximum speeds and accelerations before calling
 * @note This method loads circle parameters from stored configuration (CIRCLE_RADIUS, CIRCLE_RATE)
 * @note Terrain altitude mode is disabled (circle center uses EKF origin reference)
 * @note Starting angle calculation uses vehicle heading for minimum initial yaw movement
 * 
 * @warning Vehicle must have valid position estimate and stable attitude before calling
 * @warning Stopping point must be calculated and available from position controller
 */
void AC_Circle::init()
{
    // Load circle configuration parameters from persistent storage
    _radius_cm = _radius_parm_cm;           // Circle radius in centimeters
    _last_radius_param = _radius_parm_cm;   // Store for parameter change detection
    _rate_degs = _rate_parm_degs;           // Angular rate in degrees per second

    // Initialize position controller using current vehicle state as reference point
    // This ensures smooth transition by setting target attitudes and integral terms
    // based on current lean angles, preventing attitude step changes
    _pos_control.init_NE_controller_stopping_point();  // Horizontal position controller
    _pos_control.init_U_controller_stopping_point();   // Vertical position controller

    // Retrieve the calculated stopping point from position controller
    // This represents where the vehicle would naturally stop given current velocity and deceleration
    const Vector3p& stopping_point = _pos_control.get_pos_desired_NEU_cm();

    // Calculate circle center position based on configured initialization mode
    _center_neu_cm = stopping_point;  // Start with stopping point as base
    
    // Check INIT_AT_CENTER option bit to determine center placement algorithm
    if ((_options.get() & CircleOptions::INIT_AT_CENTER) == 0) {
        // Standard mode: Place circle center one radius distance ahead of vehicle
        // Center position = stopping_point + radius * unit_vector_in_yaw_direction
        // This creates a circle where vehicle starts on the perimeter
        _center_neu_cm.x += _radius_cm * _ahrs.cos_yaw();  // North component
        _center_neu_cm.y += _radius_cm * _ahrs.sin_yaw();  // East component
        // Note: Z coordinate remains at stopping point altitude
    }
    // If INIT_AT_CENTER is set, center remains at stopping point (vehicle starts at center)
    
    // Configure altitude reference mode (false = altitude above EKF origin, not terrain)
    _is_terrain_alt = false;

    // Calculate angular velocity and acceleration constraints based on:
    // - Circle radius and target rate parameters
    // - Position controller speed/acceleration limits
    // - Dynamic vehicle constraints for stable circular motion
    calc_velocities(true);  // true = reset angular velocity to zero for smooth startup

    // Calculate initial angular position around circle using vehicle heading
    // This minimizes initial yaw rotation by aligning circle angle with current heading
    init_start_angle(true);  // true = use heading-based angle calculation
}

/**
 * @brief Set circle center using GPS Location with automatic altitude frame handling
 * 
 * @details This function converts a GPS Location object to the internal NEU coordinate system
 *          and configures the circle center with appropriate altitude reference mode. The conversion
 *          process handles multiple altitude reference frames and implements error recovery for
 *          invalid location data.
 *          
 *          Altitude Frame Processing:
 *          
 *          ABOVE_TERRAIN Mode:
 *          - Location altitude interpreted as height above terrain
 *          - Requires terrain database or rangefinder for altitude conversion
 *          - Enables terrain-following circular flight patterns
 *          - Sets terrain altitude flag for subsequent calculations
 *          
 *          Other Altitude Frames (ABOVE_HOME, ABOVE_ORIGIN, ABSOLUTE):
 *          - Location altitude converted to EKF origin reference frame
 *          - Uses barometric/GPS altitude references
 *          - Standard altitude control without terrain following
 *          - Clears terrain altitude flag for barometric operations
 * 
 * Error Handling and Recovery:
 * - Location conversion failures trigger fallback to current position
 * - Error logging provides diagnostic information for troubleshooting
 * - Graceful degradation prevents mode initialization failures
 * - Position controller maintains valid state during error conditions
 * 
 * @param[in] center GPS Location object containing circle center coordinates
 *                  Supports all ArduPilot altitude reference frames
 *                  Latitude/longitude converted to local NEU coordinates
 * 
 * @note Location conversion depends on valid EKF origin and GPS lock
 * @note Terrain altitude mode requires additional terrain data sources
 * @note Error conditions are logged for post-flight analysis
 * @note Fallback uses current vehicle position to maintain flight safety
 * 
 * @warning Invalid locations will not prevent mode initialization but may affect accuracy
 */
void AC_Circle::set_center(const Location& center)
{
    // Determine altitude reference frame and process accordingly
    if (center.get_alt_frame() == Location::AltFrame::ABOVE_TERRAIN) {
        // === TERRAIN ALTITUDE MODE: ALTITUDE-ABOVE-TERRAIN PROCESSING ===
        
        // Convert horizontal coordinates from GPS lat/lon to local NEU frame
        Vector2f center_ne_cm;
        int32_t terr_alt_cm;
        
        // Attempt coordinate conversion with error checking
        if (center.get_vector_xy_from_origin_NE_cm(center_ne_cm) && 
            center.get_alt_cm(Location::AltFrame::ABOVE_TERRAIN, terr_alt_cm)) {
            
            // Successful conversion: Set center with terrain altitude mode
            set_center_NEU_cm(Vector3f(center_ne_cm.x, center_ne_cm.y, terr_alt_cm), true);
            
        } else {
            // Conversion failed: Use current position as fallback and log error
            set_center_NEU_cm(_pos_control.get_pos_estimate_NEU_cm().tofloat(), false);
            LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_CIRCLE_INIT);
        }
        
    } else {
        // === BAROMETRIC ALTITUDE MODE: STANDARD ALTITUDE REFERENCE PROCESSING ===
        // Handle ABOVE_HOME, ABOVE_ORIGIN, or ABSOLUTE altitude frames
        
        Vector3f circle_center_neu_cm;
        
        // Convert complete Location (lat/lon/alt) to NEU coordinate system
        if (!center.get_vector_from_origin_NEU_cm(circle_center_neu_cm)) {
            // Conversion failed: Use current position as fallback
            circle_center_neu_cm = _pos_control.get_pos_estimate_NEU_cm().tofloat();
            LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_CIRCLE_INIT);
        }
        
        // Set center with barometric altitude mode (terrain following disabled)
        set_center_NEU_cm(circle_center_neu_cm, false);
    }
}

/**
 * @brief Set circle rotation rate with runtime configuration update
 * 
 * @details This function updates the target angular rate for circle navigation with change
 *          detection to prevent unnecessary velocity recalculations. Rate changes take effect
 *          on the next update cycle through the velocity ramping algorithm.
 *          
 *          Rate Convention:
 *          - Positive values: Clockwise rotation (when viewed from above)
 *          - Negative values: Counter-clockwise rotation
 *          - Range: Typically ±90 degrees/second maximum
 *          - Zero: Stationary position (no orbital motion)
 * 
 * @param[in] rate_degs Target rotation rate in degrees per second
 *                     Positive for clockwise, negative for counter-clockwise
 * 
 * @note Change detection prevents redundant velocity recalculations
 * @note New rate affects velocity limits calculated in next calc_velocities() call
 * @note Angular acceleration ensures smooth transition to new rate
 * @note Rate constraints may limit actual achieved rate based on radius and vehicle dynamics
 */
void AC_Circle::set_rate_degs(float rate_degs)
{
    // Apply change detection to prevent unnecessary processing
    if (!is_equal(rate_degs, _rate_degs)) {
        // Store new rate for velocity calculations and angular control
        _rate_degs = rate_degs;
        // Note: Velocity limits will be recalculated in next update cycle
    }
}

/**
 * @brief Set circle radius with safety constraints and runtime configuration update
 * 
 * @details This function updates the circle radius with automatic range limiting to ensure
 *          safe flight operations. Radius changes affect orbital velocity calculations and
 *          centripetal acceleration requirements on the next update cycle.
 *          
 *          Radius Constraints:
 *          - Minimum: 0 cm (enables panorama mode for stationary rotation)
 *          - Maximum: AC_CIRCLE_RADIUS_MAX (2000 meters for safety)
 *          - Large radii: May require velocity reductions for stability
 *          - Zero radius: Panorama mode (vehicle rotates in place)
 * 
 * Safety Considerations:
 * - Large radius changes during flight may cause temporary trajectory deviations
 * - Velocity limits automatically adjust to maintain centripetal acceleration constraints
 * - Maximum radius prevents excessive orbital velocities and navigation errors
 * 
 * @param[in] radius_cm Circle radius in centimeters (0 to AC_CIRCLE_RADIUS_MAX)
 * 
 * @note Radius constraint ensures compliance with maximum safe orbital parameters
 * @note Zero radius enables panorama mode for stationary rotation operations
 * @note Velocity recalculation occurs automatically in subsequent update cycles
 * @note Large radius changes may temporarily affect flight path smoothness
 */
void AC_Circle::set_radius_cm(float radius_cm)
{
    // Apply safety constraints to prevent unsafe orbital parameters
    // Minimum: 0 (panorama mode), Maximum: 2000m (safety limit)
    _radius_cm = constrain_float(radius_cm, 0, AC_CIRCLE_RADIUS_MAX);
    
    // Note: Velocity and acceleration limits will be recalculated automatically
    // in the next calc_velocities() call during the update cycle
}

/// returns true if update has been run recently
/// used by vehicle code to determine if get_yaw() is valid
bool AC_Circle::is_active() const
{
    return (AP_HAL::millis() - _last_update_ms < 200);
}

/**
 * @brief Main circle navigation update function with position command generation
 * 
 * @details This function implements the core circle navigation algorithm, managing continuous
 *          orbital motion through position controller integration. The update process encompasses:
 *          
 *          1. Angular velocity control with smooth acceleration ramping
 *          2. Angular position tracking and circle completion detection
 *          3. Terrain offset handling for altitude-above-terrain operations
 *          4. Target position calculation using circular trajectory mathematics
 *          5. Yaw control mode implementation (face center vs. direction of travel)
 *          6. Position controller command generation for velocity and acceleration
 *          
 *          Circle Mathematics:
 *          - Target position: center + radius * [cos(-angle), -sin(-angle), 0]
 *          - Negative angle convention: 0° = North, increases clockwise
 *          - Angular velocity integration: angle += ω × dt
 *          - Total angle tracking enables multi-revolution orbit detection
 * 
 * @param[in] climb_rate_cms Desired vertical climb rate in cm/s for non-terrain modes
 *                          Ignored when terrain altitude mode is active
 * 
 * @return true if update successful and commands sent to position controller
 *         false if terrain data unavailable in terrain altitude mode (triggers failsafe)
 * 
 * @note Position controller must be initialized before calling this function
 * @note Update frequency should match main control loop (typically 400Hz)
 * @note Terrain failsafe return (false) indicates critical navigation failure
 * 
 * @warning Terrain altitude mode failure requires immediate altitude reference fallback
 */
bool AC_Circle::update_cms(float climb_rate_cms)
{
    // Update velocity and acceleration constraints based on current parameters
    // This handles runtime parameter changes without requiring mode restart
    calc_velocities(false);  // false = preserve current angular velocity

    // Calculate time step for integration (typically 2.5ms at 400Hz)
    const float dt = _pos_control.get_dt_s();

    // === ANGULAR VELOCITY CONTROL WITH SMOOTH RAMPING ===
    // Implement controlled acceleration/deceleration to target angular velocity
    // This prevents abrupt velocity changes that could destabilize the vehicle
    
    if (_angular_vel_rads < _angular_vel_max_rads) {
        // Accelerate toward target velocity using calculated angular acceleration
        _angular_vel_rads += fabsf(_angular_accel_radss) * dt;
        // Clamp to maximum to prevent overshoot
        _angular_vel_rads = MIN(_angular_vel_rads, _angular_vel_max_rads);
    }
    
    if (_angular_vel_rads > _angular_vel_max_rads) {
        // Decelerate toward target velocity using same acceleration magnitude
        _angular_vel_rads -= fabsf(_angular_accel_radss) * dt;
        // Clamp to maximum to prevent undershoot  
        _angular_vel_rads = MAX(_angular_vel_rads, _angular_vel_max_rads);
    }

    // === ANGULAR POSITION INTEGRATION AND CIRCLE COMPLETION TRACKING ===
    // Calculate angular position change for this time step
    float angle_change = _angular_vel_rads * dt;
    
    // Update current angular position around circle (modulo 2π for wrapping)
    _angle_rad += angle_change;
    _angle_rad = wrap_PI(_angle_rad);  // Maintain angle in [-π, π] range
    
    // Accumulate total angle for circle completion detection and multi-revolution tracking
    // This value continuously increases and enables detection of:
    // - Single circle completion (2π radians)
    // - Multiple orbit counting for mission parameters
    // - Average rate calculation over extended periods
    _angle_total_rad += angle_change;

    // === TERRAIN OFFSET HANDLING FOR ALTITUDE-ABOVE-TERRAIN OPERATIONS ===
    float terr_offset = 0.0f;
    if (_is_terrain_alt && !get_terrain_offset_cm(terr_offset)) {
        // Terrain altitude mode requested but terrain data unavailable
        // This is a critical failure requiring immediate altitude reference fallback
        return false;  // Triggers terrain failsafe in calling code
    }

    // === ALTITUDE TARGET CALCULATION BASED ON REFERENCE MODE ===
    float target_z_cm;
    if (_is_terrain_alt) {
        // Terrain altitude mode: Circle center altitude + terrain offset
        // Result: Absolute altitude maintaining constant height above terrain
        target_z_cm = _center_neu_cm.z + terr_offset;
    } else {
        // Barometric altitude mode: Use position controller's current altitude target
        // Allows pilot climb rate input through climb_rate_cms parameter
        target_z_cm = _pos_control.get_pos_desired_U_cm();
    }

    // === TARGET POSITION CALCULATION FOR CIRCULAR TRAJECTORY ===
    // Initialize target position with circle center coordinates
    Vector3p target {
        _center_neu_cm.x,
        _center_neu_cm.y,
        target_z_cm
    };
    
    // Check for panorama mode (zero radius) vs. circular flight mode
    if (!is_zero(_radius_cm)) {
        // === CIRCULAR FLIGHT MODE: ORBITAL POSITION CALCULATION ===
        // Calculate position on circle perimeter using parametric circle equations
        // Circle equation: P = C + r × [cos(θ), sin(θ)]
        // Note: Negative angle convention for ArduPilot coordinate system
        target.x += _radius_cm * cosf(-_angle_rad);   // North component
        target.y += -_radius_cm * sinf(-_angle_rad);  // East component (negative for coordinate system)

        // === YAW CONTROL MODE IMPLEMENTATION ===
        // Calculate base heading from vehicle position to circle center
        _yaw_cd = get_bearing_cd(_pos_control.get_pos_desired_NEU_cm().xy().tofloat(), 
                                _center_neu_cm.xy().tofloat());

        // Apply yaw mode option: face center vs. face direction of travel
        if ((_options.get() & CircleOptions::FACE_DIRECTION_OF_TRAVEL) != 0) {
            // Face direction of travel mode: Add 90° offset based on rotation direction
            // Clockwise rotation (positive rate): subtract 90° (face forward in orbit)
            // Counter-clockwise rotation (negative rate): add 90° (face forward in orbit)
            _yaw_cd += is_positive(_rate_degs) ? -9000.0f : 9000.0f;  // ±90° in centidegrees
            _yaw_cd = wrap_360_cd(_yaw_cd);  // Normalize to [0, 36000) range
        }
        // Default mode: face toward circle center (no additional offset)

    } else {
        // === PANORAMA MODE: STATIONARY ROTATION ===
        // Target position remains at circle center, only heading changes
        // Convert angular position directly to heading for in-place rotation
        _yaw_cd = rad_to_cd(_angle_rad);
    }

    // === POSITION CONTROLLER INTEGRATION FOR VELOCITY AND ACCELERATION COMMANDS ===
    // Generate position, velocity, and acceleration commands for AC_PosControl system
    
    // Horizontal (North-East) position control with zero velocity and acceleration
    // Position controller will calculate required velocities and accelerations internally
    Vector2f zero_vel_accel;  // Zero velocity and acceleration targets
    _pos_control.input_pos_vel_accel_NE_cm(target.xy(), zero_vel_accel, zero_vel_accel);
    
    // Vertical (Up) position control based on altitude reference mode
    if (_is_terrain_alt) {
        // Terrain altitude mode: Direct altitude target with zero velocity/acceleration
        float zero_vel = 0.0f;
        float target_alt = target.z;
        _pos_control.input_pos_vel_accel_U_cm(target_alt, zero_vel, 0.0f);
    } else {
        // Barometric altitude mode: Use climb rate for smooth vertical motion
        // This allows pilot input integration and smooth altitude changes
        _pos_control.set_pos_target_U_from_climb_rate_cm(climb_rate_cms);
    }

    // Execute position controller update to generate attitude and thrust commands
    // This translates position errors into roll/pitch angles and throttle adjustments
    _pos_control.update_NE_controller();

    // Update timestamp for activity monitoring and timeout detection
    _last_update_ms = AP_HAL::millis();

    // Successful update with commands sent to position controller
    return true;
}

/**
 * @brief Calculate closest point on circle perimeter to vehicle's current position
 * 
 * @details This function implements geometric algorithms to find the point on the circle perimeter
 *          that is closest to the vehicle's current or predicted stopping position. The calculation
 *          handles special cases and provides distance information for navigation decisions.
 *          
 *          Geometric Algorithm:
 *          1. Calculate vector from vehicle stopping point to circle center
 *          2. Normalize vector to unit length (direction from center to vehicle)
 *          3. Scale normalized vector by circle radius
 *          4. Add scaled vector to circle center to get perimeter point
 *          
 *          Mathematical Formula:
 *          closest_point = center + radius * (vehicle_pos - center) / |vehicle_pos - center|
 *          
 *          Where:
 *          - center: Circle center coordinates
 *          - radius: Circle radius in centimeters
 *          - vehicle_pos: Current vehicle position or stopping point
 *          - |·|: Vector magnitude (distance)
 * 
 * Special Case Handling:
 * 
 * Panorama Mode (radius ≤ 0):
 * - Returns circle center directly
 * - No perimeter calculation needed for stationary rotation
 * 
 * Vehicle at Center (distance = 0):
 * - Returns point directly behind vehicle based on current heading
 * - Prevents division by zero in normalization calculation
 * - Creates predictable movement pattern for center initialization
 * 
 * @param[out] result_NEU_cm Calculated closest point on circle perimeter in NEU frame
 *                          X,Y coordinates on circle perimeter
 *                          Z coordinate matches circle center altitude
 * @param[out] dist_cm 3D distance from vehicle position to circle center in centimeters
 *                    Used for navigation accuracy assessment and mode transitions
 * 
 * @note Circle center must be initialized before calling this function
 * @note Stopping point calculation includes current velocity and deceleration
 * @note Result altitude always matches circle center, ignoring vehicle altitude
 * @note Distance calculation uses 3D geometry including altitude differences
 * 
 * @warning Division by zero protection implemented for center coincidence case
 */
void AC_Circle::get_closest_point_on_circle_NEU_cm(Vector3f& result_NEU_cm, float& dist_cm) const
{
    // === VEHICLE POSITION ACQUISITION ===
    // Get current vehicle position including predicted stopping point
    // Stopping point accounts for current velocity and deceleration characteristics
    Vector3p stopping_point;
    _pos_control.get_stopping_point_NE_cm(stopping_point.xy());  // Horizontal stopping point
    _pos_control.get_stopping_point_U_cm(stopping_point.z);     // Vertical stopping point

    // === DISTANCE CALCULATION ===
    // Calculate 3D vector from vehicle stopping point to circle center
    Vector3f vec = (stopping_point - _center_neu_cm).tofloat();
    
    // Calculate 3D distance magnitude for navigation assessment
    // This distance indicates how far the vehicle is from the circle center
    dist_cm = vec.length();

    // === SPECIAL CASE: PANORAMA MODE ===
    // Handle zero radius case (stationary rotation without translation)
    if (!is_positive(_radius_cm)) {
        // Return circle center directly - no perimeter calculation needed
        result_NEU_cm = _center_neu_cm.tofloat();
        return;
    }

    // === SPECIAL CASE: VEHICLE AT CIRCLE CENTER ===
    // Handle singularity where vehicle position coincides with circle center
    if (is_zero(dist_cm)) {
        // Calculate point directly behind vehicle based on current heading
        // This provides predictable movement direction away from center
        result_NEU_cm.x = _center_neu_cm.x - _radius_cm * _ahrs.cos_yaw();  // North component
        result_NEU_cm.y = _center_neu_cm.y - _radius_cm * _ahrs.sin_yaw();  // East component  
        result_NEU_cm.z = _center_neu_cm.z;                                 // Circle center altitude
        return;
    }

    // === STANDARD CASE: CLOSEST PERIMETER POINT CALCULATION ===
    // Calculate closest point on circle perimeter using vector projection
    
    // Normalize direction vector (from center to vehicle) to unit length
    // Unit vector: vec / |vec| gives direction from center toward vehicle
    float inv_dist = 1.0f / dist_cm;  // Avoid repeated division
    
    // Scale unit vector by radius to get perimeter point
    // Formula: closest_point = center + radius * unit_vector_toward_vehicle
    result_NEU_cm.x = _center_neu_cm.x + vec.x * inv_dist * _radius_cm;  // North coordinate
    result_NEU_cm.y = _center_neu_cm.y + vec.y * inv_dist * _radius_cm;  // East coordinate
    result_NEU_cm.z = _center_neu_cm.z;                                  // Circle center altitude
    
    // Note: Resulting point lies on circle perimeter at minimum distance from vehicle
    // This point represents the optimal entry or approach target for circle mode
}

/**
 * @brief Calculate orbital velocity and acceleration constraints for circular motion
 * 
 * @details This function computes the maximum allowable angular velocity and acceleration for stable
 *          circular flight based on vehicle dynamic constraints and safety margins. The calculation
 *          implements two distinct modes:
 *          
 *          Panorama Mode (radius ≤ 0):
 *          - Angular velocity = desired rate (no radius constraint)
 *          - Angular acceleration = max(|desired_rate|, minimum_accel) for 1-second ramp time
 *          - Used for in-place rotation without translation
 *          
 *          Circular Flight Mode (radius > 0):
 *          - Implements centripetal acceleration constraint: a_centripetal = v²/r
 *          - Reserves 50% of maximum acceleration for centripetal force
 *          - Remaining acceleration available for tangential speed changes
 *          
 * Mathematical relationships:
 * - Linear velocity: v = ω × r (tangential velocity at circle perimeter)
 * - Centripetal acceleration: a_c = v²/r = ω² × r (acceleration toward center)
 * - Constraint: a_c ≤ 0.5 × a_max (reserve acceleration for orbit maintenance)
 * - Therefore: v_max = √(0.5 × a_max × r)
 * - Angular velocity: ω_max = v_max / r = √(0.5 × a_max / r)
 * 
 * @param[in] init_velocity If true, reset current angular velocity to zero for smooth startup;
 *                         if false, maintain current angular velocity for parameter updates
 * 
 * @note This function should be called whenever radius or rate parameters change
 * @note Angular acceleration ensures 1-second ramp time to maximum velocity
 * @note Velocity limits consider both user-requested rate and dynamic constraints
 * 
 * @warning Radius must be positive for circular flight mode calculations
 */
void AC_Circle::calc_velocities(bool init_velocity)
{
    // Handle panorama mode: stationary rotation without orbital motion
    if (_radius_cm <= 0) {
        // Direct angular velocity from parameter (no radius-based constraint)
        _angular_vel_max_rads = radians(_rate_degs);
        
        // Angular acceleration for 1-second ramp to maximum velocity
        // Minimum acceleration prevents excessively slow ramp rates
        _angular_accel_radss = MAX(fabsf(_angular_vel_max_rads), radians(AC_CIRCLE_ANGULAR_ACCEL_MIN));
    } else {
        // Circular flight mode: calculate velocity limits based on centripetal acceleration constraint
        
        // Step 1: Calculate maximum safe linear velocity at circle perimeter
        // Constraint: Reserve 50% of maximum acceleration for centripetal force
        // Centripetal acceleration: a_c = v²/r, must satisfy a_c ≤ 0.5 × a_max
        // Therefore: v_max = √(0.5 × a_max × r)
        float centripetal_accel_limit = 0.5f * _pos_control.get_max_accel_NE_cmss() * _radius_cm;
        float vel_max_cms = MIN(_pos_control.get_max_speed_NE_cms(), safe_sqrt(centripetal_accel_limit));

        // Step 2: Convert linear velocity to angular velocity
        // Relationship: v = ω × r, therefore ω = v / r
        _angular_vel_max_rads = vel_max_cms / _radius_cm;
        
        // Step 3: Apply user-requested rate constraint
        // Limit calculated maximum to user's desired rate (respecting direction)
        float desired_angular_vel = radians(_rate_degs);
        _angular_vel_max_rads = constrain_float(desired_angular_vel, -_angular_vel_max_rads, _angular_vel_max_rads);

        // Step 4: Calculate angular acceleration for velocity ramp control
        // Use maximum available tangential acceleration divided by radius
        // Ensure minimum acceleration for reasonable ramp times
        float angular_accel_from_dynamics = _pos_control.get_max_accel_NE_cmss() / _radius_cm;
        float angular_accel_minimum = radians(AC_CIRCLE_ANGULAR_ACCEL_MIN);
        _angular_accel_radss = MAX(angular_accel_from_dynamics, angular_accel_minimum);
    }

    // Initialize or maintain current angular velocity based on context
    if (init_velocity) {
        // Reset to zero for smooth startup (new circle initialization)
        _angular_vel_rads = 0;
    }
    // If not initializing, preserve current angular velocity for parameter updates
}

/**
 * @brief Initialize starting angular position around circle perimeter
 * 
 * @details This function calculates the initial angular position for circle navigation using
 *          two different algorithms based on the initialization context. The angular position
 *          determines where on the circle perimeter the vehicle begins its orbital motion.
 *          
 *          Angular Position Convention:
 *          - 0 radians = North of circle center (positive Y direction)
 *          - π/2 radians = East of circle center (positive X direction) 
 *          - π radians = South of circle center (negative Y direction)
 *          - -π/2 radians = West of circle center (negative X direction)
 *          - Range: [-π, π] with wrap_PI() normalization
 *          
 *          Heading-Based Calculation (use_heading = true):
 *          - Minimizes initial yaw movement by aligning circle angle with vehicle heading
 *          - Algorithm: angle = current_yaw - π (180° offset)
 *          - Used when circle center is calculated from vehicle heading
 *          - Results in smooth transition into circle mode
 *          
 *          Position-Based Calculation (use_heading = false):
 *          - Uses vehicle's geometric position relative to circle center
 *          - Algorithm: angle = atan2(vehicle_pos - center_pos)
 *          - Used when circle center is explicitly specified
 *          - Maintains current relative position on circle perimeter
 * 
 * @param[in] use_heading If true, calculate angle from vehicle heading for minimum yaw movement;
 *                       if false, calculate angle from geometric position relative to center
 * 
 * @note This function resets the total angle accumulator to zero for orbit counting
 * @note Panorama mode (radius ≤ 0) uses heading directly without offset calculation
 * @note Special case handling when vehicle is exactly at circle center (backup movement)
 * 
 * @warning Vehicle must have valid position estimate and attitude before calling
 * @warning Circle center must be initialized before position-based angle calculation
 */
void AC_Circle::init_start_angle(bool use_heading)
{
    // Reset total angle accumulator for circle completion tracking
    // This enables accurate multi-revolution counting from initialization point
    _angle_total_rad = 0;

    // === PANORAMA MODE: DIRECT HEADING MAPPING ===
    if (_radius_cm <= 0) {
        // Zero radius mode: Vehicle rotates in place without translation
        // Angular position directly maps to vehicle heading for stationary rotation
        _angle_rad = _ahrs.yaw;
        return;
    }

    // === CIRCULAR FLIGHT MODE: PERIMETER POSITION CALCULATION ===
    
    if (use_heading) {
        // === HEADING-BASED ANGLE CALCULATION ===
        // Minimize initial yaw movement by setting circle angle based on current heading
        // 
        // Relationship: If vehicle faces North (yaw = 0), we want it positioned South of center
        // so it can begin circular motion without large heading change
        // 
        // Mathematical derivation:
        // - Vehicle heading points toward intended direction of motion
        // - Circle position should be offset 180° from heading for tangent motion
        // - Therefore: circle_angle = vehicle_yaw - π
        _angle_rad = wrap_PI(_ahrs.yaw - M_PI);
        
    } else {
        // === POSITION-BASED ANGLE CALCULATION ===
        // Calculate angle from vehicle's actual geometric position relative to circle center
        
        // Get current desired position from position controller (excludes terrain offsets)
        const Vector3f &curr_pos_desired = _pos_control.get_pos_desired_NEU_cm().tofloat();
        
        // Special case: Vehicle exactly at circle center
        if (is_equal(curr_pos_desired.x, float(_center_neu_cm.x)) && 
            is_equal(curr_pos_desired.y, float(_center_neu_cm.y))) {
            
            // Vehicle at center: Position behind vehicle for backward movement to perimeter
            // This creates predictable motion pattern: backup to perimeter, then begin orbit
            _angle_rad = wrap_PI(_ahrs.yaw - M_PI);
            
        } else {
            // Standard case: Calculate angle from center to vehicle position
            // 
            // Vector from circle center to vehicle position
            float delta_x = curr_pos_desired.x - _center_neu_cm.x;  // North component
            float delta_y = curr_pos_desired.y - _center_neu_cm.y;  // East component
            
            // Calculate bearing angle using two-argument arctangent
            // atan2(y, x) gives angle from positive X-axis to vector (x, y)
            // Result: Angular position of vehicle relative to circle center
            float bearing_rad = atan2f(delta_y, delta_x);
            _angle_rad = wrap_PI(bearing_rad);
        }
    }
}

/**
 * @brief Determine optimal terrain data source for altitude-above-terrain operations
 * 
 * @details This function implements a hierarchical selection algorithm for terrain altitude
 *          data sources, prioritizing real-time sensor data over pre-loaded terrain databases.
 *          The selection follows this priority order:
 *          
 *          1. Rangefinder (highest priority): Real-time ground distance measurement
 *             - Provides immediate terrain clearance data
 *             - Most accurate for local terrain variations
 *             - Limited range but high update rate
 *          
 *          2. Terrain Database (medium priority): Pre-loaded elevation maps
 *             - Global coverage from SRTM or similar datasets
 *             - Good for flight planning and broad area operations
 *             - May not reflect recent terrain changes
 *          
 *          3. Unavailable (fallback): No terrain data available
 *             - Circle mode falls back to barometric altitude references
 *             - May compromise terrain-following accuracy
 * 
 * @return TerrainSource enum indicating the selected terrain data source:
 *         - TERRAIN_FROM_RANGEFINDER: Active rangefinder available for real-time measurement
 *         - TERRAIN_FROM_TERRAINDATABASE: Terrain database loaded and enabled
 *         - TERRAIN_UNAVAILABLE: No terrain data sources available
 * 
 * @note Rangefinder availability is determined by external rangefinder integration status
 * @note Terrain database availability depends on compile-time AP_TERRAIN_AVAILABLE flag
 * @note Selection result affects altitude reference calculations in terrain-following mode
 */
AC_Circle::TerrainSource AC_Circle::get_terrain_source() const
{
    // Priority 1: Use rangefinder if available and configured
    // Rangefinder provides real-time terrain clearance with highest accuracy for local operations
    if (_rangefinder_available) {
        return AC_Circle::TerrainSource::TERRAIN_FROM_RANGEFINDER;
    }
    
#if AP_TERRAIN_AVAILABLE
    // Priority 2: Use terrain database if compiled in and enabled
    // Terrain database provides global elevation data from SRTM or similar sources
    const AP_Terrain *terrain = AP_Terrain::get_singleton();
    if ((terrain != nullptr) && terrain->enabled()) {
        return AC_Circle::TerrainSource::TERRAIN_FROM_TERRAINDATABASE;
    } else {
        // Terrain library available but not enabled or initialized
        return AC_Circle::TerrainSource::TERRAIN_UNAVAILABLE;
    }
#else
    // Terrain database not compiled in - no terrain following capability
    return AC_Circle::TerrainSource::TERRAIN_UNAVAILABLE;
#endif
}

/**
 * @brief Calculate terrain altitude offset for altitude-above-terrain operations
 * 
 * @details This function computes the terrain altitude offset required to convert between
 *          altitude-above-terrain and altitude-above-EKF-origin reference frames. The calculation
 *          varies based on the available terrain data source:
 *          
 *          Rangefinder Method:
 *          - Uses real-time ground distance measurement
 *          - Offset = pre-calculated rangefinder terrain offset (external calculation)
 *          - Requires rangefinder health validation
 *          
 *          Terrain Database Method:
 *          - Uses pre-loaded elevation data interpolated to current position
 *          - Calculation: offset = current_altitude_NEU - (terrain_height_AGL * 100)
 *          - Where terrain_height_AGL is from terrain database in meters
 *          - Conversion to centimeters: multiply by 100
 *          
 * Reference Frame Relationships:
 * - EKF Origin: Coordinate system origin (typically takeoff location)
 * - Terrain Altitude: Ground elevation at current position
 * - Offset: Difference between terrain and EKF origin elevations
 * - Positive offset: Terrain is above EKF origin elevation
 * - Negative offset: Terrain is below EKF origin elevation
 * 
 * @param[out] offset_cm Calculated terrain offset in centimeters above EKF origin
 *                       Positive values indicate terrain above EKF origin
 *                       Negative values indicate terrain below EKF origin
 * 
 * @return true if terrain offset calculation successful and data valid
 *         false if terrain data unavailable, unhealthy, or calculation failed
 * 
 * @note Rangefinder health status is validated before using rangefinder data
 * @note Terrain database queries may fail if position is outside loaded area
 * @note Failed terrain calculations should trigger altitude reference fallback
 * 
 * @warning Return value must be checked before using offset_cm value
 */
bool AC_Circle::get_terrain_offset_cm(float& offset_cm)
{
    // Determine terrain data source and calculate offset accordingly
    switch (get_terrain_source()) {
    
    case AC_Circle::TerrainSource::TERRAIN_UNAVAILABLE:
        // No terrain data available - cannot calculate offset
        return false;
        
    case AC_Circle::TerrainSource::TERRAIN_FROM_RANGEFINDER:
        // Use rangefinder-based terrain offset calculation
        if (_rangefinder_healthy) {
            // Rangefinder terrain offset is pre-calculated externally
            // This offset represents terrain height above EKF origin
            offset_cm = _rangefinder_terrain_offset_cm;
            return true;
        }
        // Rangefinder available but not healthy - cannot use data
        return false;
        
    case AC_Circle::TerrainSource::TERRAIN_FROM_TERRAINDATABASE:
#if AP_TERRAIN_AVAILABLE
        // Use terrain database for elevation lookup at current position
        float terr_alt = 0.0f;  // Height above terrain in meters
        AP_Terrain *terrain = AP_Terrain::get_singleton();
        
        // Query terrain database for current position elevation
        if (terrain != nullptr && terrain->height_above_terrain(terr_alt, true)) {
            // Calculate terrain offset: current_altitude - terrain_height_above_ground
            // Current position in NEU frame (Z = altitude above EKF origin)
            // Terrain height above ground in meters, convert to centimeters
            // Result: terrain elevation relative to EKF origin
            offset_cm = _pos_control.get_pos_estimate_NEU_cm().z - (terr_alt * 100.0f);
            return true;
        }
        // Terrain database query failed (outside loaded area, corrupted data, etc.)
#endif
        return false;
    }

    // Code should never reach this point due to exhaustive switch coverage
    // Defensive programming for unknown enum values
    return false;
}

/**
 * @brief Monitor and apply runtime parameter changes for circle navigation
 * 
 * @details This function implements parameter change detection and runtime configuration updates
 *          for the circle navigation system. The change detection mechanism uses cached parameter
 *          values to identify modifications made through ground control stations or other interfaces
 *          during active flight operations.
 *          
 *          Parameter Change Detection Algorithm:
 *          1. Compare current parameter value with cached previous value
 *          2. If values differ, update active configuration and cache
 *          3. Apply any dependent calculations (velocities, constraints, etc.)
 *          
 *          Currently Monitored Parameters:
 *          - CIRCLE_RADIUS (radius_parm_cm): Circle radius in centimeters
 *            * Affects orbital velocity calculations
 *            * May require velocity recalculation if changed during flight
 *            * Changes take effect immediately for smooth parameter tuning
 * 
 * Runtime Parameter Update Sequence:
 * 1. Detect parameter change using floating-point equality comparison
 * 2. Copy new parameter value to active configuration variable
 * 3. Update cached value for future change detection
 * 4. Dependent calculations (velocity limits) updated on next update cycle
 * 
 * @note This function should be called regularly during circle operations (typically in main update loop)
 * @note Parameter changes take effect immediately without requiring mode restart
 * @note Velocity recalculation happens automatically in subsequent update cycles
 * @note Rate parameter changes are handled separately through set_rate_degs() interface
 * 
 * @warning Large radius changes during flight may cause temporary trajectory deviations
 * @warning Parameter validation should be performed at the parameter interface level
 */
void AC_Circle::check_param_change()
{
    // Monitor CIRCLE_RADIUS parameter for runtime changes
    // Use floating-point equality check to detect parameter modifications
    if (!is_equal(_last_radius_param, _radius_parm_cm.get())) {
        // Parameter change detected - update active configuration
        
        // Apply new radius value to active circle configuration
        // This change takes effect immediately in subsequent position calculations
        _radius_cm = _radius_parm_cm;
        
        // Update cached parameter value for future change detection
        // Prevents repeated processing of same parameter value
        _last_radius_param = _radius_parm_cm;
        
        // Note: Velocity and acceleration recalculation will occur automatically
        // in the next calc_velocities() call during the update cycle
        // This ensures smooth parameter transitions without abrupt changes
    }
    
    // Future parameter monitoring can be added here:
    // - CIRCLE_RATE parameter monitoring
    // - CIRCLE_OPTIONS bitmask changes
    // - Terrain following parameter updates
}
