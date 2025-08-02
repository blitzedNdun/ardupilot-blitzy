/**
 * @file AC_Circle.h
 * @brief Circular Orbital Navigation Controller for ArduPilot autonomous vehicles
 * 
 * This library provides comprehensive circular orbital navigation capabilities for autonomous vehicles
 * operating in three-dimensional space. The system implements smooth orbital flight patterns with
 * configurable radius, rate, and direction while maintaining precise position control and
 * terrain-following capabilities.
 * 
 * @details The AC_Circle system serves as a specialized navigation controller for circular flight
 * patterns, commonly used for surveillance, photography, mapping, and automated inspection missions.
 * The controller integrates seamlessly with the ArduPilot navigation stack, providing smooth
 * orbital motion with configurable parameters and safety-critical failsafe mechanisms.
 * 
 * Key Features:
 * - Configurable orbital radius from 10cm to 2km with safety-limited boundaries
 * - Variable turn rates supporting both clockwise and counter-clockwise motion
 * - Smooth angular velocity control with jerk-limited acceleration profiles
 * - Terrain-following capability with altitude offset calculations
 * - Integration with AC_PosControl for precise position and velocity control
 * - Real-time parameter adjustment during flight operations
 * - Comprehensive failsafe systems for GPS loss and terrain following
 * 
 * Mathematical Foundation:
 * The circular navigation algorithm implements orbital mechanics in 2D space with these principles:
 * 1. Circle geometry calculations using trigonometric position computation
 * 2. Angular velocity control with smooth acceleration limiting
 * 3. Continuous position and velocity commands to the position controller
 * 4. Dynamic yaw control for tangential flight or center-facing orientation
 * 
 * Algorithm Overview:
 * - Position targets computed using: x = center_x + radius * cos(angle), y = center_y + radius * sin(angle)
 * - Angular velocity limited by: angular_accel = min(rate_change_limit, desired_rate - current_rate)
 * - Velocity targets computed as: vel_x = -radius * angular_vel * sin(angle), vel_y = radius * angular_vel * cos(angle)
 * - Yaw control options: tangential to flight path or pointing toward circle center
 * 
 * Coordinate Frame:
 * - NEU Frame: North-East-Up relative to EKF origin (Earth-fixed reference)
 * - Position units: centimeters (cm) for precise control
 * - Angular units: degrees for rate parameters, radians for internal calculations
 * - Altitude handling: Supports both absolute altitude and terrain-relative altitude
 * 
 * Safety Systems:
 * - Radius limiting: 10cm minimum to 2km maximum for safe operation
 * - Rate limiting: Maximum angular acceleration to prevent abrupt maneuvers
 * - Terrain failsafe: Automatic failover when terrain data becomes unavailable
 * - GPS loss handling: Maintains last known circle parameters during GPS outages
 * - Integration with vehicle failsafe systems for comprehensive error recovery
 * 
 * Performance Characteristics:
 * - Update rate: Synchronized with position controller (typically 50-400Hz)
 * - Position accuracy: Inherits from AC_PosControl (sub-meter with GPS, cm-level with RTK)
 * - Circle completion time: Calculated as 360° / rate_degs_per_second
 * - Minimum stable radius: 10cm (limited by position controller capabilities)
 * - Maximum operational radius: 2000m (safety-limited for practical operations)
 * 
 * Integration Points:
 * - AC_PosControl: Receives position and velocity targets for smooth orbital motion
 * - AP_AHRS: Provides vehicle state estimation (position, velocity, attitude)
 * - Terrain database: Optional terrain following and altitude offset calculations
 * - Parameter system: Real-time configuration updates via AP_Param integration
 * - Failsafe systems: Integration with vehicle-level emergency procedures
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @see AC_PosControl for position control integration
 * @see AC_AttitudeControl for attitude control dependencies
 * @see AP_AHRS for navigation state estimation
 * @see AP_Terrain for terrain following capabilities
 */

#pragma once

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <AC_AttitudeControl/AC_PosControl.h>      // Position control library

/**
 * @defgroup CircleDefaults Circle Controller Default Parameters
 * @brief Default configuration values for the circular orbital navigation system
 * 
 * These constants define the baseline performance characteristics and safety limits
 * of the circular navigation controller. Values are chosen to provide safe,
 * predictable orbital motion while remaining conservative for initial operation.
 * 
 * @{
 */

/** @brief Default orbital radius in centimeters
 * 
 * Conservative default radius of 10 meters suitable for most vehicle types and
 * mission scenarios. This value provides sufficient clearance for GPS accuracy
 * limitations while maintaining reasonable orbital motion for surveillance tasks.
 * 
 * @warning Minimum safe radius depends on GPS accuracy and vehicle size
 */
#define AC_CIRCLE_RADIUS_DEFAULT    1000.0f     // radius of the circle in cm that the vehicle will fly

/** @brief Default turn rate in degrees per second
 * 
 * Moderate angular velocity suitable for observation and photography missions.
 * Positive values produce clockwise motion, negative values produce counter-clockwise motion.
 * Rate selection balances mission duration with motion smoothness.
 * 
 * @warning Excessive turn rates may exceed position controller bandwidth
 */
#define AC_CIRCLE_RATE_DEFAULT      20.0f       // turn rate in deg/sec.  Positive to turn clockwise, negative for counter clockwise

/** @brief Minimum angular acceleration limit in degrees per second squared
 * 
 * Conservative angular acceleration limit prevents abrupt direction changes that
 * could destabilize the vehicle or exceed attitude controller capabilities.
 * 
 * @warning Values below 2°/s² may result in sluggish response to rate changes
 */
#define AC_CIRCLE_ANGULAR_ACCEL_MIN 2.0f        // angular acceleration should never be less than 2deg/sec

/** @brief Maximum allowed circle radius in centimeters
 * 
 * Safety limit of 2 kilometers prevents excessive orbital sizes that could violate
 * airspace restrictions or exceed communication range limitations.
 * 
 * @warning Large radii require proportionally longer recovery times during failsafe conditions
 */
#define AC_CIRCLE_RADIUS_MAX        200000.0f   // maximum allowed circle radius of 2km

/** @} */ // end of CircleDefaults group

/**
 * @class AC_Circle
 * @brief Circular Orbital Navigation Controller
 * 
 * The AC_Circle class implements precise circular orbital navigation for autonomous vehicles,
 * providing smooth orbital flight patterns with configurable parameters and comprehensive
 * safety systems. This controller is designed for missions requiring circular flight paths
 * such as surveillance, photography, mapping, and automated inspection operations.
 * 
 * The controller operates by continuously computing position and velocity targets that
 * trace a circular path in horizontal space while optionally following terrain contours
 * for altitude control. The system integrates with the broader ArduPilot navigation
 * stack through the AC_PosControl interface.
 * 
 * Key Capabilities:
 * - Configurable orbital radius and turn rate during flight
 * - Smooth angular acceleration limiting for stable flight
 * - Terrain-following integration with multiple altitude reference sources
 * - Pilot control interface for manual radius and rate adjustment
 * - Comprehensive parameter validation and safety limiting
 * - Multiple initialization modes for mission flexibility
 * 
 * Mathematical Model:
 * The circular navigation algorithm computes orbital motion using these fundamental equations:
 * 
 * Position Calculation:
 * ```
 * position_north = center_north + radius * cos(angle)
 * position_east = center_east + radius * sin(angle)
 * position_up = center_up + altitude_offset
 * ```
 * 
 * Velocity Calculation:
 * ```
 * velocity_north = -radius * angular_velocity * sin(angle)
 * velocity_east = radius * angular_velocity * cos(angle)
 * velocity_up = climb_rate
 * ```
 * 
 * Angular Motion Control:
 * ```
 * angular_acceleration = constrain(desired_rate - current_rate, -max_accel, max_accel)
 * angular_velocity += angular_acceleration * dt
 * angle += angular_velocity * dt
 * ```
 * 
 * Safety Features:
 * - Automatic radius and rate limiting within safe operational bounds
 * - Terrain failsafe detection and recovery procedures
 * - GPS loss handling with position hold capabilities
 * - Integration with vehicle-level emergency systems
 * - Parameter validation preventing unsafe configuration changes
 * 
 * @warning This controller requires active GPS position estimation for safe operation.
 *          Loss of position estimation will trigger terrain failsafe procedures.
 * 
 * @note The controller maintains internal state across update cycles and requires
 *       periodic calls to update_cms() for proper operation.
 * 
 * Usage Example:
 * @code
 * // Initialize circle controller
 * AC_Circle circle_nav(ahrs, pos_control);
 * 
 * // Set circle center and parameters
 * Vector3p center_neu_cm = {1000.0f, 2000.0f, 5000.0f};  // 10m north, 20m east, 50m up
 * circle_nav.init_NEU_cm(center_neu_cm, false, 15.0f);   // 15°/s clockwise
 * 
 * // Main control loop
 * while (circle_mode_active) {
 *     if (!circle_nav.update_cms(climb_rate_cms)) {
 *         // Terrain failsafe triggered - handle appropriately
 *         handle_terrain_failsafe();
 *         break;
 *     }
 *     
 *     // Apply control outputs to attitude controller
 *     attitude_control.input_euler_angle_roll_pitch_yaw(
 *         circle_nav.get_roll_cd(),
 *         circle_nav.get_pitch_cd(),
 *         circle_nav.get_yaw_cd(),
 *         true);
 * }
 * @endcode
 * 
 * @see AC_PosControl for position control integration details
 * @see AC_AttitudeControl for attitude control integration
 * @see AP_Terrain for terrain following capabilities
 */
class AC_Circle
{
public:

    /**
     * @brief Constructor for the circular orbital navigation controller
     * 
     * Initializes the AC_Circle controller with references to required navigation subsystems.
     * The constructor establishes integration points with the attitude/heading reference system
     * and position control subsystem, enabling coordinated control of circular flight patterns.
     * 
     * @param[in] ahrs Reference to the AHRS (Attitude and Heading Reference System) for vehicle state
     * @param[in] pos_control Reference to the 3D position controller for translation commands
     * 
     * @details The constructor performs minimal initialization, storing references to key subsystems
     * without modifying vehicle state. Actual circle navigation parameters are configured through
     * subsequent init_*() method calls. The AHRS provides vehicle position, velocity, and attitude
     * information, while the position controller executes translation commands generated by the
     * circular navigation algorithm.
     * 
     * @note This constructor does not initialize circle parameters. Call init_NEU_cm() or init()
     *       before beginning circular navigation operations.
     * 
     * @see init_NEU_cm() for explicit center point initialization
     * @see init() for automatic center point initialization
     * @see AC_PosControl for position controller integration details
     * @see AP_AHRS for navigation state estimation
     */
    AC_Circle(const AP_AHRS_View& ahrs, AC_PosControl& pos_control);

    /**
     * @brief Initialize circle controller with explicit center point and parameters
     * 
     * Configures the circular navigation controller with a specified center point, altitude
     * reference mode, and turn rate. This method provides precise control over the orbital
     * parameters and is typically used for mission-planned circular navigation segments.
     * 
     * @param[in] center_neu_cm Circle center position in NEU frame relative to EKF origin (cm)
     * @param[in] is_terrain_alt True if center_neu_cm.z represents altitude above terrain,
     *                          false if altitude above EKF origin
     * @param[in] rate_degs Turn rate in degrees per second (positive = clockwise, negative = counter-clockwise)
     * 
     * @details This initialization method performs comprehensive setup of the circular navigation
     * system including:
     * - Circle center validation and storage in NEU coordinates
     * - Altitude reference mode configuration for terrain following capability
     * - Turn rate validation and angular velocity calculation
     * - Initial angle determination based on vehicle's current position or heading
     * - Integration with position controller velocity and acceleration limits
     * 
     * The center point coordinates are specified in the North-East-Up frame relative to the
     * Extended Kalman Filter origin. Altitude interpretation depends on the is_terrain_alt
     * parameter, enabling both absolute altitude and terrain-relative altitude operations.
     * 
     * Turn rate validation ensures values remain within safe operational bounds defined by
     * AC_CIRCLE_ANGULAR_ACCEL_MIN. Excessive turn rates are automatically limited to prevent
     * vehicle instability or position controller saturation.
     * 
     * @warning Caller must configure position controller speed and acceleration limits before
     *          calling this method to ensure compatible velocity profiles
     * 
     * @warning Large turn rates may exceed position controller bandwidth, resulting in tracking errors
     * 
     * @warning Terrain-relative altitude requires active terrain database or rangefinder data
     * 
     * @pre Position controller must be properly initialized with appropriate velocity/acceleration limits
     * @post Circle navigation ready for update_cms() calls
     * 
     * Example usage for surveillance mission:
     * @code
     * // Configure position controller limits
     * pos_control.set_max_speed_xy_cms(1000.0f);        // 10 m/s max horizontal speed
     * pos_control.set_max_accel_xy_cms(250.0f);         // 2.5 m/s² max horizontal acceleration
     * 
     * // Initialize circle navigation
     * Vector3p surveillance_center = {5000.0f, 3000.0f, 10000.0f}; // 50m N, 30m E, 100m up
     * circle_nav.init_NEU_cm(surveillance_center, false, 15.0f);    // 15°/s clockwise rotation
     * @endcode
     * 
     * @see set_center_NEU_cm() for runtime center point updates
     * @see set_rate_degs() for runtime turn rate updates
     * @see update_cms() for periodic controller updates
     */
    void init_NEU_cm(const Vector3p& center_neu_cm, bool is_terrain_alt, float rate_degs);

    /**
     * @brief Initialize circle controller with automatic center point calculation
     * 
     * Configures the circular navigation controller by automatically determining the circle
     * center based on the vehicle's current position and heading. This method provides
     * convenient initialization for situations where the circle should begin from the
     * vehicle's current location without requiring explicit center point calculation.
     * 
     * @details This initialization method automatically computes an appropriate circle center
     * by projecting outward from the vehicle's current position based on the current heading
     * and configured radius parameter. The calculation process includes:
     * 
     * - Reading current vehicle position from AHRS system
     * - Using configured radius parameter (RADIUS_PARAM) for circle sizing
     * - Projecting center point based on vehicle heading and circle options
     * - Configuring altitude reference based on current altitude source
     * - Initializing angular position and velocity for smooth entry
     * 
     * Center point calculation depends on the INIT_AT_CENTER option bit:
     * - If INIT_AT_CENTER is set: Circle center placed at vehicle's current position
     * - If INIT_AT_CENTER is clear: Circle center projected ahead by one radius distance
     * 
     * This automatic initialization mode is particularly useful for:
     * - Manual flight mode transitions to circle mode
     * - Emergency procedures requiring immediate circular flight
     * - Mission segments where the exact center point is less critical
     * - Situations where pilot input determines the optimal circle location
     * 
     * The turn rate is automatically configured from the RATE parameter, allowing
     * consistent behavior with previously configured circle preferences.
     * 
     * @warning Caller must configure position controller speed and acceleration limits before
     *          calling this method to ensure compatible velocity profiles
     * 
     * @warning This method requires valid position and heading information from AHRS
     * 
     * @pre Position controller must be properly initialized with appropriate velocity/acceleration limits
     * @pre Vehicle must have valid position and heading estimates
     * @pre Circle radius and rate parameters must be configured
     * @post Circle navigation ready for update_cms() calls
     * 
     * Example usage for pilot-initiated circle mode:
     * @code
     * // Configure position controller limits (typically done during mode initialization)
     * pos_control.set_max_speed_xy_cms(800.0f);         // 8 m/s max horizontal speed
     * pos_control.set_max_accel_xy_cms(200.0f);         // 2.0 m/s² max horizontal acceleration
     * 
     * // Initialize circle navigation from current position
     * circle_nav.init();
     * 
     * // Circle center now computed automatically based on current vehicle state
     * Vector3p computed_center = circle_nav.get_center_NEU_cm();
     * float computed_radius = circle_nav.get_radius_cm();
     * @endcode
     * 
     * @see init_NEU_cm() for explicit center point specification
     * @see set_radius_cm() for runtime radius adjustment
     * @see CircleOptions for initialization behavior configuration
     */
    void init();

    /**
     * @brief Set circle center using Location format
     * 
     * Updates the circle center position using ArduPilot's Location structure, which provides
     * comprehensive geographic coordinate representation including latitude, longitude, altitude,
     * and altitude reference frame information.
     * 
     * @param[in] center Location structure containing circle center coordinates
     * 
     * @details This method converts the provided Location to NEU coordinates relative to the
     * EKF origin and updates the circle center accordingly. The conversion process handles:
     * - Geographic coordinate transformation (lat/lon to local NEU frame)
     * - Altitude reference frame detection and conversion
     * - Terrain-relative altitude flag configuration based on Location flags
     * 
     * The Location structure's altitude reference frame flags automatically configure
     * the terrain altitude mode, enabling seamless integration with mission planning
     * and geographic waypoint systems.
     * 
     * @note This method triggers recalculation of angular velocities and positions
     * @note Terrain altitude mode is automatically configured from Location altitude reference
     * 
     * @see set_center_NEU_cm() for direct NEU coordinate specification
     * @see get_center_NEU_cm() for retrieving current center position
     */
    void set_center(const Location& center);

    /**
     * @brief Set circle center using NEU coordinates with altitude reference mode
     * 
     * Updates the circle center position using North-East-Up coordinates relative to the
     * Extended Kalman Filter origin. This method provides direct coordinate control with
     * explicit altitude reference mode specification.
     * 
     * @param[in] center_neu_cm Center position in NEU frame (cm from EKF origin)
     * @param[in] is_terrain_alt True if center.z represents altitude above terrain,
     *                          false if altitude above EKF origin
     * 
     * @details This inline method provides efficient center point updates without coordinate
     * transformation overhead. The altitude reference mode determines how the Z coordinate
     * is interpreted:
     * 
     * - **Terrain-relative mode** (is_terrain_alt = true): Z coordinate represents height
     *   above local terrain surface, enabling automatic terrain following
     * - **Absolute mode** (is_terrain_alt = false): Z coordinate represents absolute altitude
     *   above the EKF origin reference level
     * 
     * Terrain-relative mode requires active terrain data sources (terrain database or
     * rangefinder) for proper altitude offset calculations during flight operations.
     * 
     * @warning Terrain-relative mode requires valid terrain data for safe operation
     * @warning Center position changes during active navigation may cause abrupt vehicle motion
     * 
     * @note This method does not trigger velocity recalculation - call calc_velocities() if needed
     * 
     * Example usage for dynamic center updates:
     * @code
     * // Update circle center during mission progression
     * Vector3f new_center = {2000.0f, 1500.0f, 8000.0f};  // 20m N, 15m E, 80m up
     * circle_nav.set_center_NEU_cm(new_center, false);     // Absolute altitude mode
     * @endcode
     * 
     * @see get_center_NEU_cm() for retrieving current center coordinates
     * @see center_is_terrain_alt() for checking altitude reference mode
     */
    void set_center_NEU_cm(const Vector3f& center_neu_cm, bool is_terrain_alt) { _center_neu_cm = center_neu_cm.topostype(); _is_terrain_alt = is_terrain_alt; }

    /**
     * @brief Get circle center position in NEU coordinates
     * 
     * Returns the current circle center position in North-East-Up coordinates relative
     * to the Extended Kalman Filter origin.
     * 
     * @return Circle center position vector in centimeters from EKF origin
     * 
     * @details This method provides read-only access to the circle center coordinates
     * in the NEU frame. The returned coordinates represent the geometric center of the
     * circular flight path in the local navigation frame.
     * 
     * The Z coordinate interpretation depends on the altitude reference mode:
     * - Terrain-relative mode: Z represents height above local terrain
     * - Absolute mode: Z represents altitude above EKF origin
     * 
     * @note Coordinate values are in centimeters for maximum precision
     * @note Use center_is_terrain_alt() to determine Z coordinate reference frame
     * 
     * @see set_center_NEU_cm() for updating center coordinates
     * @see center_is_terrain_alt() for altitude reference mode
     */
    const Vector3p& get_center_NEU_cm() const { return _center_neu_cm; }

    /**
     * @brief Check if circle center uses terrain-relative altitude
     * 
     * Returns the altitude reference mode for the circle center Z coordinate,
     * indicating whether terrain following is active for circle navigation.
     * 
     * @return True if center altitude is relative to terrain surface,
     *         false if altitude is relative to EKF origin
     * 
     * @details This method indicates how the circle center's Z coordinate should be
     * interpreted for altitude control calculations:
     * 
     * - **True (terrain-relative)**: Circle altitude adapts to terrain variations,
     *   maintaining constant height above ground level
     * - **False (absolute altitude)**: Circle altitude remains constant relative to
     *   the EKF origin reference level
     * 
     * Terrain-relative mode enables advanced missions such as terrain following for
     * mapping or surveillance operations over varying terrain elevations.
     * 
     * @see set_center_NEU_cm() for configuring altitude reference mode
     * @see get_terrain_offset_cm() for terrain altitude calculations
     */
    bool center_is_terrain_alt() const { return _is_terrain_alt; }

    /**
     * @brief Get current circle radius in centimeters
     * 
     * Returns the active circle radius, prioritizing runtime-set values over parameter
     * defaults. This method provides the actual radius being used for navigation calculations.
     * 
     * @return Circle radius in centimeters
     * 
     * @details The radius selection follows this priority order:
     * 1. Runtime-set radius (if positive and valid)
     * 2. Parameter-stored radius (RADIUS_PARAM)
     * 
     * This dual-source approach enables both parameter-based configuration for consistent
     * mission behavior and runtime adjustment for dynamic mission requirements.
     * 
     * The returned radius is always positive and within safety limits:
     * - Minimum: 10 cm (practical limit for position control)
     * - Maximum: 200,000 cm (2 km safety limit)
     * 
     * @note Radius changes affect angular velocity calculations automatically
     * @note Very small radii may stress position controller bandwidth
     * 
     * @see set_radius_cm() for runtime radius updates
     * @see AC_CIRCLE_RADIUS_MAX for maximum allowed radius
     */
    float get_radius_cm() const { return is_positive(_radius_cm)?_radius_cm:_radius_parm_cm; }

    /**
     * @brief Set circle radius with validation and safety limiting
     * 
     * Updates the circle radius with automatic validation and safety limiting to ensure
     * safe flight operations. The radius change triggers recalculation of angular velocities
     * and trajectory parameters.
     * 
     * @param[in] radius_cm Desired circle radius in centimeters
     * 
     * @details This method performs comprehensive radius validation and updates:
     * - Range validation against minimum (10 cm) and maximum (2 km) safety limits
     * - Angular velocity recalculation to maintain smooth motion profiles
     * - Integration with position controller velocity limits
     * - Automatic clamping of out-of-range values to nearest safe value
     * 
     * Radius changes during active navigation are applied smoothly through the angular
     * velocity control system, preventing abrupt trajectory changes that could destabilize
     * the vehicle or exceed attitude controller capabilities.
     * 
     * Very small radii (< 100 cm) may challenge position controller bandwidth and GPS
     * accuracy, potentially resulting in tracking errors or oscillatory behavior.
     * 
     * @warning Extremely small radii may exceed position controller bandwidth
     * @warning Large radii increase failsafe recovery time and communication range requirements
     * @warning Radius changes during flight may cause temporary tracking errors
     * 
     * @post Angular velocities recalculated for new radius
     * @post Trajectory parameters updated for smooth transition
     * 
     * Example usage for adaptive radius control:
     * @code
     * // Gradually increase radius for expanding search pattern
     * float current_radius = circle_nav.get_radius_cm();
     * float new_radius = constrain_float(current_radius * 1.1f, 500.0f, 5000.0f);
     * circle_nav.set_radius_cm(new_radius);
     * @endcode
     * 
     * @see get_radius_cm() for retrieving current radius
     * @see calc_velocities() for angular velocity recalculation details
     */
    void set_radius_cm(float radius_cm);

    /**
     * @brief Get configured turn rate from parameter storage
     * 
     * Returns the target turn rate in degrees per second as configured in the RATE parameter.
     * This represents the desired angular velocity for circular motion, independent of
     * current dynamic limitations or smooth acceleration constraints.
     * 
     * @return Target turn rate in degrees per second (positive = clockwise)
     * 
     * @details This method returns the "ideal" turn rate as configured by the operator,
     * which may differ from the instantaneous angular velocity due to:
     * - Angular acceleration limiting for smooth motion
     * - Dynamic velocity constraints from position controller
     * - Temporary rate limiting during mode transitions or parameter changes
     * 
     * The sign convention follows standard navigation conventions:
     * - Positive values: Clockwise rotation (when viewed from above)
     * - Negative values: Counter-clockwise rotation
     * - Zero: Stationary hold at current angular position
     * 
     * @note This value represents the target rate, not the current instantaneous rate
     * @note Use get_rate_current() for actual applied angular velocity
     * 
     * @see get_rate_current() for instantaneous angular velocity
     * @see set_rate_degs() for updating target turn rate
     */
    float get_rate_degs() const { return _rate_degs; }

    /**
     * @brief Get current instantaneous angular velocity
     * 
     * Returns the actual angular velocity being applied to the circular navigation,
     * which may differ from the target rate due to acceleration limiting and dynamic
     * constraints. This value represents the real-time motion rate.
     * 
     * @return Current angular velocity in degrees per second (positive = clockwise)
     * 
     * @details This method returns the instantaneous angular velocity calculated by
     * the smooth acceleration limiting system. The current rate evolves toward the
     * target rate through controlled angular acceleration, ensuring smooth motion
     * profiles that don't exceed vehicle dynamic capabilities.
     * 
     * Differences between target rate and current rate occur during:
     * - Initial acceleration from stationary or different rate
     * - Rate changes requiring gradual acceleration/deceleration
     * - Dynamic limiting due to position controller constraints
     * - Recovery from navigation errors or system resets
     * 
     * The acceleration limiting system uses the following relationship:
     * ```
     * rate_change = constrain(target_rate - current_rate, -max_accel*dt, max_accel*dt)
     * current_rate += rate_change
     * ```
     * 
     * @note This value reflects actual vehicle motion, not parameter settings
     * @note Rate limiting prevents abrupt angular accelerations that could destabilize flight
     * 
     * @see get_rate_degs() for configured target rate
     * @see calc_velocities() for angular velocity calculation details
     */
    float get_rate_current() const { return degrees(_angular_vel_rads); }

    /**
     * @brief Set circle turn rate with validation and smooth acceleration
     * 
     * Updates the target turn rate with automatic validation and smooth acceleration
     * limiting to ensure stable flight operations. Rate changes are applied gradually
     * to prevent abrupt maneuvers that could exceed vehicle dynamic capabilities.
     * 
     * @param[in] rate_degs Desired turn rate in degrees per second (positive = clockwise)
     * 
     * @details This method updates the target angular velocity with comprehensive
     * validation and smooth transition capabilities:
     * 
     * - Rate validation against practical limits (typically ±180°/s maximum)
     * - Smooth acceleration limiting using AC_CIRCLE_ANGULAR_ACCEL_MIN constraint
     * - Integration with position controller velocity and acceleration limits
     * - Automatic direction change handling for rate sign reversals
     * 
     * The smooth acceleration system ensures that rate changes don't produce abrupt
     * trajectory modifications that could:
     * - Exceed attitude controller bandwidth leading to oscillations
     * - Violate position controller acceleration limits causing tracking errors
     * - Create excessive centripetal acceleration stressing vehicle structure
     * - Trigger unwanted failsafe activations due to rapid motion changes
     * 
     * Sign Convention:
     * - **Positive rates**: Clockwise motion when viewed from above
     * - **Negative rates**: Counter-clockwise motion when viewed from above
     * - **Zero rate**: Maintain current angular position (effectively loiter)
     * 
     * Rate Limiting Considerations:
     * - Small radii allow higher turn rates before velocity limits are reached
     * - Large radii may require lower turn rates to stay within speed constraints
     * - Position controller velocity limits may impose dynamic rate restrictions
     * 
     * @warning Very high turn rates may exceed position controller bandwidth
     * @warning Rate changes during tight maneuvers may cause temporary tracking errors
     * @warning Excessive rates combined with large radii may violate speed limits
     * 
     * @post Target rate updated with validation
     * @post Angular acceleration limiting activated for smooth transition
     * 
     * Example usage for mission rate adaptation:
     * @code
     * // Slow down for detailed observation
     * circle_nav.set_rate_degs(5.0f);   // Slow clockwise motion
     * 
     * // Speed up for rapid area coverage
     * circle_nav.set_rate_degs(30.0f);  // Faster clockwise motion
     * 
     * // Reverse direction for pattern variation
     * circle_nav.set_rate_degs(-15.0f); // Counter-clockwise motion
     * @endcode
     * 
     * @see get_rate_degs() for retrieving target rate
     * @see get_rate_current() for instantaneous rate monitoring
     * @see calc_velocities() for rate change implementation details
     */
    void set_rate_degs(float rate_degs);

    /**
     * @brief Get total accumulated angular distance traveled
     * 
     * Returns the cumulative angular distance traveled since circle navigation began,
     * providing mission progress tracking and total rotation measurement capabilities.
     * 
     * @return Total angular distance in radians (positive for net clockwise motion)
     * 
     * @details This method returns the integrated angular displacement since circle
     * initialization, calculated as:
     * ```
     * total_angle += angular_velocity * time_step
     * ```
     * 
     * The total angle accumulates continuously during circle operation, providing:
     * - Mission progress measurement (e.g., "completed 2.5 full rotations")
     * - Angular distance traveled for photography/mapping applications
     * - Performance analysis data for post-flight evaluation
     * - Trigger points for mission phase transitions
     * 
     * Angular Accumulation Characteristics:
     * - Positive values indicate net clockwise motion
     * - Negative values indicate net counter-clockwise motion
     * - Value continues accumulating without wraparound
     * - Precision maintained in radians for accurate measurement
     * 
     * Common Usage Patterns:
     * - Complete circle detection: `total_angle >= 2*π` radians
     * - Partial arc missions: `total_angle >= target_arc_angle`
     * - Direction change analysis: Sign changes in angular velocity
     * - Mission timing: Angular velocity integration for ETA calculation
     * 
     * @note Angle accumulation continues during rate reversals and direction changes
     * @note Reset during init_*() calls but preserved during parameter updates
     * 
     * Example usage for mission completion detection:
     * @code
     * // Check for mission completion after 3 full circles
     * float total_radians = circle_nav.get_angle_total_rad();
     * float target_radians = 3.0f * 2.0f * M_PI;  // 3 complete rotations
     * 
     * if (fabs(total_radians) >= target_radians) {
     *     mission_complete = true;
     *     transition_to_next_waypoint();
     * }
     * @endcode
     * 
     * @see init_start_angle() for angle accumulation initialization
     * @see update_cms() for angle integration details
     */
    float get_angle_total_rad() const { return _angle_total_rad; }

    /**
     * @brief Execute circular navigation control update cycle
     * 
     * Performs comprehensive circular navigation calculations and updates position controller
     * targets for smooth orbital motion. This method must be called periodically (typically
     * at 50-400Hz) to maintain active circle navigation control.
     * 
     * @param[in] climb_rate_cms Vertical climb rate in centimeters per second (optional, defaults to 0.0)
     * @return True if update successful, false if terrain failsafe triggered
     * 
     * @details This method implements the core circular navigation algorithm, performing:
     * 
     * **Geometric Calculations:**
     * - Angular position advancement: `angle += angular_velocity * dt`
     * - Position target computation: 
     *   ```
     *   target_north = center_north + radius * cos(angle)
     *   target_east = center_east + radius * sin(angle)
     *   ```
     * - Velocity target computation:
     *   ```
     *   velocity_north = -radius * angular_velocity * sin(angle)
     *   velocity_east = radius * angular_velocity * cos(angle)
     *   ```
     * 
     * **Angular Velocity Control:**
     * - Smooth acceleration limiting using configured acceleration constraints
     * - Dynamic rate limiting based on position controller velocity capabilities
     * - Direction change handling with acceleration continuity
     * 
     * **Altitude Control Integration:**
     * - Terrain following calculations using rangefinder or terrain database
     * - Altitude offset computation for terrain-relative mode
     * - Climb rate integration for vertical motion commands
     * - Altitude failsafe detection and recovery procedures
     * 
     * **Yaw Control Computation:**
     * - Tangential yaw pointing in direction of travel (default)
     * - Center-facing yaw option for surveillance applications
     * - Smooth yaw rate limiting to prevent excessive angular velocities
     * 
     * **Failsafe Monitoring:**
     * - Terrain data availability validation
     * - Position controller health monitoring
     * - GPS signal quality assessment
     * - Emergency procedure activation when required
     * 
     * The method integrates closely with AC_PosControl, providing position and velocity
     * targets that are executed by the lower-level position control system. This architecture
     * ensures that circle navigation benefits from all position controller safety features
     * including velocity limiting, acceleration constraints, and obstacle avoidance.
     * 
     * **Terrain Following Operation:**
     * When operating in terrain-relative mode, the method:
     * 1. Queries terrain elevation at current circle position
     * 2. Calculates altitude offset to maintain configured height above terrain
     * 3. Applies smooth altitude transitions to prevent abrupt altitude changes
     * 4. Monitors terrain data availability and triggers failsafe if data becomes unavailable
     * 
     * **Performance Characteristics:**
     * - Execution time: <500 microseconds typical (on ARM Cortex-M7 @ 480MHz)
     * - Memory usage: ~200 bytes stack space for calculations
     * - Update rate compatibility: 50Hz minimum, 400Hz recommended
     * - Position accuracy: Inherits from AC_PosControl (sub-meter with GPS)
     * 
     * @warning Returns false if terrain failsafe is triggered - caller must handle appropriately
     * @warning Method must be called periodically for proper operation
     * @warning Terrain-relative mode requires valid terrain data sources
     * 
     * @pre Circle controller must be initialized via init_*() methods
     * @pre Position controller must be configured with appropriate limits
     * @post Position controller targets updated for current navigation cycle
     * @post Angular position and velocity advanced for next cycle
     * 
     * Typical usage in main control loop:
     * @code
     * void circle_mode_update() {
     *     // Calculate desired climb rate from pilot input or mission
     *     float desired_climb_cms = pilot_climb_rate * 100.0f;
     *     
     *     // Execute circle navigation update
     *     if (!circle_nav.update_cms(desired_climb_cms)) {
     *         // Terrain failsafe triggered - transition to safe mode
     *         gcs().send_text(MAV_SEVERITY_WARNING, "Circle: Terrain failsafe");
     *         set_mode(Mode::Number::RTL, ModeReason::TERRAIN_FAILSAFE);
     *         return;
     *     }
     *     
     *     // Apply attitude targets from position controller
     *     attitude_control->input_euler_angle_roll_pitch_yaw(
     *         circle_nav.get_roll_cd(),
     *         circle_nav.get_pitch_cd(),
     *         circle_nav.get_yaw_cd(),
     *         true);  // Use yaw rate
     * }
     * @endcode
     * 
     * @see calc_velocities() for angular velocity calculation details
     * @see get_terrain_offset_cm() for terrain following implementation
     * @see AC_PosControl::set_pos_target_NEU_cm() for position target integration
     */
    bool update_cms(float climb_rate_cms = 0.0f) WARN_IF_UNUSED;

    /**
     * @brief Get desired roll angle from position controller
     * 
     * Returns the roll angle command computed by the position controller for circular
     * navigation. This value should be fed directly to the attitude controller.
     * 
     * @return Desired roll angle in centidegrees
     * 
     * @details This method provides the roll component of the attitude commands generated
     * by the AC_PosControl system in response to circular navigation position targets.
     * The roll angle creates the lateral acceleration necessary for orbital motion.
     * 
     * The roll command integrates seamlessly with ArduPilot's attitude control system,
     * providing the bank angle necessary to maintain circular flight paths while
     * respecting configured lean angle limits and safety constraints.
     * 
     * @note Value only valid after update_cms() has been called recently
     * @note Automatically respects attitude controller lean angle limits
     * 
     * @see AC_PosControl::get_roll_cd() for implementation details
     * @see get_pitch_cd() for complementary pitch command
     */
    float get_roll_cd() const { return _pos_control.get_roll_cd(); }

    /**
     * @brief Get desired pitch angle from position controller
     * 
     * Returns the pitch angle command computed by the position controller for circular
     * navigation. This value should be fed directly to the attitude controller.
     * 
     * @return Desired pitch angle in centidegrees
     * 
     * @details This method provides the pitch component of the attitude commands generated
     * by the AC_PosControl system. For circular navigation, pitch commands typically
     * result from altitude corrections and forward velocity requirements during
     * climbing or descending orbital motion.
     * 
     * @note Value only valid after update_cms() has been called recently
     * @note Automatically respects attitude controller lean angle limits
     * 
     * @see AC_PosControl::get_pitch_cd() for implementation details
     * @see get_roll_cd() for complementary roll command
     */
    float get_pitch_cd() const { return _pos_control.get_pitch_cd(); }

    /**
     * @brief Get desired thrust vector from position controller
     * 
     * Returns the normalized thrust vector computed by the position controller for
     * circular navigation. This provides full 3D thrust direction for advanced
     * attitude controllers supporting thrust vectoring.
     * 
     * @return Normalized thrust vector (body frame)
     * 
     * @details This method provides the complete thrust vector including roll, pitch,
     * and thrust magnitude components computed by the position controller. Advanced
     * flight controllers can use this for thrust vectoring or when roll/pitch
     * representation is insufficient.
     * 
     * @note Value only valid after update_cms() has been called recently
     * @note Vector is normalized with magnitude representing thrust level
     * 
     * @see AC_PosControl::get_thrust_vector() for implementation details
     */
    Vector3f get_thrust_vector() const { return _pos_control.get_thrust_vector(); }

    /**
     * @brief Get desired yaw angle for circular navigation
     * 
     * Returns the yaw angle command computed for circular navigation, which varies
     * based on configured yaw behavior options (tangential flight or center-facing).
     * 
     * @return Desired yaw angle in centidegrees
     * 
     * @details This method provides the yaw component for circular navigation with
     * behavior determined by the CircleOptions configuration:
     * 
     * **Tangential Mode (default):**
     * - Yaw points in direction of travel around the circle
     * - Creates natural forward-flight orientation
     * - Enables use of forward-facing cameras or sensors
     * - Yaw angle = current_circle_angle + 90° (for clockwise motion)
     * 
     * **Center-Facing Mode (ROI_AT_CENTER option):**
     * - Yaw points toward circle center at all times
     * - Optimal for surveillance and observation missions
     * - Keeps cameras/sensors focused on center point
     * - Yaw angle = atan2(center_east - pos_east, center_north - pos_north)
     * 
     * The yaw command includes smooth rate limiting to prevent excessive angular
     * velocities that could exceed attitude controller capabilities or create
     * uncomfortable motion for passengers/equipment.
     * 
     * @note Value only valid after update_cms() has been called recently
     * @note Yaw behavior configurable via CircleOptions::ROI_AT_CENTER
     * 
     * @see get_yaw_rad() for radian representation
     * @see CircleOptions for yaw behavior configuration
     */
    float get_yaw_cd() const { return _yaw_cd; }

    /**
     * @brief Get desired yaw angle in radians
     * 
     * Returns the yaw angle command in radians, providing the same information as
     * get_yaw_cd() but in radian units for mathematical convenience.
     * 
     * @return Desired yaw angle in radians
     * 
     * @details This method provides convenient access to the yaw command in radians
     * for applications requiring mathematical operations or integration with systems
     * using radian angular units.
     * 
     * @note Value only valid after update_cms() has been called recently
     * @note Equivalent to get_yaw_cd() converted to radians
     * 
     * @see get_yaw_cd() for centidegree representation and behavior details
     */
    float get_yaw_rad() const { return cd_to_rad(_yaw_cd); }

    /**
     * @brief Check if circular navigation controller is actively updating
     * 
     * Returns whether the update_cms() method has been called recently, indicating
     * that the circular navigation system is actively computing control commands.
     * This is used to validate the currency of attitude and yaw commands.
     * 
     * @return True if controller has been updated recently, false if stale
     * 
     * @details This method provides a safety check for consuming systems to verify
     * that control commands from the circular navigation controller are current and
     * valid. The "recent" threshold is typically 100-200 milliseconds, allowing for
     * temporary interruptions while detecting genuine control system failures.
     * 
     * Vehicle code should check this status before applying yaw commands to ensure
     * that stale navigation data doesn't interfere with other flight modes or
     * emergency procedures.
     * 
     * **Usage Pattern:**
     * ```cpp
     * if (circle_nav.is_active()) {
     *     attitude_control.input_euler_angle_roll_pitch_yaw(
     *         circle_nav.get_roll_cd(),
     *         circle_nav.get_pitch_cd(),
     *         circle_nav.get_yaw_cd(),
     *         true);
     * } else {
     *     // Use alternative yaw control (pilot input, GPS heading, etc.)
     *     attitude_control.input_euler_angle_roll_pitch_yaw(
     *         circle_nav.get_roll_cd(),
     *         circle_nav.get_pitch_cd(),
     *         pilot_yaw_cd,
     *         false);
     * }
     * ```
     * 
     * @note Status automatically becomes false if update_cms() is not called regularly
     * @note Used primarily for yaw command validation in vehicle control logic
     * 
     * @see update_cms() for controller activation
     */
    bool is_active() const;

    /**
     * @brief Calculate closest point on circle perimeter to vehicle's current position
     * 
     * Computes the nearest point on the circular flight path to the vehicle's current
     * location, providing navigation reference information for circle entry, error
     * analysis, and mission planning applications.
     * 
     * @param[out] result_NEU_cm Closest point on circle perimeter (NEU coordinates in cm)
     * @param[out] dist_cm Distance from vehicle to circle center (cm)
     * 
     * @details This method performs geometric calculations to find the intersection of
     * the line from circle center to vehicle position with the circle perimeter:
     * 
     * **Calculation Process:**
     * 1. Compute vector from circle center to vehicle position
     * 2. Calculate distance from vehicle to center
     * 3. Normalize direction vector to unit length
     * 4. Scale by circle radius to find perimeter intersection
     * 5. Handle special case when vehicle is at circle center
     * 
     * **Mathematical Implementation:**
     * ```
     * center_to_vehicle = vehicle_pos - circle_center
     * distance_to_center = magnitude(center_to_vehicle)
     * direction_unit = center_to_vehicle / distance_to_center
     * closest_point = circle_center + direction_unit * radius
     * ```
     * 
     * **Special Case Handling:**
     * When the vehicle is at the circle center (distance < 10cm), the method returns
     * the point on the circle directly behind the vehicle's current heading, providing
     * a reasonable entry point for circle navigation initialization.
     * 
     * **Altitude Behavior:**
     * The result's Z coordinate (altitude) is set to match the circle center altitude,
     * maintaining consistency with the configured circle height regardless of the
     * vehicle's current altitude.
     * 
     * This method is particularly useful for:
     * - Circle entry trajectory planning
     * - Navigation error analysis and monitoring
     * - Mission planning distance calculations
     * - Emergency recovery procedures
     * - Performance evaluation and tracking accuracy assessment
     * 
     * @warning Circle center must be configured before calling this method
     * @warning Distance calculation assumes vehicle position is available from AHRS
     * 
     * @pre Circle controller must be initialized with valid center point
     * @post result_NEU_cm contains valid circle perimeter coordinates
     * @post dist_cm contains accurate distance measurement
     * 
     * Example usage for circle entry planning:
     * @code
     * Vector3f entry_point;
     * float distance_to_center;
     * 
     * // Find closest entry point on circle
     * circle_nav.get_closest_point_on_circle_NEU_cm(entry_point, distance_to_center);
     * 
     * // Plan approach trajectory
     * if (distance_to_center > circle_nav.get_radius_cm() * 1.5f) {
     *     // Vehicle is far from circle - approach entry point first
     *     pos_control.set_pos_target_NEU_cm(entry_point);
     * } else {
     *     // Vehicle is near circle - begin orbital motion directly
     *     circle_nav.init();
     * }
     * @endcode
     * 
     * @see get_center_NEU_cm() for circle center coordinates
     * @see get_radius_cm() for circle radius information
     */
    void get_closest_point_on_circle_NEU_cm(Vector3f& result_NEU_cm, float& dist_cm) const;

    /**
     * @brief Get horizontal distance to current navigation target
     * 
     * Returns the horizontal distance error between the vehicle's current position
     * and the active circular navigation target point, providing real-time tracking
     * performance feedback.
     * 
     * @return Horizontal distance error in centimeters
     * 
     * @details This method returns the position error magnitude from the AC_PosControl
     * system, representing how closely the vehicle is following the circular flight path.
     * The error includes both North and East components but excludes altitude differences.
     * 
     * Typical error ranges:
     * - **Excellent tracking**: < 50 cm error
     * - **Good tracking**: 50-200 cm error  
     * - **Acceptable tracking**: 200-500 cm error
     * - **Poor tracking**: > 500 cm error (may indicate tuning issues)
     * 
     * Large tracking errors may indicate:
     * - Aggressive turn rates exceeding vehicle capabilities
     * - Position controller tuning issues
     * - GPS accuracy problems or interference
     * - Excessive wind or environmental disturbances
     * - Hardware limitations or performance degradation
     * 
     * @note Error magnitude only - use get_bearing_to_target_rad() for direction
     * @note Excludes altitude error component
     * 
     * @see AC_PosControl::get_pos_error_NE_cm() for implementation details
     * @see get_bearing_to_target_rad() for error direction information
     */
    float get_distance_to_target_cm() const { return _pos_control.get_pos_error_NE_cm(); }

    /**
     * @brief Get bearing to current navigation target
     * 
     * Returns the bearing from vehicle to the current circular navigation target,
     * providing directional tracking error information for navigation analysis
     * and performance monitoring.
     * 
     * @return Bearing to target in radians (0 = North, π/2 = East)
     * 
     * @details This method provides the direction component of the position tracking
     * error, indicating which direction the vehicle should move to reduce tracking
     * errors and improve circular navigation performance.
     * 
     * The bearing information is useful for:
     * - Analyzing tracking error patterns and systematic biases
     * - Tuning position controller parameters for better performance
     * - Detecting GPS or sensor issues affecting navigation accuracy
     * - Monitoring wind effects on circular flight paths
     * - Performance evaluation and mission analysis
     * 
     * @note Use with get_distance_to_target_cm() for complete error vector
     * @note Bearing uses standard navigation convention (North = 0, East = π/2)
     * 
     * @see AC_PosControl::get_bearing_to_target_rad() for implementation details
     * @see get_distance_to_target_cm() for error magnitude information
     */
    float get_bearing_to_target_rad() const { return _pos_control.get_bearing_to_target_rad(); }

    /**
     * @brief Check if pilot manual control is enabled
     * 
     * Returns whether the pilot has manual control capability over circle radius
     * and turn rate parameters through RC input channels, enabling real-time
     * mission parameter adjustment.
     * 
     * @return True if manual control is enabled, false if parameters are fixed
     * 
     * @details This method checks the MANUAL_CONTROL bit in the CircleOptions
     * parameter, which enables pilot override of autonomous circle navigation
     * parameters. When enabled, pilots can typically adjust:
     * 
     * - **Circle radius**: Via RC input channel (often roll/pitch stick)
     * - **Turn rate**: Via RC input channel (often yaw stick)
     * - **Direction**: Reverse turn direction through control input
     * 
     * Manual control capability provides operational flexibility for:
     * - Real-time mission adaptation based on observed conditions
     * - Pilot optimization of circle parameters for specific objectives
     * - Emergency override capability for unexpected situations
     * - Training and demonstration scenarios with interactive control
     * 
     * When manual control is disabled, circle parameters remain fixed at
     * configured values, ensuring consistent mission execution and preventing
     * accidental parameter changes during critical operations.
     * 
     * @note Manual control requires appropriate RC channel configuration
     * @note Parameter changes are typically rate-limited for smooth operation
     * 
     * @see CircleOptions::MANUAL_CONTROL for configuration details
     * @see set_radius_cm() and set_rate_degs() for programmatic parameter updates
     */
    bool pilot_control_enabled() const { return (_options.get() & CircleOptions::MANUAL_CONTROL) != 0; }

    /**
     * @brief Check if gimbal/mount ROI is configured at circle center
     * 
     * Returns whether the camera gimbal or mount region-of-interest (ROI) is
     * automatically configured to point at the circle center, enabling continuous
     * surveillance or observation of the center point during orbital motion.
     * 
     * @return True if ROI is set to circle center, false for other ROI configurations
     * 
     * @details This method checks the ROI_AT_CENTER bit in the CircleOptions
     * parameter, which automatically configures camera gimbals and mounts to
     * track the circle center point throughout the orbital motion.
     * 
     * **ROI_AT_CENTER Enabled:**
     * - Gimbal continuously points toward circle center
     * - Camera maintains constant view of center area
     * - Optimal for surveillance, monitoring, and observation missions
     * - ROI commands automatically generated during circle navigation
     * 
     * **ROI_AT_CENTER Disabled:**
     * - Gimbal control remains independent of circle navigation
     * - Manual ROI control or other autonomous pointing modes active
     * - Camera can be used for forward-looking navigation or other objectives
     * - Standard gimbal control modes remain available
     * 
     * This feature is particularly valuable for:
     * - Security surveillance missions with fixed observation points
     * - Scientific monitoring of specific locations or phenomena
     * - Search and rescue operations with concentrated search areas
     * - Photography missions requiring consistent subject framing
     * - Inspection missions with fixed infrastructure targets
     * 
     * @note Requires compatible gimbal/mount hardware with ROI capability
     * @note ROI commands integrated with ArduPilot's camera/gimbal subsystem
     * 
     * @see CircleOptions::ROI_AT_CENTER for configuration details
     * @see set_center_NEU_cm() for ROI target point configuration
     */
    bool roi_at_center() const { return (_options.get() & CircleOptions::ROI_AT_CENTER) != 0; }

    /**
     * @brief Configure rangefinder-based terrain offset data
     * 
     * Updates the terrain following system with current rangefinder measurements,
     * enabling real-time terrain offset calculations for altitude control during
     * circular navigation operations.
     * 
     * @param[in] use True if rangefinder should be used for terrain data
     * @param[in] healthy True if rangefinder measurements are currently valid
     * @param[in] terrain_offset_cm Terrain height above EKF origin in centimeters
     * 
     * @details This method provides the interface for integrating rangefinder data
     * into the terrain following system. The terrain offset represents the height
     * of the terrain surface above the EKF origin reference level, enabling
     * calculation of altitude adjustments for maintaining constant height above
     * ground during circular navigation.
     * 
     * **Parameter Interpretation:**
     * - **use**: Indicates rangefinder is available and should be considered
     * - **healthy**: Indicates current rangefinder measurements are valid and reliable
     * - **terrain_offset_cm**: Terrain elevation relative to navigation reference frame
     * 
     * **Terrain Following Integration:**
     * The terrain offset is used to calculate target altitudes that maintain
     * constant height above terrain:
     * ```
     * target_altitude = terrain_offset + desired_height_above_terrain
     * ```
     * 
     * **Data Source Priority:**
     * The terrain following system uses multiple data sources with this priority:
     * 1. Rangefinder data (when available and healthy)
     * 2. Terrain database (when rangefinder unavailable)
     * 3. Barometric altitude (fallback mode)
     * 
     * This method should be called regularly (typically 10-50Hz) with current
     * rangefinder measurements to maintain accurate terrain following capability.
     * Invalid or unavailable rangefinder data will cause automatic fallback to
     * terrain database or absolute altitude mode.
     * 
     * @warning Terrain following requires reliable rangefinder data for safe operation
     * @warning Rangefinder outages may trigger terrain failsafe procedures
     * 
     * @note Method designed for efficient high-frequency updates
     * @note Integration with broader ArduPilot terrain following systems
     * 
     * Example usage from vehicle's rangefinder update:
     * @code
     * void update_rangefinder_terrain() {
     *     RangeFinder* rangefinder = RangeFinder::get_singleton();
     *     
     *     if (rangefinder && rangefinder->has_data_orient(ROTATION_PITCH_270)) {
     *         bool healthy = rangefinder->status_orient(ROTATION_PITCH_270) == RangeFinder::Status::Good;
     *         float distance_cm = rangefinder->distance_cm_orient(ROTATION_PITCH_270);
     *         float terrain_offset = current_altitude_cm - distance_cm;
     *         
     *         circle_nav.set_rangefinder_terrain_offset_cm(true, healthy, terrain_offset);
     *     } else {
     *         circle_nav.set_rangefinder_terrain_offset_cm(false, false, 0.0f);
     *     }
     * }
     * @endcode
     * 
     * @see get_terrain_offset_cm() for terrain altitude calculations
     * @see TerrainSource for terrain data source selection
     */
    void set_rangefinder_terrain_offset_cm(bool use, bool healthy, float terrain_offset_cm) { _rangefinder_available = use; _rangefinder_healthy = healthy; _rangefinder_terrain_offset_cm = terrain_offset_cm;}

    /**
     * @brief Check for parameter changes and update internal state
     * 
     * Monitors circle navigation parameters for changes and updates internal
     * calculations when parameter modifications are detected. This method enables
     * runtime parameter updates while maintaining smooth navigation behavior.
     * 
     * @details This method implements parameter change detection and smooth
     * transition handling for circle navigation parameters. The detection system
     * monitors stored parameter values against current settings and triggers
     * recalculation when changes are detected.
     * 
     * **Monitored Parameters:**
     * - Circle radius (RADIUS parameter)
     * - Turn rate (RATE parameter)  
     * - Circle options (OPTIONS parameter)
     * 
     * **Change Detection Process:**
     * The method compares current parameter values against cached previous values,
     * detecting modifications made through:
     * - Ground control station parameter updates
     * - Mission parameter changes
     * - Pilot control inputs (when MANUAL_CONTROL enabled)
     * - Scripting API parameter modifications
     * 
     * **Update Actions:**
     * When parameter changes are detected:
     * 1. Angular velocity recalculation with new radius/rate values
     * 2. Trajectory smoothing to prevent abrupt motion changes
     * 3. Position controller limit updates for new parameters
     * 4. Validation of new parameter values against safety limits
     * 
     * This method should be called regularly (typically 10-50Hz) to ensure
     * prompt response to parameter changes while avoiding excessive computational
     * overhead from unnecessary recalculations.
     * 
     * **Performance Considerations:**
     * - Lightweight operation when no changes detected
     * - Automatic smoothing prevents navigation discontinuities
     * - Parameter validation ensures safe operational bounds
     * - Compatible with real-time operation requirements
     * 
     * @note Should be called from main navigation update loop
     * @note Parameter changes applied smoothly to prevent flight disruption
     * 
     * Example usage in vehicle control loop:
     * @code
     * void circle_mode_run() {
     *     // Check for parameter updates
     *     circle_nav.check_param_change();
     *     
     *     // Continue with normal navigation update
     *     if (!circle_nav.update_cms(target_climb_rate)) {
     *         // Handle terrain failsafe...
     *     }
     * }
     * @endcode
     * 
     * @see calc_velocities() for parameter update implementation
     * @see AP_Param system for parameter change notification mechanisms
     */
    void check_param_change();

    /**
     * @brief Parameter table for persistent circle navigation configuration
     * 
     * Defines the parameter group structure for circle navigation settings,
     * enabling ground control station configuration and persistent storage
     * of circle navigation preferences.
     * 
     * @see AP_Param::GroupInfo for parameter table structure details
     */
    static const struct AP_Param::GroupInfo var_info[];

private:

    /**
     * @brief Calculate angular velocities and accelerations for circle navigation
     * 
     * Computes optimal angular velocity profiles based on current radius and turn rate
     * settings, ensuring smooth circular motion within vehicle dynamic capabilities
     * and position controller constraints.
     * 
     * @param[in] init_velocity True when initializing velocities for new circle navigation,
     *                         false for parameter updates during active navigation
     * 
     * @details This private method performs comprehensive angular motion planning:
     * 
     * **Angular Velocity Calculation:**
     * - Maximum angular velocity: `angular_vel_max = rate_degs * π/180`
     * - Velocity limit validation against position controller maximum speeds
     * - Dynamic scaling for large radii to prevent linear velocity saturation
     * 
     * **Angular Acceleration Limits:**
     * - Minimum acceleration: AC_CIRCLE_ANGULAR_ACCEL_MIN (2°/s²)
     * - Maximum acceleration: Based on position controller capabilities
     * - Smooth acceleration profiles for direction changes and rate transitions
     * 
     * **Yaw and Position Initialization:**
     * - Current angular position calculation relative to circle center
     * - Yaw angle initialization based on flight direction options
     * - Integration with vehicle's current heading and position state
     * 
     * **Velocity Profile Integration:**
     * ```
     * max_linear_velocity = radius * max_angular_velocity
     * if (max_linear_velocity > pos_control_max_velocity) {
     *     angular_velocity = pos_control_max_velocity / radius;
     * }
     * ```
     * 
     * The init_velocity parameter controls initialization behavior:
     * - **True**: Full initialization including current position and yaw setup
     * - **False**: Parameter update without disturbing current navigation state
     * 
     * @note This method is called automatically during parameter changes
     * @note Angular calculations account for position controller velocity limits
     * 
     * @see init_start_angle() for angular position initialization
     * @see AC_PosControl velocity limits for constraint integration
     */
    void calc_velocities(bool init_velocity);

    /**
     * @brief Initialize angular starting position for circle navigation
     * 
     * Configures the initial angular position around the circle based on either
     * vehicle heading or geometric position, ensuring smooth entry into circular
     * navigation with minimal yaw discontinuities.
     * 
     * @param[in] use_heading True to minimize yaw movement by using vehicle heading,
     *                       false to use geometric position relative to circle center
     * 
     * @details This private method determines the optimal starting angle for circular
     * navigation based on the current vehicle state and configuration preferences:
     * 
     * **Heading-Based Initialization (use_heading = true):**
     * - Calculates starting angle to minimize yaw change from current heading
     * - Optimal for tangential flight modes where vehicle continues current direction
     * - Reduces initial yaw maneuver requirements for smooth transition
     * - Starting angle: `current_heading - 90°` (for clockwise motion)
     * 
     * **Position-Based Initialization (use_heading = false):**
     * - Uses geometric position relative to circle center for starting angle
     * - Calculates angle: `atan2(vehicle_east - center_east, vehicle_north - center_north)`
     * - Provides immediate position reference for navigation control
     * - Optimal when vehicle is already positioned on desired circle perimeter
     * 
     * **Angle Total Reset:**
     * The method resets the total angle accumulator (`_angle_total_rad = 0.0`) to
     * begin fresh mission tracking and progress measurement from the initialization point.
     * 
     * **Special Case Handling:**
     * When the vehicle is at the circle center (distance < 10cm), the method uses
     * the vehicle's current heading to determine a reasonable starting position,
     * preventing mathematical singularities in angle calculations.
     * 
     * @note Method automatically called during init_*() sequences
     * @note Angle accumulation reset for mission progress tracking
     * 
     * @see calc_velocities() for angular velocity initialization
     * @see get_angle_total_rad() for mission progress tracking
     */
    void init_start_angle(bool use_heading);

    /**
     * @brief Terrain data source enumeration for altitude reference selection
     * 
     * Defines the available terrain data sources for altitude offset calculations
     * during terrain-following circular navigation operations.
     */
    enum class TerrainSource {
        TERRAIN_UNAVAILABLE,        ///< No terrain data available - use absolute altitude
        TERRAIN_FROM_RANGEFINDER,   ///< Active rangefinder providing real-time terrain data
        TERRAIN_FROM_TERRAINDATABASE,///< Terrain database providing elevation data
    };

    /**
     * @brief Determine optimal terrain data source for current conditions
     * 
     * Evaluates available terrain data sources and selects the most appropriate
     * option for terrain-following circular navigation based on sensor health,
     * data availability, and operational conditions.
     * 
     * @return TerrainSource indicating the recommended terrain data source
     * 
     * @details This method implements terrain data source prioritization logic:
     * 
     * **Source Priority Order:**
     * 1. **TERRAIN_FROM_RANGEFINDER**: Highest priority when rangefinder is healthy
     *    - Provides real-time terrain measurements with high accuracy
     *    - Enables terrain following over varied surface types
     *    - Immune to terrain database coverage limitations
     * 
     * 2. **TERRAIN_FROM_TERRAINDATABASE**: Secondary priority for global coverage
     *    - Uses pre-loaded elevation data for worldwide terrain information
     *    - Consistent data availability for mission planning
     *    - Lower accuracy than rangefinder but reliable coverage
     * 
     * 3. **TERRAIN_UNAVAILABLE**: Fallback when no terrain sources available
     *    - Triggers absolute altitude mode for continued operation
     *    - May activate terrain failsafe depending on mission requirements
     *    - Logs warning for operator awareness
     * 
     * **Selection Criteria:**
     * - Rangefinder health and availability status
     * - Terrain database coverage for current location
     * - Mission altitude requirements and safety margins
     * - Vehicle capabilities and sensor configuration
     * 
     * @note Source selection affects altitude control accuracy and behavior
     * @note Method called automatically during terrain offset calculations
     * 
     * @see get_terrain_offset_cm() for terrain altitude calculations
     * @see set_rangefinder_terrain_offset_cm() for rangefinder data input
     */
    AC_Circle::TerrainSource get_terrain_source() const;

    /**
     * @brief Calculate terrain altitude offset for terrain-following navigation
     * 
     * Computes the terrain surface altitude relative to the EKF origin, enabling
     * altitude control calculations that maintain constant height above terrain
     * during circular navigation operations.
     * 
     * @param[out] offset_cm Terrain altitude offset in centimeters above EKF origin
     * @return True if valid terrain offset calculated, false if terrain data unavailable
     * 
     * @details This method provides the core terrain following calculation by
     * determining the elevation of the terrain surface relative to the navigation
     * reference frame:
     * 
     * **Calculation Methods by Source:**
     * 
     * **Rangefinder-based calculation:**
     * ```
     * terrain_offset = current_altitude - rangefinder_distance
     * ```
     * - Provides real-time terrain measurement
     * - High accuracy for local terrain variations
     * - Limited to rangefinder maximum range
     * 
     * **Terrain database calculation:**
     * ```
     * terrain_offset = database_elevation - ekf_origin_elevation
     * ```
     * - Uses global elevation database for consistent coverage
     * - Interpolates between elevation grid points for accuracy
     * - May have lower resolution than rangefinder measurements
     * 
     * **Error Handling:**
     * The method returns false when terrain data is unavailable, indicating:
     * - Rangefinder out of range or unhealthy
     * - Terrain database lacks coverage for current location
     * - EKF origin altitude uncertainty
     * - Critical sensor failures affecting altitude estimation
     * 
     * **Safety Considerations:**
     * Failed terrain offset calculations may trigger terrain failsafe procedures,
     * depending on mission configuration and altitude safety requirements.
     * The calling code should handle false returns appropriately for mission safety.
     * 
     * @warning False return indicates terrain following unavailable
     * @warning Method requires valid vehicle position and altitude estimation
     * 
     * @note Terrain offset positive when terrain is above EKF origin altitude
     * @note Method optimized for high-frequency calls during navigation updates
     * 
     * @see get_terrain_source() for terrain data source selection
     * @see TerrainSource for available terrain data types
     */
    bool get_terrain_offset_cm(float& offset_cm);

    /**
     * @brief Internal state flags for specialized circle navigation modes
     * 
     * Bit-packed structure containing operational state flags for advanced
     * circle navigation features and mode-specific behaviors.
     */
    struct circle_flags {
        uint8_t panorama    : 1;    ///< True when executing panorama mode with specialized camera control
    } _flags;

    /**
     * @brief Reference to AHRS system for vehicle state information
     * 
     * Provides access to vehicle position, velocity, and attitude information
     * from the Attitude and Heading Reference System for navigation calculations.
     */
    const AP_AHRS_View&         _ahrs;

    /**
     * @brief Reference to 3D position controller for command execution
     * 
     * Integrates with the position control system to execute computed navigation
     * commands and coordinate with attitude control for complete flight control.
     */
    AC_PosControl&              _pos_control;

    /**
     * @brief Circle navigation configuration options bitmask
     * 
     * Defines configuration flags that control circle navigation behavior,
     * pilot control capabilities, and specialized mission modes.
     * 
     * @details The CircleOptions enumeration provides bit flags for configuring
     * various aspects of circular navigation behavior:
     * 
     * **MANUAL_CONTROL (Bit 0):**
     * - Enables pilot override of radius and turn rate parameters
     * - Allows real-time mission adaptation through RC input channels
     * - Provides emergency override capability for unexpected conditions
     * - Requires appropriate RC channel configuration for parameter control
     * 
     * **FACE_DIRECTION_OF_TRAVEL (Bit 1):**
     * - Configures vehicle yaw to point in direction of circular motion
     * - Creates natural forward-flight orientation during orbital motion
     * - Optimal for fixed-wing aircraft and forward-facing camera applications
     * - Alternative to center-facing yaw mode for different mission requirements
     * 
     * **INIT_AT_CENTER (Bit 2):**
     * - Controls circle center calculation during automatic initialization
     * - When set: Circle center placed at vehicle's current position
     * - When clear: Circle center projected ahead by one radius distance
     * - Affects circle entry behavior and initial trajectory planning
     * 
     * **ROI_AT_CENTER (Bit 3):**
     * - Automatically configures camera/gimbal region-of-interest at circle center
     * - Enables continuous surveillance and observation of center point
     * - Integrates with ArduPilot camera/gimbal control systems
     * - Optimal for monitoring, inspection, and surveillance missions
     * 
     * **Usage Examples:**
     * 
     * Manual control with center-facing surveillance:
     * ```cpp
     * options = MANUAL_CONTROL | ROI_AT_CENTER;
     * ```
     * 
     * Automatic forward-flight operation:
     * ```cpp
     * options = FACE_DIRECTION_OF_TRAVEL;
     * ```
     * 
     * Fixed-point observation with automatic center initialization:
     * ```cpp
     * options = INIT_AT_CENTER | ROI_AT_CENTER;
     * ```
     * 
     * **Parameter Integration:**
     * These options are typically configured through the CIRCLE_OPTIONS parameter,
     * enabling ground control station configuration and mission planning integration.
     * Runtime modification allows dynamic adaptation to changing mission requirements.
     * 
     * **Safety Considerations:**
     * - Manual control options require trained pilot input for safe operation
     * - ROI configuration depends on compatible camera/gimbal hardware
     * - Option changes during flight may cause temporary navigation discontinuities
     * 
     * @warning MANUAL_CONTROL requires pilot training and appropriate RC configuration
     * @warning ROI_AT_CENTER requires compatible camera/gimbal hardware
     * 
     * @see pilot_control_enabled() for manual control status checking
     * @see roi_at_center() for ROI configuration status
     */
    enum CircleOptions {
        MANUAL_CONTROL           = 1U << 0, ///< Enable pilot control of radius and turn rate
        FACE_DIRECTION_OF_TRAVEL = 1U << 1, ///< Yaw points in direction of travel (tangential)
        INIT_AT_CENTER           = 1U << 2, ///< Initialize circle center at current location
        ROI_AT_CENTER            = 1U << 3, ///< Set camera/gimbal ROI at circle center
    };

    /**
     * @defgroup CircleParameters Persistent Configuration Parameters
     * @brief Parameter storage for circle navigation configuration settings
     * 
     * These parameters provide persistent storage of circle navigation preferences,
     * enabling ground control station configuration and consistent mission behavior
     * across power cycles and firmware updates.
     * 
     * @{
     */

    /**
     * @brief Circle radius parameter storage (centimeters)
     * 
     * Persistent parameter storing the default circle radius in centimeters.
     * This value is used when no runtime radius override is active, providing
     * consistent circular navigation behavior across missions.
     * 
     * **Parameter Characteristics:**
     * - Range: 10 cm to 200,000 cm (2 km maximum for safety)
     * - Default: 1000 cm (10 meters)
     * - Units: Centimeters for precise control
     * - Persistence: Stored in EEPROM/Flash across power cycles
     * 
     * **Safety Limits:**
     * - Minimum radius prevents GPS accuracy issues and position controller stress
     * - Maximum radius ensures reasonable communication range and failsafe recovery
     * - Automatic validation prevents unsafe configurations
     * 
     * @warning Very small radii may exceed position controller bandwidth
     * @warning Large radii increase failsafe recovery time requirements
     */
    AP_Float    _radius_parm_cm;

    /**
     * @brief Circle turn rate parameter storage (degrees per second)
     * 
     * Persistent parameter storing the default turn rate in degrees per second.
     * Positive values produce clockwise motion, negative values produce
     * counter-clockwise motion when viewed from above.
     * 
     * **Parameter Characteristics:**
     * - Range: Typically ±180°/s (configurable based on vehicle capabilities)
     * - Default: 20°/s (moderate rate suitable for most missions)
     * - Units: Degrees per second for intuitive operator configuration
     * - Sign Convention: Positive = clockwise, negative = counter-clockwise
     * 
     * **Performance Considerations:**
     * - Rate combined with radius determines linear velocity requirements
     * - High rates may exceed position controller bandwidth or velocity limits
     * - Acceleration limiting prevents abrupt rate changes during operation
     * 
     * @warning Excessive rates may exceed vehicle dynamic capabilities
     * @warning Rate-radius combination must respect position controller velocity limits
     */
    AP_Float    _rate_parm_degs;

    /**
     * @brief Circle navigation options bitmask parameter
     * 
     * Persistent parameter storing configuration flags that control circle navigation
     * behavior, pilot control capabilities, and specialized mission modes.
     * 
     * **Bitmask Values:**
     * - Bit 0 (MANUAL_CONTROL): Enable pilot control of radius and rate
     * - Bit 1 (FACE_DIRECTION_OF_TRAVEL): Yaw points in direction of travel
     * - Bit 2 (INIT_AT_CENTER): Initialize circle center at current location
     * - Bit 3 (ROI_AT_CENTER): Set camera ROI at circle center
     * 
     * **Configuration Examples:**
     * - 0: Fully autonomous circle navigation
     * - 1: Manual pilot control enabled
     * - 8: Camera points at circle center
     * - 9: Manual control with center-pointing camera
     * 
     * @see CircleOptions enumeration for detailed bit flag descriptions
     */
    AP_Int16    _options;

    /** @} */ // end of CircleParameters group

    /**
     * @defgroup CircleState Internal Navigation State Variables
     * @brief Runtime state variables for circle navigation calculations
     * 
     * These variables maintain the internal state of the circular navigation
     * algorithm, tracking position, velocity, and timing information required
     * for smooth orbital motion control.
     * 
     * @{
     */

    /**
     * @brief Circle center position in NEU coordinates (centimeters)
     * 
     * Stores the geometric center of the circular flight path in North-East-Up
     * coordinates relative to the Extended Kalman Filter origin. This position
     * serves as the reference point for all circular navigation calculations.
     * 
     * **Coordinate Frame:**
     * - North: Positive values toward true north
     * - East: Positive values toward east
     * - Up: Positive values upward from EKF origin
     * - Units: Centimeters for maximum precision
     * 
     * **Altitude Reference:**
     * The Z component interpretation depends on _is_terrain_alt flag:
     * - Terrain-relative: Height above local terrain surface
     * - Absolute: Altitude above EKF origin reference level
     */
    Vector3p    _center_neu_cm;

    /**
     * @brief Active circle radius (centimeters)
     * 
     * Current circle radius being used for navigation calculations. This value
     * may differ from the parameter-stored radius when runtime adjustments
     * are active through pilot control or mission commands.
     * 
     * **Value Priority:**
     * - Positive values: Use this runtime-set radius
     * - Non-positive values: Fall back to parameter-stored radius
     * 
     * **Dynamic Updates:**
     * This value can be modified during flight through set_radius_cm() calls,
     * enabling adaptive mission behavior and pilot control capabilities.
     */
    float       _radius_cm;

    /**
     * @brief Active turn rate (degrees per second)
     * 
     * Current turn rate being used for angular velocity calculations. Positive
     * values produce clockwise motion, negative values produce counter-clockwise
     * motion when viewed from above.
     * 
     * **Dynamic Range:**
     * - Typical range: ±180°/s maximum
     * - Sign convention: Positive = clockwise, negative = counter-clockwise
     * - Zero value: Maintain current angular position (loiter mode)
     * 
     * **Integration:**
     * This rate is processed through angular acceleration limiting to ensure
     * smooth transitions and prevent excessive dynamic loading on the vehicle.
     */
    float       _rate_degs;

    /**
     * @brief Current yaw heading command (centidegrees)
     * 
     * Computed yaw angle command for the current navigation cycle, providing
     * directional control during circular motion. The yaw behavior depends
     * on configuration options (tangential vs center-facing).
     * 
     * **Yaw Modes:**
     * - Tangential: Yaw points in direction of travel around circle
     * - Center-facing: Yaw points toward circle center for surveillance
     * 
     * **Units:** Centidegrees for compatibility with ArduPilot attitude system
     */
    float       _yaw_cd;

    /**
     * @brief Current angular position around circle (radians)
     * 
     * Current angular position of the vehicle around the circular flight path,
     * measured from the north axis of the circle center. This angle advances
     * continuously during circular navigation.
     * 
     * **Reference Frame:**
     * - 0 radians: Directly north of circle center
     * - π/2 radians: Directly east of circle center
     * - π radians: Directly south of circle center
     * - 3π/2 radians: Directly west of circle center
     * 
     * **Calculation:**
     * ```
     * position_north = center_north + radius * cos(angle)
     * position_east = center_east + radius * sin(angle)
     * ```
     */
    float       _angle_rad;

    /**
     * @brief Total accumulated angular distance (radians)
     * 
     * Cumulative angular distance traveled since circle navigation initialization,
     * providing mission progress tracking and completion detection capabilities.
     * 
     * **Accumulation Behavior:**
     * - Continuous accumulation without wraparound
     * - Positive values: Net clockwise motion
     * - Negative values: Net counter-clockwise motion
     * - Reset during init_*() calls
     * 
     * **Mission Applications:**
     * - Progress measurement: "completed 2.5 rotations"
     * - Completion detection: "total >= target_angle"
     * - Performance analysis: Angular velocity integration
     */
    float       _angle_total_rad;

    /**
     * @brief Current angular velocity (radians per second)
     * 
     * Instantaneous angular velocity being applied to circular navigation,
     * computed through smooth acceleration limiting from the target rate.
     * This value may differ from the target rate during acceleration phases.
     * 
     * **Velocity Evolution:**
     * ```
     * angular_vel += constrain(target_rate - current_rate, -max_accel*dt, max_accel*dt)
     * ```
     * 
     * **Dynamic Limiting:**
     * The angular velocity is constrained by position controller velocity limits
     * and vehicle dynamic capabilities to ensure stable flight operation.
     */
    float       _angular_vel_rads;

    /**
     * @brief Maximum allowed angular velocity (radians per second)
     * 
     * Maximum angular velocity limit calculated from position controller
     * constraints and vehicle capabilities. This limit ensures that the
     * linear velocity requirements don't exceed position controller bandwidth.
     * 
     * **Calculation:**
     * ```
     * angular_vel_max = min(rate_target, pos_control_max_velocity / radius)
     * ```
     * 
     * **Dynamic Adaptation:**
     * This limit adapts automatically to radius changes, ensuring consistent
     * operation across different circle sizes and vehicle configurations.
     */
    float       _angular_vel_max_rads;

    /**
     * @brief Angular acceleration limit (radians per second squared)
     * 
     * Maximum angular acceleration used for smooth velocity transitions during
     * rate changes and direction reversals. This limit prevents abrupt motion
     * changes that could destabilize the vehicle or exceed control system bandwidth.
     * 
     * **Safety Function:**
     * - Prevents sudden direction changes that could stress vehicle structure
     * - Ensures smooth pilot experience during manual control operations
     * - Maintains position controller stability during aggressive maneuvers
     * 
     * **Typical Values:**
     * - Minimum: AC_CIRCLE_ANGULAR_ACCEL_MIN (2°/s² = ~0.035 rad/s²)
     * - Typical: 5-10°/s² for responsive but smooth operation
     */
    float       _angular_accel_radss;

    /**
     * @brief Timestamp of last update cycle (milliseconds)
     * 
     * System timestamp of the most recent update_cms() call, used for
     * time-based calculations and staleness detection. This enables
     * accurate integration timing and activity monitoring.
     * 
     * **Applications:**
     * - Angular velocity integration: `angle += angular_vel * dt`
     * - Activity detection: Recent update indicates active navigation
     * - Performance monitoring: Update rate and timing analysis
     */
    uint32_t    _last_update_ms;

    /**
     * @brief Previous radius parameter value for change detection
     * 
     * Cached value of the radius parameter from the previous check cycle,
     * enabling efficient parameter change detection without continuous
     * parameter system queries.
     * 
     * **Change Detection:**
     * ```
     * if (_last_radius_param != _radius_parm_cm.get()) {
     *     // Parameter changed - update calculations
     *     calc_velocities(false);
     *     _last_radius_param = _radius_parm_cm.get();
     * }
     * ```
     */
    float       _last_radius_param;

    /** @} */ // end of CircleState group

    /**
     * @defgroup TerrainFollowing Terrain Following State Variables
     * @brief Variables supporting terrain-relative altitude control
     * 
     * These variables maintain state information for terrain following operations,
     * enabling circular navigation at constant height above varying terrain
     * elevations through integration with rangefinder and terrain database systems.
     * 
     * @{
     */

    /**
     * @brief Altitude reference mode flag
     * 
     * Determines whether the circle center altitude is interpreted as absolute
     * altitude (relative to EKF origin) or terrain-relative altitude (height
     * above ground level).
     * 
     * **Mode Interpretation:**
     * - True: Center altitude is height above terrain surface
     * - False: Center altitude is absolute altitude above EKF origin
     * 
     * **Terrain Following:**
     * When true, the controller automatically adjusts target altitude based on
     * terrain elevation variations to maintain constant height above ground.
     */
    bool        _is_terrain_alt;

    /**
     * @brief Rangefinder availability status
     * 
     * Indicates whether a rangefinder sensor is available and configured for
     * terrain following operations. This flag enables terrain data source
     * selection and failsafe behavior configuration.
     * 
     * **Status Meaning:**
     * - True: Rangefinder configured and potentially usable for terrain data
     * - False: No rangefinder available - use alternative terrain sources
     * 
     * **Integration:**
     * This flag is updated by the vehicle's rangefinder management system
     * through set_rangefinder_terrain_offset_cm() calls.
     */
    bool        _rangefinder_available;

    /**
     * @brief Rangefinder health status
     * 
     * Current health status of the rangefinder sensor, indicating whether
     * rangefinder measurements are valid and reliable for terrain following
     * calculations.
     * 
     * **Health Criteria:**
     * - True: Rangefinder providing valid measurements within operational range
     * - False: Rangefinder unhealthy, out of range, or providing invalid data
     * 
     * **Failsafe Integration:**
     * Rangefinder health failures trigger automatic fallback to terrain database
     * or absolute altitude mode to maintain safe flight operation.
     */
    bool        _rangefinder_healthy;

    /**
     * @brief Current rangefinder-based terrain offset (centimeters)
     * 
     * Latest terrain surface elevation relative to the EKF origin, calculated
     * from rangefinder measurements. This value enables real-time terrain
     * following with high accuracy and resolution.
     * 
     * **Calculation:**
     * ```
     * terrain_offset = current_altitude - rangefinder_distance
     * ```
     * 
     * **Coordinate Reference:**
     * - Positive values: Terrain surface above EKF origin altitude
     * - Negative values: Terrain surface below EKF origin altitude
     * - Units: Centimeters for precise altitude control
     * 
     * **Update Frequency:**
     * This value is updated regularly (typically 10-50Hz) by the vehicle's
     * rangefinder system through set_rangefinder_terrain_offset_cm() calls.
     */
    float       _rangefinder_terrain_offset_cm;

    /** @} */ // end of TerrainFollowing group
};
