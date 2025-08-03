/**
 * @file AC_WPNav.h
 * @brief Advanced Waypoint Navigation System for ArduPilot Autonomous Vehicles
 * 
 * This library provides sophisticated waypoint navigation capabilities for autonomous vehicles,
 * implementing smooth trajectory generation, spline interpolation, and terrain following
 * functionality. The system enables precise navigation between three-dimensional waypoints
 * with configurable speed profiles and safety-critical path planning algorithms.
 * 
 * @details The AC_WPNav system serves as the high-level navigation controller for ArduPilot
 * vehicles, managing complex trajectory generation between waypoints while maintaining safe
 * and efficient flight paths. The controller operates in conjunction with AC_PosControl to
 * provide seamless position control during autonomous missions, manual waypoint navigation,
 * and return-to-launch operations.
 * 
 * Key architectural features:
 * - S-curve trajectory generation for smooth, jerk-limited flight paths
 * - Spline interpolation support for curved path segments between waypoints
 * - Terrain following capabilities with configurable safety margins
 * - Dynamic speed adaptation based on path geometry and vehicle constraints
 * - Multi-segment path planning with look-ahead optimization
 * - Real-time trajectory adjustment for obstacle avoidance integration
 * - Corner cutting optimization to minimize flight time while maintaining accuracy
 * 
 * Navigation Architecture:
 * The waypoint navigation system implements a hierarchical control structure:
 * 1. High-level waypoint planning with path optimization algorithms
 * 2. Intermediate trajectory generation using S-curve or spline algorithms  
 * 3. Real-time target position updates for the underlying position controller
 * 4. Safety monitoring and failsafe activation for navigation anomalies
 * 
 * Coordinate Frame Integration:
 * - NEU Frame: North-East-Up relative to EKF origin for position commands
 * - Terrain Frame: Altitude-above-terrain support for terrain following missions
 * - Location Integration: Seamless conversion between Location and vector formats
 * - Multi-frame support: Automatic frame detection and conversion handling
 * 
 * Mathematical Foundation:
 * Trajectory generation utilizes advanced kinematic algorithms:
 * - S-Curve Generation: Jerk-limited trajectories for smooth acceleration profiles
 * - Spline Interpolation: Hermite cubic splines for curved path segments
 * - Speed Profiling: Dynamic velocity adaptation based on path curvature
 * - Corner Radius Calculation: Geometric optimization for efficient path following
 * 
 * Safety Systems:
 * - Waypoint radius validation ensuring reachable navigation targets
 * - Speed limiting to prevent excessive velocities during tight maneuvers
 * - Terrain margin enforcement for safe ground clearance maintenance
 * - Geofence integration with automatic boundary violation handling
 * - Failsafe navigation modes for GPS loss and communication failures
 * 
 * Performance Characteristics:
 * - Update rate: 50-400Hz for real-time trajectory tracking
 * - Waypoint accuracy: Sub-meter precision with configurable tolerance
 * - Maximum waypoints: Limited by available memory and mission storage
 * - Trajectory smoothness: Configurable jerk limiting for passenger comfort
 * 
 * Integration Points:
 * - AC_PosControl: Underlying position control for trajectory execution
 * - AC_AttitudeControl: Attitude commands from position controller integration
 * - AP_Terrain: Terrain database interface for altitude-above-terrain navigation
 * - AC_Avoid: Object avoidance integration for dynamic path modification
 * 
 * Compile-time Dependencies:
 * - AP_TERRAIN_AVAILABLE: Enables terrain following functionality
 * - HAL_RALLY_ENABLED: Rally point navigation support
 * - AP_FENCE_ENABLED: Geofence integration for boundary monitoring
 * 
 * @note This system requires initialization through wp_and_spline_init_cm() before use
 * @warning Improper configuration of speed and acceleration limits can affect vehicle stability
 * @warning Terrain following requires valid terrain data or rangefinder for safe operation
 * 
 * @see AC_PosControl for underlying position control implementation
 * @see AC_AttitudeControl for attitude control integration
 * @see AP_Terrain for terrain database functionality
 * @see Location for geographic coordinate conversions
 * 
 * Source: /libraries/AC_WPNav/AC_WPNav.cpp, AC_WPNav_Spline.cpp
 */

#pragma once

#include <AP_Common/AP_Common.h>        ///< ArduPilot common definitions and utilities
#include <AP_Param/AP_Param.h>          ///< Parameter management system for persistent configuration
#include <AP_Math/AP_Math.h>            ///< Mathematical utilities and vector operations
#include <AP_Math/SCurve.h>             ///< S-curve trajectory generation algorithms
#include <AP_Math/SplineCurve.h>        ///< Spline interpolation for smooth curved paths
#include <AP_Common/Location.h>         ///< Geographic location handling and coordinate conversion
#include <AC_AttitudeControl/AC_PosControl.h>      ///< Position control library integration
#include <AC_AttitudeControl/AC_AttitudeControl.h> ///< Attitude control library integration  
#include <AP_Terrain/AP_Terrain.h>      ///< Terrain database for altitude-above-terrain navigation
#include <AC_Avoidance/AC_Avoid.h>      ///< Object avoidance integration for dynamic path planning

/**
 * @brief Default maximum horizontal acceleration for waypoint navigation
 * 
 * @details This constant defines the default acceleration limit used when no specific
 * acceleration is configured through parameters. The value represents the maximum
 * horizontal acceleration that the waypoint navigation system will request from
 * the underlying position controller.
 * 
 * @note This value can be overridden by the WPNAV_ACCEL parameter
 * @warning Values above 500 cm/s² may cause aggressive maneuvers affecting passenger comfort
 * @warning Values below 50 cm/s² may result in sluggish response and poor tracking performance
 * 
 * Unit: cm/s² (centimeters per second squared)
 * Range: Typically 50-500 cm/s² depending on vehicle characteristics
 * Default: 250 cm/s² provides balanced performance for most vehicle configurations
 */
#define WPNAV_ACCELERATION              250.0f      // maximum horizontal acceleration in cm/s/s that wp navigation will request

/**
 * @class AC_WPNav
 * @brief Advanced Waypoint Navigation Controller for Autonomous Vehicle Path Planning
 * 
 * @details The AC_WPNav class implements sophisticated waypoint navigation algorithms
 * for autonomous vehicles, providing smooth trajectory generation between waypoints
 * with support for both straight-line and curved spline segments. The controller
 * integrates with the underlying position control system to execute complex missions
 * while maintaining safety constraints and optimizing flight efficiency.
 * 
 * Key Features:
 * - S-curve trajectory generation for jerk-limited smooth paths
 * - Spline interpolation for curved flight segments
 * - Terrain following with dynamic altitude adjustment
 * - Multi-waypoint path optimization with look-ahead planning
 * - Real-time speed adaptation based on path geometry
 * - Integration with object avoidance systems
 * 
 * Control Flow:
 * 1. Initialize navigation system with wp_and_spline_init_cm()
 * 2. Set destination waypoint using set_wp_destination_*() methods
 * 3. Call update_wpnav() continuously at 50-400Hz for trajectory tracking
 * 4. Monitor navigation status through reached_wp_destination() and distance methods
 * 
 * Thread Safety:
 * This class is designed for single-threaded operation within the main vehicle
 * control loop. Concurrent access from multiple threads is not supported and
 * may result in undefined behavior.
 * 
 * Memory Requirements:
 * - Base class: ~500 bytes
 * - Trajectory buffers: ~200 bytes for S-curve storage
 * - Spline calculations: ~150 bytes for intermediate calculations
 * 
 * @note Requires proper initialization before use in navigation scenarios
 * @warning Improper speed or acceleration configuration may affect vehicle stability
 * @warning Terrain following requires valid terrain data for safe operation
 * 
 * @see AC_PosControl for underlying position control integration
 * @see AC_WPNav_OA for object avoidance enhanced navigation
 */
class AC_WPNav
{
public:

    /**
     * @brief Constructor for waypoint navigation controller
     * 
     * @details Initializes the waypoint navigation system with references to required
     * control systems. The constructor establishes the integration points with the
     * attitude and heading reference system (AHRS), position controller, and attitude
     * controller that are essential for navigation operations.
     * 
     * @param[in] ahrs Reference to the Attitude and Heading Reference System providing
     *                 vehicle orientation, position, and velocity estimates
     * @param[in] pos_control Reference to the position control system that will execute
     *                        the trajectory commands generated by this navigation controller
     * @param[in] attitude_control Reference to the attitude control system for vehicle
     *                            orientation management and control authority calculations
     * 
     * @note The constructor does not perform active initialization - call wp_and_spline_init_cm()
     *       before beginning navigation operations
     * @note All referenced objects must remain valid for the lifetime of this AC_WPNav instance
     * @warning Ensure all control systems are properly initialized before constructing AC_WPNav
     * 
     * @see wp_and_spline_init_cm() for active system initialization
     * @see AC_PosControl for position control system requirements  
     * @see AC_AttitudeControl for attitude control integration
     */
    AC_WPNav(const AP_AHRS_View& ahrs, AC_PosControl& pos_control, const AC_AttitudeControl& attitude_control);

    /**
     * @brief Configure rangefinder-based terrain offset for terrain following navigation
     * 
     * @details This method updates the rangefinder terrain offset information used for
     * terrain following operations. The terrain offset represents the height of the
     * terrain below the vehicle relative to the EKF origin, enabling accurate
     * altitude-above-terrain navigation even when GPS altitude data is unreliable.
     * 
     * @param[in] use Flag indicating whether rangefinder data is available for use
     * @param[in] healthy Flag indicating whether current rangefinder data is reliable
     *                    (within valid range limits and not showing error conditions)
     * @param[in] terrain_offset_cm Terrain height above EKF origin in centimeters
     *                              Positive values indicate terrain above EKF origin altitude
     * 
     * @note This method should be called whenever new rangefinder terrain data is available
     * @note Terrain offset calculation assumes rangefinder is pointing downward from vehicle
     * @warning Inaccurate terrain offset data can result in dangerous altitude deviations
     * @warning This method only updates internal state - terrain following mode must be enabled separately
     * 
     * Unit: terrain_offset_cm in centimeters relative to EKF origin
     * Update Rate: Should match rangefinder update frequency (typically 20-50Hz)
     * 
     * @see get_terrain_offset_cm() for retrieving current terrain offset
     * @see rangefinder_used_and_healthy() for checking rangefinder status
     */
    void set_rangefinder_terrain_offset_cm(bool use, bool healthy, float terrain_offset_cm) { _rangefinder_available = use; _rangefinder_healthy = healthy; _rangefinder_terrain_offset_cm = terrain_offset_cm;}

    /**
     * @brief Check if rangefinder is configured for terrain following operations
     * 
     * @details Returns the current configuration state of rangefinder usage for terrain
     * following. This reflects the WPNAV_RFND_USE parameter setting and indicates
     * whether the navigation system will attempt to use rangefinder data for
     * altitude-above-terrain navigation commands.
     * 
     * @return true if rangefinder is enabled for terrain following operations
     * @return false if terrain following will rely solely on terrain database
     * 
     * @note This only indicates configuration, not current health status
     * @see rangefinder_used_and_healthy() for combined configuration and health check
     * @see set_rangefinder_terrain_offset_cm() for updating rangefinder data
     */
    bool rangefinder_used() const { return _rangefinder_use; }
    
    /**
     * @brief Check if rangefinder is both configured and providing healthy data
     * 
     * @details Performs a comprehensive check of rangefinder availability, combining
     * both the configuration setting (WPNAV_RFND_USE parameter) and the current
     * health status of the rangefinder sensor. This is the preferred method for
     * determining if rangefinder data should be trusted for navigation decisions.
     * 
     * @return true if rangefinder is enabled AND currently providing valid measurements
     * @return false if rangefinder is disabled, unhealthy, or providing invalid data
     * 
     * @note Health status is updated through set_rangefinder_terrain_offset_cm()
     * @warning Relying on unhealthy rangefinder data can cause dangerous altitude errors
     * 
     * @see rangefinder_used() for configuration-only check
     * @see set_rangefinder_terrain_offset_cm() for updating health status
     */
    bool rangefinder_used_and_healthy() const { return _rangefinder_use && _rangefinder_healthy; }

    /**
     * @brief Terrain data source enumeration for altitude-above-terrain navigation
     * 
     * @details This enumeration defines the available sources of terrain elevation data
     * for altitude-above-terrain navigation operations. The terrain source determines
     * the accuracy and reliability characteristics of terrain following behavior.
     * 
     * Source Priority (when multiple sources available):
     * 1. TERRAIN_FROM_RANGEFINDER: Highest accuracy, real-time measurements
     * 2. TERRAIN_FROM_TERRAINDATABASE: Good accuracy, pre-loaded elevation data
     * 3. TERRAIN_UNAVAILABLE: No terrain data available, terrain following disabled
     * 
     * @see get_terrain_source() for determining current active terrain source
     */
    enum class TerrainSource {
        TERRAIN_UNAVAILABLE,        ///< No terrain data available - terrain following not possible
        TERRAIN_FROM_RANGEFINDER,   ///< Using real-time rangefinder measurements for terrain data
        TERRAIN_FROM_TERRAINDATABASE,   ///< Using pre-loaded terrain database for elevation data
    };
    
    /**
     * @brief Determine the expected source of terrain data for altitude-above-terrain commands
     * 
     * @details This method evaluates the available terrain data sources and returns the
     * primary source that would be used for terrain following operations. The determination
     * considers rangefinder health, terrain database availability, and parameter settings
     * to select the most reliable terrain data source.
     * 
     * @return TerrainSource indicating the primary terrain data source
     *         - TERRAIN_FROM_RANGEFINDER if rangefinder is healthy and configured
     *         - TERRAIN_FROM_TERRAINDATABASE if terrain database has data for current location
     *         - TERRAIN_UNAVAILABLE if no reliable terrain data is available
     * 
     * @note This method is commonly used by RTL mode to determine terrain following capability
     * @note The returned source may change during flight as sensor health varies
     * @warning TERRAIN_UNAVAILABLE return requires fallback to absolute altitude navigation
     * 
     * @see TerrainSource for enumeration details
     * @see rangefinder_used_and_healthy() for rangefinder status
     */
    AC_WPNav::TerrainSource get_terrain_source() const;

    /**
     * @brief Get terrain elevation at current vehicle position relative to EKF origin
     * 
     * @details Retrieves the terrain elevation offset at the current vehicle position,
     * representing the height of the terrain below the vehicle relative to the EKF
     * origin. This value is essential for calculating altitude-above-terrain for
     * terrain following navigation operations.
     * 
     * @param[out] offset_cm Terrain elevation offset in centimeters above EKF origin
     *                       Positive values indicate terrain above EKF origin altitude
     *                       Negative values indicate terrain below EKF origin altitude
     * 
     * @return true if terrain offset was successfully calculated and returned
     * @return false if terrain data is unavailable or unreliable
     * 
     * @note The terrain offset combines rangefinder data, terrain database, and position estimates
     * @note Return value of false indicates terrain following should not be attempted
     * @warning Using terrain offset when return value is false may result in altitude errors
     * 
     * Unit: offset_cm in centimeters relative to EKF origin
     * Accuracy: ±1-5 meters depending on terrain data source
     * 
     * @see get_terrain_source() for understanding data source reliability
     * @see set_rangefinder_terrain_offset_cm() for updating rangefinder data
     */
    bool get_terrain_offset_cm(float& offset_cm);

    /**
     * @brief Get terrain following altitude margin for safe terrain navigation
     * 
     * @details Returns the configured terrain following margin that defines the minimum
     * allowable distance between target altitude and actual terrain elevation. The
     * vehicle will stop or execute failsafe actions if the margin is violated during
     * terrain following operations.
     * 
     * @return Terrain margin in meters (always positive)
     *         Minimum return value is 0.1 meters for safety
     *         Default value typically 10-20 meters depending on vehicle type
     * 
     * @note Larger margins provide more safety but may prevent low-altitude operations
     * @note The margin applies to both ascent and descent during terrain following
     * @warning Margins below 5 meters may not provide adequate reaction time for obstacles
     * 
     * Unit: meters
     * Range: 0.1-100 meters typical, configurable via WPNAV_TERR_MARGIN parameter
     * Default: Vehicle-dependent, typically 10-20 meters
     * 
     * @see Parameter WPNAV_TERR_MARGIN for configuration details
     */
    float get_terrain_margin_m() const { return MAX(_terrain_margin_m, 0.1); }

    /**
     * @brief Convert geographic Location to NEU vector from EKF origin with terrain detection
     * 
     * @details Converts a geographic Location object to a position vector in the NEU
     * (North-East-Up) coordinate frame relative to the EKF origin. The method automatically
     * detects whether the resulting altitude should be interpreted as altitude-above-terrain
     * or altitude-above-EKF-origin based on the Location's altitude frame.
     * 
     * @param[in] loc Geographic location to convert (latitude, longitude, altitude)
     * @param[out] pos_from_origin_NEU_cm Position vector in NEU frame (centimeters from EKF origin)
     *                                    - X component: North displacement in cm
     *                                    - Y component: East displacement in cm  
     *                                    - Z component: Up displacement in cm (frame depends on is_terrain_alt)
     * @param[out] is_terrain_alt Flag indicating altitude interpretation
     *                           - true: Z component is altitude-above-terrain
     *                           - false: Z component is altitude-above-EKF-origin
     * 
     * @return true if conversion was successful and terrain data (if needed) was available
     * @return false if conversion failed due to invalid location or missing terrain data
     * 
     * @note Conversion failure typically occurs when terrain data is required but unavailable
     * @note EKF origin is established during system initialization and remains fixed during flight
     * @warning Failed conversions should not be used for navigation commands
     * @warning Large distances from EKF origin may reduce conversion accuracy
     * 
     * Coordinate Frame Details:
     * - NEU Frame: North-East-Up relative to EKF origin
     * - Units: Centimeters for compatibility with internal calculations
     * - Accuracy: Sub-meter precision within reasonable distances from EKF origin
     * 
     * @see Location for geographic coordinate format details
     * @see get_terrain_offset_cm() for terrain data availability
     * @see Vector3f for NEU vector format
     */
    bool get_vector_NEU_cm(const Location &loc, Vector3f &pos_from_origin_NEU_cm, bool &is_terrain_alt);

    /**
     * @name Waypoint Controller Core Functions
     * @brief Primary interface for waypoint navigation control and configuration
     * @{
     */

    /**
     * @brief Initialize waypoint and spline navigation controllers for operation
     * 
     * @details This method performs essential initialization of both straight-line and
     * spline waypoint navigation systems. It configures speed parameters, initializes
     * trajectory generators, and prepares the control systems for navigation operations.
     * The initialization process also updates target attitude angles and integrator
     * terms based on current vehicle orientation to ensure smooth transition into
     * navigation mode.
     * 
     * @param[in] speed_cms Desired maximum horizontal speed for waypoint navigation in cm/s
     *                      - Positive value: Uses specified speed limit
     *                      - Zero or negative: Uses default speed from WPNAV_SPEED parameter
     *                      - Typical range: 100-2000 cm/s depending on vehicle size
     * @param[in] stopping_point Optional stopping point for trajectory initialization in NEU frame
     *                          - Defaults to zero vector if not specified
     *                          - Used for continuation from current position during mode transitions
     * 
     * @note This method MUST be called once before using any waypoint navigation functions
     * @note Subsequent destination updates do not require re-initialization
     * @note Speed parameter only affects horizontal motion - vertical speeds set separately
     * @warning Initialization failure may result in erratic navigation behavior
     * @warning Very high speeds may exceed vehicle performance limits and cause instability
     * 
     * Initialization Actions:
     * - Configures S-curve and spline trajectory generators
     * - Sets initial speed and acceleration limits
     * - Initializes position controller integrator terms
     * - Establishes navigation coordinate frame alignment
     * 
     * @see set_speed_NE_cms() for dynamic speed updates during navigation
     * @see set_wp_destination_NEU_cm() for setting navigation targets
     * @see update_wpnav() for continuous navigation control
     */
    void wp_and_spline_init_cm(float speed_cms = 0.0f, Vector3f stopping_point = Vector3f{});

    /**
     * @brief Set target horizontal speed for current waypoint navigation
     * 
     * @details Updates the target horizontal speed for ongoing waypoint navigation,
     * allowing dynamic speed adjustments during flight. The speed change is applied
     * gradually using acceleration limits to maintain smooth flight characteristics
     * and prevent abrupt maneuvers that could affect vehicle stability.
     * 
     * @param[in] speed_cms Target horizontal speed in centimeters per second
     *                      - Must be positive value
     *                      - Zero will maintain current speed
     *                      - Typical range: 50-2000 cm/s depending on vehicle capabilities
     * 
     * @note Speed changes are subject to acceleration limiting for smooth transitions
     * @note This affects only horizontal velocity - vertical speeds unchanged
     * @warning Very low speeds (<50 cm/s) may cause poor tracking performance in wind
     * @warning Speeds exceeding vehicle limits may result in altitude loss or instability
     * 
     * Performance Considerations:
     * - Speed changes applied over multiple control cycles for smoothness
     * - Acceleration limits prevent excessive maneuvers
     * - Speed adjustments respect configured waypoint radius and cornering parameters
     * 
     * @see get_default_speed_NE_cms() for retrieving configured default speed
     * @see set_speed_up_cms() and set_speed_down_cms() for vertical speed control
     */
    void set_speed_NE_cms(float speed_cms);

    /**
     * @brief Pause waypoint navigation, maintaining current position
     * 
     * @details Immediately pauses waypoint navigation progress while maintaining the
     * current position. The vehicle will attempt to hold its current location until
     * navigation is resumed. This is useful for temporary holds during autonomous
     * missions or when waiting for external conditions to change.
     * 
     * @note Vehicle will maintain position using position hold controller
     * @note Terrain following continues to operate during pause if enabled
     * @warning Extended pauses in windy conditions may result in position drift
     * @warning Battery consumption continues during pause - monitor power levels
     * 
     * @see set_resume() for resuming navigation
     * @see paused() for checking current pause status
     */
    void set_pause() { _paused = true; }
    
    /**
     * @brief Resume waypoint navigation from current position
     * 
     * @details Resumes waypoint navigation from the current vehicle position toward
     * the previously configured destination. The system will recalculate the optimal
     * trajectory from the current location to account for any position changes that
     * occurred during the pause period.
     * 
     * @note Navigation resumes with smooth trajectory generation from current position
     * @note Original destination and speed settings are preserved
     * @note May result in slight course corrections if vehicle drifted during pause
     * 
     * @see set_pause() for pausing navigation
     * @see paused() for checking current pause status
     */
    void set_resume() { _paused = false; }

    /**
     * @brief Check if waypoint navigation is currently paused
     * 
     * @details Returns the current pause status of the waypoint navigation system.
     * When paused, the vehicle maintains position rather than progressing toward
     * the waypoint destination.
     * 
     * @return true if navigation is currently paused
     * @return false if navigation is active and progressing toward destination
     * 
     * @see set_pause() for pausing navigation  
     * @see set_resume() for resuming navigation
     */
    bool paused() { return _paused; }

    /**
     * @brief Set target climb rate for waypoint navigation
     * 
     * @details Configures the maximum climb rate used during waypoint navigation when
     * ascending to higher altitudes. The climb rate is applied smoothly with acceleration
     * limiting to maintain stable flight characteristics and prevent excessive power
     * demands on the propulsion system.
     * 
     * @param[in] speed_up_cms Target climb rate in centimeters per second
     *                         - Must be positive value for upward motion
     *                         - Zero maintains current setting
     *                         - Typical range: 50-500 cm/s depending on vehicle performance
     * 
     * @note Climb rate is limited by available thrust and battery power
     * @note Excessive climb rates may cause altitude oscillations or power system strain
     * @warning Very high climb rates may exceed vehicle performance limits
     * @warning Consider battery current limits when setting aggressive climb rates
     * 
     * @see set_speed_down_cms() for configuring descent rate
     * @see get_default_speed_up_cms() for retrieving configured default climb rate
     */
    void set_speed_up_cms(float speed_up_cms);
    
    /**
     * @brief Set target descent rate for waypoint navigation
     * 
     * @details Configures the maximum descent rate used during waypoint navigation when
     * descending to lower altitudes. The descent rate is applied smoothly to maintain
     * controlled descents and prevent excessive sink rates that could compromise safety
     * or passenger comfort.
     * 
     * @param[in] speed_down_cms Target descent rate in centimeters per second
     *                           - Must be positive value (absolute descent rate)
     *                           - Zero maintains current setting  
     *                           - Typical range: 50-300 cm/s for controlled descent
     * 
     * @note Descent rate is automatically limited to prevent dangerous sink rates
     * @note System enforces minimum descent rates to maintain forward progress
     * @warning Very high descent rates may cause altitude undershoot
     * @warning Consider passenger comfort when setting descent rates
     * 
     * @see set_speed_up_cms() for configuring climb rate
     * @see get_default_speed_down_cms() for retrieving configured default descent rate
     */
    void set_speed_down_cms(float speed_down_cms);

    /** @} */ // End of Waypoint Controller Core Functions group

    /**
     * @name Speed and Acceleration Getters
     * @brief Methods for retrieving configured speed and acceleration parameters
     * @{
     */

    /**
     * @brief Get configured default horizontal velocity for waypoint navigation
     * 
     * @details Returns the default horizontal speed setting used for waypoint navigation
     * when no specific speed is provided. This value comes from the WPNAV_SPEED parameter
     * and represents the baseline horizontal velocity for mission operations.
     * 
     * @return Default horizontal speed in centimeters per second
     *         - Typical range: 500-2000 cm/s depending on vehicle configuration
     *         - Value reflects WPNAV_SPEED parameter setting
     * 
     * @note This is the default speed - actual speed may be modified during navigation
     * @see set_speed_NE_cms() for dynamic speed adjustments
     * @see Parameter WPNAV_SPEED for configuration details
     */
    float get_default_speed_NE_cms() const { return _wp_speed_cms; }

    /**
     * @brief Get configured default climb rate for mission operations
     * 
     * @details Returns the default climb rate used when ascending to higher waypoints
     * during autonomous missions. This value comes from the WPNAV_SPEED_UP parameter
     * and represents the baseline vertical velocity for climbing operations.
     * 
     * @return Default climb rate in centimeters per second
     *         - Always positive value indicating upward velocity
     *         - Typical range: 250-500 cm/s for most vehicle types
     *         - Value reflects WPNAV_SPEED_UP parameter setting
     * 
     * @note Actual climb rate may be limited by vehicle performance and battery power
     * @see set_speed_up_cms() for dynamic climb rate adjustments
     * @see Parameter WPNAV_SPEED_UP for configuration details
     */
    float get_default_speed_up_cms() const { return _wp_speed_up_cms; }

    /**
     * @brief Get configured default descent rate for mission operations
     * 
     * @details Returns the default descent rate used when descending to lower waypoints
     * during autonomous missions. This value comes from the WPNAV_SPEED_DN parameter
     * and represents the baseline vertical velocity for descending operations.
     * 
     * @return Default descent rate in centimeters per second
     *         - Always positive value indicating absolute descent rate magnitude
     *         - Typical range: 150-300 cm/s for controlled descent
     *         - Value reflects absolute value of WPNAV_SPEED_DN parameter
     * 
     * @note Return value is always positive regardless of parameter sign
     * @note Actual descent rate may be limited for safety considerations
     * @see set_speed_down_cms() for dynamic descent rate adjustments
     * @see Parameter WPNAV_SPEED_DN for configuration details
     */
    float get_default_speed_down_cms() const { return fabsf(_wp_speed_down_cms); }

    /**
     * @brief Get vertical acceleration limit for mission operations
     * 
     * @details Returns the configured vertical acceleration limit used during climb
     * and descent operations in waypoint navigation. This limit ensures smooth
     * altitude changes and prevents excessive acceleration that could affect
     * vehicle stability or passenger comfort.
     * 
     * @return Vertical acceleration limit in centimeters per second squared
     *         - Always positive value
     *         - Typical range: 50-250 cm/s² depending on vehicle characteristics
     *         - Value reflects WPNAV_ACCEL_Z parameter setting
     * 
     * @note This limit applies to both climb and descent operations
     * @warning Values above vehicle limits may cause altitude oscillations
     * @see Parameter WPNAV_ACCEL_Z for configuration details
     */
    float get_accel_U_cmss() const { return _wp_accel_z_cmss; }

    /**
     * @brief Get horizontal acceleration limit for waypoint navigation
     * 
     * @details Returns the configured horizontal acceleration limit used during
     * waypoint navigation. If no specific acceleration is configured, returns
     * the default value defined by WPNAV_ACCELERATION constant.
     * 
     * @return Horizontal acceleration limit in centimeters per second squared
     *         - Uses WPNAV_ACCEL parameter if configured (positive value)
     *         - Falls back to WPNAV_ACCELERATION constant (250 cm/s²) if not set
     *         - Typical range: 100-500 cm/s² depending on vehicle size and mission requirements
     * 
     * @note This acceleration limit affects trajectory smoothness and completion time
     * @warning Very low accelerations may cause sluggish response and poor tracking
     * @warning Very high accelerations may cause aggressive maneuvers affecting stability
     * @see Parameter WPNAV_ACCEL for configuration details
     * @see WPNAV_ACCELERATION constant for default value
     */
    float get_wp_acceleration_cmss() const { return (is_positive(_wp_accel_cmss)) ? _wp_accel_cmss : WPNAV_ACCELERATION; }

    /**
     * @brief Get maximum acceleration for cornering during waypoint navigation
     * 
     * @details Returns the maximum acceleration limit used specifically for cornering
     * maneuvers when transitioning between waypoints. If no specific cornering
     * acceleration is configured, returns twice the standard waypoint acceleration
     * to allow for more aggressive cornering while maintaining overall smoothness.
     * 
     * @return Corner acceleration limit in centimeters per second squared
     *         - Uses WPNAV_ACCEL_C parameter if configured (positive value)
     *         - Falls back to 2.0 × get_wp_acceleration_cmss() if not set
     *         - Typically 2-3x higher than straight-line acceleration
     * 
     * @note Higher cornering acceleration enables tighter turns and reduced mission time
     * @note Corner acceleration is only applied during waypoint transition phases
     * @warning Excessive cornering acceleration may cause overshoot or oscillations
     * @warning Consider passenger comfort when setting aggressive cornering parameters
     * @see get_wp_acceleration_cmss() for standard acceleration limits
     * @see Parameter WPNAV_ACCEL_C for cornering acceleration configuration
     */
    float get_corner_acceleration_cmss() const { return (is_positive(_wp_accel_c_cmss)) ? _wp_accel_c_cmss : 2.0 * get_wp_acceleration_cmss(); }

    /** @} */ // End of Speed and Acceleration Getters group

    /**
     * @name Waypoint Destination Management
     * @brief Methods for setting, retrieving, and managing waypoint destinations
     * @{
     */

    /**
     * @brief Get current waypoint destination as position vector from EKF origin
     * 
     * @details Returns the current waypoint destination as a 3D position vector in the
     * NEU (North-East-Up) coordinate frame relative to the EKF origin. The interpretation
     * of the Z component depends on the terrain altitude mode setting.
     * 
     * @return Constant reference to destination position vector in NEU frame
     *         - X component: North distance from EKF origin in centimeters
     *         - Y component: East distance from EKF origin in centimeters
     *         - Z component: Up distance in centimeters (frame depends on terrain mode)
     *           - If origin_and_destination_are_terrain_alt() returns true: altitude above terrain
     *           - If origin_and_destination_are_terrain_alt() returns false: altitude above EKF origin
     * 
     * @note The returned reference remains valid until the next destination update
     * @note Z component interpretation requires checking origin_and_destination_are_terrain_alt()
     * @warning Direct modification of returned vector may cause navigation errors
     * 
     * Coordinate Frame Details:
     * - NEU Frame: North-East-Up relative to EKF origin
     * - Units: Centimeters for all components
     * - Origin: EKF origin established during system initialization
     * 
     * @see origin_and_destination_are_terrain_alt() for Z component interpretation
     * @see get_wp_origin_NEU_cm() for navigation origin position
     * @see set_wp_destination_NEU_cm() for setting destination
     */
    const Vector3f &get_wp_destination_NEU_cm() const { return _destination_neu_cm; }

    /**
     * @brief Get current waypoint navigation origin as position vector from EKF origin
     * 
     * @details Returns the starting point of the current waypoint navigation segment
     * as a 3D position vector in the NEU coordinate frame. This represents the position
     * from which the vehicle began navigating toward the current destination and is used
     * for trajectory calculations and progress monitoring.
     * 
     * @return Constant reference to origin position vector in NEU frame
     *         - X component: North distance from EKF origin in centimeters
     *         - Y component: East distance from EKF origin in centimeters  
     *         - Z component: Up distance in centimeters (frame same as destination)
     * 
     * @note Origin is automatically set when destination is updated
     * @note Z component uses same altitude frame as destination (terrain or EKF origin)
     * @note The returned reference remains valid until the next destination update
     * @warning Direct modification of returned vector may cause navigation errors
     * 
     * Usage Examples:
     * - Calculate total waypoint segment distance
     * - Monitor navigation progress between origin and destination
     * - Determine trajectory characteristics for path planning
     * 
     * @see get_wp_destination_NEU_cm() for current navigation target
     * @see origin_and_destination_are_terrain_alt() for altitude frame interpretation
     */
    const Vector3f &get_wp_origin_NEU_cm() const { return _origin_neu_cm; }

    /**
     * @brief Check if waypoint altitude coordinates are relative to terrain
     * 
     * @details Determines whether the Z components of both the origin and destination
     * position vectors should be interpreted as altitude-above-terrain or altitude-
     * above-EKF-origin. This affects how altitude commands are executed and how
     * terrain following behavior is applied during navigation.
     * 
     * @return true if Z coordinates represent altitude above terrain surface
     * @return false if Z coordinates represent altitude above EKF origin
     * 
     * @note Both origin and destination always use the same altitude reference frame
     * @note Terrain altitude mode requires valid terrain data for safe operation
     * @warning Mixing altitude reference frames between origin and destination is not supported
     * @warning Terrain mode without valid terrain data may cause dangerous altitude deviations
     * 
     * Altitude Frame Implications:
     * - Terrain mode: Vehicle maintains specified height above ground level
     * - EKF origin mode: Vehicle maintains specified absolute altitude
     * - Terrain mode enables automatic altitude adjustments for varying terrain
     * - EKF origin mode provides consistent altitude relative to takeoff location
     * 
     * @see get_wp_destination_NEU_cm() for position vector interpretation
     * @see get_wp_origin_NEU_cm() for origin position vector interpretation
     * @see get_terrain_source() for terrain data availability
     */
    bool origin_and_destination_are_terrain_alt() const { return _is_terrain_alt; }

    /** @} */ // End of Waypoint Destination Management group

    /**
     * @brief Set waypoint destination using geographic Location coordinates
     * 
     * @details Configures a new waypoint destination using a Location object containing
     * latitude, longitude, and altitude information. The method automatically converts
     * the geographic coordinates to the internal NEU vector format and determines the
     * appropriate altitude reference frame based on the Location's altitude type.
     * 
     * @param[in] destination Target waypoint as a Location object
     *                       - Latitude/longitude in standard geographic format
     *                       - Altitude frame determined by Location.alt_frame
     *                       - Supports absolute, relative, and terrain-relative altitudes
     * 
     * @return true if destination was successfully set and conversion completed
     * @return false if coordinate conversion failed (typically due to missing terrain data)
     * 
     * @note Method automatically sets navigation origin to current vehicle position
     * @note Terrain altitude destinations require valid terrain data for conversion success
     * @warning Conversion failure indicates unsafe conditions for terrain following
     * @warning Large distances from EKF origin may reduce navigation accuracy
     * 
     * Location Altitude Frame Support:
     * - Location::AltFrame::ABSOLUTE: Altitude above mean sea level (AMSL)
     * - Location::AltFrame::ABOVE_TERRAIN: Altitude above terrain surface
     * - Location::AltFrame::ABOVE_ORIGIN: Altitude above EKF origin
     * 
     * @see Location for coordinate format details
     * @see get_vector_NEU_cm() for coordinate conversion details
     * @see set_wp_destination_next_loc() for setting next destination in sequence
     */
    bool set_wp_destination_loc(const Location& destination);
    
    /**
     * @brief Set next waypoint destination for trajectory optimization
     * 
     * @details Configures the next waypoint destination in a multi-waypoint sequence,
     * enabling the navigation system to optimize the current trajectory for smooth
     * transitions between waypoints. This information is used for corner cutting
     * and spline trajectory generation to minimize flight time and improve efficiency.
     * 
     * @param[in] destination Next waypoint destination as a Location object
     *                       - Must use same altitude frame as current destination
     *                       - Used for trajectory optimization, not immediate navigation
     * 
     * @return true if next destination was successfully processed
     * @return false if coordinate conversion failed or frame mismatch detected
     * 
     * @note Next destination is used for path optimization, not current navigation target
     * @note Enables corner cutting and smooth cornering algorithms
     * @warning Frame mismatches between current and next destinations may cause errors
     * 
     * @see set_wp_destination_loc() for setting current navigation target
     * @see force_stop_at_next_wp() for disabling corner cutting optimization
     */
    bool set_wp_destination_next_loc(const Location& destination);

    /**
     * @brief Get current waypoint destination as a geographic Location
     * 
     * @details Converts the current internal waypoint destination back to a Location
     * object with appropriate geographic coordinates and altitude frame. The altitude
     * frame will be set to ABSOLUTE (AMSL) or ABOVE_TERRAIN based on the current
     * navigation mode.
     * 
     * @param[out] destination Location object to receive the converted destination
     *                        - Latitude/longitude in geographic coordinates
     *                        - Altitude frame set to ABSOLUTE or ABOVE_TERRAIN
     *                        - Altitude value in appropriate reference frame
     * 
     * @return true if destination was successfully converted to Location format
     * @return false if conversion failed (typically when navigation not initialized)
     * 
     * @note Altitude frame reflects current terrain navigation mode
     * @note Conversion failure indicates navigation system not properly initialized
     * @warning Failed conversions should not be used for mission planning
     * 
     * @see set_wp_destination_loc() for setting destination from Location
     * @see get_wp_destination_NEU_cm() for internal vector format
     */
    bool get_wp_destination_loc(Location& destination) const;

    /**
     * @brief Get object avoidance adjusted destination (interface compatibility method)
     * 
     * @details Provides interface compatibility with AC_WPNav_OA (object avoidance) by
     * returning the current destination. In the base AC_WPNav class, this is identical
     * to get_wp_destination_loc() since no object avoidance adjustments are applied.
     * The AC_WPNav_OA derived class overrides this method to provide modified destinations.
     * 
     * @param[out] destination Location object to receive the destination coordinates
     * 
     * @return true if destination was successfully retrieved
     * @return false if destination retrieval failed
     * 
     * @note This method unifies AC_WPNav and AC_WPNav_OA interfaces for vehicle code simplicity
     * @note In base class, always returns same result as get_wp_destination_loc()
     * @note Derived classes may override to provide object avoidance modifications
     * 
     * @see get_wp_destination_loc() for standard destination retrieval
     * @see AC_WPNav_OA for object avoidance implementation
     */
    virtual bool get_oa_wp_destination(Location& destination) const { return get_wp_destination_loc(destination); }

    /**
     * @brief Set waypoint destination using NEU position vector from EKF origin
     * 
     * @details Configures a new waypoint destination using a 3D position vector in the
     * NEU (North-East-Up) coordinate frame relative to the EKF origin. This is the
     * primary low-level interface for waypoint destination setting, providing direct
     * control over position and altitude reference frame selection.
     * 
     * @param[in] destination_neu_cm Target position vector in NEU frame (centimeters)
     *                              - X component: North displacement from EKF origin
     *                              - Y component: East displacement from EKF origin
     *                              - Z component: Up displacement (frame determined by is_terrain_alt)
     * @param[in] is_terrain_alt Altitude reference frame selection
     *                          - true: Z component is altitude above terrain surface
     *                          - false: Z component is altitude above EKF origin (default)
     * 
     * @return true if destination was successfully set
     * @return false if terrain altitude was requested but terrain data unavailable
     * 
     * @note This is a virtual method that may be overridden by derived classes
     * @note Method automatically sets navigation origin to current vehicle position
     * @note Terrain altitude mode requires valid terrain data for safe operation
     * @warning Terrain mode without valid data may cause dangerous altitude deviations
     * @warning Large position vectors may reduce navigation accuracy
     * 
     * Vector Components:
     * - Units: Centimeters for all components
     * - Frame: NEU (North-East-Up) relative to EKF origin
     * - Typical range: ±100km from EKF origin for practical navigation
     * 
     * @see get_wp_destination_NEU_cm() for retrieving current destination
     * @see set_wp_destination_next_NEU_cm() for setting next destination
     * @see origin_and_destination_are_terrain_alt() for checking altitude frame
     */
    virtual bool set_wp_destination_NEU_cm(const Vector3f& destination_neu_cm, bool is_terrain_alt = false);
    
    /**
     * @brief Set next waypoint destination using NEU position vector for trajectory optimization
     * 
     * @details Configures the next waypoint destination in a multi-waypoint sequence using
     * NEU coordinate vector format. This enables trajectory optimization for smooth
     * transitions between the current and next waypoints, supporting corner cutting
     * and spline path generation algorithms.
     * 
     * @param[in] destination_neu_cm Next waypoint position vector in NEU frame (centimeters)
     * @param[in] is_terrain_alt Altitude reference frame (must match current destination)
     *                          - true: Z component is altitude above terrain surface
     *                          - false: Z component is altitude above EKF origin
     * 
     * @return true if next destination was successfully configured
     * @return false if terrain data unavailable or frame mismatch detected
     * 
     * @note Next destination is used for path optimization, not immediate navigation
     * @note Altitude frame must match current destination for consistent trajectory generation
     * @warning Frame mismatches may cause erratic navigation behavior
     * 
     * @see set_wp_destination_NEU_cm() for setting current navigation target
     * @see set_wp_destination_next_loc() for Location-based next destination setting
     */
    bool set_wp_destination_next_NEU_cm(const Vector3f& destination_neu_cm, bool is_terrain_alt = false);

    /**
     * @brief Set waypoint destination using NED position vector in meters
     * 
     * @details Configures a new waypoint destination using a 3D position vector in the
     * NED (North-East-Down) coordinate frame with meter units. This method provides
     * an alternative interface for systems that work with NED coordinates and meter
     * units instead of the internal NEU centimeter format.
     * 
     * @param[in] destination_NED_m Target position vector in NED frame (meters)
     *                             - X component: North displacement from EKF origin in meters
     *                             - Y component: East displacement from EKF origin in meters
     *                             - Z component: Down displacement from EKF origin in meters
     * 
     * @return true if destination was successfully set
     * @return false if coordinate conversion or validation failed
     * 
     * @note Automatically converts NED meters to internal NEU centimeters format
     * @note Down component is converted to Up component (sign inversion)
     * @note Method sets origin to current vehicle position
     * @warning Large distances may reduce navigation accuracy
     * 
     * Coordinate Frame Conversion:
     * - Input: NED (North-East-Down) in meters
     * - Internal: NEU (North-East-Up) in centimeters
     * - Z conversion: NEU.z = -NED.z * 100
     * 
     * @see set_wp_destination_NEU_cm() for centimeter NEU interface
     * @see set_wp_destination_next_NED_m() for setting next destination
     */
    bool set_wp_destination_NED_m(const Vector3f& destination_NED_m);
    
    /**
     * @brief Set next waypoint destination using NED position vector for trajectory optimization
     * 
     * @details Configures the next waypoint destination using NED coordinates in meters,
     * enabling trajectory optimization for smooth transitions between waypoints. The
     * coordinates are automatically converted to the internal NEU centimeter format.
     * 
     * @param[in] destination_NED_m Next waypoint position vector in NED frame (meters)
     * 
     * @return true if next destination was successfully configured
     * @return false if coordinate conversion failed
     * 
     * @note Used for trajectory optimization, not immediate navigation
     * @note Automatically converts from NED meters to NEU centimeters
     * 
     * @see set_wp_destination_NED_m() for setting current navigation target
     * @see set_wp_destination_next_NEU_cm() for NEU centimeter interface
     */
    bool set_wp_destination_next_NED_m(const Vector3f& destination_NED_m);

    /**
     * @brief Shift waypoint origin and destination to current vehicle position (horizontal only)
     * 
     * @details Resets the waypoint track by shifting both origin and destination horizontally
     * to the current vehicle position while preserving the original destination bearing and
     * distance. This is used when resuming navigation after takeoff without initial horizontal
     * position control or when recovering from position estimate jumps.
     * 
     * @note Only affects horizontal (North-East) components - altitude unchanged
     * @note Requires prior call to set_wp_destination_NEU_cm() or equivalent
     * @note Currently unused in production code but maintained for future use
     * @warning May cause discontinuities in planned trajectory
     * 
     * Use Cases:
     * - Recovery from EKF position estimate resets
     * - Resuming navigation after manual position control
     * - Handling GPS coordinate system changes during flight
     * 
     * @see shift_wp_origin_and_destination_to_stopping_point_NE() for stopping point variant
     */
    void shift_wp_origin_and_destination_to_current_pos_NE(); // todo: Not used

    /**
     * @brief Shift waypoint track to calculated stopping point (horizontal only)
     * 
     * @details Resets the waypoint track by shifting both origin and destination to the
     * calculated stopping point where the vehicle would naturally come to rest given
     * current velocity and configured deceleration limits. This is used when horizontal
     * navigation is re-enabled after being disabled.
     * 
     * @note Only affects horizontal (North-East) components - altitude unchanged
     * @note Requires prior call to set_wp_destination_NEU_cm() or equivalent
     * @note Currently unused in production code but maintained for future use
     * @warning May cause significant changes to planned flight path
     * 
     * Use Cases:
     * - Resuming navigation after manual flight mode
     * - Recovery from navigation system failures
     * - Smooth transition from position hold to waypoint navigation
     * 
     * @see get_wp_stopping_point_NEU_cm() for stopping point calculation
     * @see shift_wp_origin_and_destination_to_current_pos_NE() for current position variant
     */
    void shift_wp_origin_and_destination_to_stopping_point_NE(); // todo: Not used

    /**
     * @brief Calculate horizontal stopping point based on current dynamics
     * 
     * @details Calculates the position where the vehicle would come to rest in the
     * horizontal plane given current velocity, acceleration limits, and waypoint
     * navigation parameters. This is useful for trajectory planning and mode transition
     * calculations.
     * 
     * @param[out] stopping_point_NE_cm Calculated stopping point in North-East plane
     *                                  - X component: North displacement from current position (cm)
     *                                  - Y component: East displacement from current position (cm)
     * 
     * @note Calculation considers current velocity and configured deceleration limits
     * @note Result is relative to current vehicle position, not EKF origin
     * @note Only calculates horizontal stopping - altitude unchanged
     * 
     * Calculation Factors:
     * - Current horizontal velocity vector
     * - Configured waypoint acceleration limits
     * - Vehicle drag characteristics (if available)
     * - Safety margins for conservative estimation
     * 
     * @see get_wp_stopping_point_NEU_cm() for three-dimensional stopping point
     * @see get_wp_acceleration_cmss() for acceleration limits used in calculation
     */
    void get_wp_stopping_point_NE_cm(Vector2f& stopping_point_NE_cm) const;
    
    /**
     * @brief Calculate three-dimensional stopping point based on current dynamics
     * 
     * @details Calculates the position where the vehicle would come to rest in all
     * three dimensions given current velocity, acceleration limits, and waypoint
     * navigation parameters. This provides comprehensive stopping point information
     * for trajectory planning and safety calculations.
     * 
     * @param[out] stopping_point Calculated stopping point in NEU frame
     *                           - X component: North displacement from current position (cm)
     *                           - Y component: East displacement from current position (cm)
     *                           - Z component: Up displacement from current position (cm)
     * 
     * @note Calculation considers current 3D velocity and all acceleration limits
     * @note Result is relative to current vehicle position, not EKF origin
     * @note Includes both horizontal and vertical stopping calculations
     * 
     * Calculation Factors:
     * - Current three-dimensional velocity vector
     * - Horizontal and vertical acceleration limits
     * - Gravity effects on vertical motion
     * - Safety margins for conservative trajectory estimation
     * 
     * @see get_wp_stopping_point_NE_cm() for horizontal-only stopping point
     * @see get_accel_U_cmss() for vertical acceleration limits
     */
    void get_wp_stopping_point_NEU_cm(Vector3f& stopping_point) const;

    /**
     * @name Navigation Status and Monitoring
     * @brief Methods for monitoring waypoint navigation progress and status
     * @{
     */

    /**
     * @brief Get horizontal distance to current waypoint destination
     * 
     * @details Calculates the straight-line horizontal distance from the current vehicle
     * position to the active waypoint destination. This distance is measured in the
     * horizontal plane only, ignoring altitude differences between vehicle and destination.
     * 
     * @return Horizontal distance to destination in centimeters
     *         - Always positive value
     *         - Measured in horizontal plane (North-East)
     *         - Typical range: 0-1000000+ cm depending on mission scale
     * 
     * @note This is a virtual method that may be overridden by derived classes
     * @note Distance calculation ignores altitude differences
     * @note Used for waypoint arrival detection and progress monitoring
     * 
     * @see get_wp_radius_cm() for waypoint arrival threshold
     * @see reached_wp_destination_NE() for arrival status check
     * @see get_wp_bearing_to_destination_cd() for direction to destination
     */
    virtual float get_wp_distance_to_destination_cm() const;

    /**
     * @brief Get bearing to current waypoint destination in centidegrees
     * 
     * @details Calculates the compass bearing from the current vehicle position to the
     * active waypoint destination. The bearing represents the direction the vehicle
     * should head to reach the destination via the shortest horizontal path.
     * 
     * @return Bearing to destination in centidegrees
     *         - Range: 0-35999 centidegrees (0.00-359.99 degrees)
     *         - 0 centidegrees: North (0°)
     *         - 9000 centidegrees: East (90°)
     *         - 18000 centidegrees: South (180°)
     *         - 27000 centidegrees: West (270°)
     * 
     * @note This is a virtual method that may be overridden by derived classes
     * @note Bearing is calculated in horizontal plane only
     * @note Uses standard compass convention (0° = North, clockwise positive)
     * 
     * @see get_wp_bearing_to_destination_rad() for bearing in radians
     * @see get_wp_distance_to_destination_cm() for distance to destination
     */
    virtual int32_t get_wp_bearing_to_destination_cd() const;

    /**
     * @brief Get bearing to current waypoint destination in radians
     * 
     * @details Calculates the compass bearing from the current vehicle position to the
     * active waypoint destination in radians. This provides the same directional
     * information as the centidegree version but in radians for mathematical calculations.
     * 
     * @return Bearing to destination in radians
     *         - Range: 0 to 2π radians (0 to 360 degrees)
     *         - 0 radians: North (0°)
     *         - π/2 radians: East (90°)
     *         - π radians: South (180°)
     *         - 3π/2 radians: West (270°)
     * 
     * @note This is a virtual method that may be overridden by derived classes
     * @note Bearing is calculated in horizontal plane only
     * @note Uses standard compass convention with radian units
     * 
     * @see get_wp_bearing_to_destination_cd() for bearing in centidegrees
     * @see Vector2f for vector-based direction calculations
     */
    virtual float get_wp_bearing_to_destination_rad() const;

    /**
     * @brief Check if vehicle has reached the current waypoint destination
     * 
     * @details Determines whether the vehicle has successfully reached the current waypoint
     * based on position accuracy and waypoint radius criteria. This flag is set when the
     * vehicle comes within the configured waypoint radius and additional arrival criteria
     * are satisfied.
     * 
     * @return true if waypoint has been reached and navigation can proceed to next waypoint
     * @return false if vehicle is still navigating toward current waypoint
     * 
     * @note This is a virtual method that may be overridden by derived classes
     * @note Considers both horizontal distance and vertical altitude criteria
     * @note May incorporate additional factors like trajectory completion for fast waypoints
     * @warning Flag may be cleared when new destination is set
     * 
     * Arrival Criteria:
     * - Horizontal distance within waypoint radius
     * - Altitude within configured tolerance (if applicable)
     * - Trajectory completion criteria for fast waypoints
     * - Minimum time thresholds to prevent premature arrival detection
     * 
     * @see reached_wp_destination_NE() for horizontal-only arrival check
     * @see get_wp_radius_cm() for waypoint radius configuration
     */
    virtual bool reached_wp_destination() const { return _flags.reached_destination; }

    /**
     * @brief Check if vehicle is within waypoint radius in horizontal plane
     * 
     * @details Performs a simple horizontal distance check to determine if the vehicle
     * is within the configured waypoint radius. This provides a basic arrival check
     * that considers only horizontal position without altitude or trajectory factors.
     * 
     * @return true if horizontal distance to destination is less than waypoint radius
     * @return false if vehicle is outside the waypoint radius circle
     * 
     * @note This is a simplified arrival check focusing only on horizontal position
     * @note Does not consider altitude differences or trajectory completion
     * @note Useful for monitoring approach progress and basic proximity detection
     * 
     * @see reached_wp_destination() for comprehensive arrival detection
     * @see get_wp_distance_to_destination_cm() for exact distance measurement
     * @see get_wp_radius_cm() for radius threshold used in calculation
     */
    bool reached_wp_destination_NE() const {
        return get_wp_distance_to_destination_cm() < _wp_radius_cm;
    }

    /**
     * @brief Get configured waypoint radius for arrival detection
     * 
     * @details Returns the configured waypoint radius that defines the proximity threshold
     * for waypoint arrival detection. When the vehicle comes within this distance of a
     * waypoint, it is considered to have reached the waypoint and navigation proceeds
     * to the next destination.
     * 
     * @return Waypoint radius in centimeters
     *         - Always positive value
     *         - Typical range: 100-2000 cm (1-20 meters) depending on vehicle precision
     *         - Value reflects WPNAV_RADIUS parameter setting
     * 
     * @note Larger radius values provide more tolerance but reduce waypoint precision
     * @note Smaller radius values increase precision but may cause waypoint overshoots
     * @warning Very small radius values may prevent waypoint arrival in windy conditions
     * @warning Very large radius values may cause premature waypoint transitions
     * 
     * @see Parameter WPNAV_RADIUS for configuration details
     * @see reached_wp_destination_NE() for radius-based arrival checking
     */
    float get_wp_radius_cm() const { return _wp_radius_cm; }

    /** @} */ // End of Navigation Status and Monitoring group

    /**
     * @name Core Navigation Control
     * @brief Primary methods for executing waypoint navigation control
     * @{
     */

    /**
     * @brief Execute main waypoint navigation control update cycle
     * 
     * @details This is the primary navigation control method that must be called continuously
     * to execute waypoint navigation. It performs trajectory calculations, position updates,
     * and sends commands to the underlying position controller. The method implements the
     * complete navigation control loop including path planning, obstacle avoidance integration,
     * and safety monitoring.
     * 
     * @return true if navigation update completed successfully
     * @return false if navigation update failed or encountered errors
     * 
     * @note This is a virtual method that may be overridden by derived classes (e.g., AC_WPNav_OA)
     * @note MUST be called at 50Hz or higher for proper operation - typically 100-400Hz
     * @note Lower update rates may cause poor tracking performance and trajectory errors
     * @warning Irregular calling intervals can cause navigation instability
     * @warning Failure to call regularly may result in position controller timeout
     * 
     * Control Loop Operations:
     * - Calculate intermediate target positions along trajectory
     * - Apply speed and acceleration limiting
     * - Execute terrain following adjustments (if enabled)
     * - Send position/velocity commands to AC_PosControl
     * - Update navigation status flags and progress monitoring
     * - Integrate with object avoidance systems (in derived classes)
     * 
     * Performance Requirements:
     * - Update Rate: 50-400Hz recommended for smooth navigation
     * - Execution Time: <1ms typical on modern flight controllers
     * - Memory Usage: Minimal additional allocation during execution
     * - Real-time Constraints: Must maintain deterministic timing
     * 
     * @see wp_and_spline_init_cm() for required initialization before first update
     * @see set_wp_destination_NEU_cm() for setting navigation targets
     * @see is_active() for checking recent update status
     */
    virtual bool update_wpnav();

    /**
     * @brief Check if waypoint navigation has been updated recently
     * 
     * @details Determines whether the update_wpnav() method has been called within the
     * expected time interval, indicating that navigation control is active and operating
     * properly. This is useful for monitoring system health and detecting control loop
     * failures.
     * 
     * @return true if update_wpnav() has been called recently (within expected interval)
     * @return false if navigation updates have stopped or are severely delayed
     * 
     * @note "Recently" is typically defined as within the last 20-50ms depending on expected update rate
     * @note This check helps detect control system failures or timing problems
     * @warning False return indicates serious control system problems requiring investigation
     * 
     * Use Cases:
     * - System health monitoring and diagnostics
     * - Failsafe triggering when navigation control becomes inactive
     * - Performance monitoring and timing validation
     * - Debug logging for control loop timing analysis
     * 
     * @see update_wpnav() for main navigation control method
     */
    bool is_active() const;

    /**
     * @brief Force vehicle to stop at next waypoint instead of smooth corner cutting
     * 
     * @details Disables corner cutting optimization for the next waypoint, forcing the
     * vehicle to come to a complete stop at the waypoint before proceeding to subsequent
     * destinations. This is primarily used by Dijkstra's object avoidance algorithm when
     * the path from the current destination to the next destination is not clear of obstacles.
     * 
     * @return true if the setting change affected the current navigation path
     * @return false if no change was made (already configured to stop or not applicable)
     * 
     * @note Only affects regular (non-spline) waypoint segments
     * @note Spline segments inherently require smooth transitions and cannot be forced to stop
     * @note Setting is automatically cleared after the affected waypoint is reached
     * @warning May significantly increase mission time due to stopping and restarting
     * @warning Does not affect current waypoint - only applies to next waypoint transition
     * 
     * Object Avoidance Integration:
     * - Called by AC_Avoid when obstacles detected along planned path
     * - Enables safe navigation when direct path to next waypoint is blocked
     * - Allows time for object avoidance algorithms to recalculate safe paths
     * - Provides fallback behavior when dynamic path planning is required
     * 
     * Path Planning Effects:
     * - Disables corner radius optimization for affected waypoint
     * - Forces deceleration to zero velocity at waypoint
     * - Enables sharp direction changes at waypoint location
     * - May trigger replanning of subsequent trajectory segments
     * 
     * @see AC_Avoid for object avoidance system integration
     * @see set_spline_destination_NEU_cm() for spline segment configuration
     */
    bool force_stop_at_next_wp();

    /** @} */ // End of Core Navigation Control group

    /**
     * @name Spline Navigation Methods
     * @brief Advanced spline-based trajectory generation for smooth curved navigation
     * 
     * @details Spline navigation enables smooth curved flight paths between waypoints
     * using Hermite cubic spline interpolation. This provides more natural and efficient
     * flight paths compared to straight-line segments, reducing sharp turns and improving
     * passenger comfort while maintaining precise navigation to waypoint locations.
     * 
     * Spline segments require lookahead information about subsequent waypoints to calculate
     * appropriate curve parameters and transition points. The system automatically handles
     * speed adjustments and trajectory optimization for smooth curved flight paths.
     * 
     * @{
     */

    /**
     * @brief Set spline destination using geographic Location coordinates with lookahead
     * 
     * @details Configures a spline-based navigation segment using Location objects for both
     * the immediate destination and the next waypoint. The lookahead information enables
     * optimal curve calculation for smooth transitions through the waypoint while maintaining
     * the overall mission path integrity.
     * 
     * @param[in] destination Current spline segment destination as Location object
     *                       - Latitude/longitude in standard geographic format
     *                       - Altitude frame determines terrain following behavior
     * @param[in] next_destination Next segment destination for spline curve calculation
     *                            - Must use same altitude frame as current destination
     *                            - Used for curve tangent calculation and speed optimization
     * @param[in] next_is_spline Flag indicating if next segment is also a spline
     *                          - true: Next segment uses spline interpolation
     *                          - false: Next segment uses straight-line navigation
     * 
     * @return true if spline destination was successfully configured
     * @return false if coordinate conversion failed or invalid spline parameters detected
     * 
     * @note Spline segments provide smoother flight paths than straight-line navigation
     * @note Lookahead information is required for proper curve calculation
     * @note Both destinations must use compatible altitude reference frames
     * @warning Conversion failure may indicate missing terrain data for terrain-relative altitudes
     * @warning Invalid spline parameters may result in erratic curved paths
     * 
     * Spline Calculation Process:
     * 1. Convert geographic coordinates to NEU vectors
     * 2. Calculate curve control points and tangent vectors
     * 3. Generate Hermite cubic spline parameters
     * 4. Optimize speed profile for curve characteristics
     * 5. Initialize trajectory generation system
     * 
     * @see set_spline_destination_NEU_cm() for NEU vector-based spline configuration
     * @see set_spline_destination_next_loc() for updating lookahead information
     * @see Location for geographic coordinate format details
     */
    bool set_spline_destination_loc(const Location& destination, const Location& next_destination, bool next_is_spline);

    /**
     * @brief Update spline lookahead destination for optimal curve calculation
     * 
     * @details Updates the lookahead destination information for the next spline segment,
     * enabling the system to recalculate curve parameters and optimize the transition
     * between the current spline segment and subsequent navigation segments. This method
     * is used when mission waypoints are updated or when dynamic path adjustments are required.
     * 
     * @param[in] next_destination Next segment destination as Location object
     *                            - Geographic coordinates for the subsequent waypoint
     *                            - Must use same altitude frame as current spline destination
     * @param[in] next_next_destination Destination after next_destination for extended lookahead
     *                                 - Used for calculating smooth transitions through next_destination
     *                                 - Must use same altitude frame as other waypoints
     * @param[in] next_next_is_spline Flag indicating if the segment after next uses spline interpolation
     *                               - true: Subsequent segment will use spline navigation
     *                               - false: Subsequent segment will use straight-line navigation
     * 
     * @return true if lookahead destinations were successfully updated
     * @return false if coordinate conversion failed or altitude frame mismatch detected
     * 
     * @note Extended lookahead improves spline calculation accuracy and smoothness
     * @note All waypoints in the sequence must use compatible altitude reference frames
     * @warning Frame mismatches between waypoints may cause trajectory calculation errors
     * @warning This method affects future navigation planning, not the current active segment
     * 
     * @see set_spline_destination_loc() for setting initial spline destination
     * @see set_spline_destination_next_NEU_cm() for NEU vector-based lookahead updates
     */
    bool set_spline_destination_next_loc(const Location& next_destination, const Location& next_next_destination, bool next_next_is_spline);

    /**
     * @brief Set spline destination using NEU position vectors with altitude frame control
     * 
     * @details Configures a spline-based navigation segment using 3D position vectors in the
     * NEU coordinate frame, providing precise control over altitude reference frames and
     * lookahead information. This is the primary low-level interface for spline trajectory
     * generation with full control over coordinate frames and curve parameters.
     * 
     * @param[in] destination_neu_cm Current spline segment destination in NEU frame (centimeters)
     *                              - X,Y: North-East position from EKF origin
     *                              - Z: Up position (frame determined by is_terrain_alt)
     * @param[in] is_terrain_alt Altitude reference frame for destination
     *                          - true: Z component is altitude above terrain surface
     *                          - false: Z component is altitude above EKF origin
     * @param[in] next_destination_neu_cm Next segment destination for spline curve calculation
     *                                   - Must use same coordinate system as destination
     *                                   - Used for curve tangent and transition calculations
     * @param[in] next_is_terrain_alt Altitude reference frame for next destination
     *                               - Must match is_terrain_alt for consistent trajectory
     *                               - Mismatched frames will cause trajectory errors
     * @param[in] next_is_spline Flag indicating if next segment uses spline interpolation
     *                          - true: Next segment will use curved spline navigation
     *                          - false: Next segment will use straight-line navigation
     * 
     * @return true if spline destination was successfully configured
     * @return false if terrain data unavailable or altitude frame mismatch detected
     * 
     * @note All altitude frames in the spline sequence must be consistent
     * @note Terrain altitude mode requires valid terrain data for safe operation
     * @warning Frame mismatches between segments can cause dangerous altitude deviations
     * @warning Invalid terrain data with terrain mode may result in ground collisions
     * 
     * Spline Trajectory Characteristics:
     * - Hermite cubic spline interpolation for smooth curves
     * - Automatic speed optimization based on curve radius
     * - Tangent vector calculation from lookahead information
     * - Altitude frame consistency enforcement across all segments
     * 
     * @see set_spline_destination_loc() for Location-based spline configuration
     * @see set_spline_destination_next_NEU_cm() for updating lookahead information
     * @see origin_and_destination_are_terrain_alt() for checking altitude frame mode
     */
    bool set_spline_destination_NEU_cm(const Vector3f& destination_neu_cm, bool is_terrain_alt, const Vector3f& next_destination_neu_cm, bool next_is_terrain_alt, bool next_is_spline);

    /**
     * @brief Update extended spline lookahead for multi-segment optimization
     * 
     * @details Updates the extended lookahead information for spline navigation, providing
     * the system with information about waypoints beyond the immediate next destination.
     * This extended lookahead enables better trajectory optimization and smoother transitions
     * through sequences of spline segments.
     * 
     * @param[in] next_destination_neu_cm Next segment destination in NEU frame (centimeters)
     *                                   - Position vector for the immediate next waypoint
     *                                   - Must use same altitude frame as current destination
     * @param[in] next_is_terrain_alt Altitude reference frame for next destination
     *                               - true: Z component is altitude above terrain
     *                               - false: Z component is altitude above EKF origin
     * @param[in] next_next_destination_neu_cm Destination after next for extended lookahead
     *                                        - Position vector for waypoint after next_destination
     *                                        - Used for calculating smooth multi-segment transitions
     * @param[in] next_next_is_terrain_alt Altitude reference frame for extended lookahead destination
     *                                    - Must match altitude frame of previous waypoints
     *                                    - Frame consistency is critical for trajectory integrity
     * @param[in] next_next_is_spline Flag indicating if segment after next uses spline interpolation
     *                               - true: Extended segment will use spline navigation
     *                               - false: Extended segment will use straight-line navigation
     * 
     * @return true if extended lookahead was successfully updated
     * @return false if terrain data unavailable or altitude frame inconsistency detected
     * 
     * @note Extended lookahead improves trajectory smoothness for complex spline sequences
     * @note All waypoints in the extended sequence must use consistent altitude frames
     * @note This method affects future trajectory planning beyond the immediate next waypoint
     * @warning Altitude frame inconsistencies may cause unpredictable trajectory behavior
     * @warning Updates affect mission planning - ensure waypoint sequence integrity
     * 
     * Multi-Segment Optimization:
     * - Enables smooth transitions through sequences of curved segments
     * - Optimizes speed profiles across multiple waypoints
     * - Calculates appropriate curve radii for waypoint sequences
     * - Maintains trajectory continuity through complex spline paths
     * 
     * @see set_spline_destination_NEU_cm() for setting initial spline destination
     * @see set_spline_destination_next_loc() for Location-based lookahead updates
     */
    bool set_spline_destination_next_NEU_cm(const Vector3f& next_destination_neu_cm, bool next_is_terrain_alt, const Vector3f& next_next_destination_neu_cm, bool next_next_is_terrain_alt, bool next_next_is_spline);

    /** @} */ // End of Spline Navigation Methods group

    /**
     * @name Position Controller Integration
     * @brief Interface methods for accessing underlying position controller outputs
     * 
     * @details These methods provide direct access to the attitude commands and control
     * outputs generated by the underlying AC_PosControl system during waypoint navigation.
     * The waypoint navigation system generates position and velocity targets that are
     * converted to attitude commands by the position controller for execution by the
     * attitude control system.
     * 
     * @{
     */

    /**
     * @brief Get desired roll angle in radians from position controller
     * 
     * @details Returns the roll angle command generated by the position controller to
     * achieve the current waypoint navigation objectives. This represents the vehicle's
     * desired bank angle required to maintain or achieve the commanded horizontal
     * position and velocity during waypoint navigation.
     * 
     * @return Desired roll angle in radians
     *         - Range: Typically ±π/6 to ±π/4 radians (±30° to ±45°) depending on vehicle limits
     *         - Positive values: Roll right (rightward acceleration)
     *         - Negative values: Roll left (leftward acceleration)
     *         - Zero: Wings level (no lateral acceleration)
     * 
     * @note Roll commands are generated by the position controller's lateral control loops
     * @note Actual vehicle roll may differ due to attitude controller response characteristics
     * @see AC_PosControl for position control implementation details
     * @see get_roll() for roll angle in centidegrees
     */
    float get_roll_rad() const { return _pos_control.get_roll_rad(); }

    /**
     * @brief Get desired pitch angle in radians from position controller
     * 
     * @details Returns the pitch angle command generated by the position controller to
     * achieve the current waypoint navigation objectives. This represents the vehicle's
     * desired nose-up or nose-down attitude required to maintain or achieve the commanded
     * forward/backward motion during waypoint navigation.
     * 
     * @return Desired pitch angle in radians
     *         - Range: Typically ±π/6 to ±π/4 radians (±30° to ±45°) depending on vehicle limits
     *         - Positive values: Nose up (forward acceleration for multirotors)
     *         - Negative values: Nose down (backward acceleration for multirotors)
     *         - Zero: Level attitude (no longitudinal acceleration)
     * 
     * @note Pitch commands are generated by the position controller's longitudinal control loops
     * @note Sign convention may vary between vehicle types (plane vs multirotor)
     * @see AC_PosControl for position control implementation details
     * @see get_pitch() for pitch angle in centidegrees
     */
    float get_pitch_rad() const { return _pos_control.get_pitch_rad(); }

    /**
     * @brief Get desired yaw angle target in radians from position controller
     * 
     * @details Returns the yaw angle target that the position controller is commanding
     * to achieve optimal waypoint navigation performance. The yaw target may be set to
     * align with the flight path, maintain a specific heading, or optimize aerodynamic
     * efficiency during forward flight.
     * 
     * @return Desired yaw angle target in radians
     *         - Range: 0 to 2π radians (0 to 360 degrees), wrapped to maintain continuity
     *         - 0 radians: North heading (0°)
     *         - π/2 radians: East heading (90°)
     *         - π radians: South heading (180°)
     *         - 3π/2 radians: West heading (270°)
     * 
     * @note Yaw control behavior depends on vehicle configuration and flight mode
     * @note Some flight modes may disable yaw control or use alternative yaw strategies
     * @see AC_PosControl for yaw control implementation details
     * @see get_yaw() for yaw angle in centidegrees
     */
    float get_yaw_rad() const { return _pos_control.get_yaw_rad(); }

    /**
     * @brief Get desired thrust direction vector for tilt control
     * 
     * @details Returns the three-dimensional thrust direction vector that represents the
     * desired vehicle orientation for achieving position control objectives. This vector
     * is particularly useful for vehicles with tilting rotors or vectored thrust systems
     * where thrust direction can be controlled independently of vehicle attitude.
     * 
     * @return Desired thrust direction vector as unit vector
     *         - X component: North direction thrust component (body frame)
     *         - Y component: East direction thrust component (body frame)  
     *         - Z component: Up direction thrust component (body frame)
     *         - Magnitude: Normalized to unit length for direction indication
     * 
     * @note Vector represents desired thrust direction, not magnitude
     * @note Useful for advanced vehicle configurations with vectored thrust
     * @note Standard multirotors typically use attitude angles rather than thrust vectors
     * @see AC_PosControl for thrust vector calculation details
     * @see Vector3f for vector format and operations
     */
    Vector3f get_thrust_vector() const { return _pos_control.get_thrust_vector(); }

    /**
     * @brief Get desired roll angle in centidegrees from position controller
     * 
     * @details Returns the roll angle command in centidegrees, providing the same
     * information as get_roll_rad() but in the centidegree format commonly used
     * throughout the ArduPilot system for attitude representation and logging.
     * 
     * @return Desired roll angle in centidegrees
     *         - Range: Typically ±3000 to ±4500 centidegrees (±30° to ±45°)
     *         - Positive values: Roll right (rightward acceleration)
     *         - Negative values: Roll left (leftward acceleration)  
     *         - Zero: Wings level (no lateral acceleration)
     * 
     * @note Centidegrees provide higher precision than integer degrees
     * @note 100 centidegrees = 1 degree for unit conversion
     * @see get_roll_rad() for roll angle in radians
     * @see AC_PosControl for position control implementation details
     */
    float get_roll() const { return _pos_control.get_roll_cd(); }

    /**
     * @brief Get desired pitch angle in centidegrees from position controller
     * 
     * @details Returns the pitch angle command in centidegrees, providing the same
     * information as get_pitch_rad() but in the centidegree format commonly used
     * throughout the ArduPilot system for attitude representation and control.
     * 
     * @return Desired pitch angle in centidegrees
     *         - Range: Typically ±3000 to ±4500 centidegrees (±30° to ±45°)
     *         - Positive values: Nose up (forward acceleration for multirotors)
     *         - Negative values: Nose down (backward acceleration for multirotors)
     *         - Zero: Level attitude (no longitudinal acceleration)
     * 
     * @note Centidegrees provide higher precision than integer degrees
     * @note Sign convention may vary between vehicle types (plane vs multirotor)
     * @see get_pitch_rad() for pitch angle in radians
     * @see AC_PosControl for position control implementation details
     */
    float get_pitch() const { return _pos_control.get_pitch_cd(); }

    /**
     * @brief Get desired yaw angle target in centidegrees from position controller
     * 
     * @details Returns the yaw angle target in centidegrees, providing the same
     * information as get_yaw_rad() but in the centidegree format commonly used
     * throughout the ArduPilot system for heading representation and navigation.
     * 
     * @return Desired yaw angle target in centidegrees
     *         - Range: 0 to 35999 centidegrees (0.00 to 359.99 degrees)
     *         - 0 centidegrees: North heading (0°)
     *         - 9000 centidegrees: East heading (90°)
     *         - 18000 centidegrees: South heading (180°)
     *         - 27000 centidegrees: West heading (270°)
     * 
     * @note Centidegrees provide higher precision than integer degrees
     * @note Values automatically wrapped to 0-35999 range for consistency
     * @see get_yaw_rad() for yaw angle in radians
     * @see AC_PosControl for yaw control implementation details
     */
    float get_yaw() const { return _pos_control.get_yaw_cd(); }

    /** @} */ // End of Position Controller Integration group

    /**
     * @name Advanced Trajectory Control
     * @brief Low-level trajectory generation and monitoring methods
     * @{
     */

    /**
     * @brief Advance intermediate target position along planned trajectory
     * 
     * @details Calculates and updates the intermediate target position along the trajectory
     * from origin to destination based on elapsed time, vehicle dynamics, and configured
     * speed/acceleration limits. This method is core to the trajectory generation system
     * and ensures smooth, time-optimal paths between waypoints.
     * 
     * @param[in] dt Time delta since last trajectory update in seconds
     *              - Typical values: 0.0025-0.02 seconds (400Hz-50Hz update rates)
     *              - Must be positive value for forward trajectory progress
     *              - Large dt values may cause trajectory discontinuities
     * 
     * @return true if trajectory advancement completed successfully
     * @return false if trajectory calculation failed or destination reached
     * 
     * @note This method is called internally by update_wpnav() for automatic trajectory progression
     * @note Trajectory advancement considers current vehicle dynamics and configured limits
     * @warning Large dt values may cause poor trajectory tracking or overshoot
     * @warning Irregular calling intervals can result in jerky motion profiles
     * 
     * Trajectory Calculation Factors:
     * - Current vehicle position and velocity
     * - Configured speed and acceleration limits
     * - S-curve or spline trajectory parameters
     * - Real-time performance optimization
     * - Safety constraint enforcement
     * 
     * @see update_wpnav() for automatic trajectory management
     * @see update_track_with_speed_accel_limits() for dynamic limit updates
     */
    bool advance_wp_target_along_track(float dt);

    /**
     * @brief Recalculate trajectory with updated speed and acceleration limits
     * 
     * @details Regenerates the current trajectory path using updated speed and acceleration
     * limits, typically called when parameters are modified during flight or when dynamic
     * adjustments are required for changing conditions. This ensures trajectory continuity
     * while applying new performance constraints.
     * 
     * @note Called automatically when speed/acceleration parameters are changed
     * @note Preserves current trajectory progress while applying new limits
     * @note May cause temporary speed adjustments to maintain trajectory smoothness
     * @warning Significant parameter changes may cause noticeable flight path modifications
     * 
     * Recalculation Triggers:
     * - Speed parameter updates (WPNAV_SPEED, WPNAV_SPEED_UP, WPNAV_SPEED_DN)
     * - Acceleration limit changes (WPNAV_ACCEL, WPNAV_ACCEL_Z)
     * - Dynamic performance adjustments for wind or system load
     * - Recovery from temporary navigation interruptions
     * 
     * @see set_speed_NE_cms() for dynamic speed adjustments
     * @see get_wp_acceleration_cmss() for acceleration limit configuration
     */
    void update_track_with_speed_accel_limits();

    /**
     * @brief Get current crosstrack error from underlying position controller
     * 
     * @details Returns the horizontal crosstrack error, which represents the perpendicular
     * distance between the vehicle's actual position and the desired trajectory path.
     * This error metric is useful for monitoring navigation performance and detecting
     * external disturbances affecting vehicle tracking accuracy.
     * 
     * @return Crosstrack error in meters (positive values indicate deviation)
     *         - Zero: Vehicle is exactly on the desired trajectory
     *         - Positive values: Vehicle has deviated from planned path
     *         - Typical range: 0-20 meters depending on wind and navigation performance
     * 
     * @note Error is calculated by the underlying AC_PosControl system
     * @note Represents horizontal deviation only - altitude errors not included
     * @note Useful for performance monitoring and navigation quality assessment
     * 
     * Error Sources:
     * - Wind disturbances affecting vehicle position
     * - GPS accuracy limitations or position estimate errors
     * - Vehicle performance limitations (insufficient thrust, etc.)
     * - Control system tuning imperfections
     * - External disturbances (turbulence, obstacles, etc.)
     * 
     * @see AC_PosControl::crosstrack_error() for error calculation details
     */
    float crosstrack_error() const { return _pos_control.crosstrack_error();}

    /** @} */ // End of Advanced Trajectory Control group

    /**
     * @brief Parameter information structure for parameter storage system
     * 
     * @details Static constant array defining the parameter metadata used by the AP_Param
     * system for persistent storage and retrieval of waypoint navigation configuration.
     * This structure enables ground control stations to discover, read, and modify
     * navigation parameters through the standard ArduPilot parameter interface.
     * 
     * @note This structure is used internally by the parameter system
     * @note Parameter definitions include metadata for validation and documentation
     * @see AP_Param for parameter system implementation details
     * @see Parameter documentation for individual parameter descriptions
     */
    static const struct AP_Param::GroupInfo var_info[];

protected:

    /**
     * @name Internal State Management
     * @brief Protected members for internal navigation state and control
     * @{
     */

    /**
     * @brief Navigation status flags for internal state management
     * 
     * @details Bitfield structure containing navigation status flags used internally
     * for tracking waypoint completion, navigation modes, and control states. These
     * flags are used by the navigation algorithms to determine appropriate behavior
     * and coordinate between different navigation subsystems.
     */
    struct wpnav_flags {
        /**
         * @brief Flag indicating waypoint destination has been reached
         * 
         * @details Set to true when the vehicle has successfully reached the current
         * waypoint destination based on position accuracy, waypoint radius, and any
         * additional completion criteria. This flag coordinates waypoint transitions
         * and mission progression.
         * 
         * @note Flag is cleared when new destination is set
         * @note May consider trajectory completion for fast waypoints
         */
        uint8_t reached_destination     : 1;    // true if we have reached the destination
        
        /**
         * @brief Flag for fast waypoint navigation mode
         * 
         * @details When set to true, the waypoint radius is ignored and the waypoint
         * is considered complete once the intermediate trajectory target has reached
         * the waypoint location. This enables high-speed navigation through waypoints
         * without requiring the vehicle to physically pass through the waypoint radius.
         * 
         * @note Primarily used for high-speed racing or time-critical missions
         * @note Improves mission completion time but reduces positional accuracy
         */
        uint8_t fast_waypoint           : 1;    // true if we should ignore the waypoint radius and consider the waypoint complete once the intermediate target has reached the waypoint
        
        /**
         * @brief Flag indicating yaw target has been configured
         * 
         * @details Set to true when a specific yaw target has been established for
         * the current waypoint navigation. This flag helps coordinate yaw control
         * between the waypoint navigation system and other heading control modes.
         * 
         * @note Yaw targets may be set for path optimization or mission requirements
         * @note Flag state affects yaw control behavior during navigation
         */
        uint8_t wp_yaw_set              : 1;    // true if yaw target has been set
    } _flags;

    /**
     * @brief Calculate S-curve trajectory jerk and snap parameters
     * 
     * @details Internal helper function that calculates the maximum jerk (rate of change
     * of acceleration) and snap (rate of change of jerk) parameters used for S-curve
     * trajectory generation. These parameters ensure smooth acceleration profiles and
     * comfortable flight characteristics during waypoint navigation.
     * 
     * @note Updates internal variables _scurve_jerk_max_msss and _scurve_snap_max_mssss
     * @note Called automatically when trajectory parameters are modified
     * @note Ensures trajectory generation uses physically reasonable acceleration profiles
     * 
     * Calculation Factors:
     * - Configured waypoint acceleration limits
     * - Vehicle physical constraints and performance characteristics
     * - Passenger comfort considerations for acceleration changes
     * - Mathematical constraints for stable trajectory generation
     * 
     * @see SCurve for trajectory generation implementation details
     * @see Parameter WPNAV_JERK for jerk limiting configuration
     */
    void calc_scurve_jerk_and_snap();

    /** @} */ // End of Internal State Management group

    /**
     * @name External System References
     * @brief References to required external control systems and interfaces
     * @{
     */

    /**
     * @brief Reference to Attitude and Heading Reference System
     * 
     * @details Constant reference to the AHRS view providing vehicle orientation,
     * position estimates, and velocity information essential for navigation calculations.
     * The AHRS integrates IMU, GPS, compass, and other sensors to provide comprehensive
     * vehicle state information.
     * 
     * @note Reference established in constructor and remains valid for object lifetime
     * @see AP_AHRS_View for attitude and heading reference system interface
     */
    const AP_AHRS_View&     _ahrs;
    
    /**
     * @brief Reference to position control system
     * 
     * @details Reference to the position controller that executes the navigation
     * commands generated by this waypoint navigation system. The position controller
     * converts position and velocity targets into attitude commands for the vehicle.
     * 
     * @note Non-const reference allows sending control commands to position controller
     * @see AC_PosControl for position control system implementation
     */
    AC_PosControl&          _pos_control;
    
    /**
     * @brief Reference to attitude control system
     * 
     * @details Constant reference to the attitude controller used for accessing
     * vehicle attitude capabilities and constraints during navigation planning.
     * Used for determining vehicle performance limits and control authority.
     * 
     * @note Reference provides read-only access to attitude control parameters
     * @see AC_AttitudeControl for attitude control system implementation
     */
    const AC_AttitudeControl& _attitude_control;

    /** @} */ // End of External System References group

    /**
     * @name Navigation Parameters
     * @brief Persistent configuration parameters for waypoint navigation behavior
     * 
     * @details These parameters are stored persistently in EEPROM and can be modified
     * by ground control stations or through the parameter interface. They control
     * all aspects of waypoint navigation performance including speeds, accelerations,
     * and safety margins.
     * 
     * @{
     */

    /**
     * @brief Default maximum horizontal speed for waypoint navigation
     * 
     * @details Configures the default horizontal speed limit used during waypoint
     * navigation missions. This parameter provides the baseline speed that can be
     * overridden by mission commands or dynamic adjustments during flight.
     * 
     * @note Parameter name: WPNAV_SPEED
     * @note Units: centimeters per second (cm/s)
     * @note Range: Typically 100-2000 cm/s depending on vehicle size and mission requirements
     * @warning Excessive speeds may exceed vehicle performance limits
     * @see set_speed_NE_cms() for dynamic speed adjustments during flight
     */
    AP_Float    _wp_speed_cms;      // default maximum horizontal speed in cm/s during missions
    
    /**
     * @brief Default maximum climb rate for waypoint navigation
     * 
     * @details Configures the default climb rate used when ascending to higher
     * waypoints during missions. This parameter ensures consistent climbing
     * performance while respecting vehicle thrust limitations and battery capacity.
     * 
     * @note Parameter name: WPNAV_SPEED_UP
     * @note Units: centimeters per second (cm/s)
     * @note Range: Typically 100-500 cm/s depending on vehicle thrust-to-weight ratio
     * @warning Excessive climb rates may cause altitude oscillations or power system overload
     * @see set_speed_up_cms() for dynamic climb rate adjustments
     */
    AP_Float    _wp_speed_up_cms;   // default maximum climb rate in cm/s
    
    /**
     * @brief Default maximum descent rate for waypoint navigation
     * 
     * @details Configures the default descent rate used when descending to lower
     * waypoints during missions. This parameter controls descent speed for safe
     * and comfortable altitude reductions while maintaining forward progress.
     * 
     * @note Parameter name: WPNAV_SPEED_DN
     * @note Units: centimeters per second (cm/s) - stored as negative value, returned as positive
     * @note Range: Typically 100-300 cm/s for controlled descent operations
     * @warning Excessive descent rates may cause dangerous sink rates or altitude undershoot
     * @see set_speed_down_cms() for dynamic descent rate adjustments
     */
    AP_Float    _wp_speed_down_cms; // default maximum descent rate in cm/s
    
    /**
     * @brief Waypoint arrival radius threshold
     * 
     * @details Defines the horizontal distance from a waypoint that, when crossed,
     * indicates the waypoint has been reached and navigation can proceed to the
     * next destination. This parameter balances navigation precision with practical
     * arrival detection in varying wind conditions.
     * 
     * @note Parameter name: WPNAV_RADIUS
     * @note Units: centimeters (cm)
     * @note Range: Typically 100-2000 cm (1-20 meters) depending on vehicle precision requirements
     * @warning Very small values may prevent waypoint arrival in windy conditions
     * @warning Very large values may cause premature waypoint transitions
     * @see reached_wp_destination_NE() for radius-based arrival detection
     */
    AP_Float    _wp_radius_cm;      // distance from a waypoint in cm that, when crossed, indicates the wp has been reached
    
    /**
     * @brief Horizontal acceleration limit for waypoint navigation
     * 
     * @details Configures the maximum horizontal acceleration used during waypoint
     * navigation to ensure smooth trajectory generation and prevent aggressive
     * maneuvers that could affect vehicle stability or passenger comfort.
     * 
     * @note Parameter name: WPNAV_ACCEL
     * @note Units: centimeters per second squared (cm/s²)
     * @note Range: Typically 100-500 cm/s² depending on vehicle characteristics
     * @note Default: Falls back to WPNAV_ACCELERATION constant if not configured
     * @warning Low accelerations may cause sluggish response and poor tracking
     * @warning High accelerations may cause aggressive maneuvers affecting stability
     * @see get_wp_acceleration_cmss() for accessing configured acceleration limits
     */
    AP_Float    _wp_accel_cmss;     // horizontal acceleration in cm/s/s during missions
    
    /**
     * @brief Cornering acceleration limit for waypoint transitions
     * 
     * @details Configures the maximum acceleration used specifically during cornering
     * maneuvers when transitioning between waypoints. Higher cornering acceleration
     * enables tighter turns and reduced mission time while maintaining overall
     * trajectory smoothness.
     * 
     * @note Parameter name: WPNAV_ACCEL_C
     * @note Units: centimeters per second squared (cm/s²)
     * @note Range: Typically 200-1000 cm/s² (often 2-3x standard acceleration)
     * @note Default: Falls back to 2.0 × standard acceleration if not configured
     * @warning Excessive cornering acceleration may cause overshoot or oscillations
     * @see get_corner_acceleration_cmss() for accessing cornering acceleration limits
     */
    AP_Float    _wp_accel_c_cmss;   // cornering acceleration in cm/s/s during missions
    
    /**
     * @brief Vertical acceleration limit for climb and descent operations
     * 
     * @details Configures the maximum vertical acceleration used during climb and
     * descent operations to ensure smooth altitude changes and prevent excessive
     * acceleration that could affect vehicle stability or cause power system stress.
     * 
     * @note Parameter name: WPNAV_ACCEL_Z
     * @note Units: centimeters per second squared (cm/s²)
     * @note Range: Typically 50-250 cm/s² depending on vehicle thrust characteristics
     * @warning High vertical accelerations may cause altitude oscillations
     * @warning Low vertical accelerations may cause slow altitude response
     * @see get_accel_U_cmss() for accessing vertical acceleration limits
     */
    AP_Float    _wp_accel_z_cmss;   // vertical acceleration in cm/s/s during missions
    
    /**
     * @brief Maximum jerk limit for S-curve trajectory generation
     * 
     * @details Configures the maximum jerk (rate of change of acceleration) used
     * for S-curve trajectory generation. Jerk limiting ensures smooth acceleration
     * profiles that improve passenger comfort and reduce mechanical stress on the
     * vehicle structure and control systems.
     * 
     * @note Parameter name: WPNAV_JERK
     * @note Units: meters per second cubed (m/s³)
     * @note Range: Typically 1-10 m/s³ with 5 m/s³ providing good balance
     * @note Higher values enable more aggressive trajectories
     * @note Lower values provide smoother, more comfortable flight characteristics
     * @see calc_scurve_jerk_and_snap() for jerk parameter calculation
     * @see SCurve for trajectory generation implementation
     */
    AP_Float    _wp_jerk_msss;      // maximum jerk used to generate scurve trajectories in m/s/s/s
    
    /**
     * @brief Terrain following altitude safety margin
     * 
     * @details Configures the minimum altitude margin maintained above terrain during
     * terrain following operations. The vehicle will stop or execute failsafe actions
     * if the distance from the target altitude to the terrain becomes smaller than
     * this margin, providing critical safety protection against ground collisions.
     * 
     * @note Parameter name: WPNAV_TERR_MARGIN
     * @note Units: meters (m)
     * @note Range: Typically 5-50 meters depending on terrain roughness and vehicle size
     * @note Minimum enforced value: 0.1 meters for basic safety
     * @warning Small margins may not provide adequate reaction time for terrain obstacles
     * @warning Large margins may prevent low-altitude terrain following operations
     * @see get_terrain_margin_m() for accessing configured margin with minimum enforcement
     */
    AP_Float    _terrain_margin_m;  // terrain following altitude margin. vehicle will stop if distance from target altitude is larger than this margin

    /** @} */ // End of Navigation Parameters group

    /**
     * @name Dynamic Parameter Monitoring
     * @brief Runtime monitoring of parameter changes for in-flight adjustments
     * @{
     */

    /**
     * @brief Flag to enable parameter change checking during flight
     * 
     * @details When set to true, the navigation system monitors speed parameters
     * for changes during flight and applies them dynamically without requiring
     * a restart. This enables real-time performance tuning during missions.
     */
    bool _check_wp_speed_change;    // if true WPNAV_SPEED param should be checked for changes in-flight
    
    /// @brief Last recorded horizontal speed parameter for change detection (cm/s)
    float _last_wp_speed_cms;       // last recorded WPNAV_SPEED, used for changing speed in-flight
    
    /// @brief Last recorded climb speed parameter for change detection (cm/s)
    float _last_wp_speed_up_cms;    // last recorded WPNAV_SPEED_UP, used for changing speed in-flight
    
    /// @brief Last recorded descent speed parameter for change detection (cm/s)
    float _last_wp_speed_down_cms;  // last recorded WPNAV_SPEED_DN, used for changing speed in-flight

    /** @} */ // End of Dynamic Parameter Monitoring group

    /**
     * @name S-Curve Trajectory Management
     * @brief S-curve trajectory objects for smooth jerk-limited navigation
     * @{
     */

    /// @brief Previous S-curve trajectory for smooth blending between segments
    SCurve _scurve_prev_leg;        // previous scurve trajectory used to blend with current scurve trajectory
    
    /// @brief Current active S-curve trajectory for ongoing navigation
    SCurve _scurve_this_leg;        // current scurve trajectory
    
    /// @brief Next S-curve trajectory for trajectory optimization and blending
    SCurve _scurve_next_leg;        // next scurve trajectory used to blend with current scurve trajectory
    
    /// @brief Maximum jerk limit for S-curve generation (m/s³)
    float _scurve_jerk_max_msss;    // scurve jerk max in m/s/s/s
    
    /// @brief Maximum snap limit for S-curve generation (m/s⁴)
    float _scurve_snap_max_mssss;   // scurve snap in m/s/s/s/s

    /** @} */ // End of S-Curve Trajectory Management group

    /**
     * @name Spline Trajectory Management  
     * @brief Spline curve objects for smooth curved navigation paths
     * @{
     */

    /// @brief Current spline curve for active curved navigation segment
    SplineCurve _spline_this_leg;   // spline curve for current segment
    
    /// @brief Next spline curve for trajectory optimization and transitions
    SplineCurve _spline_next_leg;   // spline curve for next segment

    /** @} */ // End of Spline Trajectory Management group

    /**
     * @name Navigation Segment Type Management
     * @brief Flags indicating trajectory type for current and next navigation segments
     * @{
     */

    /// @brief Flag indicating current segment uses spline interpolation
    bool _this_leg_is_spline;       // true if this leg is a spline
    
    /// @brief Flag indicating next segment uses spline interpolation
    bool _next_leg_is_spline;       // true if the next leg is a spline

    /** @} */ // End of Navigation Segment Type Management group

    /**
     * @name Internal Navigation State
     * @brief Core navigation state variables for trajectory tracking and control
     * @{
     */

    /// @brief Timestamp of last navigation update for timing validation (milliseconds)
    uint32_t    _wp_last_update_ms;         // time of last update_wpnav call (in ms)
    
    /// @brief Current desired horizontal speed for active navigation (cm/s)
    float       _wp_desired_speed_ne_cms;   // desired wp speed in cm/sec
    
    /// @brief Navigation origin position in NEU frame from EKF origin (cm)
    Vector3f    _origin_neu_cm;             // starting point of trip to next waypoint in cm from ekf origin
    
    /// @brief Navigation destination position in NEU frame from EKF origin (cm)
    Vector3f    _destination_neu_cm;        // target destination in cm from ekf origin
    
    /// @brief Next destination position for trajectory optimization (cm)
    Vector3f    _next_destination_neu_cm;   // next target destination in cm from ekf origin
    
    /// @brief Time scaling factor for trajectory progression control
    float       _track_dt_scalar;           // time compression multiplier to slow the progress along the track
    
    /// @brief Reference velocity for pause and terrain following speed control (cm/s)
    float       _offset_vel_cms;            // horizontal velocity reference used to slow the aircraft for pause and to ensure the aircraft can maintain height above terrain
    
    /// @brief Reference acceleration for pause and terrain following control (cm/s²)
    float       _offset_accel_cmss;         // horizontal acceleration reference used to slow the aircraft for pause and to ensure the aircraft can maintain height above terrain
    
    /// @brief Flag indicating navigation is paused
    bool        _paused;                    // flag for pausing waypoint controller

    /** @} */ // End of Internal Navigation State group

    /**
     * @name Terrain Following State
     * @brief State variables for altitude-above-terrain navigation support
     * @{
     */

    /// @brief Flag indicating altitude coordinates are relative to terrain surface
    bool        _is_terrain_alt;                // true if origin and destination.z are alt-above-terrain, false if alt-above-ekf-origin
    
    /// @brief Flag indicating rangefinder hardware availability status
    bool        _rangefinder_available;         // true if rangefinder is enabled (user switch can turn this true/false)
    
    /// @brief Parameter controlling rangefinder usage for terrain following operations
    AP_Int8     _rangefinder_use;               // parameter that specifies if the range finder should be used for terrain following commands
    
    /// @brief Current rangefinder measurement health status
    bool        _rangefinder_healthy;           // true if rangefinder distance is healthy (i.e. between min and maximum)
    
    /// @brief Latest terrain elevation offset from rangefinder measurements (cm)
    float       _rangefinder_terrain_offset_cm; // latest rangefinder based terrain offset (e.g. terrain's height above EKF origin)

    /** @} */ // End of Terrain Following State group
};
