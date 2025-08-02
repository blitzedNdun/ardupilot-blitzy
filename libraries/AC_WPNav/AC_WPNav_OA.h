/**
 * @file AC_WPNav_OA.h
 * @brief Obstacle avoidance extension for AC_WPNav waypoint navigation controller
 * 
 * This file implements an obstacle avoidance enhanced waypoint navigation system that extends
 * the base AC_WPNav functionality with dynamic path planning around detected obstacles.
 * 
 * @author ArduPilot Development Team
 * @date 2019-2023
 */

#pragma once

#include "AC_WPNav_config.h"

/**
 * @brief Compile-time feature flag for obstacle avoidance waypoint navigation
 * 
 * @details The AC_WPNAV_OA_ENABLED macro controls whether obstacle avoidance functionality 
 *          is compiled into the firmware. This feature depends on AP_OAPATHPLANNER_ENABLED
 *          being defined in the avoidance subsystem configuration.
 * 
 * When enabled, this provides:
 * - Dynamic obstacle detection and avoidance during waypoint navigation
 * - Integration with AP_OAPathPlanner for path computation
 * - Automatic waypoint coordinate backup and restoration
 * - Transparent fallback to base waypoint navigation when avoidance fails
 * 
 * @note Disabling this feature reduces memory footprint and CPU usage but removes
 *       all obstacle avoidance capabilities during autonomous waypoint navigation.
 * 
 * @see AC_WPNav_config.h
 * @see AC_Avoidance/AC_Avoidance_config.h
 */
#if AC_WPNAV_OA_ENABLED

#include <AC_WPNav/AC_WPNav.h>
#include <AC_Avoidance/AP_OAPathPlanner.h>
#include <AC_Avoidance/AP_OABendyRuler.h>

/**
 * @brief Obstacle Avoidance Enhanced Waypoint Navigation Controller
 * 
 * @details AC_WPNav_OA extends the base AC_WPNav waypoint navigation controller with
 *          intelligent obstacle avoidance capabilities. This class provides transparent
 *          integration with the AP_OAPathPlanner system to dynamically adjust flight
 *          paths around detected obstacles while maintaining mission integrity.
 * 
 * ## Architecture Overview
 * 
 * The obstacle avoidance system operates through the following key components:
 * - **Path Planning Integration**: Interfaces with AP_OAPathPlanner for computing
 *   alternative routes around obstacles using multiple algorithms
 * - **Coordinate Backup System**: Maintains backup copies of original waypoint
 *   coordinates to enable restoration when avoidance is complete
 * - **Transparent Override**: Overrides base class navigation methods to inject
 *   obstacle avoidance logic while maintaining API compatibility
 * 
 * ## Obstacle Avoidance Algorithms
 * 
 * The system supports multiple path planning algorithms via AP_OAPathPlanner:
 * - **BendyRuler Algorithm**: Fast, lightweight path planning suitable for simple
 *   obstacle scenarios and real-time execution
 * - **Dijkstra Algorithm**: Advanced graph-based path planning for complex obstacle
 *   fields with optimal path computation
 * - **Hybrid Approach**: Combines multiple algorithms for robust obstacle handling
 * 
 * ## State Management
 * 
 * Obstacle avoidance operates through distinct states managed by _oa_state:
 * - `OA_NOT_REQUIRED`: No obstacles detected, normal waypoint navigation
 * - `OA_PROCESSING`: Computing alternative path around detected obstacles  
 * - `OA_ERROR`: Path planning failed, fallback to direct navigation
 * - `OA_SUCCESS`: Alternative path computed, navigating via intermediate waypoints
 * 
 * ## Coordinate Backup and Restoration
 * 
 * To maintain mission integrity, the system implements a comprehensive backup
 * mechanism that preserves original mission waypoints during avoidance:
 * - Original coordinates backed up when avoidance begins
 * - Alternative intermediate waypoints used during obstacle navigation
 * - Original coordinates restored when obstacles are cleared
 * - Terrain altitude flags preserved throughout the process
 * 
 * @warning Obstacle avoidance failure conditions:
 *          - Path planning algorithms fail to find safe route
 *          - Sensor data insufficient for reliable obstacle detection  
 *          - Vehicle dynamics incompatible with computed avoidance maneuvers
 *          - Memory allocation failures during path computation
 * 
 * @note Fallback Behavior: When obstacle avoidance fails, the system automatically
 *       reverts to direct waypoint navigation using original coordinates. This
 *       ensures mission continuation while alerting operators to avoidance limitations.
 * 
 * @see AP_OAPathPlanner - Core path planning and obstacle detection
 * @see AP_OABendyRuler - BendyRuler algorithm implementation
 * @see AP_OADijkstra - Dijkstra algorithm implementation  
 * @see AC_WPNav - Base waypoint navigation controller
 * 
 * @since ArduPilot 4.0
 * @author ArduPilot Development Team
 */
class AC_WPNav_OA : public AC_WPNav
{

public:
    /**
     * @brief Construct obstacle avoidance enhanced waypoint navigation controller
     * 
     * @details Initializes the obstacle avoidance waypoint navigation system with
     *          the same interface as the base AC_WPNav controller. The constructor
     *          sets up the avoidance state machine and prepares coordinate backup
     *          storage for mission waypoint preservation.
     * 
     * @param[in] ahrs           Attitude and Heading Reference System for navigation
     * @param[in] pos_control    Position controller for vehicle movement commands
     * @param[in] attitude_control Attitude controller for vehicle orientation
     * 
     * @note The constructor initializes _oa_state to OA_NOT_REQUIRED and clears
     *       all backup coordinate storage to ensure deterministic startup behavior.
     * 
     * @see AC_WPNav::AC_WPNav() - Base class constructor
     */
    AC_WPNav_OA(const AP_AHRS_View& ahrs, AC_PosControl& pos_control, const AC_AttitudeControl& attitude_control);

    /**
     * @brief Get obstacle avoidance adjusted waypoint destination
     * 
     * @details Returns the current navigation destination adjusted for obstacle avoidance.
     *          This method overrides the base class implementation to provide dynamically
     *          computed intermediate waypoints when obstacles are detected along the path.
     * 
     * ## Behavioral Differences from Base Class:
     * - **Base Class**: Always returns the final mission destination
     * - **OA Extension**: Returns intermediate avoidance waypoint when obstacles detected
     * - **Fallback**: Reverts to base class behavior when avoidance is inactive
     * 
     * ## Avoidance State Handling:
     * - `OA_SUCCESS`: Returns dynamically computed intermediate destination (_oa_destination)
     * - `OA_PROCESSING`: Returns current destination while path is being computed
     * - `OA_ERROR` or `OA_NOT_REQUIRED`: Returns original mission destination
     * 
     * @param[out] destination Location object to populate with avoidance-adjusted destination
     * 
     * @return true if destination successfully retrieved and coordinate conversion successful
     * @return false if unable to convert from target vector to global coordinates
     * 
     * @warning May return intermediate waypoint different from final mission destination.
     *          Calling code must not assume this represents the ultimate navigation target.
     * 
     * @note This method enables transparent obstacle avoidance for vehicle navigation code
     *       without requiring awareness of the underlying avoidance algorithm details.
     * 
     * @see get_wp_destination_loc() - Base class implementation
     * @see AP_OAPathPlanner::mission_avoidance() - Path planning algorithm
     */
    bool get_oa_wp_destination(Location& destination) const override;

    /**
     * @brief Set waypoint destination with obstacle avoidance coordinate backup
     * 
     * @details Sets the navigation destination while creating backup copies of coordinate
     *          data required for obstacle avoidance operations. This method extends the
     *          base class functionality by preserving original waypoint information that
     *          can be restored when obstacle avoidance is no longer required.
     * 
     * ## Behavioral Differences from Base Class:
     * - **Base Class**: Directly sets destination coordinates without backup
     * - **OA Extension**: Creates backup of current coordinates before setting new destination
     * - **Restoration**: Enables restoration of original coordinates after avoidance
     * 
     * ## Coordinate Backup Process:
     * 1. **Current State Backup**: Saves origin, destination, and next_destination vectors
     * 2. **Terrain Flag Backup**: Preserves terrain altitude interpretation flags  
     * 3. **Base Class Execution**: Calls parent implementation to set new destination
     * 4. **Avoidance Reset**: Clears any active obstacle avoidance state
     * 
     * @param[in] destination     Position vector from EKF origin in North-East-Up coordinates (cm)
     * @param[in] is_terrain_alt  true if destination.z represents altitude above terrain,
     *                           false if altitude above EKF origin
     * 
     * @return true if destination set successfully and coordinate conversion completed
     * @return false on failure, typically caused by missing terrain data when is_terrain_alt=true
     * 
     * @warning Calling this method resets any active obstacle avoidance state to OA_NOT_REQUIRED.
     *          Ensure avoidance algorithms are prepared to reinitialize if obstacles are re-detected.
     * 
     * @note The backup coordinates (_origin_oabak_neu_cm, _destination_oabak_neu_cm) are
     *       automatically used for restoration when obstacle avoidance completes successfully.
     * 
     * @see set_wp_destination_NEU_cm() - Base class implementation
     * @see restore_original_destination() - Coordinate restoration process
     */
    bool set_wp_destination_NEU_cm(const Vector3f& destination, bool is_terrain_alt = false) override;

    /**
     * @brief Get horizontal distance to final mission destination
     * 
     * @details Returns the direct horizontal distance to the ultimate mission destination,
     *          deliberately ignoring any intermediate obstacle avoidance waypoints. This
     *          ensures consistent mission progress reporting regardless of active avoidance.
     * 
     * ## Behavioral Differences from Base Class:
     * - **Base Class**: Returns distance to current navigation target
     * - **OA Extension**: Always returns distance to original mission destination
     * - **Consistency**: Provides stable distance reporting during obstacle avoidance
     * 
     * ## Distance Calculation Priority:
     * 1. **Original Destination**: Uses backed-up destination coordinates when available
     * 2. **Current Destination**: Falls back to current target if no backup exists
     * 3. **Horizontal Only**: Ignores altitude differences for pure horizontal distance
     * 
     * @return Horizontal distance to final destination in centimeters
     * 
     * @note This method provides mission progress tracking that remains consistent
     *       even when the vehicle is following complex avoidance paths that may
     *       temporarily increase distance to intermediate waypoints.
     * 
     * @warning Does not reflect actual remaining flight distance when obstacle avoidance
     *          is active, as the vehicle may follow longer avoidance paths.
     * 
     * @see get_wp_distance_to_destination_cm() - Base class implementation
     * @see get_oa_wp_destination() - Current avoidance-adjusted target
     */
    float get_wp_distance_to_destination_cm() const override;

    /**
     * @brief Get bearing to final mission destination in centi-degrees
     * 
     * @details Returns the direct bearing to the ultimate mission destination,
     *          deliberately ignoring any intermediate obstacle avoidance waypoints.
     *          This provides consistent navigation reference regardless of active avoidance.
     * 
     * ## Behavioral Differences from Base Class:
     * - **Base Class**: Returns bearing to current navigation target
     * - **OA Extension**: Always returns bearing to original mission destination  
     * - **Stability**: Provides stable bearing reference during complex avoidance maneuvers
     * 
     * ## Bearing Calculation Priority:
     * 1. **Original Destination**: Uses backed-up destination coordinates when available
     * 2. **Current Destination**: Falls back to current target if no backup exists
     * 3. **True Bearing**: Calculates geodesic bearing accounting for Earth curvature
     * 
     * @return Bearing to final destination in centi-degrees (0-35999, where 0=North, 9000=East)
     * 
     * @note This method enables consistent navigation displays and autopilot heading
     *       references that don't fluctuate due to temporary obstacle avoidance maneuvers.
     * 
     * @warning Does not reflect optimal heading when obstacle avoidance is active.
     *          Use get_oa_wp_destination() for actual navigation target bearing.
     * 
     * @see get_wp_bearing_to_destination_cd() - Base class implementation  
     * @see get_wp_bearing_to_destination_rad() - Radian equivalent method
     */
    int32_t get_wp_bearing_to_destination_cd() const override;

    /**
     * @brief Get bearing to final mission destination in radians
     * 
     * @details Returns the direct bearing to the ultimate mission destination in radians,
     *          providing the same consistent navigation reference as the centi-degree version
     *          but in floating-point radians for mathematical calculations.
     * 
     * ## Behavioral Differences from Base Class:
     * - **Base Class**: Returns bearing to current navigation target
     * - **OA Extension**: Always returns bearing to original mission destination
     * - **Precision**: Maintains full floating-point precision for control algorithms
     * 
     * ## Mathematical Representation:
     * - **Range**: 0.0 to 2π radians (0 to 360 degrees)
     * - **Reference**: 0 radians = North, π/2 radians = East
     * - **Precision**: Full floating-point accuracy for control loop calculations
     * 
     * @return Bearing to final destination in radians (0.0 to 2π)
     * 
     * @note Preferred method for control algorithms requiring high-precision bearing
     *       calculations without the overhead of centi-degree conversion.
     * 
     * @warning Same limitations as centi-degree version - does not reflect optimal
     *          heading during active obstacle avoidance operations.
     * 
     * @see get_wp_bearing_to_destination_cd() - Centi-degree equivalent method
     * @see get_wp_bearing_to_destination_rad() - Base class implementation
     */
    virtual float get_wp_bearing_to_destination_rad() const override;

    /**
     * @brief Check if vehicle has reached the final mission destination
     * 
     * @details Determines if the vehicle has arrived within the configured acceptance
     *          radius of the ultimate mission destination. This method ensures that
     *          waypoint completion is based on the original mission target rather than
     *          intermediate obstacle avoidance waypoints.
     * 
     * ## Behavioral Differences from Base Class:
     * - **Base Class**: Checks arrival at current navigation target
     * - **OA Extension**: Always checks arrival at original mission destination
     * - **Mission Integrity**: Ensures proper mission progression regardless of avoidance
     * 
     * ## Arrival Detection Logic:
     * 1. **Final Destination**: Uses backed-up destination coordinates when available
     * 2. **Acceptance Radius**: Applies configured WPNAV_RADIUS parameter
     * 3. **Horizontal Distance**: Typically ignores altitude for arrival detection
     * 4. **State Validation**: May require obstacle avoidance completion
     * 
     * @return true when vehicle is within acceptance radius of final destination
     * @return false when vehicle has not yet reached final destination
     * 
     * @note This ensures that missions progress correctly even when the vehicle
     *       takes complex avoidance paths that temporarily move away from the target.
     * 
     * @warning During active obstacle avoidance, the vehicle may be far from the
     *          final destination while navigating around obstacles. This method
     *          will correctly return false until avoidance is complete and the
     *          vehicle reaches the original target.
     * 
     * @see reached_wp_destination() - Base class implementation
     * @see WPNAV_RADIUS - Acceptance radius parameter
     */
    bool reached_wp_destination() const override;

    /**
     * @brief Execute obstacle avoidance enhanced waypoint navigation update
     * 
     * @details This is the primary control method that integrates obstacle avoidance
     *          with waypoint navigation. Called at regular intervals (typically 50-400Hz),
     *          it orchestrates obstacle detection, path planning, and navigation execution
     *          while maintaining mission integrity and safety.
     * 
     * ## Behavioral Differences from Base Class:
     * - **Base Class**: Direct navigation to target waypoint
     * - **OA Extension**: Dynamic obstacle detection and avoidance path planning
     * - **Transparency**: Maintains same interface and return behavior as base class
     * 
     * ## Obstacle Avoidance Update Sequence:
     * 
     * ### 1. Obstacle Assessment Phase
     * - Query AP_OAPathPlanner for obstacles along current path
     * - Evaluate need for avoidance based on vehicle position and mission state
     * - Update _oa_state based on obstacle detection results
     * 
     * ### 2. Path Planning Phase (if obstacles detected)
     * - **OA_PROCESSING**: Invoke mission_avoidance() algorithm
     * - **Algorithm Selection**: Choose between BendyRuler, Dijkstra, or hybrid approach
     * - **Path Computation**: Calculate safe alternative route around obstacles
     * - **Validation**: Verify computed path meets safety and mission requirements
     * 
     * ### 3. Navigation Execution Phase
     * - **OA_SUCCESS**: Navigate to intermediate avoidance waypoint
     * - **OA_ERROR**: Fallback to direct navigation with obstacle warnings
     * - **OA_NOT_REQUIRED**: Standard waypoint navigation via base class
     * 
     * ### 4. State Management Phase
     * - Monitor avoidance progress and obstacle clearance
     * - Restore original destination coordinates when avoidance complete
     * - Transition back to normal navigation mode
     * 
     * ## Integration with AP_OAPathPlanner:
     * 
     * The method interfaces with the path planning system through:
     * - `mission_avoidance()`: Primary path planning algorithm interface
     * - `OA_RetState`: State tracking for avoidance progress
     * - `OAPathPlannerUsed`: Algorithm selection and reporting
     * 
     * @return true if navigation update successful and control commands generated
     * @return false if navigation update failed or invalid state detected
     * 
     * @warning Obstacle avoidance failure scenarios:
     *          - Path planning algorithms timeout or fail to converge
     *          - Detected obstacles block all feasible alternative routes
     *          - Vehicle dynamics incompatible with computed avoidance maneuvers
     *          - Sensor failures compromise obstacle detection reliability
     * 
     * @note **Performance Considerations**: This method may invoke computationally
     *       intensive path planning algorithms. Ensure adequate CPU budget and
     *       consider reducing call frequency if performance issues occur.
     * 
     * @note **Failsafe Behavior**: When obstacle avoidance fails, the system
     *       automatically reverts to direct waypoint navigation to maintain
     *       mission progression while alerting operators to the failure.
     * 
     * @see update_wpnav() - Base class implementation
     * @see AP_OAPathPlanner::mission_avoidance() - Core path planning algorithm
     * @see AP_OABendyRuler - BendyRuler algorithm implementation
     * @see AP_OADijkstra - Dijkstra algorithm implementation
     */
    bool update_wpnav() override;

protected:

    // ===============================================================================
    // Obstacle Avoidance State Management and Coordinate Backup System
    // ===============================================================================

    /**
     * @brief Current state of obstacle avoidance path planning
     * 
     * @details Tracks the progress and status of obstacle avoidance operations through
     *          the AP_OAPathPlanner::OA_RetState enumeration. This state variable
     *          determines how the navigation controller interprets and acts upon
     *          obstacle detection and path planning results.
     * 
     * ## State Transitions:
     * - `OA_NOT_REQUIRED` → `OA_PROCESSING`: Obstacles detected, path planning initiated
     * - `OA_PROCESSING` → `OA_SUCCESS`: Valid avoidance path computed successfully  
     * - `OA_PROCESSING` → `OA_ERROR`: Path planning failed, fallback to direct navigation
     * - `OA_SUCCESS` → `OA_NOT_REQUIRED`: Obstacle cleared, returning to normal navigation
     * - `OA_ERROR` → `OA_NOT_REQUIRED`: Error cleared, attempting normal navigation
     * 
     * @note State is reset to OA_NOT_REQUIRED when new destinations are set via
     *       set_wp_destination_NEU_cm() to ensure clean initialization.
     * 
     * @see AP_OAPathPlanner::OA_RetState - State enumeration definition
     */
    AP_OAPathPlanner::OA_RetState _oa_state;

    /**
     * @brief Backup of original waypoint origin coordinates
     * 
     * @details Preserves the original origin coordinates (in North-East-Up format,
     *          centimeters from EKF origin) before obstacle avoidance modifies the
     *          navigation path. This enables restoration of the original mission
     *          geometry when obstacle avoidance is no longer required.
     * 
     * ## Backup and Restoration Lifecycle:
     * 1. **Backup Creation**: Coordinates saved when set_wp_destination_NEU_cm() called
     * 2. **Avoidance Period**: Original coordinates preserved during obstacle navigation
     * 3. **Restoration**: Original coordinates restored when avoidance completes
     * 4. **Cleanup**: Backup cleared when new destinations set
     * 
     * @note Coordinates stored in vehicle North-East-Up reference frame with
     *       distances measured in centimeters from EKF origin point.
     * 
     * @see _destination_oabak_neu_cm - Corresponding destination backup
     * @see _is_terrain_alt_oabak - Terrain altitude interpretation flag
     */
    Vector3f    _origin_oabak_neu_cm;

    /**
     * @brief Backup of original waypoint destination coordinates  
     * 
     * @details Preserves the original destination coordinates (in North-East-Up format,
     *          centimeters from EKF origin) before obstacle avoidance computes alternative
     *          intermediate waypoints. Critical for maintaining mission integrity and
     *          enabling proper restoration when obstacles are cleared.
     * 
     * ## Mission Integrity Preservation:
     * - **Distance Calculation**: Used by get_wp_distance_to_destination_cm() for consistent reporting
     * - **Bearing Reference**: Used by bearing methods to provide stable navigation reference  
     * - **Arrival Detection**: Used by reached_wp_destination() for proper mission progression
     * - **Path Restoration**: Enables seamless return to original mission path
     * 
     * @warning This backup must be maintained throughout the entire obstacle avoidance
     *          process to ensure mission waypoints are not permanently modified by
     *          temporary avoidance maneuvers.
     * 
     * @see _origin_oabak_neu_cm - Corresponding origin backup
     * @see _oa_destination - Current avoidance intermediate destination
     */
    Vector3f    _destination_oabak_neu_cm;

    /**
     * @brief Backup of original next waypoint destination coordinates
     * 
     * @details Preserves the original next destination coordinates for multi-waypoint
     *          mission segments where the path planner needs to consider the entire
     *          route segment for optimal avoidance path computation. Some algorithms
     *          like Dijkstra consider multiple waypoints for path optimization.
     * 
     * ## Multi-Waypoint Path Planning:
     * - **Lookahead Planning**: Enables algorithms to plan beyond current waypoint
     * - **Path Optimization**: Supports optimal path computation across multiple segments
     * - **Smooth Transitions**: Facilitates smooth waypoint transitions after avoidance
     * 
     * @note May be uninitialized if mission contains only single waypoint or if
     *       next waypoint information is not available during path planning.
     * 
     * @see AP_OAPathPlanner::mission_avoidance() - Multi-waypoint path planning interface
     */
    Vector3f    _next_destination_oabak_neu_cm;

    /**
     * @brief Terrain altitude interpretation flag for backup coordinates
     * 
     * @details Preserves the altitude reference frame interpretation for backed-up
     *          coordinates, indicating whether Z-axis values represent altitude above
     *          terrain (true) or altitude above EKF origin (false). Critical for
     *          proper coordinate restoration and terrain following functionality.
     * 
     * ## Altitude Reference Preservation:
     * - **Terrain Following**: Maintains proper terrain-relative altitude interpretation
     * - **Mission Restoration**: Ensures altitude reference consistency after avoidance
     * - **Safety**: Prevents altitude reference frame confusion during coordinate restoration
     * 
     * @warning Incorrect altitude reference interpretation can result in dangerous
     *          altitude commands during coordinate restoration, potentially causing
     *          ground collision or excessive altitude deviations.
     * 
     * @note This flag applies to all backed-up coordinate sets (_origin_oabak_neu_cm,
     *       _destination_oabak_neu_cm, _next_destination_oabak_neu_cm) as they must
     *       maintain consistent altitude reference interpretation.
     */
    bool        _is_terrain_alt_oabak;

    /**
     * @brief Current intermediate destination during obstacle avoidance
     * 
     * @details Contains the dynamically computed intermediate waypoint destination
     *          when obstacle avoidance is active (OA_SUCCESS state). This location
     *          represents the current navigation target that avoids detected obstacles
     *          while progressing toward the original mission destination.
     * 
     * ## Dynamic Path Computation:
     * - **Algorithm Output**: Updated by AP_OAPathPlanner::mission_avoidance() results
     * - **Navigation Target**: Used by get_oa_wp_destination() as current destination
     * - **Temporary Waypoint**: Replaced when obstacles cleared or path recalculated
     * 
     * ## Geographic Coordinate System:
     * - **Format**: Standard ArduPilot Location class (latitude, longitude, altitude)
     * - **Altitude Reference**: May be absolute (AMSL) or terrain-relative
     * - **Precision**: Full geographic precision for accurate navigation
     * 
     * @note This destination is automatically computed and should not be manually
     *       modified. It represents the current best path around detected obstacles.
     * 
     * @see _oa_next_destination - Corresponding next intermediate destination
     * @see get_oa_wp_destination() - Method that returns this location
     */
    Location    _oa_destination;

    /**
     * @brief Next intermediate destination during obstacle avoidance
     * 
     * @details Contains the next intermediate waypoint in the obstacle avoidance path
     *          when multi-waypoint path planning is active. Used by advanced algorithms
     *          like Dijkstra that compute multi-segment paths around complex obstacle
     *          configurations.
     * 
     * ## Advanced Path Planning:
     * - **Multi-Segment Paths**: Supports complex avoidance routes with multiple waypoints
     * - **Path Continuity**: Enables smooth transitions between avoidance segments  
     * - **Algorithm Dependent**: Only populated by algorithms supporting multi-waypoint paths
     * 
     * @note May be uninitialized when using simple algorithms like BendyRuler that
     *       compute single-segment avoidance paths directly to the destination.
     * 
     * @see _oa_destination - Current intermediate destination
     * @see AP_OADijkstra - Algorithm supporting multi-waypoint paths
     */
    Location    _oa_next_destination;
};

#endif  // AC_WPNAV_OA_ENABLED

/**
 * @file AC_WPNav_OA.h
 * 
 * ## Implementation Notes
 * 
 * ### Thread Safety
 * This class is designed for single-threaded execution within the main vehicle
 * control loop. Obstacle avoidance state variables are not protected by mutexes
 * and should not be accessed from multiple threads simultaneously.
 * 
 * ### Performance Considerations  
 * Obstacle avoidance path planning can be computationally intensive, particularly
 * with Dijkstra algorithm on complex obstacle fields. Consider computational
 * budget and reduce update frequency if necessary.
 * 
 * ### Memory Usage
 * The coordinate backup system adds approximately 60 bytes of RAM usage per
 * instance for state variables and coordinate storage.
 * 
 * ### Integration Requirements
 * - **AP_OAPathPlanner**: Core path planning capability must be available
 * - **Obstacle Detection**: Requires sensor inputs for obstacle detection
 * - **Vehicle Dynamics**: Compatible with vehicle agility and response characteristics
 * 
 * ## See Also
 * - `libraries/AC_Avoidance/` - Complete obstacle avoidance subsystem
 * - `libraries/AC_WPNav/AC_WPNav.cpp` - Base waypoint navigation implementation  
 * - ArduPilot Wiki: Object Avoidance documentation
 * - Parameter Reference: OA_* parameter documentation
 * 
 * @version 1.0
 * @since ArduPilot 4.0
 */
