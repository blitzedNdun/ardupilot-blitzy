/**
 * @file avoidance_adsb.h
 * @brief ArduPlane ADS-B collision avoidance system interface
 * 
 * This file defines the ArduPlane-specific implementation of ADS-B collision avoidance,
 * providing real-time traffic monitoring and automatic avoidance maneuvers for fixed-wing aircraft.
 * The system integrates with AP_Avoidance to provide plane-specific collision avoidance behaviors
 * while maintaining flight envelope constraints and operational safety.
 */

#pragma once

#include <AP_Avoidance/AP_Avoidance.h>

#if AP_ADSB_AVOIDANCE_ENABLED

/**
 * @brief ArduPlane ADS-B collision avoidance system
 * 
 * @details The AP_Avoidance_Plane class provides fixed-wing aircraft specific implementation
 *          of ADS-B collision avoidance algorithms. It extends the base AP_Avoidance framework
 *          with plane-specific behaviors including:
 *          
 *          - Fixed-wing flight envelope constraints for avoidance maneuvers
 *          - Vertical and horizontal avoidance coordination optimized for plane dynamics
 *          - Integration with ArduPlane flight modes and navigation systems
 *          - Ground operation safety interlocks preventing avoidance while landed
 *          
 *          The system continuously monitors ADS-B traffic and executes collision avoidance
 *          maneuvers when potential conflicts are detected, automatically returning to
 *          normal flight operations after threats are resolved.
 * 
 * @note This system requires ADS-B receiver hardware and valid traffic data for operation
 * @warning Collision avoidance is not guaranteed - maintain visual flight rules and ATC separation
 * 
 * Architecture:
 * - Inherits core avoidance logic from AP_Avoidance base class
 * - Implements plane-specific override methods for avoidance and recovery
 * - Coordinates with ArduPlane flight modes for seamless integration
 * - Provides both vertical and horizontal avoidance strategies
 * 
 * Integration Requirements:
 * - ADS-B receiver connected via MAVLink or serial interface
 * - ADSB_ENABLE parameter set to 1 for basic operation
 * - AVOID_ENABLE parameter configured for desired avoidance types
 * - Sufficient GPS accuracy for position-based collision calculations
 * 
 * Configuration Parameters:
 * - ADSB_LIST_MAX: Maximum number of tracked aircraft (default: 25)
 * - AVOID_MARGIN: Minimum separation distance in meters (default: 500m)
 * - AVOID_BEHAVE: Avoidance behavior bitmask for enabled maneuver types
 * - AVOID_ANGLE_MAX: Maximum avoidance turn angle in degrees (default: 45°)
 */
class AP_Avoidance_Plane : public AP_Avoidance {
public:

    /**
     * @brief Inherit constructors from base AP_Avoidance class
     * 
     * @details Enables construction of AP_Avoidance_Plane using any constructor
     *          available in the base AP_Avoidance class. This provides seamless
     *          initialization while maintaining plane-specific behavior overrides.
     */
    using AP_Avoidance::AP_Avoidance;

    /**
     * @brief Prevent object copying for singleton safety
     * 
     * @details Collision avoidance system maintains critical flight state and should
     *          not be copied. This macro prevents accidental copying that could lead
     *          to inconsistent avoidance behavior or duplicate traffic processing.
     * 
     * @warning Attempting to copy this object will result in compilation error
     */
    CLASS_NO_COPY(AP_Avoidance_Plane);

protected:
    /**
     * @brief Execute collision avoidance maneuver for detected traffic conflict
     * 
     * @details Implements ArduPlane-specific collision avoidance logic when a traffic
     *          conflict is detected. Evaluates the requested avoidance action against
     *          plane flight envelope constraints and current operational state.
     *          Prevents avoidance maneuvers while landed or in inappropriate flight modes.
     * 
     * @param[in] obstacle Pointer to obstacle data containing traffic position, velocity, and threat assessment
     * @param[in] requested_action Recommended collision avoidance action from base avoidance system
     * 
     * @return MAV_COLLISION_ACTION Actual avoidance action taken, may differ from requested based on flight constraints
     * 
     * @note This method is called at high frequency during active avoidance scenarios
     * @warning Avoidance actions may override pilot commands during critical conflict situations
     * 
     * Avoidance Actions:
     * - MAV_COLLISION_ACTION_NONE: No action required, continue normal flight
     * - MAV_COLLISION_ACTION_REPORT: Log conflict but take no evasive action
     * - MAV_COLLISION_ACTION_ASCEND_OR_DESCEND: Execute vertical avoidance maneuver
     * - MAV_COLLISION_ACTION_MOVE_HORIZONTALLY: Execute horizontal turn avoidance
     * - MAV_COLLISION_ACTION_MOVE_PERPENDICULAR: Complex perpendicular avoidance
     * - MAV_COLLISION_ACTION_RTL: Return to launch as emergency avoidance
     * - MAV_COLLISION_ACTION_HOVER: Not applicable to fixed-wing aircraft
     */
    MAV_COLLISION_ACTION handle_avoidance(const AP_Avoidance::Obstacle *obstacle, MAV_COLLISION_ACTION requested_action) override;

    /**
     * @brief Handle recovery from collision avoidance back to normal flight operations
     * 
     * @details Implements plane-specific recovery procedures after collision avoidance
     *          maneuvers are complete. Manages flight mode transitions and restores
     *          pre-avoidance flight path when traffic conflicts are resolved.
     * 
     * @param[in] recovery_action Type of recovery action to execute based on avoidance scenario
     * 
     * @note Recovery actions vary based on the original flight mode and avoidance type executed
     * @warning Recovery may take several seconds as aircraft returns to original flight path
     * 
     * Recovery Actions:
     * - RECOVERY_RESUME_MISSION: Return to waypoint navigation at point of interruption
     * - RECOVERY_RTL: Continue return-to-launch procedures
     * - RECOVERY_CONTINUE_IN_AVOID_ADSB: Maintain avoidance mode until manual intervention
     * - RECOVERY_RETURN_TO_PREVIOUS_MODE: Restore flight mode active before avoidance began
     */
    void handle_recovery(RecoveryAction recovery_action) override;

    /**
     * @brief Validate current flight mode supports ADS-B avoidance operations
     * 
     * @details Checks if the current ArduPlane flight mode is compatible with collision
     *          avoidance operations. Some modes like MANUAL or LAND may not be appropriate
     *          for automatic avoidance maneuvers. Optionally attempts to change to
     *          AVOID_ADSB mode if current mode is incompatible.
     * 
     * @param[in] allow_mode_change If true, attempt to change to AVOID_ADSB mode when current mode incompatible
     * 
     * @return true if current mode supports avoidance or mode change successful, false otherwise
     * 
     * @note MANUAL and LAND modes typically do not allow automatic avoidance maneuvers
     * @warning Mode changes during avoidance may cause temporary flight path deviations
     * 
     * Compatible Modes:
     * - AUTO: Full waypoint navigation with avoidance capability
     * - GUIDED: Guided mode with collision avoidance integration
     * - LOITER: Position hold with avoidance maneuvers
     * - CRUISE: Cruise mode with heading adjustments for avoidance
     * - AVOID_ADSB: Dedicated collision avoidance mode
     */
    bool check_flightmode(bool allow_mode_change);

    /**
     * @brief Execute vertical collision avoidance maneuver
     * 
     * @details Implements altitude-based collision avoidance for traffic conflicts
     *          that can be resolved through climbing or descending maneuvers.
     *          Evaluates aircraft performance limitations, terrain constraints,
     *          and airspace restrictions before executing vertical avoidance.
     * 
     * @param[in] obstacle Pointer to obstacle data with traffic altitude and vertical rate
     * @param[in] allow_mode_change If true, permit flight mode changes to support vertical maneuvers
     * @param[out] new_loc Modified target location with adjusted altitude for avoidance
     * 
     * @return true if vertical avoidance maneuver successfully planned and executable, false otherwise
     * 
     * @note Vertical avoidance considers aircraft climb/descent performance and stall margins
     * @warning Terrain and obstacle clearance must be maintained during vertical avoidance
     * 
     * Vertical Avoidance Considerations:
     * - Maximum climb/descent rates based on aircraft performance
     * - Minimum altitude constraints from terrain and obstacles
     * - Maximum altitude limits from airspace restrictions
     * - Aircraft stall speed margins during climb maneuvers
     * - Fuel consumption impact of altitude changes
     */
    bool handle_avoidance_vertical(const AP_Avoidance::Obstacle *obstacle, bool allow_mode_change, Location &new_loc);

    /**
     * @brief Execute horizontal collision avoidance maneuver
     * 
     * @details Implements lateral collision avoidance through heading changes and
     *          horizontal displacement maneuvers. Calculates optimal turn direction
     *          and magnitude to resolve traffic conflicts while maintaining aircraft
     *          within flight envelope limitations and operational constraints.
     * 
     * @param[in] obstacle Pointer to obstacle data with traffic bearing and horizontal geometry
     * @param[in] allow_mode_change If true, permit flight mode changes to support horizontal maneuvers
     * @param[out] new_loc Modified target location with adjusted horizontal position for avoidance
     * 
     * @return true if horizontal avoidance maneuver successfully planned and executable, false otherwise
     * 
     * @note Horizontal avoidance considers maximum bank angles and turn rates for aircraft type
     * @warning Sharp turns may cause temporary altitude loss or airspeed variations
     * 
     * Horizontal Avoidance Considerations:
     * - Maximum bank angle limits to prevent stall during turns
     * - Turn radius calculations based on current airspeed
     * - Geofence boundaries and no-fly zone constraints
     * - Traffic resolution advisory compliance (TCAS-like behavior)
     * - Return path planning to original flight trajectory
     * - Minimum separation distance maintenance throughout maneuver
     */
    bool handle_avoidance_horizontal(const AP_Avoidance::Obstacle *obstacle, bool allow_mode_change, Location &new_loc);

    /**
     * @brief Previous flight mode before collision avoidance activation
     * 
     * @details Stores the flight control mode that was active before collision
     *          avoidance procedures began. Used during recovery operations to
     *          restore normal flight operations after traffic conflicts are resolved.
     *          Defaults to RTL mode for safety if previous mode cannot be determined.
     * 
     * @note Updated automatically when avoidance mode is entered
     * @warning Should not be modified directly outside of avoidance state management
     * 
     * Mode Restoration Priority:
     * 1. Store actual previous mode when avoidance begins
     * 2. Restore to stored mode during normal recovery
     * 3. Default to RTL if previous mode is invalid or unsafe
     * 4. Require pilot intervention if automatic restoration fails
     */
    enum Mode::Number prev_control_mode_number = Mode::Number::RTL;
};

#endif  // AP_ADSB_AVOIDANCE_ENABLED
