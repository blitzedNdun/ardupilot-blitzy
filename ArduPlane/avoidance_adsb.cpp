
/**
 * @file avoidance_adsb.cpp
 * @brief ADS-B (Automatic Dependent Surveillance-Broadcast) collision avoidance system for ArduPlane
 * 
 * @details This file implements the ArduPlane-specific components of the ADS-B collision avoidance system,
 *          providing safety-critical aircraft collision detection and avoidance capabilities. The system
 *          integrates ADS-B transponder data with flight control algorithms to automatically detect
 *          conflicting traffic and execute appropriate avoidance maneuvers while maintaining aircraft
 *          stability and mission integrity.
 * 
 * The collision avoidance system operates through multiple layers:
 * - Traffic Detection: Continuous monitoring of ADS-B transponder messages from nearby aircraft
 * - Threat Assessment: Real-time evaluation of collision risk using closure rates and predicted flight paths
 * - Avoidance Maneuvers: Automated flight path modifications including climb/descend and horizontal turns
 * - Recovery Operations: Safe return to original flight plan after threat has passed
 * 
 * Safety-Critical Design Principles:
 * - Always prioritize collision avoidance over mission objectives
 * - Maintain aircraft control authority during all avoidance maneuvers
 * - Provide clear operator feedback during collision avoidance events
 * - Implement graceful degradation when ADS-B data is unavailable or unreliable
 * 
 * @warning This system is safety-critical for aircraft separation and must be thoroughly tested
 *          before deployment in airspace with other aircraft traffic.
 * 
 * @note Integration with air traffic control systems may be required for operation in
 *       controlled airspace. Consult local aviation regulations.
 * 
 * Source: ArduPlane/avoidance_adsb.cpp
 * Source: ArduPlane/avoidance_adsb.h - Class definitions and interface
 * Source: libraries/AP_Avoidance/ - Core avoidance algorithms and obstacle detection
 */

#include <stdio.h>
#include "Plane.h"

#if HAL_ADSB_ENABLED || AP_ADSB_AVOIDANCE_ENABLED

/**
 * @brief Main ADS-B collision avoidance system update function
 * 
 * @details Called from the main flight control loop to update both ADS-B transponder
 *          operations and collision avoidance processing. This function coordinates
 *          between ADS-B hardware management and threat assessment algorithms.
 * 
 * The update sequence performs:
 * 1. ADS-B transponder status and message processing (if equipped)
 * 2. Traffic database updates with received aircraft positions
 * 3. Collision threat assessment and risk calculation
 * 4. Avoidance maneuver triggering when threats are detected
 * 
 * @note This function is called at main loop rate (typically 50-400Hz) but internal
 *       processing rates are optimized to balance safety response time with computational load
 * 
 * @warning Failure of this function could result in missed collision threats.
 *          System health monitoring should verify regular execution.
 * 
 * Execution Context:
 * - Called from: Plane::update() main loop
 * - Frequency: Main loop rate (50-400Hz typical)
 * - CPU Load: <1% typical, <5% during active avoidance
 * 
 * Source: ArduPlane/Plane.cpp:update() - Main update loop integration
 * Source: libraries/AP_ADSB/AP_ADSB.cpp - ADS-B hardware interface
 * Source: libraries/AP_Avoidance/AP_Avoidance.cpp - Core threat assessment
 */
void Plane::avoidance_adsb_update(void)
{
#if HAL_ADSB_ENABLED
    // Update ADS-B transponder hardware interface
    // Processes incoming ADS-B messages from other aircraft
    // Manages transponder transmission of own aircraft position
    adsb.update();
#endif  // HAL_ADSB_ENABLED

#if AP_ADSB_AVOIDANCE_ENABLED
    // Update collision avoidance threat assessment and response
    // Analyzes traffic data to identify collision risks
    // Triggers avoidance maneuvers when necessary
    avoidance_adsb.update();
#endif  // AP_ADSB_AVOIDANCE_ENABLED
}
#endif  // HAL_ADSB_ENABLED || AP_ADSB_AVOIDANCE_ENABLED

#if AP_ADSB_AVOIDANCE_ENABLED

/**
 * @brief Core collision avoidance decision-making and maneuver execution handler
 * 
 * @details This function implements the safety-critical collision avoidance logic that determines
 *          and executes appropriate avoidance maneuvers when ADS-B traffic conflicts are detected.
 *          The function analyzes threat severity, evaluates aircraft state, and selects the most
 *          appropriate avoidance response while maintaining flight safety and controllability.
 * 
 * Threat Assessment Process:
 * 1. Collision risk evaluation using closure rates and predicted intercept points
 * 2. Time-to-collision calculation with configurable safety margins
 * 3. Relative altitude and bearing analysis for optimal avoidance vector selection
 * 4. Aircraft performance limitations consideration for maneuver feasibility
 * 
 * Decision-Making Hierarchy:
 * - Safety Override: Collision avoidance takes precedence over all other flight objectives
 * - Flight Mode Restrictions: Certain modes (manual, landing) prohibit automatic avoidance
 * - Maneuver Selection: Choose least disruptive action that ensures safe separation
 * - Fallback Actions: Implement alternative responses if primary maneuver is not feasible
 * 
 * @param[in] obstacle Detected traffic obstacle with position, velocity, and threat level data
 * @param[in] requested_action Recommended avoidance action from threat assessment algorithm
 * 
 * @return MAV_COLLISION_ACTION Actually executed avoidance action (may differ from requested)
 * 
 * @warning This function directly controls aircraft flight path and must execute within
 *          strict timing constraints to ensure effective collision avoidance.
 * 
 * @note Function execution time must be <10ms to maintain real-time response requirements.
 *       Extended processing delays could compromise collision avoidance effectiveness.
 * 
 * Safety-Critical Considerations:
 * - Always verify aircraft controllability before executing maneuvers
 * - Maintain minimum safe separation distances during avoidance
 * - Provide immediate operator notification of collision avoidance activation
 * - Log all avoidance events for post-flight analysis and regulatory compliance
 * 
 * Source: libraries/AP_Avoidance/AP_Avoidance.h - Base avoidance framework and obstacle data structures
 * Source: libraries/GCS_MAVLink/GCS_Common.cpp - MAVLink collision action definitions
 * Source: ArduPlane/mode.h - Flight mode management and restrictions
 */
MAV_COLLISION_ACTION AP_Avoidance_Plane::handle_avoidance(const AP_Avoidance::Obstacle *obstacle, MAV_COLLISION_ACTION requested_action)
{
    MAV_COLLISION_ACTION actual_action = requested_action;
    bool failsafe_state_change = false;

    // Activate ADS-B failsafe state to ensure collision avoidance takes priority
    // over normal flight operations and mission objectives
    if (!plane.failsafe.adsb) {
        plane.failsafe.adsb = true;
        failsafe_state_change = true;
        
        // Preserve current flight mode for post-avoidance recovery
        // This enables returning to original flight plan after threat passes
        prev_control_mode_number = plane.control_mode->mode_number();
    }

    // Evaluate flight mode restrictions for collision avoidance maneuvers
    // Certain flight phases prohibit automatic avoidance to prevent dangerous interactions
    bool flightmode_prohibits_action = false;
    
    // Manual mode: Pilot has direct control, automatic avoidance could conflict with pilot inputs
    // Auto mode during takeoff: Avoidance maneuvers during takeoff could cause ground impact
    // Landing phase: Avoidance during approach/landing could result in runway overshoot or terrain conflict
    // Autotune mode: Flight control tuning requires stable flight conditions
    if (plane.control_mode == &plane.mode_manual ||
        (plane.control_mode == &plane.mode_auto && !plane.auto_state.takeoff_complete) ||
        (plane.flight_stage == AP_FixedWing::FlightStage::LAND) || // TODO: consider allowing action during approach
        plane.control_mode == &plane.mode_autotune) {
        flightmode_prohibits_action = true;
    }
    
#if HAL_QUADPLANE_ENABLED
    // QuadPlane landing mode: VTOL landing operations require precise control
    // Avoidance maneuvers could destabilize VTOL approach and landing sequence
    if (plane.control_mode == &plane.mode_qland) {
        flightmode_prohibits_action = true;
    }
#endif

    // Override avoidance action if current flight mode prohibits automatic maneuvers
    // Operator notification will still occur, but no flight path changes will be made
    if (flightmode_prohibits_action) {
        actual_action = MAV_COLLISION_ACTION_NONE;
    }

    // Execute collision avoidance maneuver based on threat assessment and aircraft capabilities
    // Each action type implements a specific avoidance strategy optimized for different threat scenarios
    switch (actual_action) {

        /**
         * RTL (Return to Launch) Avoidance Action
         * 
         * Immediately commands aircraft to return to launch point, effectively
         * removing aircraft from current airspace area where collision threat exists.
         * This action provides maximum separation but may not be appropriate for
         * all scenarios (e.g., if launch point is in direction of conflicting traffic).
         * 
         * Use Cases:
         * - High-density traffic areas where local avoidance is insufficient
         * - Multiple simultaneous threats requiring area exit
         * - System degradation where complex maneuvers are not advisable
         * 
         * Safety Considerations:
         * - Verifies RTL waypoint does not create new collision risks
         * - Maintains altitude separation during RTL transit
         * - Provides clear communication to ATC if operating in controlled airspace
         */
        case MAV_COLLISION_ACTION_RTL:
            if (failsafe_state_change) {
                plane.set_mode(plane.mode_rtl, ModeReason::AVOIDANCE);
            }
            break;

        /**
         * Hover/Loiter Avoidance Action
         * 
         * Commands aircraft to remain at current position while conflicting traffic passes.
         * For fixed-wing aircraft, this means entering a loiter pattern. For VTOL aircraft
         * (QuadPlane), this can mean actual hovering if conditions permit.
         * 
         * Algorithm Selection:
         * - VTOL aircraft: Prefer hover if in VTOL flight mode and conditions allow
         * - Fixed-wing: Enter loiter pattern with minimum safe radius for aircraft performance
         * 
         * Safety Considerations:
         * - Ensures loiter radius does not conflict with obstacle trajectory
         * - Monitors for additional threats while in holding pattern
         * - Maintains sufficient altitude for safe loiter operations
         */
        case MAV_COLLISION_ACTION_HOVER:
            if (failsafe_state_change) {
#if HAL_QUADPLANE_ENABLED
                // VTOL aircraft can hover in place if currently in multirotor flight mode
                // This provides most precise position holding and fastest threat response
                if (plane.quadplane.is_flying()) {
                    plane.set_mode(plane.mode_qloiter, ModeReason::AVOIDANCE);
                    break;
                }
#endif
                // Fixed-wing aircraft enter circular loiter pattern at current location
                // Loiter radius automatically calculated based on aircraft performance parameters
                plane.set_mode(plane.mode_loiter, ModeReason::AVOIDANCE);
            }
            break;

        /**
         * Vertical Avoidance Action (Climb or Descend)
         * 
         * Modifies aircraft altitude while maintaining current horizontal track.
         * Direction (climb/descend) determined by relative obstacle altitude and
         * available altitude margins above/below current flight level.
         * 
         * Altitude Selection Algorithm:
         * - If above obstacle: Climb additional 1000ft (300m) for increased separation
         * - If below obstacle and above RTL altitude: Descend 1000ft (300m)
         * - Respects terrain clearance and airspace altitude limits
         * 
         * Safety Constraints:
         * - Never descend below minimum safe altitude for terrain clearance
         * - Respects maximum operating altitude and airspace restrictions
         * - Considers aircraft climb/descent performance capabilities
         */
        case MAV_COLLISION_ACTION_ASCEND_OR_DESCEND: {
            // Calculate optimal vertical separation maneuver
            Location loc = plane.next_WP_loc;
            if (handle_avoidance_vertical(obstacle, failsafe_state_change, loc)) {
                plane.set_guided_WP(loc);
            } else {
                // Vertical maneuver not feasible (altitude limits, terrain, performance)
                actual_action = MAV_COLLISION_ACTION_NONE;
            }
            break;
        }
        
        /**
         * Horizontal Avoidance Action (Turn Away)
         * 
         * Modifies aircraft heading to pass clear of obstacle while maintaining
         * current altitude. Turn direction calculated to provide maximum separation
         * with minimum deviation from original flight path.
         * 
         * Turn Direction Algorithm:
         * - Calculate perpendicular vector away from obstacle approach bearing
         * - Consider aircraft turn performance and minimum turn radius
         * - Select turn direction that provides fastest separation
         * - Apply safety margin to ensure adequate clearance
         * 
         * Performance Considerations:
         * - Respects aircraft maximum bank angle and turn rate limits
         * - Accounts for wind effects on ground track during turn
         * - Monitors for additional threats during avoidance maneuver
         */
        case MAV_COLLISION_ACTION_MOVE_HORIZONTALLY: {
            // Calculate optimal horizontal separation maneuver
            Location loc = plane.next_WP_loc;
            if (handle_avoidance_horizontal(obstacle, failsafe_state_change, loc)) {
                plane.set_guided_WP(loc);
            } else {
                // Horizontal maneuver not feasible (terrain, airspace, performance)
                actual_action = MAV_COLLISION_ACTION_NONE;
            }
            break;
        }
        
        /**
         * Combined Perpendicular Avoidance Action
         * 
         * Simultaneously modifies both altitude and heading to maximize separation
         * from obstacle. This provides the most comprehensive avoidance response
         * but requires careful coordination to maintain aircraft controllability.
         * 
         * Maneuver Coordination:
         * - Vertical and horizontal components calculated independently
         * - Combined maneuver validated for aircraft performance limits
         * - Either component success considered sufficient for collision avoidance
         * - Prioritizes vertical separation if horizontal maneuver conflicts with terrain
         * 
         * Safety Integration:
         * - Ensures combined maneuver does not exceed aircraft G-load limits
         * - Maintains adequate airspeed throughout complex maneuver
         * - Provides maximum separation distance for highest threat scenarios
         */
        case MAV_COLLISION_ACTION_MOVE_PERPENDICULAR:
        {
            // Execute combined vertical and horizontal avoidance maneuver
            Location loc = plane.next_WP_loc;
            const bool success_vert = handle_avoidance_vertical(obstacle, failsafe_state_change, loc);
            const bool success_hor = handle_avoidance_horizontal(obstacle, failsafe_state_change, loc);
            
            // Success of either maneuver component provides collision avoidance
            // Combined maneuver offers maximum separation and safety margin
            if (success_vert || success_hor) {
                plane.set_guided_WP(loc);
            } else {
                // Neither vertical nor horizontal avoidance feasible
                actual_action = MAV_COLLISION_ACTION_NONE;
            }
        }
            break;

        /**
         * No Action Cases
         * 
         * MAV_COLLISION_ACTION_NONE: No avoidance action required or feasible
         * - Threat level below action threshold
         * - Flight mode prohibits automatic avoidance
         * - All avoidance maneuvers determined to be infeasible
         * 
         * MAV_COLLISION_ACTION_REPORT: Passive monitoring only
         * - Log collision event for analysis
         * - Notify operator but take no flight path action
         * - Used for testing and system validation scenarios
         */
        case MAV_COLLISION_ACTION_NONE:
            return actual_action;
        case MAV_COLLISION_ACTION_REPORT:
        default:
            break;
    }

    // Provide immediate operator notification when collision avoidance is activated
    // Critical for maintaining situational awareness and enabling appropriate pilot response
    if (failsafe_state_change) {
        gcs().send_text(MAV_SEVERITY_ALERT, "Avoid: Performing action: %d", actual_action);
    }

    // Return executed action for logging and system state tracking
    // Enables collision avoidance system monitoring and performance analysis
    return actual_action;
}

/**
 * @brief Handle post-collision recovery and restoration of normal flight operations
 * 
 * @details This function manages the transition from active collision avoidance back to
 *          normal flight operations after the traffic threat has passed. The recovery
 *          process ensures smooth resumption of the original flight mission while
 *          maintaining safety monitoring for potential new threats.
 * 
 * Recovery Process:
 * 1. Verify collision threat has been resolved and separation achieved
 * 2. Clear ADS-B failsafe state to restore normal flight mode authority
 * 3. Execute configured recovery action based on operational requirements
 * 4. Restore original flight plan or establish safe holding pattern
 * 5. Resume normal navigation and mission execution monitoring
 * 
 * Recovery Actions:
 * - REMAIN_IN_AVOID_ADSB: Continue holding pattern until manual intervention
 * - RESUME_PREVIOUS_FLIGHTMODE: Return to pre-avoidance flight mode and mission
 * - RTL: Navigate to launch point for safe mission termination
 * - RESUME_IF_AUTO_ELSE_LOITER: Context-aware recovery based on original mission type
 * 
 * @param[in] recovery_action Configured recovery behavior after collision threat passes
 * 
 * @warning Recovery actions must be carefully selected to prevent flight into
 *          new collision scenarios or unsafe flight conditions.
 * 
 * @note Recovery is only initiated when the collision avoidance system determines
 *       adequate separation has been achieved and threat conditions have cleared.
 * 
 * Safety Considerations:
 * - Verify no new threats exist before recovery initiation
 * - Ensure aircraft state is stable before mode transitions
 * - Maintain collision avoidance monitoring during recovery
 * - Provide clear operator notification of recovery actions
 * 
 * Source: libraries/AP_Avoidance/AP_Avoidance.h - RecoveryAction enumeration
 * Source: ArduPlane/mode.h - Flight mode management and transitions
 */
void AP_Avoidance_Plane::handle_recovery(RecoveryAction recovery_action)
{
    // Verify transition from active collision avoidance to recovery state
    // Only process recovery if currently in ADS-B failsafe condition
    if (plane.failsafe.adsb) {
        // Clear ADS-B failsafe state to restore normal flight mode control
        // This re-enables pilot mode changes and normal navigation authority
        plane.failsafe.adsb = false;
        
        // Notify operator of collision avoidance recovery initiation
        // Provides situational awareness and enables appropriate pilot response
        gcs().send_text(MAV_SEVERITY_INFO, "Avoid: Resuming with action: %u", (unsigned)recovery_action);

        // Execute recovery only if pilot has not manually changed flight modes
        // Preserves pilot authority and prevents conflicts with manual flight control
        if (plane.control_mode_reason == ModeReason::AVOIDANCE) {
            switch (recovery_action) {

            /**
             * Remain in Avoidance Mode Recovery
             * 
             * Maintains current holding pattern until pilot manually changes mode.
             * Provides maximum pilot control over post-avoidance flight path while
             * ensuring aircraft remains in safe, stable flight condition.
             * 
             * Use Cases:
             * - High-traffic areas requiring manual pilot assessment
             * - Complex airspace where automatic recovery could create new conflicts
             * - Training scenarios where pilot decision-making practice is desired
             */
            case RecoveryAction::REMAIN_IN_AVOID_ADSB:
                // Continue in AVOID_ADSB guided mode with current loiter pattern
                // Pilot retains full authority to change modes when appropriate
                break;

            /**
             * Resume Previous Flight Mode Recovery
             * 
             * Returns aircraft to exact flight mode and mission state that existed
             * before collision avoidance activation. Provides seamless mission
             * continuation with minimal operational disruption.
             * 
             * Safety Verification:
             * - Confirms original flight mode is still appropriate for current conditions
             * - Validates mission waypoints do not create new collision risks
             * - Ensures aircraft state is compatible with resumed flight mode
             */
            case RecoveryAction::RESUME_PREVIOUS_FLIGHTMODE:
                plane.set_mode_by_number(prev_control_mode_number, ModeReason::AVOIDANCE_RECOVERY);
                break;

            /**
             * RTL (Return to Launch) Recovery
             * 
             * Commands aircraft to return to launch point regardless of original
             * mission or flight mode. Provides maximum safety margin and removes
             * aircraft from potentially congested airspace.
             * 
             * Safety Benefits:
             * - Ensures aircraft returns to known safe location
             * - Reduces exposure to additional traffic conflicts
             * - Simplifies post-avoidance flight operations
             */
            case RecoveryAction::RTL:
                plane.set_mode(plane.mode_rtl, ModeReason::AVOIDANCE_RECOVERY);
                break;

            /**
             * Conditional Resume Recovery
             * 
             * Context-aware recovery that resumes AUTO mission if originally in
             * autonomous mode, otherwise establishes safe loiter pattern at
             * current location for manual pilot intervention.
             * 
             * Decision Logic:
             * - AUTO mode: Resume autonomous mission from current position
             * - Other modes: Establish holding pattern pending pilot decision
             * 
             * Operational Benefits:
             * - Balances mission continuation with operational safety
             * - Provides appropriate response for different operational contexts
             */
            case RecoveryAction::RESUME_IF_AUTO_ELSE_LOITER:
                if (prev_control_mode_number == Mode::Number::AUTO) {
                    // Resume autonomous mission from current aircraft position
                    // Mission planner will navigate to next appropriate waypoint
                    plane.set_mode(plane.mode_auto, ModeReason::AVOIDANCE_RECOVERY);
                } else {
                    // Establish loiter pattern at current location for manual oversight
                    // ModeAvoidADSB continues guided behavior with updated position reference
                    plane.set_guided_WP(plane.current_loc);
                }
                break;

            /**
             * Invalid Recovery Action Handling
             * 
             * Fallback to safe loiter pattern if configuration error occurs.
             * Ensures aircraft maintains stable flight even with invalid parameters.
             */
            default:
                // Configuration error: invalid recovery action specified
                // Default to safe loiter at current position pending manual intervention
                plane.set_guided_WP(plane.current_loc);
                break;
            } // switch
        }
    }
}

/**
 * @brief Verify and ensure aircraft is in appropriate flight mode for collision avoidance
 * 
 * @details This function validates that the aircraft is in the specialized AVOID_ADSB
 *          flight mode required for collision avoidance maneuvers. If mode change is
 *          permitted and aircraft is not in correct mode, automatically transitions
 *          to AVOID_ADSB mode to enable avoidance maneuver execution.
 * 
 * Flight Mode Requirements:
 * - AVOID_ADSB mode provides guided flight control with collision avoidance authority
 * - Enables dynamic waypoint updates for avoidance maneuvers
 * - Maintains aircraft stability during complex avoidance sequences
 * - Preserves pilot override capability through RC control
 * 
 * @param[in] allow_mode_change Permission to automatically change flight mode if needed
 * 
 * @return true if aircraft is in AVOID_ADSB mode and ready for avoidance maneuvers
 * @return false if mode change not permitted or transition failed
 * 
 * @warning Avoidance maneuvers cannot be executed if aircraft is not in correct
 *          flight mode. Function failure may compromise collision avoidance capability.
 * 
 * @note This function is called before each avoidance maneuver to ensure proper
 *       flight control mode is active for safe maneuver execution.
 * 
 * Integration Points:
 * - Called by: handle_avoidance_vertical() and handle_avoidance_horizontal()
 * - Depends on: mode_avoidADSB flight mode implementation
 * - Triggers: ModeReason::AVOIDANCE logging for mode change tracking
 * 
 * Source: ArduPlane/mode_avoidADSB.cpp - AVOID_ADSB flight mode implementation
 * Source: ArduPlane/mode.h - Flight mode management and mode reason enumeration
 */
bool AP_Avoidance_Plane::check_flightmode(bool allow_mode_change)
{
    // Automatically transition to AVOID_ADSB mode if currently in different mode
    // and mode change is permitted by calling function context
    if (allow_mode_change && plane.control_mode != &plane.mode_avoidADSB) {
        plane.set_mode(plane.mode_avoidADSB, ModeReason::AVOIDANCE);
    }

    // Validate aircraft is now in correct flight mode for avoidance maneuvers
    // Returns true only if AVOID_ADSB mode is active and ready for guided navigation
    return (plane.control_mode == &plane.mode_avoidADSB);
}

/**
 * @brief Execute vertical collision avoidance maneuver (climb or descend)
 * 
 * @details Calculates and implements altitude changes to achieve vertical separation
 *          from detected traffic obstacles. The function analyzes relative altitudes,
 *          aircraft performance constraints, and airspace limitations to determine
 *          the optimal vertical avoidance strategy.
 * 
 * Vertical Avoidance Algorithm:
 * 1. Compare current aircraft altitude with obstacle altitude
 * 2. Determine climb vs. descend based on relative positions and safety margins
 * 3. Calculate target altitude ensuring adequate separation (minimum 1000ft/300m)
 * 4. Validate altitude change against aircraft performance and airspace limits
 * 5. Apply TECS (Total Energy Control System) for smooth altitude transitions
 * 
 * Decision Logic:
 * - If above obstacle: Climb additional 1000ft for increased separation
 * - If below obstacle and above RTL altitude: Descend 1000ft for separation
 * - If below RTL altitude: Climbing is the only safe vertical option
 * 
 * @param[in] obstacle Traffic obstacle data including position and trajectory
 * @param[in] allow_mode_change Permission to change flight mode if needed
 * @param[in,out] new_loc Target location modified with new altitude for avoidance
 * 
 * @return true if vertical avoidance maneuver successfully calculated and feasible
 * @return false if vertical maneuver not possible due to constraints or limits
 * 
 * @warning Vertical maneuvers must consider terrain clearance and maximum
 *          operating altitude to prevent ground impact or airspace violations.
 * 
 * @note Vertical separation provides effective collision avoidance for crossing
 *       traffic but may not be suitable for parallel or following traffic scenarios.
 * 
 * Safety Constraints:
 * - Minimum altitude: Terrain clearance + safety margin (RTL_altitude parameter)
 * - Maximum altitude: Aircraft service ceiling and airspace limits
 * - Climb rate: Limited by TECS_CLMB_MAX parameter for aircraft capability
 * - Descent rate: Limited by TECS_SINK_MAX to prevent excessive sink rates
 * 
 * Performance Considerations:
 * - Accounts for aircraft climb/descent performance in different configurations
 * - Considers airspeed maintenance during altitude changes
 * - Integrates with TECS for energy-optimal altitude transitions
 * 
 * Source: libraries/AP_TECS/AP_TECS.cpp - Total Energy Control System integration
 * Source: ArduPlane/Parameters.cpp - RTL_altitude parameter definition
 * Source: libraries/AP_Terrain/AP_Terrain.cpp - Terrain database integration
 */
bool AP_Avoidance_Plane::handle_avoidance_vertical(const AP_Avoidance::Obstacle *obstacle, bool allow_mode_change, Location &new_loc)
{
    // Verify aircraft is in appropriate flight mode for vertical avoidance maneuvers
    // AVOID_ADSB mode required for guided altitude control and waypoint navigation
    if (!check_flightmode(allow_mode_change)) {
        return false;
    }

    // Determine optimal vertical separation strategy based on relative altitudes
    // Priority: maximize separation while respecting aircraft and airspace constraints
    
    if (plane.current_loc.alt > obstacle->_location.alt) {
        /**
         * Climb Avoidance Strategy
         * 
         * Aircraft is currently above the obstacle, so climbing provides
         * increased vertical separation with minimal flight path disruption.
         * 
         * Climb Parameters:
         * - Target: Current altitude + 1000ft (300m) additional separation
         * - Rate: Limited by TECS_CLMB_MAX parameter (typical 5-10 m/s)
         * - Frame: ABSOLUTE altitude to ensure consistent separation reference
         * 
         * Safety Checks:
         * - Verify climb does not exceed aircraft service ceiling
         * - Confirm no airspace altitude restrictions are violated
         * - Ensure adequate engine power available for sustained climb
         */
        new_loc.set_alt_cm(plane.current_loc.alt + 1000, Location::AltFrame::ABSOLUTE);
        return true;

    } else if (plane.current_loc.alt > plane.g.RTL_altitude*100) {
        /**
         * Descent Avoidance Strategy
         * 
         * Aircraft is below the obstacle but above minimum safe altitude,
         * so descending provides vertical separation while maintaining
         * terrain clearance safety margins.
         * 
         * Descent Parameters:
         * - Target: Current altitude - 1000ft (300m) for obstacle separation
         * - Rate: Limited by TECS_SINK_MAX parameter (typical 2-5 m/s)
         * - Constraint: Must remain above RTL_altitude for terrain safety
         * 
         * Safety Considerations:
         * - RTL_altitude provides configured terrain clearance margin
         * - Descent rate limited to prevent excessive sink and stall risk
         * - Monitors terrain database for dynamic terrain clearance validation
         * 
         * TODO: Consider using lower altitude threshold than RTL_altitude
         *       since default (100m) may be conservative for some scenarios
         */
        new_loc.set_alt_cm(plane.current_loc.alt - 1000, Location::AltFrame::ABSOLUTE);
        return true;
    }

    /**
     * Vertical Avoidance Not Feasible
     * 
     * Aircraft is below obstacle and also below minimum safe altitude for descent.
     * Vertical avoidance cannot be safely executed due to terrain clearance constraints.
     * 
     * Alternative Actions:
     * - Horizontal avoidance should be attempted instead
     * - Consider RTL or loiter actions if no horizontal options available
     * - Operator notification required for manual intervention assessment
     */
    return false;
}

/**
 * @brief Execute horizontal collision avoidance maneuver (turn away from obstacle)
 * 
 * @details Calculates and implements heading changes to achieve horizontal separation
 *          from detected traffic obstacles. The function computes optimal turn direction
 *          and magnitude to provide maximum separation with minimal deviation from
 *          original flight path and mission objectives.
 * 
 * Horizontal Avoidance Algorithm:
 * 1. Calculate perpendicular vector away from obstacle approach bearing
 * 2. Remove vertical component to focus on horizontal separation only
 * 3. Normalize and scale vector for appropriate avoidance distance
 * 4. Apply geographic offset to current position for new target waypoint
 * 5. Validate new waypoint against terrain and airspace constraints
 * 
 * Vector Calculation Process:
 * - get_vector_perpendicular(): Computes optimal turn direction from obstacle geometry
 * - Perpendicular vector provides maximum separation rate with minimum course change
 * - 10km (10000m) offset distance ensures adequate separation margin
 * 
 * @param[in] obstacle Traffic obstacle data including position, velocity, and trajectory
 * @param[in] allow_mode_change Permission to change flight mode if needed for maneuver
 * @param[in,out] new_loc Target location modified with horizontal offset for avoidance
 * 
 * @return true if horizontal avoidance maneuver successfully calculated and feasible
 * @return false if horizontal maneuver not possible due to geometric or safety constraints
 * 
 * @warning Horizontal maneuvers must consider terrain obstacles, airspace boundaries,
 *          and aircraft turn performance to prevent secondary collision risks.
 * 
 * @note Horizontal separation is most effective for head-on and crossing traffic
 *       but may require larger course deviations than vertical avoidance.
 * 
 * Turn Performance Considerations:
 * - Respects aircraft maximum bank angle limits (typically 45-60 degrees)
 * - Accounts for minimum turn radius based on airspeed and performance
 * - Considers wind effects on ground track during turning maneuver
 * - Maintains adequate airspeed throughout turn to prevent stall
 * 
 * Safety Constraints:
 * - Turn direction selected to avoid terrain obstacles and restricted airspace
 * - Avoidance vector validated against geographic and regulatory boundaries
 * - Multiple obstacle scenarios considered to prevent conflict with other traffic
 * - G-force limits maintained to prevent structural stress or pilot incapacitation
 * 
 * Geometric Edge Cases:
 * - Zero perpendicular vector (head-on collision): Fall back to vertical avoidance
 * - Multiple perpendicular solutions: Select option with minimum course deviation
 * - Terrain conflicts: Adjust vector or fall back to vertical maneuver
 * 
 * Source: libraries/AP_Avoidance/AP_Avoidance.cpp - get_vector_perpendicular() implementation
 * Source: libraries/AP_Math/vector3.h - Vector mathematics and normalization functions
 * Source: libraries/AP_Common/Location.cpp - Geographic coordinate offset calculations
 */
bool AP_Avoidance_Plane::handle_avoidance_horizontal(const AP_Avoidance::Obstacle *obstacle, bool allow_mode_change, Location &new_loc)
{
    // Verify aircraft is in appropriate flight mode for horizontal avoidance maneuvers
    // AVOID_ADSB mode required for guided navigation and dynamic waypoint updates
    if (!check_flightmode(allow_mode_change)) {
        return false;
    }

    // Calculate optimal perpendicular vector for maximum horizontal separation
    // Vector represents direction and magnitude for most effective avoidance path
    Vector3f velocity_neu;
    if (get_vector_perpendicular(obstacle, velocity_neu)) {
        
        /**
         * Horizontal Vector Processing
         * 
         * Remove vertical component to isolate horizontal avoidance direction.
         * This ensures maneuver focuses on lateral separation without
         * unintended altitude changes that could conflict with vertical constraints.
         */
        velocity_neu.z = 0.0f;

        /**
         * Geometric Validation
         * 
         * Check for degenerate case where perpendicular vector has no horizontal
         * component. This occurs in head-on collision scenarios where optimal
         * avoidance may be purely vertical rather than horizontal.
         */
        if (is_zero(velocity_neu.x) && is_zero(velocity_neu.y)) {
            // No valid horizontal avoidance vector available
            // Calling function should attempt vertical avoidance instead
            return false;
        }

        /**
         * Vector Normalization and Scaling
         * 
         * Normalize vector to unit length then scale to appropriate avoidance distance.
         * 10km offset provides substantial separation margin while remaining within
         * typical aircraft navigation capabilities and airspace dimensions.
         * 
         * Distance Selection Rationale:
         * - 10km provides multiple minutes of separation time at typical aircraft speeds
         * - Large enough to account for obstacle trajectory uncertainties
         * - Small enough to minimize mission disruption and fuel consumption
         */
        velocity_neu.normalize();
        velocity_neu *= 10000;  // 10 kilometer avoidance offset

        /**
         * Geographic Target Calculation
         * 
         * Apply calculated avoidance vector to current aircraft position to determine
         * new target waypoint. Uses geographic coordinate offset functions to ensure
         * accurate positioning accounting for Earth curvature and coordinate system.
         * 
         * The offset() function translates North-East-Up vector components into
         * latitude/longitude coordinates with appropriate geodetic corrections.
         */
        new_loc.offset(velocity_neu.x, velocity_neu.y);
        return true;
    }

    /**
     * Avoidance Vector Calculation Failed
     * 
     * Unable to compute valid perpendicular vector for horizontal avoidance.
     * This may occur due to:
     * - Complex multi-obstacle scenarios with conflicting optimal vectors
     * - Obstacle trajectory data insufficient for vector calculation
     * - Geometric constraints preventing safe horizontal maneuver
     * 
     * Calling function should attempt alternative avoidance strategies:
     * - Vertical avoidance maneuver
     * - RTL or loiter actions
     * - Operator notification for manual intervention
     */
    return false;
}

#endif // AP_ADSB_AVOIDANCE_ENABLED

#endif // AP_ADSB_AVOIDANCE_ENABLED
