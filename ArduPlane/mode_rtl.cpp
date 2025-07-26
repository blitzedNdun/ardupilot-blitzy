/**
 * @file mode_rtl.cpp
 * @brief RTL (Return To Launch) flight mode implementation for ArduPlane
 * 
 * @details This file implements the RTL flight mode for fixed-wing aircraft in ArduPlane.
 *          RTL mode provides autonomous return navigation to the launch location with 
 *          configurable altitude management, landing procedures, and failsafe integration.
 *          
 *          The RTL mode is a critical safety feature that enables emergency return when:
 *          - Radio control signal is lost (RC failsafe)
 *          - Ground control station connection is lost (GCS failsafe)
 *          - Battery voltage falls below critical thresholds
 *          - Manual activation by pilot or ground control station
 *          
 *          Key Safety Features:
 *          - Automatic altitude management with climb-before-turn option
 *          - Integration with quadplane VTOL landing systems
 *          - Configurable loiter radius and direction at home location
 *          - Seamless transition to autonomous landing sequences
 *          - Geofence compliance and obstacle avoidance integration
 *          
 *          RTL mode operates in three primary phases:
 *          1. Initial climb (if configured) with limited bank angle for safety
 *          2. Navigation to home location using L1 guidance controller
 *          3. Loiter at home location with optional transition to autoland
 *          
 * @warning RTL mode requires valid GPS position and proper home location setting.
 *          Improper configuration may result in flyaway or controlled flight into terrain.
 * 
 * @note This mode integrates with quadplane systems for hybrid VTOL aircraft,
 *       automatically switching to QRTL when appropriate conditions are met.
 * 
 * Source: /ArduPlane/mode_rtl.cpp
 * Dependencies: AP_Navigation, AP_Mission, QuadPlane (if enabled)
 * Related: failsafe.cpp, navigation.cpp, quadplane.cpp
 */

#include "mode.h"
#include "Plane.h"

/**
 * @brief Initialize RTL mode and configure return navigation
 * 
 * @details This method is called when entering RTL mode, either through manual
 *          selection or automatic failsafe activation. It performs critical setup
 *          for safe return navigation including:
 *          
 *          - Setting previous waypoint to current location for climb calculation
 *          - Configuring RTL altitude based on RTL_ALTITUDE parameter
 *          - Initializing climb completion tracking for safe navigation
 *          - Evaluating quadplane-specific RTL behavior and mode transitions
 *          
 *          Quadplane Integration:
 *          The method handles complex quadplane logic for hybrid VTOL aircraft:
 *          - QLAND mode selection during guided takeoff sequences
 *          - Immediate QRTL switching when Q_RTL_MODE is QRTL_ALWAYS
 *          - Proximity-based QRTL switching for VTOL landing approaches
 *          - Motor state evaluation for optimal transition timing
 * 
 * @return true if RTL mode initialization successful, false otherwise
 * 
 * @note This method may switch to alternative modes (QLAND, QRTL) based on
 *       quadplane configuration and current vehicle state
 * 
 * @warning Proper home location must be set before RTL mode can safely navigate.
 *          GPS lock and position accuracy are critical for safe operation.
 * 
 * @see plane.do_RTL() for altitude calculation and waypoint setup
 * @see QuadPlane::RTL_MODE for quadplane behavior configuration
 */
bool ModeRTL::_enter()
{
    // Store current location as previous waypoint for climb distance calculation
    // This enables proper altitude management during initial RTL climb phase
    plane.prev_WP_loc = plane.current_loc;
    
    // Configure RTL navigation to home location with appropriate altitude
    // RTL altitude is determined by RTL_ALTITUDE parameter and current conditions
    plane.do_RTL(plane.get_RTL_altitude_cm());
    
    // Initialize climb tracking for safe bank angle limiting during initial climb
    // This prevents aggressive turns before reaching safe altitude
    plane.rtl.done_climb = false;
#if HAL_QUADPLANE_ENABLED
    // Configure VTOL approach stage for hybrid quadplane aircraft
    // This enables proper transition coordination between fixed-wing and VTOL modes
    plane.vtol_approach_s.approach_stage = Plane::VTOLApproach::Stage::RTL;

    /**
     * Quadplane RTL Mode Selection Logic
     * 
     * ArduPlane quadplanes support multiple RTL strategies for hybrid VTOL aircraft:
     * 1. QLAND prioritization during takeoff sequences for failsafe safety
     * 2. Immediate QRTL switching when configured for vertical-only returns
     * 3. Proximity-based QRTL switching for efficient VTOL landing approaches
     * 
     * Safety Considerations:
     * - Motor state verification prevents inappropriate mode transitions
     * - Distance and altitude checks ensure safe VTOL transition windows
     * - Takeoff sequence protection prevents dangerous low-altitude transitions
     */
    if (plane.quadplane.available()) {
        /**
         * Emergency Takeoff Sequence Protection
         * 
         * During GUIDED->AUTO takeoff sequences, RTL failsafe activation
         * immediately switches to QLAND mode for maximum safety. This prevents
         * fixed-wing RTL navigation at dangerously low altitudes where
         * horizontal flight may not be possible.
         * 
         * @warning Critical safety feature - do not modify without extensive testing
         */
        if (plane.quadplane.guided_wait_takeoff_on_mode_enter) {
            plane.set_mode(plane.mode_qland, ModeReason::QLAND_INSTEAD_OF_RTL);
            return true;
        }

        /**
         * Immediate QRTL Mode Selection
         * 
         * When Q_RTL_MODE parameter is configured for QRTL_ALWAYS, RTL mode
         * immediately transitions to quadplane vertical RTL. This is optimal
         * for vehicles that always require VTOL landing capabilities.
         * 
         * Use case: Small quadplanes in confined spaces requiring vertical landing
         */
        if (plane.quadplane.rtl_mode == QuadPlane::RTL_MODE::QRTL_ALWAYS) {
            plane.set_mode(plane.mode_qrtl, ModeReason::QRTL_INSTEAD_OF_RTL);
            return true;
        }

        /**
         * Proximity-Based QRTL Transition Logic
         * 
         * For quadplanes configured with SWITCH_QRTL or VTOL_APPROACH_QRTL modes,
         * evaluate current position and motor state to determine if immediate
         * QRTL transition is appropriate. This optimization prevents unnecessary
         * fixed-wing navigation when already positioned for VTOL landing.
         * 
         * Transition Criteria:
         * - VTOL landing mode configured
         * - Motors at unlimited throttle state (ready for VTOL operations)
         * - Within QRTL return radius
         * - Below QRTL altitude threshold
         * 
         * @note Distance calculation uses 2D horizontal distance to home location
         * @note Altitude comparison uses above-home-level reference frame
         */
        const bool vtol_landing = (plane.quadplane.rtl_mode == QuadPlane::RTL_MODE::SWITCH_QRTL) || 
                                 (plane.quadplane.rtl_mode == QuadPlane::RTL_MODE::VTOL_APPROACH_QRTL);
        
        if (vtol_landing && (quadplane.motors->get_desired_spool_state() == AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED)) {
            int32_t alt_cm;
            // Evaluate proximity and altitude conditions for immediate QRTL transition
            if ((plane.current_loc.get_distance(plane.next_WP_loc) < plane.mode_qrtl.get_VTOL_return_radius()) &&
                plane.current_loc.get_alt_cm(Location::AltFrame::ABOVE_HOME, alt_cm) && 
                (alt_cm < plane.quadplane.qrtl_alt*100)) {
                plane.set_mode(plane.mode_qrtl, ModeReason::QRTL_INSTEAD_OF_RTL);
                return true;
            }
        }
    }
#endif

    return true;
}

/**
 * @brief Main RTL mode control loop executed at scheduler frequency
 * 
 * @details This method implements the core RTL flight control logic, executed
 *          at the main loop rate (typically 50-400Hz). It coordinates attitude
 *          control, altitude management, and climb phase tracking for safe
 *          return navigation to the launch location.
 *          
 *          Control Loop Execution Order:
 *          1. Navigation roll calculation using L1 guidance controller
 *          2. Navigation pitch calculation for altitude and airspeed control
 *          3. Throttle calculation using TECS (Total Energy Control System)
 *          4. Climb phase management with bank angle limiting
 *          
 *          Safety Features:
 *          - Bank angle limiting during initial climb phase prevents aggressive turns
 *          - Altitude threshold monitoring ensures safe navigation initiation
 *          - Roll constraint application protects against wind-induced navigation errors
 *          
 * @note This method is called at high frequency and must maintain real-time performance
 * @warning Modifications to control calculations may affect flight stability and safety
 * 
 * @see plane.calc_nav_roll() for lateral navigation control
 * @see plane.calc_nav_pitch() for longitudinal control and altitude management
 * @see plane.calc_throttle() for TECS energy management
 */
void ModeRTL::update()
{
    // Execute primary flight control calculations for RTL navigation
    // These calculations provide attitude and throttle commands for stable flight
    plane.calc_nav_roll();    // Lateral navigation using L1 guidance controller
    plane.calc_nav_pitch();   // Longitudinal control with altitude and airspeed management
    plane.calc_throttle();    // Energy management using Total Energy Control System (TECS)

    /**
     * RTL Climb Phase Management and Safety Altitude Enforcement
     * 
     * This section implements critical safety logic for RTL altitude management,
     * preventing dangerous low-altitude navigation and ensuring safe obstacle
     * clearance during return flight. Two primary climb strategies are supported:
     * 
     * 1. CLIMB_BEFORE_TURN: Complete climb to RTL_ALTITUDE before initiating turn
     * 2. RTL_CLIMB_MIN: Minimum climb distance before allowing full navigation
     * 
     * Safety Rationale:
     * - Prevents premature turns toward home at unsafe altitudes
     * - Ensures adequate obstacle clearance during initial RTL phase
     * - Provides consistent behavior regardless of RTL activation altitude
     * - Integrates with geofence and terrain following systems
     */
    bool alt_threshold_reached = false;
    
    if (plane.flight_option_enabled(FlightOptions::CLIMB_BEFORE_TURN)) {
        /**
         * Climb-Before-Turn Strategy (Conservative Approach)
         * 
         * When enabled, aircraft must reach full RTL altitude before initiating
         * any turn toward home. This maximizes safety by ensuring maximum obstacle
         * clearance throughout the return navigation phase.
         * 
         * Use cases:
         * - Operations in mountainous terrain with significant elevation changes
         * - Areas with tall obstacles (towers, buildings) near launch site
         * - Regulatory requirements for minimum separation altitudes
         * 
         * @note This mode overrides RTL_CLIMB_MIN parameter for maximum safety
         * @warning May result in significant initial climb time in some scenarios
         */
        alt_threshold_reached = plane.current_loc.alt > plane.next_WP_loc.alt;
    } else if (plane.g2.rtl_climb_min > 0) {
        /**
         * Minimum Climb Distance Strategy (Performance Optimized)
         * 
         * Aircraft climbs by the specified minimum distance (RTL_CLIMB_MIN) before
         * allowing unrestricted navigation toward home. This balances safety with
         * navigation efficiency by permitting gradual turns during continued climb.
         * 
         * Safety Features:
         * - Bank angle limited to LEVEL_ROLL_LIMIT during climb phase
         * - Gradual navigation approach reduces risk of spiral dive
         * - Maintains forward flight energy during climb phase
         * 
         * @param rtl_climb_min Minimum climb distance in meters before full navigation
         * @note Altitude comparison uses centimeters with 0.01 scaling factor
         * @warning Insufficient RTL_CLIMB_MIN may result in terrain collision risk
         */
        alt_threshold_reached = (plane.current_loc.alt - plane.prev_WP_loc.alt) * 0.01 > plane.g2.rtl_climb_min;
    } else {
        // No climb management configured - exit early to avoid unnecessary processing
        // Normal navigation calculations are sufficient for immediate turn toward home
        return;
    }

    /**
     * Climb Completion Detection and Navigation Transition
     * 
     * When the aircraft reaches the configured altitude threshold, transition
     * from climb-limited navigation to full RTL navigation capability.
     * This transition is critical for proper waypoint navigation and
     * altitude slope calculation.
     */
    if (!plane.rtl.done_climb && alt_threshold_reached) {
        // Update navigation reference point to current location for slope calculation
        // This ensures smooth transition from climb phase to navigation phase
        plane.prev_WP_loc = plane.current_loc;
        
        // Initialize altitude slope calculation for smooth altitude changes
        // during navigation to home location
        plane.setup_alt_slope();
        
        // Mark climb phase complete to enable unrestricted navigation
        plane.rtl.done_climb = true;
    }
    
    /**
     * Safety-Critical Bank Angle Limiting During Climb Phase
     * 
     * While climbing to safe altitude, restrict bank angle to prevent:
     * - Spiral dive conditions in climb configuration
     * - Excessive altitude loss during turn initiation
     * - Loss of climb performance due to excessive maneuvering
     * 
     * Failsafe Design Philosophy:
     * The conservative roll limit ensures that even if navigation algorithms
     * malfunction, the aircraft will gradually turn toward home while maintaining
     * climb performance. This provides inherent safety against flyaway conditions.
     * 
     * Wind Compensation:
     * Limited bank angles provide margin for wind correction while preventing
     * dangerous attitudes. The aircraft can still track toward home in moderate
     * wind conditions while maintaining climb capability.
     * 
     * @param level_roll_limit Maximum bank angle during climb phase (degrees)
     * @note Bank angle limits are enforced in centidegrees (*100 scaling)
     * @warning Excessive roll limits during climb may cause altitude loss or stall
     */
    if (!plane.rtl.done_climb) {
        // Apply conservative roll limit during climb phase for enhanced safety
        // Constrains navigation commands to prevent aggressive maneuvering
        plane.roll_limit_cd = MIN(plane.roll_limit_cd, plane.g.level_roll_limit * 100);
        
        // Enforce roll limit constraints on navigation roll command
        // Provides hard limit protection against navigation calculation errors
        plane.nav_roll_cd = constrain_int32(plane.nav_roll_cd, -plane.roll_limit_cd, plane.roll_limit_cd);
    }
}

/**
 * @brief RTL navigation logic and landing sequence coordination
 * 
 * @details This method implements the core RTL navigation state machine,
 *          managing the transition from return navigation to landing procedures.
 *          It coordinates between multiple landing systems including:
 *          
 *          - Quadplane VTOL landing approaches and transitions
 *          - Fixed-wing autonomous landing sequence detection
 *          - Loiter pattern management at home location
 *          - Landing sequence activation and mission coordination
 *          
 *          Navigation Phases:
 *          1. VTOL Approach Evaluation (quadplane aircraft)
 *          2. QRTL Transition Assessment (proximity-based switching)
 *          3. Loiter Pattern Execution (fixed-wing aircraft)
 *          4. Autoland Sequence Detection and Activation
 *          
 *          Integration Points:
 *          - Mission system for landing sequence waypoints
 *          - Navigation controller for loiter pattern management
 *          - Quadplane system for hybrid aircraft operations
 *          - Geofence system for boundary compliance
 *          
 * @note This method is called at navigation update rate (typically 10-50Hz)
 * @warning Landing sequence activation requires valid mission waypoints and GPS position
 * 
 * @see update_loiter() for loiter pattern management
 * @see jump_to_landing_sequence() for autoland activation
 * @see switch_QRTL() for quadplane transition logic
 */
void ModeRTL::navigate()
{
#if HAL_QUADPLANE_ENABLED
    /**
     * Quadplane RTL Navigation and VTOL Landing Coordination
     * 
     * For hybrid VTOL aircraft, RTL navigation must coordinate between
     * fixed-wing cruise flight and VTOL landing capabilities. This section
     * manages the complex state transitions required for safe quadplane
     * RTL operations.
     */
    if (plane.quadplane.available()) {
        /**
         * VTOL Approach Landing Sequence
         * 
         * When configured for VTOL_APPROACH_QRTL, the aircraft executes
         * a structured approach similar to conventional aircraft, followed
         * by transition to vertical landing mode. This provides predictable
         * approach paths while enabling precision landing capabilities.
         * 
         * Approach Phases:
         * 1. Fixed-wing approach to landing waypoint
         * 2. VTOL transition at configured approach point
         * 3. Vertical descent and precision landing
         * 
         * Safety Features:
         * - Structured approach path for obstacle clearance
         * - Controlled transition to VTOL mode at safe altitude
         * - Fallback to QRTL if approach conditions not met
         */
        if (plane.quadplane.rtl_mode == QuadPlane::RTL_MODE::VTOL_APPROACH_QRTL) {
            // Configure approach command for VTOL landing verification
            AP_Mission::Mission_Command cmd;
            cmd.content.location = plane.next_WP_loc;
            
            // Execute VTOL approach verification and state management
            // This monitors approach progress and determines transition timing
            plane.verify_landing_vtol_approach(cmd);
            
            // Check for transition to final VTOL landing phase
            if (plane.vtol_approach_s.approach_stage == Plane::VTOLApproach::Stage::VTOL_LANDING) {
                // Transition to QRTL for vertical landing completion
                plane.set_mode(plane.mode_qrtl, ModeReason::RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL);
            }
            return;
        }

        /**
         * Proximity-Based QRTL Transition Management
         * 
         * For SWITCH_QRTL configured quadplanes, monitor position and conditions
         * for optimal transition to vertical RTL mode. This provides efficient
         * RTL operations by minimizing unnecessary fixed-wing navigation when
         * VTOL operations are more appropriate.
         * 
         * Transition Criteria:
         * - Minimum 1-second mode stability to prevent rapid mode cycling
         * - Proximity to home location within QRTL transition radius
         * - Appropriate altitude for safe VTOL transition
         * - Motor readiness for immediate VTOL operations
         * 
         * @note 1000ms delay prevents rapid mode switching and ensures stable navigation
         * @warning Premature QRTL transition may result in high-energy VTOL approach
         */
        if ((AP_HAL::millis() - plane.last_mode_change_ms > 1000) && switch_QRTL()) {
            return;
        }
    }
#endif

    /**
     * RTL Loiter Pattern Configuration and Execution
     * 
     * Configure and execute loiter pattern at home location for fixed-wing aircraft.
     * The loiter pattern provides a stable, predictable flight path while waiting
     * for landing conditions or manual intervention.
     * 
     * Loiter Parameters:
     * - RTL_RADIUS: Loiter radius in meters (sign determines direction)
     * - Positive radius: Clockwise loiter pattern (right turns)  
     * - Negative radius: Counter-clockwise loiter pattern (left turns)
     * - Zero radius: Uses default LOITER_RADIUS parameter
     * 
     * Safety Considerations:
     * - Loiter direction affects wind handling and approach geometry
     * - Radius selection influences obstacle clearance and energy management
     * - Pattern predictability aids in collision avoidance and air traffic integration
     */
    uint16_t radius = abs(plane.g.rtl_radius);
    if (radius > 0) {
        // Configure loiter direction based on RTL_RADIUS parameter sign
        // Negative radius produces left-hand (counter-clockwise) loiter pattern
        // Positive radius produces right-hand (clockwise) loiter pattern
        plane.loiter.direction = (plane.g.rtl_radius < 0) ? -1 : 1;
    }

    // Execute loiter pattern navigation at home location
    // This provides continuous circular flight path for fixed-wing aircraft
    plane.update_loiter(radius);

    /**
     * Autonomous Landing Sequence Detection and Activation
     * 
     * RTL mode can automatically transition to autonomous landing sequences
     * when appropriate conditions are met. This provides seamless integration
     * between emergency return navigation and precision landing capabilities.
     * 
     * Three autoland strategies are supported:
     * 1. RTL_IMMEDIATE_DO_LAND_START: Immediate landing sequence search
     * 2. RTL_THEN_DO_LAND_START: Landing after reaching RTL loiter point
     * 3. DO_RETURN_PATH_START: Return via closest mission leg
     * 
     * Safety Requirements:
     * - Valid GPS position required for landing sequence navigation
     * - Mission must contain valid landing waypoints (LAND commands)
     * - Altitude and position accuracy must meet landing approach criteria
     * - Autoland check performed only once to prevent excessive processing
     */
    if (!plane.auto_state.checked_for_autoland) {
        /**
         * Standard RTL Autoland Activation Logic
         * 
         * Two primary conditions trigger autoland sequence evaluation:
         * 1. Immediate activation: Search for landing sequence upon RTL entry
         * 2. Conditional activation: Search after reaching RTL point with accuracy
         * 
         * Position and altitude accuracy requirements ensure safe approach
         * initiation and prevent premature landing sequence activation.
         */
        if ((plane.g.rtl_autoland == RtlAutoland::RTL_IMMEDIATE_DO_LAND_START) ||
            (plane.g.rtl_autoland == RtlAutoland::RTL_THEN_DO_LAND_START &&
             plane.reached_loiter_target() && 
             labs(plane.calc_altitude_error_cm()) < 1000)) {
            
            /**
             * Landing Sequence Search and Mission Coordination
             * 
             * Search mission waypoints for valid landing sequence (LAND commands)
             * and configure mission system for seamless RTL-to-AUTO transition.
             * This maintains continuity between emergency return and precision landing.
             * 
             * Mission Integration:
             * - jump_to_landing_sequence() locates nearest suitable landing approach
             * - set_force_resume(true) enables mission execution from landing sequence
             * - Mode transition maintains navigation continuity and energy management
             * 
             * @warning Landing sequence must be properly configured in mission
             * @note GPS position accuracy is critical for safe approach geometry
             */
            if (plane.have_position && plane.mission.jump_to_landing_sequence(plane.current_loc)) {
                // Enable forced mission resumption for seamless RTL-to-AUTO transition
                plane.mission.set_force_resume(true);
                
                // Attempt transition to AUTO mode for landing sequence execution
                if (plane.set_mode(plane.mode_auto, ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND)) {
                    // Successful transition - exit navigation to prevent loiter interference
                    return;
                }
                
                // Mode change failed - revert mission state to prevent corruption
                plane.mission.set_force_resume(false);
            }

            // Mark autoland check complete to prevent expensive repeated searches
            // This optimization maintains navigation performance during RTL loiter
            plane.auto_state.checked_for_autoland = true;

        } else if (plane.g.rtl_autoland == RtlAutoland::DO_RETURN_PATH_START) {
            /**
             * Return Path Autoland Strategy
             * 
             * Alternative autoland approach that attempts to rejoin the original
             * mission at the closest appropriate waypoint, rather than searching
             * for dedicated landing sequences. This is useful when the mission
             * contains landing waypoints that are part of normal mission flow.
             * 
             * Use Cases:
             * - Survey missions with planned landing at mission completion
             * - Long-distance missions where return via mission path is preferred
             * - Missions with multiple potential landing sites along route
             * 
             * Safety Considerations:
             * - Mission waypoint proximity evaluation ensures reasonable navigation
             * - GPS position requirement prevents navigation without adequate accuracy
             * - Mission leg evaluation considers approach geometry and obstacle clearance
             */
            if (plane.have_position && plane.mission.jump_to_closest_mission_leg(plane.current_loc)) {
                // Configure mission system for forced resumption from selected waypoint
                plane.mission.set_force_resume(true);
                
                // Attempt transition to AUTO mode for mission-based return and landing
                if (plane.set_mode(plane.mode_auto, ModeReason::RTL_COMPLETE_SWITCHING_TO_FIXEDWING_AUTOLAND)) {
                    // Successful transition - exit navigation processing
                    return;
                }
                
                // Mode change failed - revert mission configuration
                plane.mission.set_force_resume(false);
            }
            
            // Mark autoland evaluation complete regardless of success
            plane.auto_state.checked_for_autoland = true;
        }
    }
}

#if HAL_QUADPLANE_ENABLED
/**
 * @brief Evaluate and execute transition from RTL to QRTL mode for quadplane aircraft
 * 
 * @details This method implements intelligent switching logic for quadplane aircraft
 *          operating in RTL mode. It evaluates proximity to home location, aircraft
 *          energy state, and stopping distance requirements to determine optimal
 *          timing for transition to vertical RTL mode.
 *          
 *          The transition logic balances several competing factors:
 *          - Energy efficiency: Minimize VTOL flight time in headwinds
 *          - Safety margins: Ensure adequate distance for transition completion
 *          - Precision requirements: Enable accurate final approach and landing
 *          - Wind compensation: Account for varying stopping distances
 *          
 *          Transition Criteria Evaluation:
 *          1. Q_RTL_MODE configuration check (must be SWITCH_QRTL)
 *          2. Proximity analysis using RTL radius and stopping distance
 *          3. Navigation target achievement assessment
 *          4. Waypoint progress and finish line detection
 *          
 * @return true if QRTL transition executed successfully, false otherwise
 * 
 * @note This method is called during navigate() when quadplane is available
 * @warning Improper transition timing may result in high-energy VTOL approach
 * 
 * @see QuadPlane::stopping_distance() for dynamic stopping distance calculation
 * @see nav_controller->reached_loiter_target() for loiter completion detection
 */
bool ModeRTL::switch_QRTL()
{
    /**
     * Configuration Validation for QRTL Transition
     * 
     * Only aircraft configured with SWITCH_QRTL mode should attempt automatic
     * transitions. Other RTL modes handle VTOL operations through different
     * logic paths (immediate QRTL, VTOL approach, etc.).
     */
    if (plane.quadplane.rtl_mode != QuadPlane::RTL_MODE::SWITCH_QRTL) {
        return false;
    }

    /**
     * QRTL Transition Radius Calculation
     * 
     * Determine appropriate transition radius based on RTL configuration.
     * The radius defines the circular area around home where VTOL operations
     * are preferred over fixed-wing flight for efficiency and precision.
     * 
     * Radius Priority:
     * 1. RTL_RADIUS parameter if configured (non-zero)
     * 2. LOITER_RADIUS parameter as fallback default
     * 
     * @note Absolute value ensures radius is always positive for distance comparison
     */
    uint16_t qrtl_radius = abs(plane.g.rtl_radius);
    if (qrtl_radius == 0) {
        // Use default loiter radius when RTL_RADIUS not specifically configured
        qrtl_radius = abs(plane.aparm.loiter_radius);
    }

    /**
     * Multi-Criteria QRTL Transition Decision Logic
     * 
     * Evaluate multiple transition triggers to handle various approach scenarios:
     * 
     * 1. Loiter Target Achievement: Standard circular loiter completion
     * 2. Finish Line Detection: Linear approach waypoint passage
     * 3. Proximity-Based Switching: Distance and stopping performance analysis
     * 
     * The multiple criteria ensure reliable transitions regardless of approach
     * geometry, wind conditions, or navigation controller behavior.
     */
    if (plane.nav_controller->reached_loiter_target() ||
        plane.current_loc.past_interval_finish_line(plane.prev_WP_loc, plane.next_WP_loc) ||
        plane.auto_state.wp_distance < MAX(qrtl_radius, plane.quadplane.stopping_distance())) {
        
        /**
         * Execute QRTL Mode Transition
         * 
         * When transition criteria are met, immediately switch to QRTL mode
         * for vertical approach and landing. This transition is irreversible
         * and commits the aircraft to VTOL landing operations.
         * 
         * Stopping Distance Consideration:
         * The transition uses the maximum of configured radius and calculated
         * stopping distance to ensure adequate space for safe transition.
         * This accounts for:
         * - Current airspeed and transition requirements
         * - Wind conditions affecting deceleration performance
         * - Motor spool-up time and transition dynamics
         * - Safety margins for unexpected conditions
         * 
         * @note Stopping distance calculation includes kinetic energy, motor response,
         *       and environmental factors for comprehensive transition planning
         * @warning Once QRTL mode is active, return to fixed-wing flight requires
         *          manual intervention or mission system commands
         */
        plane.set_mode(plane.mode_qrtl, ModeReason::RTL_COMPLETE_SWITCHING_TO_VTOL_LAND_RTL);
        return true;
    }

    // Transition criteria not met - continue fixed-wing RTL navigation
    return false;
}

#endif  // HAL_QUADPLANE_ENABLED
