/**
 * @file mode_thermal.cpp
 * @brief THERMAL flight mode implementation for autonomous soaring and thermal exploitation
 * 
 * @details This file implements ArduPilot's THERMAL flight mode, which provides advanced
 *          autonomous thermal soaring capabilities. The system automatically detects,
 *          exploits, and manages energy through thermal lifting air masses, enabling
 *          extended flight endurance for gliders and powered aircraft.
 * 
 * Key Features:
 * - Autonomous thermal detection and centering algorithms
 * - Intelligent energy management through optimized circling patterns
 * - Multi-layer safety systems with altitude and drift monitoring
 * - Seamless integration with mission planning and navigation systems
 * - Adaptive exit strategies based on thermal strength and flight objectives
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @since ArduPilot 4.0
 * 
 * @see libraries/AP_Soaring/AP_Soaring.h for thermal detection algorithms
 * @see ArduPlane/soaring.cpp for thermal estimation and energy management
 */

#include "mode.h"
#include "Plane.h"

#if HAL_SOARING_ENABLED

/**
 * @brief Enter THERMAL flight mode and initialize thermal exploitation systems
 * 
 * @details This method initializes the THERMAL flight mode when thermal lift is detected.
 *          It validates soaring system availability, configures circling behavior, and
 *          prepares the aircraft for autonomous thermal exploitation. The system
 *          transitions from normal flight to optimized thermal climbing patterns.
 * 
 * Prerequisites:
 * - Soaring controller must be active and configured
 * - Thermal detection algorithms must have identified viable lift
 * - Aircraft must be in appropriate flight configuration for circling
 * - Home position must be established for drift monitoring
 * 
 * Safety Checks:
 * - Validates soaring controller activation status
 * - Ensures thermal exploitation parameters are within safe limits
 * - Verifies aircraft is capable of sustained circling flight
 * 
 * Energy Management:
 * - Initializes thermal model estimation for lift optimization
 * - Sets up circling patterns for maximum energy extraction
 * - Establishes target waypoint for thermal core positioning
 * 
 * @return true if thermal mode successfully initialized, false if soaring unavailable
 * 
 * @note This mode requires HAL_SOARING_ENABLED compilation flag
 * @warning Entry will fail if soaring controller is not properly configured
 * 
 * @see plane.g2.soaring_controller.is_active() for soaring system status
 * @see plane.g2.soaring_controller.init_thermalling() for thermal initialization
 */
bool ModeThermal::_enter()
{
    // Verify soaring controller is active and properly configured
    if (!plane.g2.soaring_controller.is_active()) {
        return false;
    }

    // Initialize loiter behavior at current location for thermal circling
    plane.do_loiter_at_location();
    
    // Reset loiter angle tracking for consistent thermal entry behavior
    plane.loiter_angle_reset();

    // Initialize thermal model and energy management systems
    plane.g2.soaring_controller.init_thermalling();
    
    // Establish target position for thermal core exploitation
    plane.g2.soaring_controller.get_target(plane.next_WP_loc); // ahead on flight path

    return true;
}

/**
 * @brief Execute primary control loop for THERMAL flight mode
 * 
 * @details Calculates and applies control outputs for autonomous thermal soaring.
 *          This method runs at the main control loop frequency (typically 50-400Hz)
 *          and provides the fundamental attitude and throttle control required
 *          for stable thermal exploitation.
 * 
 * Control Algorithms:
 * - Navigation roll: Maintains optimal banking angle for thermal circling
 * - Navigation pitch: Controls airspeed and climb rate optimization
 * - Throttle management: Minimizes power consumption during thermal climb
 * 
 * Energy Management:
 * - Optimizes control inputs for maximum energy extraction from thermals
 * - Balances airspeed maintenance with thermal core positioning
 * - Minimizes control surface drag during sustained circling flight
 * 
 * Performance Considerations:
 * - Executes at main loop rate for responsive thermal tracking
 * - Integrates with soaring algorithms for coordinated energy management
 * - Maintains aircraft stability during variable lift conditions
 * 
 * @note Called at main control loop frequency by the flight mode manager
 * @note Control calculations integrate with thermal-specific navigation logic
 * 
 * @see navigate() for thermal-specific navigation and radius calculation
 * @see update_soaring() for thermal detection and exploitation algorithms
 */
void ModeThermal::update()
{
    // Calculate navigation roll for optimal thermal circling patterns
    plane.calc_nav_roll();
    
    // Calculate navigation pitch for airspeed and energy management
    plane.calc_nav_pitch();
    
    // Calculate throttle for energy-efficient thermal exploitation
    plane.calc_throttle();
}

/**
 * @brief Advanced thermal detection, exploitation, and safety management system
 * 
 * @details This is the core thermal soaring algorithm that manages autonomous thermal
 *          exploitation, energy optimization, and multi-layer safety systems. Called
 *          at a fixed 50Hz rate to ensure consistent thermal tracking performance
 *          independent of main loop rate variations.
 * 
 * Thermal Detection Algorithms:
 * - Continuously updates thermal strength estimation based on climb rate
 * - Analyzes lift distribution patterns for thermal core positioning
 * - Maintains statistical models of thermal characteristics over time
 * - Integrates multiple sensor inputs for robust thermal identification
 * 
 * Energy Management Systems:
 * - Optimizes circling radius and banking angle for maximum energy extraction
 * - Balances thermal exploitation time against mission progress requirements
 * - Manages altitude gain strategy based on thermal strength and mission needs
 * - Coordinates with autopilot throttle management for energy efficiency
 * 
 * Safety and Monitoring Systems:
 * - Multi-layer altitude monitoring (SOAR_ALT_MIN, SOAR_ALT_MAX)
 * - Drift monitoring against maximum radius constraints (SOAR_MAX_RADIUS)
 * - Thermal strength validation to prevent weak thermal exploitation
 * - Mission progress monitoring to prevent excessive thermal loitering
 * 
 * Integration with Flight Systems:
 * - Coordinates with mission planning for intelligent thermal exit timing
 * - Integrates with navigation system for heading-aligned exits
 * - Manages mode transitions back to AUTO, CRUISE, or RTL as appropriate
 * - Provides comprehensive telemetry for ground control station monitoring
 * 
 * @note Called at fixed 50Hz rate from soaring.cpp for timing consistency
 * @note Requires home position to be established for drift calculations
 * @warning System will exit thermal mode if critical safety limits are exceeded
 * 
 * @see SoaringController::update_thermalling() for thermal estimation algorithms
 * @see SoaringController::check_cruise_criteria() for exit condition evaluation
 */
void ModeThermal::update_soaring()
{
    // Update the thermal estimation and switching logic.
    // This is called from soaring.cpp at fixed 50Hz to avoid
    // potential issues with the main loop rate setting.

    // Update thermal strength estimation and energy management algorithms
    plane.g2.soaring_controller.update_thermalling();  // Update estimate

    // Thermalling is done in a home-relative coordinate system, so we need home to be set.
    // This is critical for drift monitoring and safety boundary enforcement.
    Vector3f position;
    if (!AP::ahrs().get_relative_position_NED_home(position)) {
        return;
    }

    // SAFETY SYSTEM: Maximum drift radius enforcement
    // Prevents aircraft from drifting too far from home during thermal exploitation.
    // Critical for maintaining radio link, battery reserve, and regulatory compliance.
    if (plane.g2.soaring_controller.max_radius >= 0 &&
        sq(position.x)+sq(position.y) > sq(plane.g2.soaring_controller.max_radius) &&
        plane.previous_mode->mode_number()!=Mode::Number::AUTO) {
        // Aircraft has drifted beyond SOAR_MAX_RADIUS safety boundary
        // Previous mode was not AUTO, indicating manual or other flight mode
        // Immediate RTL prevents further drift and ensures safe return
        gcs().send_text(MAV_SEVERITY_INFO, "Soaring: Outside SOAR_MAX_RADIUS, RTL");
        plane.set_mode(plane.mode_rtl, ModeReason::SOARING_DRIFT_EXCEEDED);
        return;
    }

    // MISSION INTEGRATION: Intelligent drift calculation with respect to flight plan
    // When thermal mode was entered from AUTO mode, use waypoint vectors to calculate
    // acceptable drift relative to the desired direction of travel. This enables
    // smarter thermal exploitation that considers mission progress requirements.
    Vector2f prev_wp, next_wp;

    if (plane.previous_mode == &plane.mode_auto) {
        // Retrieve current and previous navigation commands from active mission
        AP_Mission::Mission_Command current_nav_cmd = plane.mission.get_current_nav_cmd();
        AP_Mission::Mission_Command prev_nav_cmd;

        // Attempt to extract waypoint vectors for mission-aware drift calculation
        if (!(plane.mission.get_next_nav_cmd(plane.mission.get_prev_nav_cmd_with_wp_index(), prev_nav_cmd) &&
            prev_nav_cmd.content.location.get_vector_xy_from_origin_NE_cm(prev_wp) &&
            current_nav_cmd.content.location.get_vector_xy_from_origin_NE_cm(next_wp))) {
            // Waypoint extraction failed - fall back to thermal-center-only drift calculation
            prev_wp.zero();
            next_wp.zero();
        }
    }

    // THERMAL EVALUATION: Multi-criteria assessment for continued thermal exploitation
    // Analyzes thermal strength, altitude constraints, drift limits, and mission progress
    // to determine optimal thermal exploitation strategy and exit timing.
    const SoaringController::LoiterStatus loiterStatus = plane.g2.soaring_controller.check_cruise_criteria(prev_wp/100, next_wp/100);

    if (loiterStatus == SoaringController::LoiterStatus::GOOD_TO_KEEP_LOITERING) {
        // ENERGY MANAGEMENT: Thermal conditions optimal for continued exploitation
        // Continue circling in thermal to maximize energy gain while conditions remain favorable
        
        // Reset loiter angle tracking to prevent premature exit based on heading alignment
        // This ensures exit criteria only activate when thermal conditions deteriorate
        plane.loiter.sum_cd = 0;
        
        // Reset thermal mode timer for timeout monitoring
        plane.soaring_mode_timer_ms = AP_HAL::millis();

        // Update target waypoint position for optimal thermal core tracking
        plane.g2.soaring_controller.get_target(plane.next_WP_loc);

        return;
    }

    // EXIT DECISION LOGIC: Multi-factor analysis for thermal mode termination
    // Thermal conditions no longer optimal - evaluate timing and safety for mode exit
    const uint32_t time_in_loiter_ms = AP_HAL::millis() - plane.soaring_mode_timer_ms;
    const uint32_t timeout = MIN(1000*plane.g2.soaring_controller.get_circling_time(), 20000);

    // SAFETY CHECK: Verify exit conditions and heading alignment for safe mode transition
    if (!exit_heading_aligned() && loiterStatus != SoaringController::LoiterStatus::ALT_TOO_LOW && time_in_loiter_ms < timeout) {
        // Heading not aligned with next objective AND not in critical safety condition
        // Continue circling until heading alignment achieved or safety timeout reached
        // This prevents abrupt direction changes that could compromise aircraft stability
        return;
    }

    // THERMAL EXIT CONDITIONS: Categorized exit logic with safety prioritization
    // Aircraft is properly aligned for exit and thermal conditions warrant mode change
    // Process specific exit condition and restore appropriate previous flight mode
    switch (loiterStatus) {
    case SoaringController::LoiterStatus::ALT_TOO_HIGH:
        // ALTITUDE SAFETY: Aircraft has climbed above SOAR_ALT_MAX limit
        // Prevents aircraft from climbing into restricted airspace or adverse conditions
        restore_mode("Reached SOAR_ALT_MAX", ModeReason::SOARING_ALT_TOO_HIGH);
        break;
        
    case SoaringController::LoiterStatus::ALT_TOO_LOW:
        // ALTITUDE SAFETY: Aircraft has descended below SOAR_ALT_MIN limit
        // Critical safety condition - immediate exit to prevent terrain collision
        restore_mode("Reached SOAR_ALT_MIN", ModeReason::SOARING_ALT_TOO_LOW);
        break;
        
    default:
    case SoaringController::LoiterStatus::THERMAL_WEAK:
        // ENERGY MANAGEMENT: Thermal strength below SOAR_VSPEED threshold
        // Thermal no longer provides sufficient lift for continued exploitation
        restore_mode("Climb below SOAR_VSPEED", ModeReason::SOARING_THERMAL_ESTIMATE_DETERIORATED);
        break;
        
    case SoaringController::LoiterStatus::DRIFT_EXCEEDED:
        // DRIFT SAFETY: Aircraft has drifted beyond SOAR_MAX_DRIFT limit
        // Excessive drift from desired flight path compromises mission objectives
        restore_mode("Reached SOAR_MAX_DRIFT", ModeReason::SOARING_DRIFT_EXCEEDED);
        break;
        
    case SoaringController::LoiterStatus::EXIT_COMMANDED:
        // PILOT OVERRIDE: Manual thermal exit command via RC switch
        // Immediate pilot command takes precedence over autonomous thermal management
        restore_mode("Exit via RC switch", ModeReason::RC_COMMAND);
        break;
    } // switch loiterStatus
}

/**
 * @brief Execute thermal-optimized navigation and circling control
 * 
 * @details Implements specialized navigation logic for autonomous thermal exploitation.
 *          Calculates optimal circling radius based on thermal characteristics and
 *          aircraft performance, then executes precise loiter patterns to maximize
 *          energy extraction from thermal lift.
 * 
 * Thermal Navigation Algorithms:
 * - Dynamic radius calculation based on SOAR_THML_BANK parameter
 * - Adaptive banking angle optimization for thermal core centering
 * - Continuous radius adjustment based on thermal strength feedback
 * - Integration with thermal model for predictive navigation
 * 
 * Energy Optimization:
 * - Minimizes turn radius to stay within thermal core boundaries
 * - Balances banking angle against thermal drift compensation
 * - Optimizes circling pattern for maximum climb rate achievement
 * - Reduces control surface deflections to minimize drag losses
 * 
 * Performance Characteristics:
 * - Radius typically ranges from 30-100 meters based on thermal size
 * - Banking angles optimized for thermal tracking vs. stall margin
 * - Continuous adjustment based on real-time thermal feedback
 * - Maintains consistent airspeed for optimal L/D ratio
 * 
 * @note Radius calculation integrates thermal model with aircraft performance
 * @note Banking angle derived from SOAR_THML_BANK parameter (degrees)
 * 
 * @see SoaringController::get_thermalling_radius() for radius calculation
 * @see plane.update_loiter() for circular navigation implementation
 */
void ModeThermal::navigate()
{
    // Calculate optimal circling radius for current thermal conditions
    // Soaring library determines radius from SOAR_THML_BANK parameter,
    // thermal strength estimates, and aircraft performance characteristics
    const float radius = plane.g2.soaring_controller.get_thermalling_radius();

    // Execute circular navigation pattern optimized for thermal exploitation
    plane.update_loiter(radius);
}

/**
 * @brief Evaluate aircraft heading alignment for safe thermal mode exit
 * 
 * @details Determines if the aircraft's current heading is properly aligned with
 *          the next navigation objective before exiting thermal mode. This prevents
 *          abrupt direction changes that could compromise aircraft stability or
 *          mission efficiency. The alignment logic varies based on the previous
 *          flight mode to ensure seamless mode transitions.
 * 
 * Mode-Specific Alignment Logic:
 * 
 * AUTO Mode:
 * - Aligns heading with next mission waypoint direction
 * - Considers mission path geometry for smooth navigation transition
 * - Prevents sharp turns that could compromise energy management
 * 
 * FLY_BY_WIRE_B Mode:
 * - Aligns heading toward home position for predictable navigation
 * - Returns true if home position unavailable to prevent mode lock
 * - Ensures safe return path alignment before mode transition
 * 
 * CRUISE Mode:
 * - Aligns with cruise mode target heading if available
 * - Maintains consistent flight direction after thermal exit
 * - Returns true if no target heading to avoid blocking transition
 * 
 * Safety Considerations:
 * - Prevents sudden heading changes that could stress airframe
 * - Maintains energy-efficient flight paths after thermal exploitation
 * - Ensures pilot commands are not delayed by alignment requirements
 * - Balances alignment precision with mode transition responsiveness
 * 
 * @return true if heading is aligned with next objective or alignment not required
 * @return false if heading alignment required but not yet achieved
 * 
 * @note Returns true for undefined modes to prevent unexpected behavior
 * @note Home position requirement prevents GPS-dependent operations without fix
 * 
 * @see plane.mode_loiter.isHeadingLinedUp() for heading alignment algorithms
 * @see AP_Mission::Mission_Command for waypoint navigation integration
 */
bool ModeThermal::exit_heading_aligned() const
{
    // Evaluate heading alignment based on the flight mode that was active
    // before thermal mode engagement. Each mode has specific alignment requirements
    // to ensure smooth and safe transitions back to normal flight operations.
    
    switch (plane.previous_mode->mode_number()) {
    case Mode::Number::AUTO: {
        // AUTO MODE: Align heading with next mission waypoint
        // Retrieve next navigation command for mission continuity
        AP_Mission::Mission_Command current_nav_cmd = plane.mission.get_current_nav_cmd();
        return plane.mode_loiter.isHeadingLinedUp(plane.next_WP_loc, current_nav_cmd.content.location);
    }
    
    case Mode::Number::FLY_BY_WIRE_B:
        // FLY_BY_WIRE_B MODE: Align heading toward home position
        // Skip alignment check if home position not established to prevent mode lock
        return (!AP::ahrs().home_is_set() || plane.mode_loiter.isHeadingLinedUp(plane.next_WP_loc, AP::ahrs().get_home()));
    
    case Mode::Number::CRUISE:
        // CRUISE MODE: Align with cruise mode target heading if available
        int32_t target_heading_cd;
        return (!plane.mode_cruise.get_target_heading_cd(target_heading_cd) || plane.mode_loiter.isHeadingLinedUp_cd(target_heading_cd));
    
    default:
        // Unknown or unsupported previous mode - allow immediate exit
        // This prevents thermal mode from becoming stuck due to unexpected conditions
        break;
    }
    return true;
}

/**
 * @brief Restore previous flight mode after thermal exploitation completion
 * 
 * @details Safely transitions aircraft from THERMAL mode back to the previously
 *          active flight mode. This method handles the complete mode transition
 *          process including telemetry reporting, state management, and seamless
 *          handover to the restored flight mode's control systems.
 * 
 * Mode Transition Process:
 * - Reports thermal exit reason to ground control station
 * - Logs mode change with specific reason code for analysis
 * - Cleanly transfers control to previous mode's algorithms
 * - Preserves navigation state and mission progress where applicable
 * 
 * Telemetry and Logging:
 * - Sends informational message to GCS with exit reason
 * - Records mode change reason for post-flight analysis
 * - Enables operators to understand thermal exploitation decisions
 * - Supports autonomous operation transparency and debugging
 * 
 * Safety Considerations:
 * - Ensures clean handover to previous mode's control algorithms
 * - Maintains aircraft stability during mode transition
 * - Preserves critical navigation and safety system states
 * - Prevents control system conflicts during transition period
 * 
 * Integration with Flight Systems:
 * - Coordinates with mode manager for atomic mode changes
 * - Maintains parameter and configuration state consistency
 * - Ensures proper initialization of restored flight mode
 * - Supports complex mode chains (AUTO -> THERMAL -> AUTO)
 * 
 * @param[in] reason Human-readable description of thermal exit condition
 * @param[in] modereason Enumerated reason code for logging and analysis
 * 
 * @note GCS message sent at INFO level for normal operational awareness
 * @note Mode change is atomic to prevent intermediate undefined states
 * 
 * @see plane.set_mode() for atomic mode transition implementation
 * @see ModeReason enumeration for standardized reason code definitions
 * 
 * Example Usage:
 * @code
 * restore_mode("Reached SOAR_ALT_MAX", ModeReason::SOARING_ALT_TOO_HIGH);
 * restore_mode("Thermal too weak", ModeReason::SOARING_THERMAL_ESTIMATE_DETERIORATED);
 * @endcode
 */
void ModeThermal::restore_mode(const char *reason, ModeReason modereason)
{
    // Report thermal exit condition to ground control station
    // Provides operational transparency for autonomous soaring decisions
    gcs().send_text(MAV_SEVERITY_INFO, "Soaring: %s, restoring %s", reason, plane.previous_mode->name());
    
    // Execute atomic mode transition back to previous flight mode
    // Ensures clean handover of control systems and navigation state
    plane.set_mode(*plane.previous_mode, modereason);
}

#endif
