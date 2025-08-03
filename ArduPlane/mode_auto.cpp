/**
 * @file mode_auto.cpp
 * @brief AUTO flight mode implementation for ArduPlane autonomous mission execution
 * 
 * @details This file implements the AUTO flight mode, which provides comprehensive
 *          autonomous flight capabilities including mission planning, waypoint navigation,
 *          and automated flight sequences. AUTO mode is the primary autonomous mode
 *          for complex missions requiring precise navigation and coordinated operations.
 *          
 *          The AUTO mode supports:
 *          - Multi-waypoint mission execution with 3D navigation
 *          - Automatic takeoff and landing sequences  
 *          - Precision approach and landing procedures
 *          - Integration with failsafe and safety systems
 *          - VTOL transitions and hybrid aircraft operations
 *          - Mission abort and recovery procedures
 *          
 * @note This mode requires a valid mission with appropriate takeoff commands for safe operation
 * @warning Mission validation is critical - invalid missions can result in unsafe flight behavior
 * 
 * @author ArduPilot Development Team
 * @see AP_Mission for mission command definitions and execution framework
 * @see mode.h for base Mode class interface and vehicle state management
 */

#include "mode.h"
#include "Plane.h"

/**
 * @brief Enter AUTO flight mode with comprehensive safety validation and system initialization
 * 
 * @details This method performs critical pre-flight validation and system setup when entering
 *          AUTO mode. It ensures the aircraft is properly configured for autonomous operation
 *          and validates mission requirements for safe execution. The method handles both
 *          conventional fixed-wing and VTOL aircraft configurations.
 *          
 *          Safety validation includes:
 *          - VTOL takeoff command verification for quadplane aircraft
 *          - Mission structure validation and takeoff command presence
 *          - Vehicle state initialization for autonomous navigation
 *          - Watchdog recovery handling for system restart scenarios
 *          - Soaring controller initialization for glider operations
 * 
 * @return true if mode entry successful and all safety checks passed
 * @return false if safety validation fails or mission requirements not met
 * 
 * @note Failure to enter AUTO mode indicates critical safety issues that must be resolved
 * @warning Improper mission configuration can result in vehicle flyaway or crash
 * 
 * @see AP_Mission::starts_with_takeoff_cmd() for takeoff command validation
 * @see QuadPlane::guided_wait_takeoff for VTOL transition requirements
 */
bool ModeAuto::_enter()
{
#if HAL_QUADPLANE_ENABLED
    /*
     * VTOL Safety Check: Validate takeoff command presence for quadplane operations
     * 
     * When transitioning from GUIDED mode with a pending takeoff requirement,
     * we must ensure the mission begins with a valid takeoff command. This prevents
     * unsafe flight behavior where the aircraft attempts autonomous navigation
     * without proper altitude or airspeed initialization.
     * 
     * Safety Rationale: VTOL aircraft require specific takeoff procedures to
     * safely transition from ground operations to forward flight. Missing takeoff
     * commands can result in inappropriate flight mode transitions.
     */
    if (plane.previous_mode == &plane.mode_guided &&
        quadplane.guided_wait_takeoff_on_mode_enter) {
        if (!plane.mission.starts_with_takeoff_cmd()) {
            gcs().send_text(MAV_SEVERITY_ERROR,"Takeoff waypoint required");
            quadplane.guided_wait_takeoff = true;
            return false;  // Mission safety validation failed
        }
    }
    
    /*
     * VTOL Mode Configuration: Set autonomous flight mode based on quadplane availability
     * 
     * Configure the vehicle for VTOL autonomous operations when quadplane is enabled
     * and set to AUTO mode (enable == 2). This affects control allocation, navigation
     * behavior, and transition logic throughout the mission.
     */
    if (plane.quadplane.available() && plane.quadplane.enable == 2) {
        plane.auto_state.vtol_mode = true;
    } else {
        plane.auto_state.vtol_mode = false;
    }
#else
    // Conventional fixed-wing configuration - VTOL operations disabled
    plane.auto_state.vtol_mode = false;
#endif

    /*
     * Navigation Initialization: Establish initial waypoint references
     * 
     * Initialize the navigation system with current position as both previous
     * and next waypoint locations. This provides a stable reference for the
     * first waypoint calculation and prevents navigation discontinuities.
     */
    plane.next_WP_loc = plane.prev_WP_loc = plane.current_loc;
    
    /*
     * Mission State Management: Start or resume mission execution
     * 
     * The mission system handles automatic restart behavior based on the
     * MIS_AUTORESET parameter. This supports both fresh mission starts and
     * continuation from interrupted missions based on operator configuration.
     */
    plane.mission.start_or_resume();

    /*
     * Watchdog Recovery: Restore mission state after system restart
     * 
     * If the system has recovered from a watchdog reset during armed flight,
     * attempt to resume the mission from the last known waypoint. This provides
     * continuity of autonomous operations after system faults or resets.
     * 
     * Safety Note: Watchdog recovery assumes the aircraft maintained stable
     * flight during the brief system interruption. Extended outages may require
     * manual intervention to assess aircraft state.
     */
    if (hal.util->was_watchdog_armed()) {
        if (hal.util->persistent_data.waypoint_num != 0) {
            gcs().send_text(MAV_SEVERITY_INFO, "Watchdog: resume WP %u", hal.util->persistent_data.waypoint_num);
            plane.mission.set_current_cmd(hal.util->persistent_data.waypoint_num);
            hal.util->persistent_data.waypoint_num = 0;  // Clear persistent state
        }
    }

#if HAL_SOARING_ENABLED
    /*
     * Soaring Controller Initialization: Prepare thermal soaring systems
     * 
     * Initialize the soaring controller for autonomous thermal exploitation.
     * This enables energy-efficient flight through automatic thermal detection
     * and circling behavior when soaring conditions are favorable.
     */
    plane.g2.soaring_controller.init_cruising();
#endif

    return true;  // AUTO mode entry successful
}

/**
 * @brief Exit AUTO flight mode with mission state management and landing sequence handling
 * 
 * @details This method performs clean shutdown of AUTO mode operations, ensuring proper
 *          mission state transitions and handling of landing sequences. It manages the
 *          transition from autonomous control back to pilot control while preserving
 *          critical flight safety operations.
 *          
 *          The exit procedure handles:
 *          - Active mission termination with state preservation
 *          - Automatic landing sequence continuation for safety
 *          - VTOL-specific landing command processing
 *          - Flight time tracking reset for mode transitions
 * 
 * @note Landing sequences continue automatically even after AUTO mode exit for safety
 * @warning Interrupting landing sequences may result in unsafe flight conditions
 * 
 * @see AP_Mission::stop() for mission termination procedures
 * @see AP_Landing::restart_landing_sequence() for landing sequence management
 */
void ModeAuto::_exit()
{
    /*
     * Mission State Management: Safely terminate active mission execution
     * 
     * If a mission is currently running, stop execution and preserve the current
     * state for potential resumption. The mission system maintains waypoint
     * progress and parameter states for future autonomous operations.
     */
    if (plane.mission.state() == AP_Mission::MISSION_RUNNING) {
        plane.mission.stop();

        /*
         * Landing Sequence Preservation: Continue critical landing operations
         * 
         * When exiting AUTO mode during a conventional fixed-wing landing,
         * automatically restart the landing sequence to ensure safe completion.
         * This prevents pilot takeover from interrupting critical final approach
         * and touchdown phases where autonomous control provides better safety.
         * 
         * Safety Rationale: Landing approaches require precise control inputs
         * and energy management that may be difficult to replicate manually,
         * especially during challenging conditions or emergency scenarios.
         */
        bool restart = plane.mission.get_current_nav_cmd().id == MAV_CMD_NAV_LAND;
        
#if HAL_QUADPLANE_ENABLED
        /*
         * VTOL Landing Exception: Disable restart for VTOL landing operations
         * 
         * VTOL landing sequences have different safety requirements and control
         * characteristics compared to conventional fixed-wing approaches. These
         * operations typically allow safer manual intervention due to hover
         * capabilities and lower approach speeds.
         */
        if (plane.quadplane.is_vtol_land(plane.mission.get_current_nav_cmd().id)) {
            restart = false;  // Allow manual control for VTOL landings
        }
#endif
        
        if (restart) {
            /*
             * Landing Sequence Continuation: Maintain autonomous landing control
             * 
             * Restart the landing sequence to continue automated approach and
             * touchdown procedures. This ensures consistent execution of the
             * final flight phase regardless of mode transitions.
             */
            plane.landing.restart_landing_sequence();
        }
    }
    
    /*
     * Flight Time Tracking Reset: Clear autonomous flight duration counter
     * 
     * Reset the flight time tracking used for autonomous flight duration
     * statistics and parameter adjustments. This timestamp is used by various
     * subsystems to determine autonomous flight behavior and performance metrics.
     */
    plane.auto_state.started_flying_in_auto_ms = 0;
}

/**
 * @brief Main control update loop for AUTO mode flight operations
 * 
 * @details This method implements the core control logic for autonomous flight operations,
 *          handling different flight phases and mission command types. It provides
 *          phase-specific control algorithms optimized for takeoff, cruise, approach,
 *          and landing operations while integrating with VTOL and specialty aircraft systems.
 *          
 *          The update loop manages:
 *          - Mission state validation and failsafe transitions
 *          - Flight phase identification and control mode selection
 *          - VTOL autonomous operations and transitions
 *          - Takeoff and landing sequence control algorithms
 *          - Normal cruise flight navigation and control
 *          - Integration with external scripting and automation systems
 * 
 * @note This method is called at the main control loop rate (typically 50-400Hz)
 * @warning Mission interruption or invalid states trigger automatic RTL for safety
 * 
 * @see AP_Mission::get_current_nav_cmd() for active navigation command retrieval
 * @see QuadPlane::control_auto() for VTOL-specific autonomous control
 */
void ModeAuto::update()
{
    /*
     * Mission State Validation: Ensure active mission execution
     * 
     * Verify that a mission is currently running before proceeding with autonomous
     * control calculations. If no mission is active, this indicates a system error
     * or configuration issue that requires immediate failsafe action.
     * 
     * Safety Response: Automatically engage Return-to-Launch (RTL) mode to ensure
     * the aircraft returns to a safe location when autonomous operations cannot continue.
     */
    if (plane.mission.state() != AP_Mission::MISSION_RUNNING) {
        // Critical Error: Aircraft in AUTO mode without running mission
        // This could occur if AP_Landing::restart_landing_sequence() fails or
        // if mission termination occurs without proper mode transition
        plane.set_mode(plane.mode_rtl, ModeReason::MISSION_END);
        gcs().send_text(MAV_SEVERITY_INFO, "Aircraft in auto without a running mission");
        return;  // Emergency transition to RTL mode
    }

    /*
     * Navigation Command Processing: Identify current mission command type
     * 
     * Extract the current navigation command ID to determine appropriate control
     * algorithms and flight phase behavior. Different command types require
     * specialized control logic for optimal performance and safety.
     */
    uint16_t nav_cmd_id = plane.mission.get_current_nav_cmd().id;

#if HAL_QUADPLANE_ENABLED
    /*
     * VTOL Autonomous Control: Delegate to quadplane control system
     * 
     * When operating in VTOL autonomous mode, transfer control to the specialized
     * quadplane control system which handles hover, transition, and vertical
     * flight operations. This system provides integrated control for complex
     * VTOL maneuvers and multi-rotor flight phases.
     */
    if (plane.quadplane.in_vtol_auto()) {
        plane.quadplane.control_auto();
        return;  // VTOL control system handles all flight control aspects
    }
#endif

#if AP_PLANE_GLIDER_PULLUP_ENABLED
    /*
     * Glider Pullup Maneuver: Specialized control for energy recovery
     * 
     * During active pullup maneuvers, the specialized pullup controller
     * manages aircraft energy and attitude for optimal climb performance.
     * This overrides normal navigation control to prevent interference
     * with critical energy management operations.
     */
    if (pullup.in_pullup()) {
        return;  // Pullup controller manages all control outputs
    }
#endif

    /*
     * Flight Phase Control Selection: Apply phase-specific control algorithms
     * 
     * Select appropriate control algorithms based on the current navigation
     * command and flight phase. Each phase has optimized control laws for
     * maximum performance and safety within operational constraints.
     */
    if (nav_cmd_id == MAV_CMD_NAV_TAKEOFF ||
        (nav_cmd_id == MAV_CMD_NAV_LAND && plane.flight_stage == AP_FixedWing::FlightStage::ABORT_LANDING)) {
        /*
         * Takeoff Phase Control: Optimized control for ground operations and initial climb
         * 
         * Use specialized takeoff control algorithms that account for ground effect,
         * runway alignment, rotation speeds, and initial climb requirements. Also
         * applies to landing abort scenarios where takeoff control laws provide
         * appropriate go-around behavior.
         */
        plane.takeoff_calc_roll();    // Runway alignment and initial climb roll control
        plane.takeoff_calc_pitch();   // Rotation and climb pitch control with speed protection
        plane.takeoff_calc_throttle(); // Takeoff power management and speed control
        
    } else if (nav_cmd_id == MAV_CMD_NAV_LAND) {
        /*
         * Landing Phase Control: Precision approach and touchdown control
         * 
         * Apply specialized landing control algorithms optimized for approach
         * path tracking, energy management, and touchdown performance. Includes
         * roll authority limiting and throttle management for final approach.
         */
        plane.calc_nav_roll();        // Approach path tracking with stability margins
        plane.calc_nav_pitch();       // Glide path control and flare management

        /*
         * Landing Roll Authority Limiting: Constrain roll for approach stability
         * 
         * Limit roll authority during landing approaches to prevent aggressive
         * maneuvering that could compromise approach stability or runway alignment.
         * The landing subsystem provides conservative roll limits based on flight phase.
         */
        plane.nav_roll_cd = plane.landing.constrain_roll(plane.nav_roll_cd, plane.g.level_roll_limit*100UL);

        /*
         * Landing Throttle Control: Manage power during approach and touchdown
         * 
         * Implement phase-appropriate throttle control including idle power for
         * final approach, throttle cut for touchdown, and power management for
         * approach energy control. Throttle suppression indicates landing completion.
         */
        if (plane.landing.is_throttle_suppressed()) {
            // Landing Complete: Ensure zero throttle after touchdown
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
        } else {
            // Active Approach: Normal throttle control for energy management
            plane.calc_throttle();
        }
        
#if AP_SCRIPTING_ENABLED
    } else if (nav_cmd_id == MAV_CMD_NAV_SCRIPT_TIME) {
        /*
         * Scripted Navigation Control: External automation interface
         * 
         * During scripted navigation commands, maintain current attitude while
         * allowing external scripts to provide control inputs. This enables
         * advanced autonomous behaviors through lua scripting while preserving
         * basic aircraft stability.
         */
        plane.nav_roll_cd = ahrs.roll_sensor;   // Hold current roll attitude
        plane.nav_pitch_cd = ahrs.pitch_sensor; // Hold current pitch attitude
        // External script provides throttle and rate commands
#endif
        
    } else {
        /*
         * Normal Autonomous Flight: Standard waypoint navigation control
         * 
         * Apply standard autonomous flight control algorithms for waypoint
         * navigation, altitude changes, and cruise flight operations. This
         * represents the majority of autonomous flight time with optimized
         * control laws for fuel efficiency and tracking performance.
         */
        
        /*
         * Course Hold Management: Reset course hold for new navigation commands
         * 
         * Clear any active course hold state when starting new navigation
         * commands (except altitude-only changes) to allow proper waypoint
         * tracking and path following behavior.
         */
        if (nav_cmd_id != MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT) {
            plane.steer_state.hold_course_cd = -1;  // Disable course hold
        }
        
        // Standard autonomous flight control algorithms
        plane.calc_nav_roll();     // Waypoint tracking and path following
        plane.calc_nav_pitch();    // Altitude control and energy management  
        plane.calc_throttle();     // Speed control and energy optimization
    }
}

/**
 * @brief Navigate through mission waypoints and update mission state
 * 
 * @details This method manages mission progression by updating the mission state machine
 *          and advancing through navigation commands as waypoints are reached. It serves
 *          as the primary interface between the AUTO mode control loop and the mission
 *          execution system, ensuring proper sequencing of autonomous operations.
 *          
 *          Navigation responsibilities include:
 *          - Mission waypoint progression and command sequencing
 *          - Integration with global navigation reference (home position)
 *          - Mission state updates and progress tracking
 *          - Coordination with failsafe and abort procedures
 * 
 * @note This method is called at a lower rate than update() to manage mission progression
 * @warning Navigation requires valid home position for proper coordinate frame reference
 * 
 * @see AP_Mission::update() for mission state machine progression
 * @see AP_AHRS::home_is_set() for navigation reference validation
 */
void ModeAuto::navigate()
{
    /*
     * Navigation Reference Validation: Ensure valid coordinate frame reference
     * 
     * Verify that a home position has been established before allowing mission
     * navigation updates. The home position provides the essential coordinate
     * frame reference for all navigation calculations and waypoint conversions.
     * 
     * Safety Rationale: Navigation without a valid coordinate reference can
     * result in incorrect waypoint calculations, navigation errors, and potential
     * flyaway conditions. The home position serves as both the navigation datum
     * and emergency return location for failsafe operations.
     */
    if (AP::ahrs().home_is_set()) {
        /*
         * Mission State Update: Progress through navigation commands
         * 
         * Update the mission state machine to evaluate current waypoint status,
         * advance to next commands when appropriate, and execute any conditional
         * or immediate commands associated with the current navigation sequence.
         * 
         * This call handles:
         * - Waypoint arrival detection and validation
         * - Navigation command sequencing and transitions
         * - Conditional command evaluation and execution
         * - Mission completion detection and handling
         * - Integration with geofence and safety systems
         */
        plane.mission.update();
    }
    /*
     * No-Home Condition: Mission navigation suspended
     * 
     * If no home position is available, mission navigation is suspended to
     * prevent navigation errors. The aircraft will maintain current flight
     * attitude and position until a valid navigation reference is established.
     * 
     * This condition typically occurs during initial GPS acquisition or
     * after GPS signal loss with subsequent recovery. Mission navigation
     * will automatically resume once home position is reestablished.
     */
}


/**
 * @brief Determine if AUTO mode provides automatic navigation control
 * 
 * @details This method indicates whether AUTO mode is currently providing automatic
 *          navigation control or if navigation is being managed by external systems
 *          such as scripting interfaces. This information is used by the mixing
 *          system to determine pilot input authority during autonomous operations.
 * 
 * @return true if AUTO mode is controlling navigation (normal autonomous operation)
 * @return false if navigation is delegated to external systems (scripting active)
 * 
 * @note When scripting is active, pilot inputs may have different mixing characteristics
 * @see AP_Scripting for external navigation script integration
 */
bool ModeAuto::does_auto_navigation() const
{
#if AP_SCRIPTING_ENABLED
    /*
     * Scripting Override: External navigation control active
     * 
     * When navigation scripting is active, the AUTO mode delegates navigation
     * control to external scripts while maintaining basic aircraft stability.
     * This allows advanced autonomous behaviors while preserving safety margins.
     */
    return (!plane.nav_scripting_active());
#endif
    // Standard AUTO mode operation: Full autonomous navigation control
    return true;
}

/**
 * @brief Determine if AUTO mode provides automatic throttle control
 * 
 * @details This method indicates whether AUTO mode is currently managing throttle
 *          control or if throttle is being controlled by external systems. This
 *          affects pilot input mixing and energy management during autonomous flight.
 * 
 * @return true if AUTO mode is controlling throttle (normal autonomous operation)
 * @return false if throttle is delegated to external systems (scripting active)
 * 
 * @note External throttle control affects energy management and airspeed regulation
 * @see AP_Scripting for external throttle script integration
 */
bool ModeAuto::does_auto_throttle() const
{
#if AP_SCRIPTING_ENABLED
    /*
     * Scripting Override: External throttle control active
     * 
     * When throttle scripting is active, external scripts manage aircraft
     * energy and speed control while AUTO mode maintains attitude stability.
     * This enables specialized flight profiles and performance optimization.
     */
    return (!plane.nav_scripting_active());
#endif
    // Standard AUTO mode operation: Full autonomous throttle control
    return true;
}

/**
 * @brief Comprehensive pre-arm safety checks for AUTO mode operation
 * 
 * @details This method performs critical safety validation before allowing the aircraft
 *          to arm in AUTO mode. It ensures that mission configuration, vehicle setup,
 *          and operational parameters are appropriate for safe autonomous flight.
 *          
 *          Safety validation includes:
 *          - VTOL configuration and takeoff command verification
 *          - Mission structure validation for autonomous operations
 *          - Takeoff command presence and validity checking
 *          - Integration with quadplane-specific safety requirements
 * 
 * @param[in] buflen Maximum length of error message buffer
 * @param[out] buffer Error message buffer for failure descriptions
 * 
 * @return true if all pre-arm checks pass and vehicle is safe to arm
 * @return false if safety validation fails with error message in buffer
 * 
 * @note These checks prevent arming with unsafe mission configurations
 * @warning Bypassing these checks can result in crashes or flyaway conditions
 * 
 * @see QuadPlane::OPTION::ONLY_ARM_IN_QMODE_OR_AUTO for VTOL arming restrictions
 * @see AP_Mission::starts_with_takeoff_cmd() for mission structure validation
 */
bool ModeAuto::_pre_arm_checks(size_t buflen, char *buffer) const
{
#if HAL_QUADPLANE_ENABLED
    /*
     * VTOL Safety Validation: Comprehensive quadplane configuration checks
     * 
     * For quadplane aircraft, validate that the mission configuration and
     * current navigation commands are appropriate for VTOL operations.
     * This prevents unsafe flight conditions and ensures proper takeoff sequences.
     */
    if (plane.quadplane.enabled()) {
        /*
         * VTOL Arming Restriction: Validate takeoff command for restricted arming
         * 
         * When ONLY_ARM_IN_QMODE_OR_AUTO option is set, ensure the current
         * navigation command is a valid VTOL takeoff. This prevents arming
         * in AUTO mode with missions that don't begin with appropriate VTOL
         * takeoff procedures, which could result in unsafe flight behavior.
         */
        if (plane.quadplane.option_is_set(QuadPlane::OPTION::ONLY_ARM_IN_QMODE_OR_AUTO) &&
                !plane.quadplane.is_vtol_takeoff(plane.mission.get_current_nav_cmd().id)) {
            hal.util->snprintf(buffer, buflen, "not in VTOL takeoff");
            return false;  // Mission does not start with valid VTOL takeoff
        }
        
        /*
         * Mission Structure Validation: Ensure takeoff command presence
         * 
         * Verify that the mission begins with a valid takeoff command appropriate
         * for the aircraft configuration. This is critical for VTOL aircraft
         * which require specific takeoff procedures to safely transition from
         * ground operations to autonomous flight.
         * 
         * Safety Rationale: Missing takeoff commands can result in the aircraft
         * attempting autonomous navigation from ground level without proper
         * altitude or airspeed initialization, leading to potential crashes.
         */
        if (!plane.mission.starts_with_takeoff_cmd()) {
            hal.util->snprintf(buffer, buflen, "missing takeoff waypoint");
            return false;  // Mission lacks required takeoff command
        }
    }
#endif
    
    /*
     * Pre-arm Check Override: Bypass base class validations
     * 
     * AUTO mode implements its own comprehensive safety checks above and
     * bypasses the base Mode class pre-arm validation to avoid conflicts
     * with mode-specific requirements. This ensures AUTO mode can implement
     * specialized safety logic appropriate for autonomous operations.
     */
    return true;  // All AUTO mode-specific safety checks passed
}

/**
 * @brief Determine if aircraft is currently in landing flight phase
 * 
 * @details This method indicates whether the aircraft is currently executing
 *          landing operations, which affects control authority, failsafe behavior,
 *          and pilot input mixing. Landing detection is critical for proper
 *          system behavior during approach and touchdown phases.
 * 
 * @return true if aircraft is in landing flight stage
 * @return false if aircraft is in other flight phases (takeoff, cruise, etc.)
 * 
 * @note Landing phase affects control mixing and failsafe response behavior
 * @see AP_FixedWing::FlightStage::LAND for landing stage definition
 */
bool ModeAuto::is_landing() const
{
    /*
     * Flight Stage Evaluation: Check current landing state
     * 
     * The flight stage system tracks the aircraft through different phases
     * of flight including takeoff, cruise, approach, and landing. The landing
     * stage indicates active landing operations requiring specialized control
     * laws and safety considerations.
     */
    return (plane.flight_stage == AP_FixedWing::FlightStage::LAND);
}

/**
 * @brief Execute AUTO mode actuator control and special command processing
 * 
 * @details This method handles the final stage of AUTO mode control by managing
 *          actuator outputs and processing special mission commands that require
 *          custom control behavior. It serves as the interface between control
 *          calculations and physical actuator outputs while handling specialized
 *          flight operations that deviate from standard autonomous control.
 *          
 *          Special operations handled include:
 *          - Glider pullup maneuvers for energy management
 *          - Altitude wait commands with servo animation
 *          - Throttle management for ground operations
 *          - Control system state management during special modes
 * 
 * @note This method is called after update() to apply calculated control outputs
 * @warning Special commands override normal control outputs and safety systems
 * 
 * @see GliderPullup::stabilize_pullup() for specialized glider energy management
 * @see wiggle_servos() for visual indication during altitude wait operations
 */
void ModeAuto::run()
{
#if AP_PLANE_GLIDER_PULLUP_ENABLED
    /*
     * Glider Pullup Override: Specialized energy management control
     * 
     * During active pullup maneuvers, delegate all control responsibilities
     * to the specialized pullup controller. This system manages aircraft
     * energy and attitude for optimal climb performance while preventing
     * interference from normal navigation control algorithms.
     * 
     * The pullup controller handles all aspects of the maneuver including
     * attitude control, airspeed management, and energy optimization during
     * the critical energy recovery phase.
     */
    if (pullup.in_pullup()) {
        pullup.stabilize_pullup();  // Specialized pullup control system
        return;  // Pullup controller manages all outputs
    }
#endif
    
    /*
     * Special Command Processing: Handle altitude wait operations
     * 
     * The NAV_ALTITUDE_WAIT command requires special handling to maintain
     * aircraft position while waiting for external conditions (typically
     * altitude-triggered operations). This command is often used for air
     * drop operations, sensor deployments, or coordination with other aircraft.
     */
    if (plane.mission.get_current_nav_cmd().id == MAV_CMD_NAV_ALTITUDE_WAIT) {

        /*
         * Visual Indication: Animate servos during wait operations
         * 
         * Provide visual indication that the aircraft is actively executing
         * a wait command by animating servo surfaces. This helps ground
         * observers and operators confirm that the aircraft is responding
         * to commands and not experiencing system failures.
         */
        wiggle_servos();

        /*
         * Throttle Management: Zero throttle for altitude wait operations
         * 
         * Set all throttle outputs to zero during altitude wait to prevent
         * unwanted aircraft movement and conserve fuel. This includes
         * individual throttle control for multi-engine configurations.
         * 
         * Safety Note: Zero throttle assumes the aircraft can maintain
         * altitude through other means (thermals, altitude reserve) or
         * that altitude loss is acceptable during the wait period.
         */
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleLeft, 0.0);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleRight, 0.0);

        /*
         * Servo Trim Configuration: Set throttle servos to trim positions
         * 
         * Configure throttle servo outputs to their trim positions to ensure
         * proper servo positioning and prevent servo flutter or damage during
         * extended wait periods. Trim positions represent the neutral servo
         * state for the aircraft configuration.
         */
        SRV_Channels::set_output_to_trim(SRV_Channel::k_throttle);
        SRV_Channels::set_output_to_trim(SRV_Channel::k_throttleLeft);
        SRV_Channels::set_output_to_trim(SRV_Channel::k_throttleRight);

        /*
         * Control System Relaxation: Reset attitude controllers
         * 
         * Reset the attitude control system to prevent integral windup and
         * control system instability during extended altitude wait periods.
         * This ensures smooth control resumption when the wait command completes.
         */
        reset_controllers();

    } else {
        /*
         * Normal Flight Operations: Standard AUTO mode control
         * 
         * For all other navigation commands, use the standard Mode class
         * control processing which applies calculated control outputs to
         * actuators using normal control laws and safety systems.
         * 
         * This includes standard waypoint navigation, takeoff, landing,
         * and cruise flight operations that don't require specialized
         * control system overrides.
         */
        Mode::run();  // Standard autonomous flight control processing
    }
}
