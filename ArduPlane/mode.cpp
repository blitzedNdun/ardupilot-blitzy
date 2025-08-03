/**
 * @file mode.cpp
 * @brief ArduPlane Flight Mode Base Class Implementation
 * 
 * @details This file implements the foundational Mode base class that provides common
 *          functionality for all ArduPlane flight modes. The Mode class serves as the
 *          abstract base for all flight control modes including manual, stabilized,
 *          and autonomous flight operations across both traditional fixed-wing and
 *          VTOL quadplane configurations.
 * 
 *          This implementation handles:
 *          - Common mode lifecycle management (entry, exit, state transitions)
 *          - Shared controller initialization and reset procedures
 *          - Cross-mode safety validation and pre-arm checks
 *          - Vehicle state management during mode transitions
 *          - Integration patterns for vehicle-specific implementations
 * 
 * @note All mode-specific implementations inherit from this base class and override
 *       virtual methods to provide specialized behavior while maintaining consistent
 *       mode management infrastructure.
 * 
 * @see mode.h for complete Mode class interface documentation
 * @see Plane::set_mode() for mode transition orchestration
 * 
 * Source: /ArduPlane/mode.cpp
 */

#include "Plane.h"

/**
 * @brief Default constructor for Mode base class
 * 
 * @details Initializes the Mode base class with references to essential flight control
 *          subsystems. This constructor establishes connections to shared resources
 *          that are available to all flight modes including AHRS (attitude estimation),
 *          quadplane control systems (if enabled), and core vehicle state.
 * 
 *          The initialization order is critical for proper system startup:
 *          1. Initialize unused integer for constructor compatibility
 *          2. Set up quadplane control system references (if HAL_QUADPLANE_ENABLED)
 *          3. Establish AHRS reference for attitude and navigation data
 * 
 * @note Constructor uses initialization list to ensure proper reference binding
 *       and avoid unnecessary copying of large subsystem objects
 * 
 * @warning References must remain valid throughout mode lifetime - they point
 *          to systems managed by the main Plane class singleton
 * 
 * Source: /ArduPlane/mode.cpp:3-14
 */
Mode::Mode() :
    unused_integer{17},
#if HAL_QUADPLANE_ENABLED
    pos_control(plane.quadplane.pos_control),
    attitude_control(plane.quadplane.attitude_control),
    loiter_nav(plane.quadplane.loiter_nav),
    quadplane(plane.quadplane),
    poscontrol(plane.quadplane.poscontrol),
#endif
    ahrs(plane.ahrs)
{
}

/**
 * @brief Exit the current flight mode with proper cleanup
 * 
 * @details Performs comprehensive cleanup operations when transitioning away from this
 *          flight mode. This method ensures that mode-specific state is properly
 *          cleaned up and shared systems are left in a consistent state for the
 *          incoming mode.
 * 
 *          The cleanup sequence includes:
 *          1. Call mode-specific cleanup via virtual _exit() method
 *          2. Restore autotuning state if transitioning away from tuning operations
 *          3. Reset mode-specific flags and state variables
 * 
 * @note This method is called automatically during mode transitions and should
 *       not be invoked directly by user code. The mode transition system handles
 *       proper sequencing of exit/enter operations.
 * 
 * @warning Cleanup operations must complete quickly to avoid blocking mode transitions
 *          or affecting flight safety during critical phases like landing or takeoff
 * 
 * @see _exit() for mode-specific cleanup implementation in derived classes
 * @see enter() for complementary mode entry processing
 * @see Plane::set_mode() for complete mode transition orchestration
 * 
 * Source: /ArduPlane/mode.cpp:16-25
 */
void Mode::exit()
{
    // call sub-classes exit
    _exit();
    // stop autotuning if not AUTOTUNE mode
    if (plane.control_mode != &plane.mode_autotune){
        plane.autotune_restore();
    }

}

/**
 * @brief Enter this flight mode with comprehensive state initialization
 * 
 * @details Performs complete mode entry initialization including state reset, system
 *          preparation, and mode-specific setup. This method implements the standardized
 *          mode entry sequence that ensures consistent and safe transitions between all
 *          flight modes in the ArduPlane system.
 * 
 *          The entry sequence is carefully ordered to ensure system consistency:
 * 
 *          **Phase 1: State Reset and Preparation**
 *          - Reset navigation scripting and autonomous behaviors
 *          - Clear special flight states (inverted flight, takeoff sequences)
 *          - Initialize navigation waypoint tracking and mission state
 *          - Reset crash detection and safety monitoring systems
 *          - Clear external guidance and forced control inputs
 * 
 *          **Phase 2: System Configuration**
 *          - Configure camera systems for autonomous vs manual operation
 *          - Initialize flight performance tracking variables
 *          - Reset special flight modes (taildrag takeoff, rotation states)
 *          - Establish initial waypoint and loiter references
 *          - Record mode change timing for performance analysis
 * 
 *          **Phase 3: Vehicle Type Setup**
 *          - Configure VTOL vs fixed-wing operational modes
 *          - Initialize quadplane control systems if enabled
 *          - Reset terrain following and altitude management
 *          - Stop system identification operations for mode transition
 * 
 *          **Phase 4: Mode-Specific Initialization**
 *          - Call virtual _enter() method for mode-specific setup
 *          - Validate mode entry success before proceeding
 * 
 *          **Phase 5: Post-Entry System Updates** (only if _enter() succeeds)
 *          - Configure throttle management based on mode automation level
 *          - Initialize ADS-B collision avoidance for autonomous modes
 *          - Reset navigation controller state for clean mode start
 *          - Update steering and flight control integrators
 *          - Reconfigure failsafe systems for new mode requirements
 *          - Handle fence recovery procedures for manual mode entry
 *          - Reset mission state for appropriate mode types
 *          - Update flight stage classification and landing detection
 *          - Configure quadplane assistance and transition logic
 * 
 * @return true if mode entry completed successfully
 * @return false if mode-specific validation failed (handled by mode manager)
 * 
 * @note This method coordinates between common infrastructure and mode-specific
 *       requirements through the virtual _enter() method pattern
 * 
 * @warning Mode entry failure will trigger automatic fallback to a safe mode
 *          such as MANUAL or STABILIZE depending on flight conditions
 * 
 * @see _enter() for mode-specific entry validation in derived classes
 * @see exit() for complementary mode cleanup processing
 * @see Plane::set_mode() for complete mode transition state machine
 * 
 * **Integration Notes:**
 * - Navigation systems reset to prevent cross-mode interference
 * - Control integrators cleared to prevent windup from previous mode
 * - Failsafe systems reconfigured based on new mode capabilities
 * - Mission state managed appropriately for autonomous vs manual modes
 * - VTOL systems initialized based on mode flight characteristics
 * 
 * **Safety Considerations:**
 * - All safety-critical state variables reset to known safe values
 * - Crash detection cleared to prevent false positives on mode change
 * - Throttle suppression applied appropriately for mode automation level
 * - Fence recovery initiated if mode change represents pilot intervention
 * 
 * Source: /ArduPlane/mode.cpp:27-171
 */
bool Mode::enter()
{
#if AP_SCRIPTING_ENABLED
    // reset nav_scripting.enabled
    plane.nav_scripting.enabled = false;
#endif

    // cancel inverted flight
    plane.auto_state.inverted_flight = false;
    
    // cancel waiting for rudder neutral
    plane.takeoff_state.waiting_for_rudder_neutral = false;

    // don't cross-track when starting a mission
    plane.auto_state.next_wp_crosstrack = false;

    // reset landing check
    plane.auto_state.checked_for_autoland = false;

    // zero locked course
    plane.steer_state.locked_course_err = 0;
    plane.steer_state.locked_course = false;

    // reset crash detection
    plane.crash_state.is_crashed = false;
    plane.crash_state.impact_detected = false;

    // reset external attitude guidance
    plane.guided_state.last_forced_rpy_ms.zero();
    plane.guided_state.last_forced_throttle_ms = 0;

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    plane.guided_state.target_heading = -4; // radians here are in range -3.14 to 3.14, so a default value needs to be outside that range
    plane.guided_state.target_heading_type = GUIDED_HEADING_NONE;
    plane.guided_state.target_airspeed_cm = -1; // same as above, although an airspeed of -1 is rare on plane.
    plane.guided_state.target_alt_time_ms = 0;
    plane.guided_state.target_location.set_alt_cm(-1, Location::AltFrame::ABSOLUTE); 
#endif

#if AP_CAMERA_ENABLED
    plane.camera.set_is_auto_mode(this == &plane.mode_auto);
#endif

    // zero initial pitch and highest airspeed on mode change
    plane.auto_state.highest_airspeed = 0;
    plane.auto_state.initial_pitch_cd = ahrs.pitch_sensor;

    // disable taildrag takeoff on mode change
    plane.auto_state.fbwa_tdrag_takeoff_mode = false;

    // wipe the takeoff rotation complete state
    plane.auto_state.rotation_complete = false;

    // start with previous WP at current location
    plane.prev_WP_loc = plane.current_loc;

    // new mode means new loiter
    plane.loiter.start_time_ms = 0;

    // record time of mode change
    plane.last_mode_change_ms = AP_HAL::millis();

    // set VTOL auto state
    plane.auto_state.vtol_mode = is_vtol_mode();
    plane.auto_state.vtol_loiter = false;

    // initialize speed variable used in AUTO and GUIDED for DO_CHANGE_SPEED commands
    plane.new_airspeed_cm = -1;
    
    // clear postponed long failsafe if mode change (from GCS) occurs before recall of long failsafe
    plane.long_failsafe_pending = false;

#if HAL_QUADPLANE_ENABLED
    quadplane.mode_enter();
#endif

#if AP_TERRAIN_AVAILABLE
    plane.target_altitude.terrain_following_pending = false;
#endif

#if AP_PLANE_SYSTEMID_ENABLED
    plane.g2.systemid.stop();
#endif

    // disable auto mode servo idle during altitude wait command
    plane.auto_state.idle_mode = false;

    bool enter_result = _enter();

    if (enter_result) {
        // -------------------
        // these must be done AFTER _enter() because they use the results to set more flags

        // start with throttle suppressed in auto_throttle modes
        plane.throttle_suppressed = does_auto_throttle();
#if HAL_ADSB_ENABLED
        plane.adsb.set_is_auto_mode(does_auto_navigation());
#endif

        // set the nav controller stale AFTER _enter() so that we can check if we're currently in a loiter during the mode change
        plane.nav_controller->set_data_is_stale();

        // reset steering integrator on mode change
        plane.steerController.reset_I();

        // update RC failsafe, as mode change may have necessitated changing the failsafe throttle
        plane.control_failsafe();

#if AP_FENCE_ENABLED
        // pilot requested flight mode change during a fence breach indicates pilot is attempting to manually recover
        // this flight mode change could be automatic (i.e. fence, battery, GPS or GCS failsafe)
        // but it should be harmless to disable the fence temporarily in these situations as well
        plane.fence.manual_recovery_start();
#endif
        //reset mission if in landing sequence, disarmed, not flying, and have changed to a non-autothrottle mode to clear prearm
        if (plane.mission.get_in_landing_sequence_flag() &&
            !plane.is_flying() && !plane.arming.is_armed_and_safety_off() &&
            !plane.control_mode->does_auto_navigation()) {
           GCS_SEND_TEXT(MAV_SEVERITY_INFO, "In landing sequence: mission reset");
           plane.mission.reset();
        }

        // Make sure the flight stage is correct for the new mode
        plane.update_flight_stage();
        
        // reset landing state
        plane.landing.reset();


#if HAL_QUADPLANE_ENABLED
        if (quadplane.enabled()) {
            float aspeed;
            bool have_airspeed = quadplane.ahrs.airspeed_estimate(aspeed);
            quadplane.assisted_flight = quadplane.assist.should_assist(aspeed, have_airspeed);
        }

        if (is_vtol_mode() && !quadplane.tailsitter.enabled()) {
            // if flying inverted and entering a VTOL mode cancel
            // inverted flight
            plane.inverted_flight = false;
        }
#endif
    }

    return enter_result;
}

/**
 * @brief Determine if VTOL mode uses manual throttle control
 * 
 * @details Analyzes current flight configuration to determine whether the vertical
 *          throttle in VTOL modes should be under direct pilot control or automated
 *          system management. This determination is critical for proper throttle
 *          authority distribution in quadplane aircraft.
 * 
 *          **Decision Logic:**
 *          For tailsitter aircraft in Q-assisted forward flight:
 *          - Forward throttle directly controls vertical motors
 *          - Throttle authority follows forward flight mode characteristics
 *          - Manual forward throttle → manual vertical throttle
 *          - Auto forward throttle → auto vertical throttle
 * 
 *          For all other configurations:
 *          - Default to automated vertical throttle control
 *          - Individual VTOL modes override this method for manual control
 * 
 * @return true if pilot should have direct throttle control in VTOL mode
 * @return false if automated throttle control should be used (default)
 * 
 * @note The boolean logic appears inverted because forward flight uses
 *       'does_auto_throttle()' while VTOL uses 'is_vtol_man_throttle()'.
 *       This maintains consistency with ArduCopter throttle conventions.
 * 
 * @warning Incorrect throttle authority can lead to pilot confusion or
 *          loss of control during VTOL operations, especially in transitions
 * 
 * **Integration with Vehicle Types:**
 * - **Tailsitters**: Forward and vertical throttle authority must match
 * - **Tiltrotors**: Independent throttle control for forward and vertical flight
 * - **Traditional Quadplanes**: Clear separation between flight modes
 * 
 * @see does_auto_throttle() for forward flight throttle determination
 * @see QuadPlane::tailsitter for tailsitter-specific flight logic
 * @see Mode-specific overrides in QSTABILIZE, QACRO for manual control
 * 
 * Source: /ArduPlane/mode.cpp:230-242
 */
bool Mode::is_vtol_man_throttle() const
{
#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.tailsitter.is_in_fw_flight() &&
        plane.quadplane.assisted_flight) {
        // We are a tailsitter that has fully transitioned to Q-assisted forward flight.
        // In this case the forward throttle directly drives the vertical throttle so
        // set vertical throttle state to match the forward throttle state. Confusingly the booleans are inverted,
        // forward throttle uses 'does_auto_throttle' whereas vertical uses 'is_vtol_man_throttle'.
        return !does_auto_throttle();
    }
#endif
    return false;
}

/**
 * @brief Update target altitude based on current flight situation and mode requirements
 * 
 * @details Implements sophisticated altitude management logic that adapts to various
 *          flight phases and operational requirements. This method evaluates the current
 *          flight situation and selects the appropriate altitude target and management
 *          strategy from multiple available options.
 * 
 *          **Altitude Management Priority Hierarchy:**
 * 
 *          1. **Landing Flare Operations** (Highest Priority)
 *             - Uses TECS_LAND_SINK parameter for controlled descent rate
 *             - Ignores normal altitude targets during flare phase
 *             - Ensures smooth touchdown at appropriate sink rate
 * 
 *          2. **Landing Approach Phase**
 *             - Calculates precise glide slope from approach waypoint to touchdown
 *             - Integrates rangefinder data for terrain-relative adjustments
 *             - Provides consistent approach angle for safe landings
 * 
 *          3. **Landing System Altitude Override**
 *             - Defers to landing system's altitude calculation if available
 *             - Used for complex landing sequences with multiple phases
 * 
 *          4. **Soaring Operations** (Glider Energy Management)
 *             - Maintains current altitude when throttle suppressed in thermals
 *             - Prevents altitude errors during unpowered gliding flight
 *             - Resets altitude offset to avoid confusion with powered flight
 * 
 *          5. **Loiter Target Achievement**
 *             - Locks to final altitude target once loiter location reached
 *             - Prevents altitude hunting during extended loiter operations
 * 
 *          6. **Terrain-Relative Navigation**
 *             - Handles terrain-following waypoints with ground-relative altitudes
 *             - Integrates with terrain database for precise ground clearance
 * 
 *          7. **Proportional Altitude Transitions**
 *             - Smooth altitude changes between waypoints with different heights
 *             - Rate-limited climb/descent based on waypoint progress
 *             - Altitude constrained within start/end waypoint envelope
 * 
 *          8. **Direct Waypoint Altitude** (Default)
 *             - Uses next waypoint altitude when no special conditions apply
 *             - Simplest case for most navigation scenarios
 * 
 * @note This method is called at the main loop rate (typically 50Hz) and must
 *       execute efficiently to maintain real-time performance
 * 
 * @warning Altitude target changes must be smooth to prevent TECS (Total Energy
 *          Control System) oscillations or abrupt flight path changes
 * 
 * **Safety Considerations:**
 * - Landing phases take absolute priority for safety
 * - Terrain clearance maintained through appropriate altitude references
 * - Altitude constraints prevent dangerous climb/descent rates
 * - Energy management integrated for glider operations
 * 
 * **Integration Points:**
 * - TECS uses altitude targets for energy management and throttle control
 * - Navigation system uses targets for flight path planning
 * - Landing system provides override targets for approach and flare
 * - Soaring system modifies targets for energy optimization
 * 
 * @see plane.set_target_altitude_location() for altitude target implementation
 * @see TECS_controller for energy management using altitude targets
 * @see AP_Landing for landing-specific altitude management
 * @see AP_Soaring for thermal and energy-efficient flight
 * 
 * Source: /ArduPlane/mode.cpp:244-285
 */
void Mode::update_target_altitude()
{
    Location target_location;

    if (plane.landing.is_flaring()) {
        // during a landing flare, use TECS_LAND_SINK as a target sink
        // rate, and ignores the target altitude
        plane.set_target_altitude_location(plane.next_WP_loc);
    } else if (plane.landing.is_on_approach()) {
        plane.landing.setup_landing_glide_slope(plane.prev_WP_loc, plane.next_WP_loc, plane.current_loc, plane.target_altitude.offset_cm);
#if AP_RANGEFINDER_ENABLED
        plane.landing.adjust_landing_slope_for_rangefinder_bump(plane.rangefinder_state, plane.prev_WP_loc, plane.next_WP_loc, plane.current_loc, plane.auto_state.wp_distance, plane.target_altitude.offset_cm);
#endif
    } else if (plane.landing.get_target_altitude_location(target_location)) {
        plane.set_target_altitude_location(target_location);
#if HAL_SOARING_ENABLED
    } else if (plane.g2.soaring_controller.is_active() && plane.g2.soaring_controller.get_throttle_suppressed()) {
        // Reset target alt to current alt, to prevent large altitude errors when gliding.
        plane.set_target_altitude_location(plane.current_loc);
        plane.reset_offset_altitude();
#endif
    } else if (plane.reached_loiter_target()) {
        // once we reach a loiter target then lock to the final
        // altitude target
        plane.set_target_altitude_location(plane.next_WP_loc);
#if AP_TERRAIN_AVAILABLE
    } else if (plane.next_WP_loc.terrain_alt &&
               plane.set_target_altitude_proportion_terrain()) {
        // special case for target as terrain relative handled inside
        // set_target_altitude_proportion_terrain
#endif
    } else if (plane.target_altitude.offset_cm != 0 &&
               !plane.current_loc.past_interval_finish_line(plane.prev_WP_loc, plane.next_WP_loc)) {
        // control climb/descent rate
        plane.set_target_altitude_proportion(plane.next_WP_loc, 1.0f-plane.auto_state.wp_proportion);

        // stay within the range of the start and end locations in altitude
        plane.constrain_target_altitude_location(plane.next_WP_loc, plane.prev_WP_loc);
    } else {
        plane.set_target_altitude_location(plane.next_WP_loc);
    }
}

/**
 * @brief Perform comprehensive pre-arm safety checks for this flight mode
 * 
 * @details Validates that the aircraft is safe to arm in this specific flight mode
 *          by conducting mode-specific safety checks in addition to the standard
 *          vehicle-wide pre-arm validation. This method serves as a critical safety
 *          gate that prevents arming in inappropriate or unsafe configurations.
 * 
 *          **Check Sequence:**
 *          1. Call mode-specific validation via _pre_arm_checks()
 *          2. Ensure error message is provided if checks fail
 *          3. Return validation result to arming system
 * 
 *          **Safety Philosophy:**
 *          Each flight mode may have unique requirements that make arming inappropriate
 *          in certain situations. For example:
 *          - RTL mode requires valid home position
 *          - AUTO mode requires valid mission
 *          - VTOL modes may require specific quadplane configurations
 * 
 * @param buflen Size of the error message buffer
 * @param buffer Buffer to write error message if validation fails
 * 
 * @return true if all pre-arm checks pass for this mode
 * @return false if mode-specific validation fails (error message in buffer)
 * 
 * @note This method is called as part of the comprehensive vehicle pre-arm check
 *       sequence and must complete quickly to avoid blocking the arming process
 * 
 * @warning Failed pre-arm checks will prevent vehicle arming and must provide
 *          clear, actionable error messages to help operators resolve issues
 * 
 * **Error Message Requirements:**
 * - Must be concise and fit within buffer length
 * - Should clearly indicate what needs to be fixed
 * - Generic "mode not armable" used if no specific message provided
 * 
 * @see _pre_arm_checks() for mode-specific validation implementation
 * @see Plane::arming_checks() for complete vehicle pre-arm sequence
 * @see AP_Arming for comprehensive arming safety framework
 * 
 * Source: /ArduPlane/mode.cpp:346-358
 */
bool Mode::pre_arm_checks(size_t buflen, char *buffer) const
{
    if (!_pre_arm_checks(buflen, buffer)) {
        if (strlen(buffer) == 0) {
            // If no message is provided add a generic one
            hal.util->snprintf(buffer, buflen, "mode not armable");
        }
        return false;
    }

    return true;
}

/**
 * @brief Mode-specific pre-arm safety validation
 * 
 * @details Implements the base class pre-arm checks that are common across most
 *          flight modes. Individual modes override this method to add their own
 *          specific validation requirements while maintaining the common checks.
 * 
 *          **Common Safety Validations:**
 *          
 *          **Quadplane Mode Compatibility Check:**
 *          When quadplane is enabled with ONLY_ARM_IN_QMODE_OR_AUTO option:
 *          - Prevents arming in fixed-wing modes unless mode is AUTO or GUIDED
 *          - Ensures operators start in appropriate VTOL modes for safety
 *          - Prevents accidental fixed-wing takeoff when VTOL intended
 * 
 *          **Design Pattern:**
 *          This method provides a template for mode-specific validation:
 *          - Base implementation handles common restrictions
 *          - Derived classes override to add mode-specific requirements
 *          - AUTO and GUIDED modes bypass certain checks via direct _enter() calls
 * 
 * @param buflen Size of error message buffer
 * @param buffer Buffer for error message text if checks fail
 * 
 * @return true if mode-specific pre-arm checks pass
 * @return false if validation fails (error message written to buffer)
 * 
 * @note AUTO and GUIDED modes do not call this method to bypass the Q-mode
 *       check, as they are considered safe for mixed flight operations
 * 
 * @warning The quadplane mode restriction is a safety feature to prevent
 *          fixed-wing takeoffs when VTOL operations are intended
 * 
 * **Integration Notes:**
 * - Called by public pre_arm_checks() method
 * - Overridden by modes like RTL, QLAND that should not be used for arming
 * - Provides consistent error messaging across mode implementations
 * 
 * @see QuadPlane::OPTION::ONLY_ARM_IN_QMODE_OR_AUTO for mode restriction configuration
 * @see ModeAuto::_pre_arm_checks() for mission validation example
 * @see ModeRTL::_pre_arm_checks() for mode-specific restrictions
 * 
 * Source: /ArduPlane/mode.cpp:360-370
 */
bool Mode::_pre_arm_checks(size_t buflen, char *buffer) const
{
#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.enabled() && !is_vtol_mode() &&
            plane.quadplane.option_is_set(QuadPlane::OPTION::ONLY_ARM_IN_QMODE_OR_AUTO)) {
        hal.util->snprintf(buffer, buflen, "not Q mode");
        return false;
    }
#endif
    return true;
}

/**
 * @brief Execute the main flight control loop for this mode
 * 
 * @details Implements the standard control loop execution that applies to most flight
 *          modes, handling pilot stick mixing and basic attitude stabilization. This
 *          method provides the common control framework that derived classes can use
 *          or override based on their specific requirements.
 * 
 *          **Control Loop Sequence:**
 * 
 *          1. **Stick Mixing Processing**
 *             - Evaluates STICK_MIXING parameter setting
 *             - Applies appropriate pilot input mixing strategy
 *             - Preserves legacy configuration compatibility
 * 
 *          2. **Attitude Stabilization**
 *             - Executes roll stabilization control
 *             - Processes pitch attitude control
 *             - Handles yaw coordination and control
 * 
 *          **Stick Mixing Options:**
 *          - **FBW**: Fly-by-wire mixing with full pilot authority
 *          - **FBW_NO_PITCH**: FBW mixing excluding pitch channel
 *          - **DIRECT_REMOVED**: Legacy option mapped to FBW for compatibility
 *          - **NONE**: No stick mixing, pure automated control
 *          - **VTOL_YAW**: Yaw-only mixing for VTOL operations
 * 
 * @note This method is called at the main control loop rate (typically 50Hz)
 *       and must execute efficiently to maintain real-time performance
 * 
 * @note Many modes override this method to implement mode-specific control
 *       logic while some modes use this default implementation
 * 
 * @warning Control loop execution must complete within the allocated time
 *          slice to prevent scheduler overruns and maintain flight safety
 * 
 * **Design Pattern:**
 * - Base implementation provides common control structure
 * - Derived modes override for specialized control requirements
 * - Stick mixing handled consistently across mode implementations
 * - Attitude stabilization forms foundation for all flight modes
 * 
 * **Integration with Control Systems:**
 * - Stick mixing feeds pilot inputs into control loops
 * - Attitude controllers provide basic flight stability
 * - TECS integration for energy management in automated modes
 * - Navigation integration for autonomous modes
 * 
 * @see plane.stabilize_stick_mixing_fbw() for FBW stick mixing implementation
 * @see plane.stabilize_roll/pitch/yaw() for attitude control execution
 * @see update() method for mode-specific logic called before run()
 * 
 * Source: /ArduPlane/mode.cpp:372-386
 */
void Mode::run()
{
    // Direct stick mixing functionality has been removed, so as not to remove all stick mixing from the user completely
    // the old direct option is now used to enable fbw mixing, this is easier than doing a param conversion.
    switch ((StickMixing)plane.g.stick_mixing) {
        case StickMixing::FBW:
        case StickMixing::FBW_NO_PITCH:
        case StickMixing::DIRECT_REMOVED:
            plane.stabilize_stick_mixing_fbw();
            break;
        case StickMixing::NONE:
        case StickMixing::VTOL_YAW:
            break;
    }
    plane.stabilize_roll();
    plane.stabilize_pitch();
    plane.stabilize_yaw();
}

/**
 * @brief Reset all flight control controllers to clean state
 * 
 * @details Performs comprehensive reset of all control system integrators and
 *          state variables to prevent windup and ensure clean control behavior
 *          when entering a new flight mode or recovering from upset conditions.
 * 
 *          **Reset Operations:**
 * 
 *          1. **Attitude Controller Integrators**
 *             - Roll controller integral term cleared
 *             - Pitch controller integral term cleared  
 *             - Yaw controller integral term cleared
 * 
 *          2. **Steering Control State**
 *             - Locked course guidance disabled
 *             - Course error accumulation cleared
 *             - Ground steering integrators reset
 * 
 *          3. **Energy Management System**
 *             - TECS (Total Energy Control System) completely reset
 *             - Airspeed and altitude control integrators cleared
 *             - Energy error accumulation reset
 * 
 * @note This method is automatically called during mode entry to ensure
 *       clean initial conditions for the new flight mode
 * 
 * @note Can also be called manually during flight for upset recovery
 *       or when control system instability is detected
 * 
 * **When Controller Reset is Needed:**
 * - Mode transitions to prevent cross-mode interference
 * - Upset recovery when integrators have wound up
 * - After GPS signal restoration to clear navigation errors
 * - When switching between manual and automated control
 * - During failsafe activation and recovery
 * 
 * **Safety Considerations:**
 * - Temporary loss of integral control action after reset
 * - Possible transient response during controller recovery
 * - Critical for preventing oscillations from wound-up integrators
 * - Essential for clean mode transitions
 * 
 * **Performance Impact:**
 * - Brief reduction in control precision until integrators rebuild
 * - Prevents long-term oscillations and instability
 * - Enables rapid adaptation to new flight conditions
 * 
 * @see plane.rollController, pitchController, yawController for attitude control
 * @see plane.steer_state for ground steering control state
 * @see plane.TECS_controller for total energy control system
 * 
 * Source: /ArduPlane/mode.cpp:388-399
 */
void Mode::reset_controllers()
{
    // reset integrators
    plane.rollController.reset_I();
    plane.pitchController.reset_I();
    plane.yawController.reset_I();

    // reset steering controls
    plane.steer_state.locked_course = false;
    plane.steer_state.locked_course_err = 0;

    // reset TECS
    plane.TECS_controller.reset();
}

/**
 * @brief Check if aircraft is currently in takeoff flight stage
 * 
 * @details Queries the flight stage management system to determine if the aircraft
 *          is currently executing a takeoff sequence. This information is used by
 *          various flight systems to modify behavior during the critical takeoff
 *          phase when the aircraft transitions from ground to airborne operations.
 * 
 * @return true if aircraft is in takeoff flight stage
 * @return false if aircraft is in any other flight stage
 * 
 * @note Flight stage is managed automatically by the flight stage detection
 *       system based on various parameters including airspeed, altitude,
 *       attitude, and navigation state
 * 
 * **Flight Stage Integration:**
 * - Used by control systems to adjust gains during takeoff
 * - Influences throttle and pitch control authority
 * - Affects failsafe behavior during critical flight phases
 * - Integrated with ground detection and transition logic
 * 
 * **Common Usage Patterns:**
 * - Control law modification during takeoff roll and rotation
 * - Suppression of certain failsafes during takeoff sequence
 * - Adjustment of navigation behavior until established in flight
 * - Integration with runway tracking and obstacle avoidance
 * 
 * @see AP_FixedWing::FlightStage for complete flight stage definitions
 * @see plane.update_flight_stage() for flight stage detection logic
 * @see plane.in_preLaunch_flight_stage() for pre-takeoff detection
 * 
 * Source: /ArduPlane/mode.cpp:401-403
 */
bool Mode::is_taking_off() const
{
    return (plane.flight_stage == AP_FixedWing::FlightStage::TAKEOFF);
}

/**
 * @brief Output control value to both rudder and steering servo channels
 * 
 * @details Provides unified control output for aircraft that use the same physical
 *          actuator for both rudder (yaw control in flight) and steering (ground
 *          directional control). This dual-purpose approach is common in taildragger
 *          aircraft and some tricycle gear configurations where the rudder pedals
 *          control both flight yaw and ground steering.
 * 
 * @param val Control output value in servo units (-4500 to +4500 typically)
 * 
 * @note The same control value is sent to both servo channels simultaneously
 *       to ensure consistent behavior across flight and ground operations
 * 
 * **Integration with Servo System:**
 * - Automatically handles servo channel mapping and configuration
 * - Respects individual channel trim, limits, and reverse settings
 * - Provides consistent control authority across operational phases
 * 
 * **Aircraft Configuration Notes:**
 * - Not all aircraft require both outputs - unused channels remain inactive
 * - Some configurations use separate rudder and steering actuators
 * - Channel functions configured through SRV_FUNCTION parameters
 * 
 * **Usage Examples:**
 * - Ground steering during taxi operations
 * - Crosswind correction during takeoff and landing rolls
 * - Coordinated flight maneuvers requiring yaw control
 * - Emergency ground handling situations
 * 
 * @see SRV_Channels::set_output_scaled() for servo output implementation
 * @see SRV_Channel::k_rudder and k_steering for channel function definitions
 * @see plane.stabilize_yaw() for flight yaw control integration
 * 
 * Source: /ArduPlane/mode.cpp:405-408
 */
void Mode::output_rudder_and_steering(float val)
{
    SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, val);
    SRV_Channels::set_output_scaled(SRV_Channel::k_steering, val);
}

/**
 * @brief Output pilot throttle input for manual throttle control modes
 * 
 * @details Processes and outputs pilot throttle commands for flight modes that use
 *          direct pilot throttle control rather than automated throttle management.
 *          This method handles two distinct throttle processing strategies based on
 *          the THR_PASS_STAB parameter configuration.
 * 
 *          **Throttle Processing Strategies:**
 * 
 *          1. **Direct Passthrough Mode** (THR_PASS_STAB = 1)
 *             - Raw pilot throttle input mapped directly to servo output
 *             - No trim correction or curve processing applied
 *             - Provides immediate, unfiltered throttle response
 *             - Used when pilot expects direct throttle control
 * 
 *          2. **Adjusted Throttle Mode** (THR_PASS_STAB = 0, default)
 *             - Pilot input processed through trim correction system
 *             - Center stick position outputs TRIM_THROTTLE value
 *             - Provides consistent throttle response across flight conditions
 *             - Better integration with automated systems
 * 
 * @note This method is used by stabilized modes including MANUAL, STABILIZE,
 *       FBWA, FBWB, TRAINING, and ACRO where pilot retains throttle authority
 * 
 * @note Not used by autonomous modes (AUTO, GUIDED, RTL) which implement
 *       automated throttle control through TECS or mode-specific algorithms
 * 
 * **Parameter Integration:**
 * - THR_PASS_STAB: Controls processing strategy selection
 * - TRIM_THROTTLE: Center position output for adjusted mode
 * - THR_MIN/THR_MAX: Output limits applied by servo system
 * 
 * **Safety Considerations:**
 * - Direct passthrough bypasses safety limits in some cases
 * - Adjusted mode provides more predictable throttle behavior
 * - Integration with failsafe systems maintains safety authority
 * 
 * **Flight Training Applications:**
 * - Direct mode provides traditional throttle feel for training
 * - Adjusted mode helps with consistent power management
 * - Mode selection affects pilot workload and control precision
 * 
 * @see plane.get_throttle_input() for raw pilot throttle input
 * @see plane.get_adjusted_throttle_input() for trim-corrected throttle
 * @see SRV_Channels::set_output_scaled() for servo output processing
 * @see use_throttle_limits() for throttle limit application logic
 * 
 * Source: /ArduPlane/mode.cpp:410-424
 */
void Mode::output_pilot_throttle()
{
    if (plane.g.throttle_passthru_stabilize) {
        // THR_PASS_STAB set, direct mapping
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, plane.get_throttle_input(true));
        return;
    }

    // get throttle, but adjust center to output TRIM_THROTTLE if flight option set
    SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, plane.get_adjusted_throttle_input(true));
}

/**
 * @brief Determine if throttle output limits should be applied in this mode
 * 
 * @details Evaluates the current flight mode and configuration to determine whether
 *          the throttle output should be constrained by the configured minimum and
 *          maximum throttle limits. This decision affects power management, safety
 *          limits, and pilot control authority based on the operational context.
 * 
 *          **Throttle Limit Decision Logic:**
 * 
 *          1. **Navigation Scripting Override**
 *             - When nav scripting is active, limits are disabled
 *             - Allows script-based throttle control without constraints
 *             - Provides maximum flexibility for advanced automation
 * 
 *          2. **Manual Throttle Modes**
 *             - MANUAL, STABILIZE, TRAINING, ACRO, FBWA, AUTOTUNE
 *             - Limits applied only when THR_PASS_STAB = 0 (default)
 *             - Direct passthrough (THR_PASS_STAB = 1) bypasses limits
 *             - Preserves traditional pilot throttle authority when configured
 * 
 *          3. **GUIDED Mode Special Case**
 *             - When guided_throttle_passthru is enabled, limits disabled
 *             - Allows external systems full throttle authority
 *             - Used for precision control applications
 * 
 *          4. **VTOL Mode Considerations**
 *             - Forward throttle limits depend on VTOL configuration
 *             - Tailsitters may use forward throttle for vertical control
 *             - Limits applied based on allow_forward_throttle_in_vtol_mode()
 * 
 *          5. **Automated Modes** (Default)
 *             - AUTO, RTL, LOITER, CIRCLE modes use throttle limits
 *             - Ensures safe power envelope during autonomous operations
 *             - Prevents excessive power demand or engine damage
 * 
 * @return true if THR_MIN and THR_MAX limits should be enforced
 * @return false if throttle output should be unconstrained
 * 
 * @note This method affects both safety and performance characteristics
 *       of throttle control across different operational scenarios
 * 
 * **Parameter Integration:**
 * - THR_MIN: Minimum throttle output (idle power setting)
 * - THR_MAX: Maximum throttle output (full power limit)
 * - THR_PASS_STAB: Controls limit application in manual modes
 * - GUID_TIMEOUT: Affects guided mode throttle passthrough behavior
 * 
 * **Safety Implications:**
 * - Limits prevent engine over-speed and potential damage
 * - Minimum throttle maintains consistent idle power
 * - Manual mode bypass allows emergency power when needed
 * - Automated mode limits ensure predictable power management
 * 
 * @see plane.g.throttle_passthru_stabilize for manual mode configuration
 * @see plane.guided_throttle_passthru for guided mode behavior
 * @see quadplane.allow_forward_throttle_in_vtol_mode() for VTOL throttle logic
 * 
 * Source: /ArduPlane/mode.cpp:426-450
 */
bool Mode::use_throttle_limits() const
{
#if AP_SCRIPTING_ENABLED
    if (plane.nav_scripting_active()) {
        return false;
    }
#endif

    if (this == &plane.mode_stabilize ||
        this == &plane.mode_training ||
        this == &plane.mode_acro ||
        this == &plane.mode_fbwa ||
        this == &plane.mode_autotune) {
        // a manual throttle mode
        return !plane.g.throttle_passthru_stabilize;
    }

    if (is_guided_mode() && plane.guided_throttle_passthru) {
        // manual pass through of throttle while in GUIDED
        return false;
    }

#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_mode()) {
        return quadplane.allow_forward_throttle_in_vtol_mode();
    }
#endif

    return true;
}

/**
 * @brief Determine if battery voltage compensation should be applied to throttle
 * 
 * @details Evaluates current flight mode and configuration to determine whether
 *          throttle output should be automatically compensated for battery voltage
 *          variations. Battery compensation maintains consistent power output as
 *          battery voltage drops during flight, which is critical for autonomous
 *          operations but may be undesirable for manual flight training.
 * 
 *          **Battery Compensation Decision Logic:**
 * 
 *          1. **Navigation Scripting Override**
 *             - Compensation disabled when nav scripting is active
 *             - Allows script-based power management without interference
 *             - Provides predictable throttle response for scripted maneuvers
 * 
 *          2. **Manual Throttle Modes** (Compensation Disabled)
 *             - MANUAL, STABILIZE, TRAINING, ACRO, FBWA, AUTOTUNE
 *             - Pilot receives direct throttle response without voltage correction
 *             - Maintains traditional feel and pilot workload expectations
 *             - Important for flight training and pilot skill development
 * 
 *          3. **GUIDED Mode Special Case**
 *             - Compensation disabled when guided_throttle_passthru enabled
 *             - External controllers handle their own power management
 *             - Prevents conflicting compensation algorithms
 * 
 *          4. **VTOL Mode Considerations**
 *             - Battery compensation always disabled in VTOL modes
 *             - Quadplane motors have different voltage response characteristics
 *             - Vertical flight power management handled separately
 * 
 *          5. **Automated Modes** (Compensation Enabled)
 *             - AUTO, RTL, LOITER, CIRCLE modes use battery compensation
 *             - Maintains consistent climb/cruise performance throughout flight
 *             - Essential for predictable mission execution and energy management
 * 
 * @return true if throttle should be compensated for battery voltage
 * @return false if raw throttle output should be used
 * 
 * @note Battery compensation is critical for autonomous flight performance
 *       but can mask battery condition awareness in manual flight modes
 * 
 * **Technical Implementation:**
 * - Compensation typically increases throttle as battery voltage drops
 * - Based on battery voltage vs nominal voltage ratio
 * - Integrated with TECS energy management in automated modes
 * - Does not affect throttle limiting or safety constraints
 * 
 * **Flight Training Considerations:**
 * - Manual modes without compensation teach pilots to manage power
 * - Pilots learn to recognize battery degradation effects
 * - Compensation in auto modes provides consistent navigation performance
 * - Important for understanding aircraft energy management
 * 
 * **Mission Planning Integration:**
 * - Automated modes maintain planned airspeeds despite battery aging
 * - Consistent climb rates throughout mission execution
 * - Predictable endurance calculations with voltage compensation
 * - Important for commercial and survey operations
 * 
 * @see plane.nav_scripting_active() for scripting override detection
 * @see plane.guided_throttle_passthru for guided mode configuration
 * @see quadplane.in_vtol_mode() for VTOL mode detection
 * @see SRV_Channels battery compensation implementation
 * 
 * Source: /ArduPlane/mode.cpp:452-478
 */
bool Mode::use_battery_compensation() const
{
#if AP_SCRIPTING_ENABLED
    if (plane.nav_scripting_active()) {
        return false;
    }
#endif

    if (this == &plane.mode_stabilize ||
        this == &plane.mode_training ||
        this == &plane.mode_acro ||
        this == &plane.mode_fbwa ||
        this == &plane.mode_autotune) {
        // a manual throttle mode
        return false;
    }

    if (is_guided_mode() && plane.guided_throttle_passthru) {
        // manual pass through of throttle while in GUIDED
        return false;
    }

#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_mode()) {
        return false;
    }
#endif

    return true;
}
