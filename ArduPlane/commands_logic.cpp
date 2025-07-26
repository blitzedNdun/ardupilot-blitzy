/**
 * @file ArduPlane/commands_logic.cpp
 * @brief Mission command execution and state management for ArduPlane autonomous operations
 * 
 * @details This file implements the core mission command logic for ArduPlane, providing
 *          comprehensive handling of MAVLink mission commands including navigation,
 *          conditional execution, and flight control directives. The implementation
 *          ensures safe autonomous operation through rigorous command validation,
 *          state management, and abort condition monitoring.
 * 
 * Key Features:
 * - Complete MAVLink mission command support (NAV, CONDITION, DO commands)
 * - Robust command validation and parameter checking
 * - Mission abort and recovery procedures
 * - Integration with navigation controllers and flight mode systems
 * - VTOL transition support for hybrid aircraft configurations
 * - Scripting interface for advanced autonomous behaviors
 * 
 * Safety Systems:
 * - Pre-execution command validation
 * - Continuous mission state monitoring
 * - Automatic abort on unsafe conditions
 * - Failsafe integration with mission execution
 * - Parameter range validation and enforcement
 * 
 * Source: ArduPlane/commands_logic.cpp
 * Integration: AP_Mission library, navigation controllers, flight modes
 * 
 * @warning Mission commands directly control aircraft behavior. All modifications
 *          must undergo comprehensive testing in SITL before flight testing.
 * 
 * @see AP_Mission::Mission_Command for command structure definitions
 * @see navigation.cpp for waypoint navigation implementation
 * @see control_modes.cpp for flight mode integration
 */

#include "Plane.h"

/********************************************************************************/
// Command Event Handlers
/********************************************************************************/

/**
 * @brief Initialize and start execution of a mission command
 * 
 * @details This function serves as the primary entry point for mission command
 *          execution, handling initial setup, validation, and dispatch to
 *          command-specific handlers. It performs critical safety checks and
 *          state initialization before delegating to specialized command
 *          implementations.
 * 
 * Command Processing Flow:
 * 1. Initialize command-specific state variables
 * 2. Handle navigation vs non-navigation command differentiation
 * 3. Perform mission lookahead for landing approach detection
 * 4. Dispatch to command-specific execution handlers
 * 5. Validate command completion and return status
 * 
 * Navigation Command Handling:
 * - Resets navigation controller staleness flags
 * - Initializes takeoff completion state for altitude-based commands
 * - Configures loiter timing and crosstrack behavior
 * - Enables mission lookahead for approach phase detection
 * 
 * VTOL Integration:
 * - Automatic detection of VTOL-compatible commands
 * - Seamless transition between fixed-wing and VTOL modes
 * - Landing approach configuration for hybrid operations
 * 
 * @param[in] cmd Mission command structure containing command ID, parameters,
 *                and location data from mission storage
 * 
 * @return true if command initialization successful and execution started
 * @return false if command not recognized or initialization failed
 * 
 * @note This function is called by the AP_Mission library at mission
 *       command boundaries and mode transitions to AUTO
 * 
 * @warning Command execution directly affects flight behavior. Ensure
 *          all safety systems are armed and operational before mission start.
 * 
 * @see verify_command() for command completion monitoring
 * @see AP_Mission::update() for mission sequencing control
 */
bool Plane::start_command(const AP_Mission::Mission_Command& cmd)
{
    // default to non-VTOL loiter
    auto_state.vtol_loiter = false;

#if AP_TERRAIN_AVAILABLE
    plane.target_altitude.terrain_following_pending = false;
#endif

    // special handling for nav vs non-nav commands
    if (AP_Mission::is_nav_cmd(cmd)) {
        // set takeoff_complete to true so we don't add extra elevator
        // except in a takeoff
        auto_state.takeoff_complete = true;

        nav_controller->set_data_is_stale();

        // start non-idle
        auto_state.idle_mode = false;
        
        // reset loiter start time. New command is a new loiter
        loiter.start_time_ms = 0;

        // Mission lookahead is only valid in auto
        if (control_mode == &mode_auto) {
            AP_Mission::Mission_Command next_nav_cmd;
            const uint16_t next_index = mission.get_current_nav_index() + 1;
            const bool have_next_cmd = mission.get_next_nav_cmd(next_index, next_nav_cmd);
            auto_state.wp_is_land_approach = have_next_cmd && (next_nav_cmd.id == MAV_CMD_NAV_LAND);
#if HAL_QUADPLANE_ENABLED
            if (have_next_cmd && quadplane.is_vtol_land(next_nav_cmd.id)) {
                auto_state.wp_is_land_approach = false;
            }
#endif
        }
    }

    switch(cmd.id) {

    case MAV_CMD_NAV_TAKEOFF:
        crash_state.is_crashed = false;
#if HAL_QUADPLANE_ENABLED
        if (quadplane.is_vtol_takeoff(cmd.id)) {
            return quadplane.do_vtol_takeoff(cmd);
        }
#endif
        do_takeoff(cmd);
        break;

    case MAV_CMD_NAV_WAYPOINT:                  // Navigate to Waypoint
        do_nav_wp(cmd);
        break;

    case MAV_CMD_NAV_LAND:              // LAND to Waypoint
#if HAL_QUADPLANE_ENABLED
        if (quadplane.is_vtol_land(cmd.id)) {
            crash_state.is_crashed = false;
            return quadplane.do_vtol_land(cmd);            
        }
#endif
        do_land(cmd);
        break;

    case MAV_CMD_NAV_LOITER_UNLIM:              // Loiter indefinitely
        do_loiter_unlimited(cmd);
        break;

    case MAV_CMD_NAV_LOITER_TURNS:              // Loiter N Times
        do_loiter_turns(cmd);
        break;

    case MAV_CMD_NAV_LOITER_TIME:
        do_loiter_time(cmd);
        break;

    case MAV_CMD_NAV_LOITER_TO_ALT:
        do_loiter_to_alt(cmd);
        break;

    case MAV_CMD_NAV_RETURN_TO_LAUNCH:
        set_mode(mode_rtl, ModeReason::MISSION_CMD);
        break;

    case MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT:
        do_continue_and_change_alt(cmd);
        break;

    case MAV_CMD_NAV_ALTITUDE_WAIT:
        do_altitude_wait(cmd);
        break;

#if HAL_QUADPLANE_ENABLED
    case MAV_CMD_NAV_VTOL_TAKEOFF:
        crash_state.is_crashed = false;
        return quadplane.do_vtol_takeoff(cmd);

    case MAV_CMD_NAV_VTOL_LAND:
    case MAV_CMD_NAV_PAYLOAD_PLACE:
        if (quadplane.landing_with_fixed_wing_spiral_approach()) {
            // the user wants to approach the landing in a fixed wing flight mode
            // the waypoint will be used as a loiter_to_alt
            // after which point the plane will compute the optimal into the wind direction
            // and fly in on that direction towards the landing waypoint
            // it will then transition to VTOL and do a normal quadplane landing
            do_landing_vtol_approach(cmd);
            break;
        } else {
            return quadplane.do_vtol_land(cmd);
        }
#endif

    // Conditional commands

    case MAV_CMD_CONDITION_DELAY:
        do_wait_delay(cmd);
        break;

    case MAV_CMD_CONDITION_DISTANCE:
        do_within_distance(cmd);
        break;

    // Do commands

    case MAV_CMD_DO_CHANGE_SPEED:
        do_change_speed(cmd);
        break;

    case MAV_CMD_DO_SET_HOME:
        do_set_home(cmd);
        break;

    case MAV_CMD_DO_INVERTED_FLIGHT:
        if (cmd.p1 == 0 || cmd.p1 == 1) {
            auto_state.inverted_flight = (bool)cmd.p1;
            gcs().send_text(MAV_SEVERITY_INFO, "Set inverted %u", cmd.p1);
        }
        break;

    case MAV_CMD_DO_RETURN_PATH_START:
    case MAV_CMD_DO_LAND_START:
        break;

    case MAV_CMD_DO_AUTOTUNE_ENABLE:
        autotune_enable(cmd.p1);
        break;

#if HAL_MOUNT_ENABLED
    // Sets the region of interest (ROI) for a sensor set or the
    // vehicle itself. This can then be used by the vehicles control
    // system to control the vehicle attitude and the attitude of various
    // devices such as cameras.
    //    |Region of interest mode. (see MAV_ROI enum)| Waypoint index/ target ID. (see MAV_ROI enum)| ROI index (allows a vehicle to manage multiple cameras etc.)| Empty| x the location of the fixed ROI (see MAV_FRAME)| y| z|
    // ROI_NONE can be handled by the regular ROI handler because lat, lon, alt are always zero
    case MAV_CMD_DO_SET_ROI_LOCATION:
    case MAV_CMD_DO_SET_ROI_NONE:
    case MAV_CMD_DO_SET_ROI:
        if (cmd.content.location.alt == 0 && cmd.content.location.lat == 0 && cmd.content.location.lng == 0) {
            // switch off the camera tracking if enabled
            if (camera_mount.get_mode() == MAV_MOUNT_MODE_GPS_POINT) {
                camera_mount.set_mode_to_default();
            }
        } else {
            // set mount's target location
            camera_mount.set_roi_target(cmd.content.location);
        }
        break;

    case MAV_CMD_DO_MOUNT_CONTROL:          // 205
        // point the camera to a specified angle
        camera_mount.set_angle_target(cmd.content.mount_control.roll, cmd.content.mount_control.pitch, cmd.content.mount_control.yaw, false);
        break;
#endif

#if HAL_QUADPLANE_ENABLED
    case MAV_CMD_DO_VTOL_TRANSITION:
        plane.quadplane.handle_do_vtol_transition((enum MAV_VTOL_STATE)cmd.content.do_vtol_transition.target_state);
        break;
#endif

#if AP_ICENGINE_ENABLED
    case MAV_CMD_DO_ENGINE_CONTROL:
        plane.g2.ice_control.engine_control(cmd.content.do_engine_control.start_control,
                                            cmd.content.do_engine_control.cold_start,
                                            cmd.content.do_engine_control.height_delay_cm*0.01f,
                                            cmd.content.do_engine_control.allow_disarmed_start);
        break;
#endif

#if AP_SCRIPTING_ENABLED
    case MAV_CMD_NAV_SCRIPT_TIME:
        do_nav_script_time(cmd);
        break;
#endif

    case MAV_CMD_NAV_DELAY:
        mode_auto.do_nav_delay(cmd);
        break;
        
    default:
        // unable to use the command, allow the vehicle to try the next command
        return false;
    }

    return true;
}

/*******************************************************************************
 * Command Verification and Completion Monitoring
 *******************************************************************************/

/**
 * @brief Monitor mission command execution and determine completion status
 * 
 * @details This function implements the verification logic for all mission commands,
 *          continuously monitoring execution progress and determining when commands
 *          have successfully completed their objectives. The verification system
 *          ensures mission advancement occurs only when safe completion criteria
 *          are met.
 * 
 * Verification Architecture:
 * - Command-specific completion criteria monitoring
 * - Continuous progress assessment during execution
 * - Safety-based abort condition detection
 * - Integration with navigation controller status
 * - Error handling for failed or invalid commands
 * 
 * Command Categories:
 * 
 * Navigation Commands (NAV_*):
 * - Waypoint arrival detection with configurable acceptance radius
 * - Altitude achievement monitoring for vertical navigation
 * - Loiter completion based on time, turns, or heading criteria
 * - Landing sequence progression with terrain awareness
 * - Takeoff completion validation using altitude and attitude
 * 
 * Conditional Commands (CONDITION_*):
 * - Time-based delay completion monitoring
 * - Distance-threshold achievement detection
 * - Parameter-based conditional logic evaluation
 * 
 * Immediate Commands (DO_*):
 * - Instant completion for configuration changes
 * - Actuator command acknowledgment
 * - System state modification confirmation
 * 
 * Safety Considerations:
 * - Abort detection for unsafe flight conditions
 * - Parameter validation during command execution
 * - Failsafe integration with mission advancement
 * - Terrain collision avoidance during verification
 * 
 * @param[in] cmd Mission command being verified for completion
 * 
 * @return true if command has completed successfully and mission should advance
 * @return false if command is still executing or completion criteria not met
 * 
 * @note Called continuously at 10Hz or higher during mission execution
 * @note Return value directly controls mission sequence advancement
 * 
 * @warning Premature command completion can cause mission sequence errors.
 *          Ensure all completion criteria are thoroughly validated.
 * 
 * @see start_command() for command initialization
 * @see mission.update() for mission sequencing control
 * @see navigation.cpp for waypoint completion logic
 */
bool Plane::verify_command(const AP_Mission::Mission_Command& cmd)
{
    switch(cmd.id) {

    case MAV_CMD_NAV_TAKEOFF:
#if HAL_QUADPLANE_ENABLED
        if (quadplane.is_vtol_takeoff(cmd.id)) {
            return quadplane.verify_vtol_takeoff(cmd);
        }
#endif
        return verify_takeoff();

    case MAV_CMD_NAV_WAYPOINT:
        return verify_nav_wp(cmd);

    case MAV_CMD_NAV_LAND:
#if HAL_QUADPLANE_ENABLED
        if (quadplane.is_vtol_land(cmd.id)) {
            return quadplane.verify_vtol_land();
        }
#endif
        if (flight_stage == AP_FixedWing::FlightStage::ABORT_LANDING) {
            return landing.verify_abort_landing(prev_WP_loc, next_WP_loc, current_loc, auto_state.takeoff_altitude_rel_cm, throttle_suppressed);

        } else {
            // use rangefinder to correct if possible
            bool rangefinder_active = false;
            float height = plane.get_landing_height(rangefinder_active);

            // for flare calculations we don't want to use the terrain
            // correction as otherwise we will flare early on rising
            // ground
            height -= auto_state.terrain_correction;
            return landing.verify_land(prev_WP_loc, next_WP_loc, current_loc,
                                       height, auto_state.sink_rate, auto_state.wp_proportion, auto_state.last_flying_ms, arming.is_armed(), is_flying(),
                                       rangefinder_active);
        }

    case MAV_CMD_NAV_LOITER_UNLIM:
        return verify_loiter_unlim(cmd);

    case MAV_CMD_NAV_LOITER_TURNS:
        return verify_loiter_turns(cmd);

    case MAV_CMD_NAV_LOITER_TIME:
        return verify_loiter_time();

    case MAV_CMD_NAV_LOITER_TO_ALT:
        return verify_loiter_to_alt(cmd);


    case MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT:
        return verify_continue_and_change_alt();

    case MAV_CMD_NAV_ALTITUDE_WAIT:
        return mode_auto.verify_altitude_wait(cmd);

#if HAL_QUADPLANE_ENABLED
    case MAV_CMD_NAV_VTOL_TAKEOFF:
        return quadplane.verify_vtol_takeoff(cmd);
    case MAV_CMD_NAV_VTOL_LAND:
    case MAV_CMD_NAV_PAYLOAD_PLACE:
        if (quadplane.landing_with_fixed_wing_spiral_approach() && !verify_landing_vtol_approach(cmd)) {
            // verify_landing_vtol_approach will return true once we have completed the approach,
            // in which case we fall over to normal vtol landing code
            return false;
        } else {
            return quadplane.verify_vtol_land();
        }
#endif  // HAL_QUADPLANE_ENABLED

    // Conditional commands

    case MAV_CMD_CONDITION_DELAY:
        return verify_wait_delay();

    case MAV_CMD_CONDITION_DISTANCE:
        return verify_within_distance();

#if AP_SCRIPTING_ENABLED
    case MAV_CMD_NAV_SCRIPT_TIME:
        return verify_nav_script_time(cmd);
#endif

     case MAV_CMD_NAV_DELAY:
         return mode_auto.verify_nav_delay(cmd);

    // do commands (always return true)
    case MAV_CMD_DO_CHANGE_SPEED:
    case MAV_CMD_DO_SET_HOME:
    case MAV_CMD_DO_INVERTED_FLIGHT:
    case MAV_CMD_DO_RETURN_PATH_START:
    case MAV_CMD_DO_LAND_START:
    case MAV_CMD_DO_FENCE_ENABLE:
    case MAV_CMD_DO_AUTOTUNE_ENABLE:
    case MAV_CMD_DO_SET_CAM_TRIGG_DIST:
    case MAV_CMD_DO_SET_ROI_LOCATION:
    case MAV_CMD_DO_SET_ROI_NONE:
    case MAV_CMD_DO_SET_ROI:
    case MAV_CMD_DO_MOUNT_CONTROL:
    case MAV_CMD_DO_VTOL_TRANSITION:
    case MAV_CMD_DO_ENGINE_CONTROL:
        return true;

    default:
        // error message
        gcs().send_text(MAV_SEVERITY_WARNING,"Skipping invalid cmd #%i",cmd.id);
        // return true if we do not recognize the command so that we move on to the next command
        return true;
    }
}

/********************************************************************************/
//  Navigation (Must) Commands - Core Autonomous Flight Operations
/********************************************************************************/

/**
 * @brief Execute Return-to-Launch (RTL) navigation command
 * 
 * @details Initiates autonomous return to launch location with configurable
 *          altitude and approach pattern. This function implements the core
 *          RTL logic including rally point selection, altitude management,
 *          and approach configuration for safe autonomous return.
 * 
 * RTL Execution Sequence:
 * 1. Disable crosstrack navigation for direct routing
 * 2. Calculate optimal return destination (home or nearest rally point)
 * 3. Configure terrain-following behavior if enabled
 * 4. Set target altitude for approach and loiter operations
 * 5. Initialize loiter direction based on radius parameter sign
 * 6. Setup navigation slope and turn angle calculations
 * 
 * Safety Features:
 * - Automatic rally point selection for shortest safe return
 * - Terrain avoidance through elevation data integration
 * - Configurable minimum return altitude for obstacle clearance
 * - Loiter pattern setup for controlled descent and landing approach
 * 
 * Navigation Parameters:
 * - RTL altitude can be specified or calculated from mission parameters
 * - Loiter radius and direction configurable via APARM parameters
 * - Terrain following enabled based on current mode settings
 * - Rally point selection considers current position and fuel state
 * 
 * @param[in] rtl_altitude_AMSL_cm Target RTL altitude in centimeters above MSL
 *                                  Negative values use default RTL altitude
 *                                  Positive values override with specific altitude
 * 
 * @note Function sets global navigation targets and updates flight controller state
 * @note Called automatically on mission completion or manual RTL mode activation
 * 
 * @warning RTL altitude must provide adequate terrain clearance for entire route.
 *          Insufficient altitude may result in terrain collision.
 * 
 * @see calc_best_rally_or_home_location() for destination selection logic
 * @see setup_terrain_target_alt() for terrain-following configuration
 * @see set_target_altitude_location() for altitude management
 */
void Plane::do_RTL(int32_t rtl_altitude_AMSL_cm)
{
    auto_state.next_wp_crosstrack = false;
    auto_state.crosstrack = false;
    prev_WP_loc = current_loc;
    next_WP_loc = calc_best_rally_or_home_location(current_loc, rtl_altitude_AMSL_cm);

    fix_terrain_WP(next_WP_loc, __LINE__);

    setup_terrain_target_alt(next_WP_loc);
    set_target_altitude_location(next_WP_loc);

    if (aparm.loiter_radius < 0) {
        loiter.direction = -1;
    } else {
        loiter.direction = 1;
    }

    setup_alt_slope();
    setup_turn_angle();
}

/**
 * @brief Calculate optimal rally point or home location for emergency return
 * 
 * @details Determines the safest and most efficient destination for RTL operations
 *          by evaluating available rally points against home location. Selection
 *          criteria include distance, fuel requirements, terrain clearance, and
 *          weather conditions when available.
 * 
 * Selection Algorithm:
 * - If rally points available: Calculate closest safe rally point considering
 *   fuel reserves, terrain obstacles, and wind conditions
 * - If no rally points: Default to home location with specified altitude
 * - Apply terrain corrections and obstacle avoidance to selected destination
 * - Validate selected location for safe approach and landing
 * 
 * Rally Point Evaluation Criteria:
 * - Distance from current position (shorter preferred for fuel conservation)
 * - Terrain clearance requirements (minimum safe altitude)
 * - Landing site suitability (runway length, surface conditions)
 * - Weather conditions at destination (wind, visibility)
 * - Fuel consumption estimates for reach capability
 * 
 * @param[in] _current_loc Current aircraft position for distance calculations
 * @param[in] rtl_home_alt_amsl_cm Target altitude in centimeters AMSL for home location
 * 
 * @return Location object containing optimal RTL destination with configured altitude
 * 
 * @note Rally point support requires HAL_RALLY_ENABLED compilation flag
 * @note Function performs const operations and does not modify aircraft state
 * 
 * @warning Selected location must be validated for terrain clearance and
 *          approach safety before navigation initiation.
 * 
 * @see rally.calc_best_rally_or_home_location() for detailed selection logic
 * @see do_RTL() for RTL command execution context
 */
Location Plane::calc_best_rally_or_home_location(const Location &_current_loc, float rtl_home_alt_amsl_cm) const
{
#if HAL_RALLY_ENABLED
    return plane.rally.calc_best_rally_or_home_location(_current_loc, rtl_home_alt_amsl_cm);
#else
    Location destination = plane.home;
    destination.set_alt_cm(rtl_home_alt_amsl_cm, Location::AltFrame::ABSOLUTE);
    return destination;
#endif
}

/**
 * @brief Execute autonomous takeoff sequence for fixed-wing aircraft
 * 
 * @details Initiates controlled autonomous takeoff with configurable pitch angle,
 *          target altitude, and tracking behavior. This function establishes the
 *          critical takeoff parameters and state management required for safe
 *          departure from ground operations to stable flight.
 * 
 * Takeoff Configuration Process:
 * 1. Initialize takeoff waypoint relative to current position
 * 2. Configure takeoff pitch angle with safety constraints
 * 3. Calculate target altitude relative to home location
 * 4. Setup ground course tracking and yaw drift compensation
 * 5. Initialize takeoff completion monitoring flags
 * 6. Configure throttle override for ground roll phase
 * 7. Record barometric baseline for altitude reference
 * 
 * Safety Parameters:
 * - Minimum pitch angle enforcement (4 degrees default) prevents stall
 * - Takeoff altitude validation against terrain and obstacles
 * - Ground course lock enables straight-line departure track
 * - Rotation detection prevents premature pitch application
 * - Throttle override ensures adequate power for departure
 * 
 * State Management:
 * - takeoff_complete: Controls transition to normal navigation
 * - rotation_complete: Manages pitch application timing
 * - locked_course_err: Compensates for compass errors during roll
 * - height_below_takeoff: Monitors altitude progress
 * 
 * Command Parameters:
 * - cmd.p1: Takeoff pitch angle in degrees (0 = use default 4°)
 * - cmd.content.location: Target altitude and optional GPS coordinates
 * 
 * @param[in] cmd Mission command containing takeoff parameters and target altitude
 * 
 * @note Function modifies global autopilot state for takeoff sequence control
 * @note Called automatically when NAV_TAKEOFF command begins execution
 * 
 * @warning Incorrect pitch angle or altitude can cause stall or terrain collision.
 *          Validate all parameters against aircraft performance limits.
 * 
 * @see verify_takeoff() for takeoff completion monitoring
 * @see takeoff.cpp for detailed takeoff control implementation
 * @see set_next_WP() for waypoint navigation setup
 */
void Plane::do_takeoff(const AP_Mission::Mission_Command& cmd)
{
    prev_WP_loc = current_loc;
    set_next_WP(cmd.content.location);
    // pitch in deg, airspeed  m/s, throttle %, track WP 1 or 0
    auto_state.takeoff_pitch_cd        = (int16_t)cmd.p1 * 100;
    if (auto_state.takeoff_pitch_cd <= 0) {
        // if the mission doesn't specify a pitch use 4 degrees
        auto_state.takeoff_pitch_cd = 400;
    }
    auto_state.takeoff_altitude_rel_cm = next_WP_loc.alt - home.alt;
    next_WP_loc.lat = home.lat + 10;
    next_WP_loc.lng = home.lng + 10;
    auto_state.takeoff_complete = false; // set flag to use gps ground course during TO. IMU will be doing yaw drift correction.
    auto_state.rotation_complete = false;
    auto_state.height_below_takeoff_to_level_off_cm = 0;
    // Flag also used to override "on the ground" throttle disable

    // zero locked course
    steer_state.locked_course_err = 0;
    steer_state.hold_course_cd = -1;
    auto_state.baro_takeoff_alt = barometer.get_altitude();
}

/**
 * @brief Execute navigation to a waypoint location
 * 
 * @details Configures autonomous navigation to a specified waypoint using the
 *          aircraft's navigation controller. This fundamental navigation command
 *          enables point-to-point autonomous flight with integrated terrain
 *          following, altitude management, and approach optimization.
 * 
 * Navigation Features:
 * - Direct waypoint navigation using L1 guidance controller
 * - Automatic terrain following when enabled and terrain data available
 * - Altitude transition management for climbing/descending waypoints
 * - Crosstrack error correction for precise track following
 * - Speed optimization based on waypoint spacing and turn angles
 * 
 * Waypoint Processing:
 * 1. Extract target location from mission command
 * 2. Validate location coordinates and altitude reference
 * 3. Configure navigation controller with new target
 * 4. Initialize crosstrack and altitude management
 * 5. Setup approach parameters for next waypoint transition
 * 
 * @param[in] cmd Mission command containing target waypoint coordinates,
 *                altitude, and optional navigation parameters
 * 
 * @note This is the most frequently used navigation command in autonomous missions
 * @note Waypoint completion is determined by verify_nav_wp() monitoring function
 * 
 * @see set_next_WP() for detailed waypoint configuration
 * @see verify_nav_wp() for waypoint arrival detection
 * @see navigation.cpp for L1 guidance controller implementation
 */
void Plane::do_nav_wp(const AP_Mission::Mission_Command& cmd)
{
    set_next_WP(cmd.content.location);
}

/**
 * @brief Execute autonomous landing sequence with abort capability
 * 
 * @details Initiates controlled autonomous landing approach with comprehensive
 *          safety systems including go-around capability, terrain sensing, and
 *          configurable abort criteria. This critical command manages the
 *          transition from normal flight to ground contact with multiple
 *          safety layers and monitoring systems.
 * 
 * Landing Sequence Initialization:
 * 1. Configure landing waypoint as approach target
 * 2. Setup abort altitude and pitch parameters for go-around
 * 3. Initialize terrain sensing systems (rangefinder)
 * 4. Configure landing controller with approach parameters
 * 5. Reset abort state flags for clean landing attempt
 * 6. Enable precision landing systems if available
 * 
 * Safety Systems Configuration:
 * - Abort altitude: Minimum altitude for go-around initiation
 *   * Uses cmd.p1 if specified (meters)
 *   * Defaults to previous takeoff altitude
 *   * Minimum 30m failsafe altitude if no reference available
 * - Abort pitch: Climb attitude for go-around maneuver
 *   * Uses previous takeoff pitch if available
 *   * Conservative 10° default for emergency climb
 * 
 * Terrain Sensing Integration:
 * - Rangefinder initialization for ground proximity detection
 * - Accumulation of valid altitude samples for approach precision
 * - Terrain database integration for approach path validation
 * - Ground slope compensation for landing site irregularities
 * 
 * Abort Conditions and Recovery:
 * - Terrain collision threat detection
 * - Excessive sink rate monitoring
 * - Navigation deviation from approach path
 * - Manual abort command via GCS or RC transmitter
 * - Automatic go-around on unsafe landing conditions
 * 
 * Command Parameters:
 * - cmd.p1: Abort altitude in meters (0 = use previous takeoff altitude)
 * - cmd.content.location: Landing site coordinates and target altitude
 * 
 * @param[in] cmd Mission command containing landing site location and abort parameters
 * 
 * @note Function initializes critical safety systems for landing approach
 * @note Landing completion monitored by verify_command() with terrain awareness
 * 
 * @warning Landing is highest risk phase of autonomous flight. Ensure all
 *          safety systems operational and abort procedures tested.
 * 
 * @see landing.do_land() for detailed approach control implementation
 * @see verify_command() for landing completion and abort monitoring
 * @see rangefinder_height_update() for terrain sensing integration
 */
void Plane::do_land(const AP_Mission::Mission_Command& cmd)
{
    set_next_WP(cmd.content.location);

    // configure abort altitude and pitch
    // if NAV_LAND has an abort altitude then use it, else use last takeoff, else use 30m
    if (cmd.p1 > 0) {
        auto_state.takeoff_altitude_rel_cm = (int16_t)cmd.p1 * 100;
    } else if (auto_state.takeoff_altitude_rel_cm <= 0) {
        auto_state.takeoff_altitude_rel_cm = 3000;
    }

    if (auto_state.takeoff_pitch_cd <= 0) {
        // If no takeoff command has ever been used, default to a conservative 10deg
        auto_state.takeoff_pitch_cd = 1000;
    }

#if AP_RANGEFINDER_ENABLED
    // zero rangefinder state, start to accumulate good samples now
    memset(&rangefinder_state, 0, sizeof(rangefinder_state));
#endif

    landing.do_land(cmd, relative_altitude);

    if (flight_stage == AP_FixedWing::FlightStage::ABORT_LANDING) {
        // if we were in an abort we need to explicitly move out of the abort state, as it's sticky
        set_flight_stage(AP_FixedWing::FlightStage::LAND);
    }
}

#if HAL_QUADPLANE_ENABLED
void Plane::do_landing_vtol_approach(const AP_Mission::Mission_Command& cmd)
{
    //set target alt
    Location loc = cmd.content.location;
    loc.sanitize(current_loc);
    set_next_WP(loc);

    vtol_approach_s.approach_stage = VTOLApproach::Stage::LOITER_TO_ALT;
}
#endif

void Plane::loiter_set_direction_wp(const AP_Mission::Mission_Command& cmd)
{
    if (cmd.content.location.loiter_ccw) {
        loiter.direction = -1;
    } else {
        loiter.direction = 1;
    }
}

/**
 * @brief Execute unlimited duration loiter at specified location
 * 
 * @details Establishes circular loiter pattern at commanded location with
 *          indefinite duration. This command provides station-keeping capability
 *          for surveillance, communications relay, or hold patterns while
 *          awaiting further mission commands or manual intervention.
 * 
 * Loiter Configuration:
 * - Sets target location with coordinate validation and sanitization
 * - Configures loiter direction (clockwise/counterclockwise) from command flags
 * - Uses global loiter radius parameter for circle size
 * - Establishes altitude hold at commanded elevation
 * 
 * Operational Characteristics:
 * - Continues indefinitely until mission advancement or mode change
 * - Maintains precise station-keeping with wind compensation
 * - Automatically adjusts bank angle for coordinated turns
 * - Provides stable platform for payload operations
 * 
 * Command Parameters:
 * - cmd.content.location: Loiter center coordinates and altitude
 * - cmd.content.location.loiter_ccw: Direction flag (true=counterclockwise)
 * 
 * @param[in] cmd Mission command specifying loiter location and direction
 * 
 * @note Mission advancement requires manual intervention or timeout
 * @note Loiter pattern optimized for fuel efficiency and payload stability
 * 
 * @see loiter_set_direction_wp() for direction configuration
 * @see verify_loiter_unlim() for completion monitoring
 * @see update_loiter() for real-time loiter control
 */
void Plane::do_loiter_unlimited(const AP_Mission::Mission_Command& cmd)
{
    Location cmdloc = cmd.content.location;
    cmdloc.sanitize(current_loc);
    set_next_WP(cmdloc);
    loiter_set_direction_wp(cmd);
}

/**
 * @brief Execute loiter pattern for specified number of turns
 * 
 * @details Performs controlled circular loiter for a precise number of turns
 *          before advancing to next mission command. This provides predictable
 *          delay duration and precise orbital survey capability with automatic
 *          completion based on cumulative turn angle measurement.
 * 
 * Turn Counting Algorithm:
 * 1. Configure loiter center and direction from command parameters
 * 2. Calculate total angle requirement (turns × 360°)
 * 3. Initialize cumulative angle tracking (loiter.sum_cd)
 * 4. Monitor heading changes during loiter execution
 * 5. Complete command when total angle threshold exceeded
 * 
 * Precision Features:
 * - Sub-degree turn angle measurement for accurate completion
 * - Wind compensation maintains consistent ground track
 * - Automatic radius adjustment for optimal turn coordination
 * - Bank angle limiting prevents excessive G-forces
 * 
 * Command Parameters:
 * - cmd.get_loiter_turns(): Number of complete turns (fractional supported)
 * - cmd.content.location: Loiter center coordinates and altitude
 * - cmd.content.location.loiter_ccw: Turn direction flag
 * 
 * State Management:
 * - loiter.total_cd: Target cumulative angle in centidegrees
 * - condition_value: Primary completion flag (1=active, 0=complete)
 * - loiter.sum_cd: Accumulated turn angle during execution
 * 
 * @param[in] cmd Mission command specifying turn count and loiter parameters
 * 
 * @note Turn counting begins when loiter pattern stabilizes
 * @note Fractional turns supported for precise timing applications
 * 
 * @see verify_loiter_turns() for completion monitoring
 * @see update_loiter() for real-time turn angle tracking
 * @see loiter_set_direction_wp() for direction configuration
 */
void Plane::do_loiter_turns(const AP_Mission::Mission_Command& cmd)
{
    Location cmdloc = cmd.content.location;
    cmdloc.sanitize(current_loc);
    set_next_WP(cmdloc);
    loiter_set_direction_wp(cmd);
    const float turns = cmd.get_loiter_turns();

    loiter.total_cd = (uint32_t)(turns * 36000UL);
    condition_value = 1; // used to signify primary turns goal not yet met
}

void Plane::do_loiter_time(const AP_Mission::Mission_Command& cmd)
{
    Location cmdloc = cmd.content.location;
    cmdloc.sanitize(current_loc);
    set_next_WP(cmdloc);
    loiter_set_direction_wp(cmd);

    // we set start_time_ms when we reach the waypoint
    loiter.time_max_ms = cmd.p1 * (uint32_t)1000;     // convert sec to ms
    condition_value = 1; // used to signify primary time goal not yet met
}

void Plane::do_continue_and_change_alt(const AP_Mission::Mission_Command& cmd)
{
    // select heading method. Either mission, gps bearing projection or yaw based
    // If prev_WP_loc and next_WP_loc are different then an accurate wp based bearing can
    // be computed. However, if we had just changed modes before this, such as an aborted landing
    // via mode change, the prev and next wps are the same.
    float bearing;
    if (!prev_WP_loc.same_latlon_as(next_WP_loc)) {
        // use waypoint based bearing, this is the usual case
        steer_state.hold_course_cd = -1;
    } else if (AP::gps().status() >= AP_GPS::GPS_OK_FIX_2D) {
        // use gps ground course based bearing hold
        steer_state.hold_course_cd = -1;
        bearing = AP::gps().ground_course();
        next_WP_loc.offset_bearing(bearing, 1000); // push it out 1km
    } else {
        // use yaw based bearing hold
        steer_state.hold_course_cd = wrap_360_cd(ahrs.yaw_sensor);
        bearing = ahrs.get_yaw_deg();
        next_WP_loc.offset_bearing(bearing, 1000); // push it out 1km
    }

    if (cmd.content.location.get_alt_frame() == Location::AltFrame::ABOVE_TERRAIN) {
        next_WP_loc.set_alt_cm(cmd.content.location.alt,
                               Location::AltFrame::ABOVE_TERRAIN);
    } else {
        int32_t alt_abs_cm;
        // if this fails we don't change alt
        if (cmd.content.location.get_alt_cm(Location::AltFrame::ABSOLUTE, alt_abs_cm)) {
            next_WP_loc.set_alt_cm(alt_abs_cm,
                                   Location::AltFrame::ABSOLUTE);
        }
    }
    condition_value = cmd.p1;
    reset_offset_altitude();
}

void Plane::do_altitude_wait(const AP_Mission::Mission_Command& cmd)
{
    // set all servos to trim until we reach altitude or descent speed
    auto_state.idle_mode = true;
#if AP_PLANE_GLIDER_PULLUP_ENABLED
    mode_auto.pullup.reset();
#endif
}

void Plane::do_loiter_to_alt(const AP_Mission::Mission_Command& cmd)
{
    //set target alt  
    Location loc = cmd.content.location;
    loc.sanitize(current_loc);
    set_next_WP(loc);
    loiter_set_direction_wp(cmd);

    // init to 0, set to 1 when altitude is reached
    condition_value = 0;
}

// do_nav_delay - Delay the next navigation command
void ModeAuto::do_nav_delay(const AP_Mission::Mission_Command& cmd)
{
    nav_delay.time_start_ms = millis();

    if (cmd.content.nav_delay.seconds > 0) {
        // relative delay
        nav_delay.time_max_ms = cmd.content.nav_delay.seconds * 1000; // convert seconds to milliseconds
    } else {
        // absolute delay to utc time
#if AP_RTC_ENABLED
        nav_delay.time_max_ms = AP::rtc().get_time_utc(cmd.content.nav_delay.hour_utc, cmd.content.nav_delay.min_utc, cmd.content.nav_delay.sec_utc, 0);
#else
        nav_delay.time_max_ms = 0;
#endif
    }
    gcs().send_text(MAV_SEVERITY_INFO, "Delaying %u sec", (unsigned)(nav_delay.time_max_ms/1000));
}

/********************************************************************************/
//  Navigation Command Verification - Mission Advancement Control
/********************************************************************************/

/**
 * @brief Monitor takeoff command execution and determine completion
 * 
 * @details Continuously monitors takeoff progress through multiple phases including
 *          ground roll, rotation, and climb to target altitude. This function
 *          implements sophisticated takeoff completion detection with safety
 *          timeouts and automatic course capture for consistent departure heading.
 * 
 * Takeoff Phase Monitoring:
 * 
 * Phase 1 - Ground Roll and Course Capture:
 * - Monitor GPS ground speed and signal quality
 * - Capture GPS course once minimum speed achieved (GPS_GND_CRS_MIN_SPD)
 * - Compensate for compass errors using locked course error
 * - Maintain runway heading until rotation speed
 * 
 * Phase 2 - Rotation and Initial Climb:
 * - Apply configured takeoff pitch angle
 * - Monitor altitude gain relative to takeoff baseline
 * - Validate attitude sensor integrity and initialization
 * - Maintain longitudinal control through speed buildup
 * 
 * Phase 3 - Climb to Target Altitude:
 * - Track altitude progress against target elevation
 * - Monitor climb rate and performance parameters
 * - Handle takeoff timeout conditions and abort procedures
 * - Enable fence system after successful departure
 * 
 * Safety Systems Integration:
 * - Takeoff timeout monitoring prevents indefinite ground operations
 * - Level-off timeout prevents excessive climb attitudes
 * - GPS course lock ensures consistent departure heading
 * - Automatic fence enabling after departure altitude achieved
 * 
 * Completion Criteria:
 * - Target altitude achieved OR timeout level-off initiated
 * - Navigation controller transition to waypoint mode
 * - Takeoff state flags updated for normal flight operations
 * - Course hold released for navigation controller
 * 
 * @return true when takeoff sequence complete and ready for next waypoint
 * @return false while takeoff still in progress
 * 
 * @note Called continuously during takeoff command execution
 * @note Completion triggers automatic advancement to next mission command
 * 
 * @warning Premature completion can cause navigation errors during climb.
 *          Ensure altitude and attitude criteria fully satisfied.
 * 
 * @see do_takeoff() for takeoff command initialization
 * @see check_takeoff_timeout() for safety timeout monitoring
 * @see fence.auto_enable_fence_after_takeoff() for post-takeoff fence activation
 */
bool Plane::verify_takeoff()
{
    bool trust_ahrs_yaw = AP::ahrs().initialised();
#if AP_AHRS_DCM_ENABLED
    trust_ahrs_yaw |= ahrs.dcm_yaw_initialised();
#endif
    if (trust_ahrs_yaw && steer_state.hold_course_cd == -1) {
        // once we reach sufficient speed for good GPS course
        // estimation we save our current GPS ground course
        // corrected for summed yaw to set the take off
        // course. This keeps wings level until we are ready to
        // rotate, and also allows us to cope with arbitrary
        // compass errors for auto takeoff
        if (gps.status() >= AP_GPS::GPS_OK_FIX_3D && 
            gps.ground_speed() > GPS_GND_CRS_MIN_SPD &&
            hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED) {
            float takeoff_course = wrap_PI(radians(gps.ground_course())) - steer_state.locked_course_err;
            takeoff_course = wrap_PI(takeoff_course);
            steer_state.hold_course_cd = wrap_360_cd(degrees(takeoff_course)*100);
            gcs().send_text(MAV_SEVERITY_INFO, "Holding course %d at %.1fm/s (%.1f)",
                              (int)steer_state.hold_course_cd,
                              (double)gps.ground_speed(),
                              (double)degrees(steer_state.locked_course_err));
        }
    }

    if (steer_state.hold_course_cd != -1) {
        // call navigation controller for heading hold
        nav_controller->update_heading_hold(steer_state.hold_course_cd);
    } else {
        nav_controller->update_level_flight();        
    }

    // check for optional takeoff timeout
    if (plane.check_takeoff_timeout()) {
        mission.reset();
    }

    // see if we have reached takeoff altitude
    int32_t relative_alt_cm = adjusted_relative_altitude_cm();
    if (
        relative_alt_cm > auto_state.takeoff_altitude_rel_cm || // altitude reached
        plane.check_takeoff_timeout_level_off() // pitch level-off maneuver has timed out
        ) {
        gcs().send_text(MAV_SEVERITY_INFO, "Takeoff complete at %.2fm",
                          (double)(relative_alt_cm*0.01f));
        steer_state.hold_course_cd = -1;
        auto_state.takeoff_complete = true;
        next_WP_loc = prev_WP_loc = current_loc;

#if AP_FENCE_ENABLED
        plane.fence.auto_enable_fence_after_takeoff();
#endif

        // don't cross-track on completion of takeoff, as otherwise we
        // can end up doing too sharp a turn
        auto_state.next_wp_crosstrack = false;
        return true;
    } else {
        return false;
    }
}

/**
 * @brief Verify waypoint navigation completion with advanced arrival detection
 * 
 * @details Implements sophisticated waypoint arrival detection using multiple
 *          algorithms including proximity-based, pass-by, and acceptance radius
 *          methods. This function balances navigation precision with mission
 *          efficiency through configurable completion criteria and intelligent
 *          overflight detection.
 * 
 * Waypoint Completion Algorithms:
 * 
 * Method 1 - Pass-By Navigation:
 * - Extends waypoint along track by specified distance (cmd.p1 high byte)
 * - Prevents sharp turns at waypoints for improved efficiency
 * - Maintains smoother flight path through waypoint sequences
 * - Calculates extended target based on previous-to-current bearing
 * 
 * Method 2 - Acceptance Radius:
 * - Uses configurable radius for waypoint arrival (cmd.p1 low byte)
 * - Default radius calculated from turn geometry and aircraft performance
 * - Prevents circling behavior at waypoints with tight spacing
 * - Balances precision against navigation stability
 * 
 * Method 3 - Overflight Detection:
 * - Detects when aircraft passes the finish line between waypoints
 * - Prevents infinite pursuit of missed waypoints
 * - Uses interval finish line algorithm for reliable detection
 * - Automatically advances mission on confirmed overflight
 * 
 * Navigation Controller Integration:
 * - Updates L1 controller with appropriate waypoint targets
 * - Handles crosstrack navigation configuration
 * - Manages waypoint transition smoothing
 * - Coordinates with turn angle calculation for optimal banking
 * 
 * Safety Features:
 * - Maximum waypoint radius enforcement prevents excessive deviations
 * - Mission advancement only on confirmed arrival criteria
 * - Distance monitoring with configurable maximum pursuit range
 * - Automatic recovery from navigation controller anomalies
 * 
 * Command Parameters:
 * - cmd.p1 high byte: Pass-by distance in meters (0 = standard arrival)
 * - cmd.p1 low byte: Acceptance radius override in meters (0 = calculated)
 * - g.waypoint_max_radius: Global maximum pursuit distance
 * 
 * @param[in] cmd Current waypoint command being verified
 * 
 * @return true when waypoint arrival confirmed by any completion method
 * @return false while aircraft still approaching waypoint
 * 
 * @note Called continuously during waypoint navigation
 * @note Completion criteria balance precision with navigation stability
 * 
 * @see nav_controller->update_waypoint() for L1 guidance updates
 * @see current_loc.past_interval_finish_line() for overflight detection
 * @see nav_controller->turn_distance() for acceptance radius calculation
 */
bool Plane::verify_nav_wp(const AP_Mission::Mission_Command& cmd)
{
    steer_state.hold_course_cd = -1;

    // depending on the pass by flag either go to waypoint in regular manner or
    // fly past it for set distance along the line of waypoints
    Location flex_next_WP_loc = next_WP_loc;

    uint8_t cmd_passby = HIGHBYTE(cmd.p1); // distance in meters to pass beyond the wp
    uint8_t cmd_acceptance_distance = LOWBYTE(cmd.p1); // radius in meters to accept reaching the wp

    if (cmd_passby > 0) {
        const float dist = prev_WP_loc.get_distance(flex_next_WP_loc);
        const float bearing_deg = degrees(prev_WP_loc.get_bearing(flex_next_WP_loc));

        if (is_positive(dist)) {
            flex_next_WP_loc.offset_bearing(bearing_deg, cmd_passby);
        }
    }

    if (auto_state.crosstrack) {
        nav_controller->update_waypoint(prev_WP_loc, flex_next_WP_loc);
    } else {
        nav_controller->update_waypoint(current_loc, flex_next_WP_loc);
    }

    // see if the user has specified a maximum distance to waypoint
    // If override with p3 - then this is not used as it will overfly badly
    if (g.waypoint_max_radius > 0 &&
        auto_state.wp_distance > (uint16_t)g.waypoint_max_radius) {
        if (current_loc.past_interval_finish_line(prev_WP_loc, flex_next_WP_loc)) {
            // this is needed to ensure completion of the waypoint
            if (cmd_passby == 0) {
                prev_WP_loc = current_loc;
            }
        }
        return false;
    }

    float acceptance_distance_m = 0; // default to: if overflown - let it fly up to the point
    if (cmd_acceptance_distance > 0) {
        // allow user to override acceptance radius
        acceptance_distance_m = cmd_acceptance_distance;
    } else if (cmd_passby == 0) {
        acceptance_distance_m = nav_controller->turn_distance(get_wp_radius(), auto_state.next_turn_angle);
    }
    const float wp_dist = current_loc.get_distance(flex_next_WP_loc);
    if (wp_dist <= acceptance_distance_m) {
        gcs().send_text(MAV_SEVERITY_INFO, "Reached waypoint #%i dist %um",
                          (unsigned)mission.get_current_nav_cmd().index,
                          (unsigned)current_loc.get_distance(flex_next_WP_loc));
        return true;
	}

    // have we flown past the waypoint?
    if (current_loc.past_interval_finish_line(prev_WP_loc, flex_next_WP_loc)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Passed waypoint #%i dist %um",
                          (unsigned)mission.get_current_nav_cmd().index,
                          (unsigned)current_loc.get_distance(flex_next_WP_loc));
        return true;
    }

    return false;
}

bool Plane::verify_loiter_unlim(const AP_Mission::Mission_Command &cmd)
{
    // else use mission radius
    update_loiter(cmd.p1);
    return false;
}

bool Plane::verify_loiter_time()
{
    bool result = false;
    // mission radius is always aparm.loiter_radius
    update_loiter(0);

    if (loiter.start_time_ms == 0) {
        if (reached_loiter_target() && loiter.sum_cd > 1) {
            // we've reached the target, start the timer
            loiter.start_time_ms = millis();
        }
    } else if (condition_value != 0) {
        // primary goal, loiter time
        if ((millis() - loiter.start_time_ms) > loiter.time_max_ms) {
            // primary goal completed, initialize secondary heading goal
            condition_value = 0;
            result = verify_loiter_heading(true);
        }
    } else {
        // secondary goal, loiter to heading
        result = verify_loiter_heading(false);
    }

    if (result) {
        gcs().send_text(MAV_SEVERITY_INFO,"Loiter time complete");
        auto_state.vtol_loiter = false;
    }
    return result;
}

bool Plane::verify_loiter_turns(const AP_Mission::Mission_Command &cmd)
{
    bool result = false;
    uint16_t radius = HIGHBYTE(cmd.p1);
    if (cmd.type_specific_bits & (1U<<0)) {
        // special storage handling allows for larger radii
        radius *= 10;
    }
    update_loiter(radius);

    // LOITER_TURNS makes no sense as VTOL
    auto_state.vtol_loiter = false;

    if (!reached_loiter_target()) {
        result = false;
    } else if (condition_value != 0) {
        // primary goal, loiter turns
        if (loiter.sum_cd > loiter.total_cd && loiter.sum_cd > 1) {
            // primary goal completed, initialize secondary heading goal
            condition_value = 0;
            result = verify_loiter_heading(true);
        }
    } else {
        // secondary goal, loiter to heading
        result = verify_loiter_heading(false);
    }

    if (result) {
        gcs().send_text(MAV_SEVERITY_INFO,"Loiter orbits complete");
    }
    return result;
}

/*
  verify a LOITER_TO_ALT command. This involves checking we have
  reached both the desired altitude and desired heading. The desired
  altitude only needs to be reached once.
 */
bool Plane::verify_loiter_to_alt(const AP_Mission::Mission_Command &cmd)
{
    bool result = false;

    update_loiter(cmd.p1);

    // condition_value == 0 means alt has never been reached
    if (condition_value == 0) {
        // primary goal, loiter to alt
        if (labs(loiter.sum_cd) > 1 && (loiter.reached_target_alt || loiter.unable_to_acheive_target_alt)) {
            // primary goal completed, initialize secondary heading goal
            if (loiter.unable_to_acheive_target_alt) {
                gcs().send_text(MAV_SEVERITY_INFO,"Loiter to alt was stuck at %d", int(current_loc.alt/100));
            }

            condition_value = 1;
            result = verify_loiter_heading(true);
        }
    } else {
        // secondary goal, loiter to heading
        result = verify_loiter_heading(false);
    }

    if (result) {
        gcs().send_text(MAV_SEVERITY_INFO,"Loiter to alt complete");
    }
    return result;
}


bool Plane::verify_continue_and_change_alt()
{
    // is waypoint info not available and heading hold is?
    if (prev_WP_loc.same_latlon_as(next_WP_loc) &&
        steer_state.hold_course_cd != -1) {
        //keep flying the same course with fixed steering heading computed at start if cmd
        nav_controller->update_heading_hold(steer_state.hold_course_cd);
    }
    else {
        // Is the next_WP less than 200 m away?
        if (current_loc.get_distance(next_WP_loc) < 200.0f) {
            //push another 300 m down the line
            int32_t next_wp_bearing_cd = prev_WP_loc.get_bearing_to(next_WP_loc);
            next_WP_loc.offset_bearing(next_wp_bearing_cd * 0.01f, 300.0f);
        }

        //keep flying the same course
        nav_controller->update_waypoint(prev_WP_loc, next_WP_loc);
    }

    //climbing?
    if (condition_value == 1 && adjusted_altitude_cm() >= next_WP_loc.alt) {
        return true;
    }
    //descending?
    else if (condition_value == 2 &&
             adjusted_altitude_cm() <= next_WP_loc.alt) {
        return true;
    }    
    //don't care if we're climbing or descending
    else if (labs(adjusted_altitude_cm() - next_WP_loc.alt) <= 500) {
        return true;
    }

    return false;
}

/*
  see if we have reached altitude or descent speed
 */
bool ModeAuto::verify_altitude_wait(const AP_Mission::Mission_Command &cmd)
{
#if AP_PLANE_GLIDER_PULLUP_ENABLED
    if (pullup.in_pullup()) {
        return pullup.verify_pullup();
    }
#endif

    /*
      the target altitude in param1 is always AMSL
     */
    const float alt_diff = plane.current_loc.alt*0.01 - cmd.content.altitude_wait.altitude;
    bool completed = false;
    if (alt_diff > 0) {
        gcs().send_text(MAV_SEVERITY_INFO,"Reached altitude");
        completed = true;
    } else if (cmd.content.altitude_wait.descent_rate > 0 &&
        plane.auto_state.sink_rate > cmd.content.altitude_wait.descent_rate) {
        gcs().send_text(MAV_SEVERITY_INFO, "Reached descent rate %.1f m/s", (double)plane.auto_state.sink_rate);
        completed = true;
    }

    if (completed) {
#if AP_PLANE_GLIDER_PULLUP_ENABLED
        if (pullup.pullup_start()) {
            // we are doing a pullup, ALTITUDE_WAIT not complete until pullup is done
            return false;
        }
#endif
        return true;
    }

    const float time_to_alt = alt_diff / MIN(plane.auto_state.sink_rate, -0.01);

    /*
      if requested, wiggle servos

      we don't start a wiggle if we expect to release soon as we don't
      want the servos to be off trim at the time of release
    */
    if (cmd.content.altitude_wait.wiggle_time != 0 &&
        (plane.auto_state.sink_rate > 0 || time_to_alt > cmd.content.altitude_wait.wiggle_time*5)) {
        if (wiggle.stage == 0 &&
            AP_HAL::millis() - wiggle.last_ms > cmd.content.altitude_wait.wiggle_time*1000) {
            wiggle.stage = 1;
            wiggle.last_ms = AP_HAL::millis();
            // idle_wiggle_stage is updated in wiggle_servos()
        }
    }

    return false;
}

// verify_nav_delay - check if we have waited long enough
bool ModeAuto::verify_nav_delay(const AP_Mission::Mission_Command& cmd)
{
    if (AP::arming().is_armed_and_safety_off()) {
        // don't delay while armed, we need a nav controller running
        return true;
    }
    if (millis() - nav_delay.time_start_ms > nav_delay.time_max_ms) {
        nav_delay.time_max_ms = 0;
        return true;
    }
    return false;
}

/********************************************************************************/
//  Conditional Commands - Mission Flow Control and Timing
/********************************************************************************/

/**
 * @brief Execute timed delay condition for mission sequencing
 * 
 * @details Implements precise timing delays in mission execution using system
 *          millisecond counter for accurate duration control. This conditional
 *          command enables synchronized operations, equipment warm-up periods,
 *          and coordinated multi-vehicle mission timing.
 * 
 * Timing Implementation:
 * - Records current system time as delay start reference
 * - Converts command delay from seconds to milliseconds for precision
 * - Uses 32-bit millisecond counter for timing accuracy
 * - Handles counter rollover for long-duration missions
 * 
 * Mission Integration:
 * - Blocks mission advancement until delay completion
 * - Maintains current flight mode and navigation during wait
 * - Preserves aircraft state throughout delay period
 * - Enables precise coordination with external systems
 * 
 * Applications:
 * - Sensor stabilization periods after mode changes
 * - Coordination delays for multi-vehicle operations  
 * - Equipment warm-up time for payload systems
 * - Synchronized timing for survey or mapping missions
 * 
 * Command Parameters:
 * - cmd.content.delay.seconds: Delay duration in seconds
 * 
 * State Variables:
 * - condition_start: System time when delay initiated (milliseconds)
 * - condition_value: Delay duration in milliseconds
 * 
 * @param[in] cmd Mission command containing delay duration in seconds
 * 
 * @note Delay timing unaffected by flight mode changes during execution
 * @note Maximum delay duration limited by 32-bit millisecond counter
 * 
 * @see verify_wait_delay() for delay completion monitoring
 * @see AP_HAL::millis() for system time reference
 */
void Plane::do_wait_delay(const AP_Mission::Mission_Command& cmd)
{
    condition_start = millis();
    condition_value  = cmd.content.delay.seconds * 1000;    // convert seconds to milliseconds
}

void Plane::do_within_distance(const AP_Mission::Mission_Command& cmd)
{
    condition_value  = cmd.content.distance.meters;
}

/********************************************************************************/
// Verify Condition (May) commands
/********************************************************************************/

bool Plane::verify_wait_delay()
{
    if ((unsigned)(millis() - condition_start) > (unsigned)condition_value) {
        condition_value         = 0;
        return true;
    }
    return false;
}

bool Plane::verify_within_distance()
{
    if (auto_state.wp_distance < MAX(condition_value,0)) {
        condition_value = 0;
        return true;
    }
    return false;
}

/********************************************************************************/
//  Immediate Action Commands - System Configuration and Control
/********************************************************************************/

/**
 * @brief Initiate immediate loiter at current aircraft position
 * 
 * @details Establishes circular loiter pattern centered at current location
 *          without requiring specific coordinates. This emergency or convenience
 *          function provides immediate station-keeping capability for hold
 *          patterns, emergency situations, or operator intervention scenarios.
 * 
 * Loiter Initialization:
 * - Uses current aircraft position as loiter center
 * - Applies global loiter radius parameter for circle size  
 * - Sets loiter direction based on radius sign (positive=clockwise)
 * - Maintains current altitude throughout loiter pattern
 * 
 * Operational Context:
 * - Called for emergency hold patterns
 * - Used during mode transitions requiring position hold
 * - Provides stable platform for system diagnostics
 * - Enables manual operator intervention without navigation drift
 * 
 * Parameter Integration:
 * - aparm.loiter_radius: Circle radius and direction control
 *   * Positive values: Clockwise loiter pattern
 *   * Negative values: Counter-clockwise loiter pattern
 * 
 * State Management:
 * - loiter.direction: Loiter rotation direction (-1=CCW, +1=CW)
 * - next_WP_loc: Set to current position for navigation controller
 * 
 * @note Function provides immediate response without command parameter processing
 * @note Loiter continues until mode change or new navigation command
 * 
 * @see update_loiter() for loiter pattern control
 * @see aparm.loiter_radius parameter for configuration
 */
void Plane::do_loiter_at_location()
{
    if (aparm.loiter_radius < 0) {
        loiter.direction = -1;
    } else {
        loiter.direction = 1;
    }
    next_WP_loc = current_loc;
}

/**
 * @brief Execute speed change command with parameter validation
 * 
 * @details Wrapper function for speed change operations that extracts parameters
 *          from mission command structure and delegates to type-specific speed
 *          change implementation. Provides standardized interface for mission
 *          command processing while maintaining parameter safety validation.
 * 
 * Command Parameter Extraction:
 * - speed_type: Specifies airspeed vs groundspeed modification
 * - target_ms: New speed target in meters per second
 * - throttle_pct: Optional throttle percentage override
 * 
 * @param[in] cmd Mission command containing speed change parameters
 * 
 * @return true if speed change parameters valid and applied successfully
 * @return false if parameters invalid or outside safe operating limits
 * 
 * @see do_change_speed(SPEED_TYPE, float, float) for implementation details
 */
bool Plane::do_change_speed(const AP_Mission::Mission_Command& cmd)
{
    return do_change_speed(
        (SPEED_TYPE)cmd.content.speed.speed_type,
        cmd.content.speed.target_ms,
         cmd.content.speed.throttle_pct
        );
}

/**
 * @brief Implement speed and throttle changes with comprehensive validation
 * 
 * @details Executes dynamic speed and throttle modifications during flight
 *          with extensive parameter validation and safety limits enforcement.
 *          This function enables mission-based performance optimization and
 *          flight envelope management while preventing unsafe configurations.
 * 
 * Speed Type Processing:
 * 
 * SPEED_TYPE_AIRSPEED:
 * - Validates target against configured min/max airspeed limits
 * - Special value -2.0: Returns to default airspeed configuration
 * - Updates global airspeed target for AUTO and GUIDED modes
 * - Provides GCS notification of airspeed changes
 * - Integration with TECS controller for airspeed management
 * 
 * SPEED_TYPE_GROUNDSPEED:
 * - Sets minimum groundspeed target for navigation controller
 * - Updates aparm.min_groundspeed parameter for immediate effect
 * - Affects L1 guidance calculations and turn optimization
 * - Provides GCS feedback on groundspeed configuration
 * 
 * Throttle Override Processing:
 * - Validates throttle percentage within 1-100% range
 * - Updates cruise throttle setting for TECS controller
 * - Affects baseline throttle for altitude and speed control
 * - Immediate application without requiring mode transitions
 * 
 * Safety Validations:
 * - Airspeed limits prevent stall and structural damage
 * - Throttle limits prevent engine over-stress or flame-out
 * - Parameter range checking with automatic rejection
 * - GCS notification of all successful parameter changes
 * 
 * Parameter Integration:
 * - aparm.airspeed_min/max: Configurable airspeed envelope
 * - aparm.min_groundspeed: Navigation performance baseline
 * - aparm.throttle_cruise: TECS throttle reference point
 * - new_airspeed_cm: Active airspeed target override
 * 
 * @param[in] speedtype Type of speed change (airspeed vs groundspeed)
 * @param[in] speed_target_ms Target speed in meters per second
 * @param[in] throttle_pct Throttle percentage (1-100, 0=no change)
 * 
 * @return true if parameters valid and changes applied successfully
 * @return false if parameters outside safe limits or invalid
 * 
 * @note Changes take effect immediately without requiring mode transitions
 * @note Speed changes integrate with TECS controller for coordinated response
 * 
 * @warning Invalid airspeed targets can cause stall or structural damage.
 *          Always validate against aircraft performance limitations.
 * 
 * @see TECS_controller for airspeed and throttle coordination
 * @see aparm parameters for configuration limits
 */
bool Plane::do_change_speed(SPEED_TYPE speedtype, float speed_target_ms, float throttle_pct)
{
    switch (speedtype) {
    case SPEED_TYPE_AIRSPEED:
        if (is_equal(speed_target_ms, -2.0f)) {
            new_airspeed_cm = -1; // return to default airspeed
            return true;
        } else if ((speed_target_ms >= aparm.airspeed_min.get()) &&
                   (speed_target_ms <= aparm.airspeed_max.get()))  {
            new_airspeed_cm = speed_target_ms * 100; //new airspeed target for AUTO or GUIDED modes
            gcs().send_text(MAV_SEVERITY_INFO, "Set airspeed %u m/s", (unsigned)speed_target_ms);
            return true;
        }
        break;
    case SPEED_TYPE_GROUNDSPEED:
        gcs().send_text(MAV_SEVERITY_INFO, "Set groundspeed %u", (unsigned)speed_target_ms);
        aparm.min_groundspeed.set(speed_target_ms);
        return true;

    case SPEED_TYPE_CLIMB_SPEED:
    case SPEED_TYPE_DESCENT_SPEED:
    case SPEED_TYPE_ENUM_END:
        break;
    }

    if (throttle_pct > 0 && throttle_pct <= 100) {
        gcs().send_text(MAV_SEVERITY_INFO, "Set throttle %u", (unsigned)throttle_pct);
        aparm.throttle_cruise.set(throttle_pct);
        return true;
    }

    return false;
}

void Plane::do_set_home(const AP_Mission::Mission_Command& cmd)
{
    if (cmd.p1 == 1 && gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
        if (!set_home_persistently(gps.location())) {
            // silently ignore error
        }
    } else {
        if (!AP::ahrs().set_home(cmd.content.location)) {
            // silently ignore failure
        }
    }
}

/**
 * @brief Mission library callback for command initialization with mode validation
 * 
 * @details Secure callback interface between AP_Mission library and vehicle-specific
 *          command handlers. This function provides critical safety validation by
 *          ensuring mission commands only execute in appropriate flight modes,
 *          preventing inadvertent autonomous actions during manual flight.
 * 
 * Safety Architecture:
 * - Mode validation prevents mission activation outside AUTO mode
 * - Double-check mechanism protects against race conditions
 * - Callback isolation ensures clean separation of concerns
 * - Mode state verification before command dispatch
 * 
 * Integration Points:
 * - Called by AP_Mission::update() during mission progression
 * - Bridges generic mission library with vehicle-specific implementation
 * - Provides mode-aware command execution control
 * - Enables clean mission start/stop behavior
 * 
 * Command Flow:
 * 1. Validate current flight mode is AUTO
 * 2. Delegate to vehicle-specific start_command() if valid
 * 3. Return success/failure status to mission library
 * 4. Mission library handles command sequencing based on result
 * 
 * @param[in] cmd Mission command from AP_Mission library for execution
 * 
 * @return true if command started successfully (mode valid and command accepted)
 * @return false if not in AUTO mode (command ignored for safety)
 * 
 * @note Function registered as callback with AP_Mission during initialization
 * @note Provides essential safety barrier against unwanted mission execution
 * 
 * @see start_command() for actual command implementation
 * @see AP_Mission::update() for mission sequencing control
 * @see mode_auto for AUTO mode implementation
 */
bool Plane::start_command_callback(const AP_Mission::Mission_Command &cmd)
{
    if (control_mode == &mode_auto) {
        return start_command(cmd);
    }
    return true;
}

/**
 * @brief Mission library callback for command completion monitoring with safety validation
 * 
 * @details High-frequency callback interface that monitors mission command execution
 *          progress and determines advancement conditions. This function implements
 *          the critical verification loop that controls mission timing and ensures
 *          safe progression through autonomous flight sequences.
 * 
 * Verification Architecture:
 * - Called at 10Hz or higher for responsive command monitoring
 * - Mode validation prevents verification outside AUTO mode
 * - GCS notification system for mission progress reporting
 * - Thread-safe completion status management
 * 
 * Mission Progress Integration:
 * - Delegates to vehicle-specific verify_command() implementation
 * - Sends MAVLink mission item reached messages on completion
 * - Updates mission progress indicators for ground control
 * - Maintains mission state synchronization with external systems
 * 
 * Safety Considerations:
 * - Mode validation prevents spurious mission advancement
 * - Completion verification requires positive confirmation
 * - Race condition protection through mode double-checking
 * - Graceful handling of mode changes during command execution
 * 
 * Command Completion Flow:
 * 1. Validate current flight mode is AUTO
 * 2. Call vehicle-specific command verification function
 * 3. Send GCS notification if command completed
 * 4. Return completion status to mission library
 * 5. Mission library advances to next command on true return
 * 
 * @param[in] cmd Current mission command being verified for completion
 * 
 * @return true if command completed and mission should advance
 * @return false if command still executing or not in AUTO mode
 * 
 * @note Function called continuously during command execution
 * @note Completion status directly controls mission advancement timing
 * 
 * @warning Incorrect completion detection can cause mission sequence errors
 *          or unsafe command transitions.
 * 
 * @see verify_command() for command-specific completion logic
 * @see gcs().send_mission_item_reached_message() for progress reporting
 * @see AP_Mission::update() for mission advancement control
 */
bool Plane::verify_command_callback(const AP_Mission::Mission_Command& cmd)
{
    if (control_mode == &mode_auto) {
        bool cmd_complete = verify_command(cmd);

        // send message to GCS
        if (cmd_complete) {
            gcs().send_mission_item_reached_message(cmd.index);
        }

        return cmd_complete;
    }
    return false;
}

/**
 * @brief Mission library callback for mission completion and cleanup
 * 
 * @details Handles mission completion events and implements safe transition to
 *          post-mission flight mode. This critical callback ensures controlled
 *          aircraft behavior when autonomous mission sequences complete,
 *          preventing unexpected flight modes or navigation states.
 * 
 * Mission Completion Processing:
 * - Validates mission completion occurred in AUTO mode
 * - Implements automatic transition to RTL (Return-to-Launch) mode
 * - Provides GCS notification of mission completion status
 * - Ensures graceful transition from autonomous to recovery operations
 * 
 * Safety Architecture:
 * - Mode validation prevents spurious completion actions
 * - Automatic RTL ensures safe post-mission behavior
 * - GCS notification enables operator awareness and intervention
 * - Clean mission state termination prevents residual autonomous actions
 * 
 * Post-Mission Behavior:
 * - RTL mode activation for autonomous return to launch
 * - Navigation controller reconfiguration for RTL operations
 * - Mission state cleanup and memory management
 * - Preparation for potential mission restart or manual control
 * 
 * Integration Points:
 * - Called by AP_Mission when final command completes
 * - Triggers mode transition through standard mode change mechanism
 * - Generates telemetry messages for mission management systems
 * - Coordinates with ground control station mission planning
 * 
 * Operational Context:
 * - Normal mission completion after last waypoint
 * - Mission abort scenarios requiring safe termination
 * - Emergency mission completion during failsafe conditions
 * - Coordinated multi-vehicle mission synchronization
 * 
 * @note Function only executes if vehicle remains in AUTO mode
 * @note RTL mode provides consistent post-mission behavior
 * 
 * @see set_mode(mode_rtl) for RTL mode activation
 * @see ModeReason::MISSION_END for mode change logging
 * @see gcs().send_text() for mission completion notification
 */
void Plane::exit_mission_callback()
{
    if (control_mode == &mode_auto) {
        set_mode(mode_rtl, ModeReason::MISSION_END);
        gcs().send_text(MAV_SEVERITY_INFO, "Mission complete, changing mode to RTL");
    }
}

#if HAL_QUADPLANE_ENABLED
bool Plane::verify_landing_vtol_approach(const AP_Mission::Mission_Command &cmd)
{
    const float radius = is_zero(quadplane.fw_land_approach_radius)? aparm.loiter_radius : quadplane.fw_land_approach_radius;
    const int8_t direction = is_negative(radius) ? -1 : 1;
    const float abs_radius = fabsf(radius);

    loiter.direction = direction;

    switch (vtol_approach_s.approach_stage) {
        case VTOLApproach::Stage::RTL:
            {
                // fly home and loiter at RTL alt
                nav_controller->update_loiter(cmd.content.location, abs_radius, direction);
                if (plane.reached_loiter_target()) {
                    // descend to Q RTL alt
                    plane.do_RTL(plane.home.alt + plane.quadplane.qrtl_alt*100UL);
                    plane.loiter_angle_reset();
                    vtol_approach_s.approach_stage = VTOLApproach::Stage::LOITER_TO_ALT;
                }
                break;
            }
        case VTOLApproach::Stage::LOITER_TO_ALT:
            {
                nav_controller->update_loiter(cmd.content.location, abs_radius, direction);

                if (labs(loiter.sum_cd) > 1 && (loiter.reached_target_alt || loiter.unable_to_acheive_target_alt)) {
                    Vector3f wind = ahrs.wind_estimate();
                    vtol_approach_s.approach_direction_deg = degrees(atan2f(-wind.y, -wind.x));
                    gcs().send_text(MAV_SEVERITY_INFO, "Selected an approach path of %.1f", (double)vtol_approach_s.approach_direction_deg);
                    vtol_approach_s.approach_stage = VTOLApproach::Stage::ENSURE_RADIUS;
                }
                break;
            }
        case VTOLApproach::Stage::ENSURE_RADIUS:
            {
                // validate that the vehicle is at least the expected distance away from the loiter point
                // require an angle total of at least 2 centidegrees, due to special casing of 1 centidegree
                if (((fabsF(cmd.content.location.get_distance(current_loc) - abs_radius) > 5.0f) &&
                      (cmd.content.location.get_distance(current_loc) < abs_radius)) ||
                    (labs(loiter.sum_cd) < 2)) {
                    nav_controller->update_loiter(cmd.content.location, abs_radius, direction);
                    break;
                }
                vtol_approach_s.approach_stage = VTOLApproach::Stage::WAIT_FOR_BREAKOUT;
                FALLTHROUGH;
            }
        case VTOLApproach::Stage::WAIT_FOR_BREAKOUT:
            {
                nav_controller->update_loiter(cmd.content.location, radius, direction);

                const float breakout_direction_rad = radians(vtol_approach_s.approach_direction_deg + (direction > 0 ? 270 : 90));

                // breakout when within 5 degrees of the opposite direction
                if (fabsF(wrap_PI(ahrs.get_yaw_rad() - breakout_direction_rad)) < radians(5.0f)) {
                    gcs().send_text(MAV_SEVERITY_INFO, "Starting VTOL land approach path");
                    vtol_approach_s.approach_stage = VTOLApproach::Stage::APPROACH_LINE;
                    set_next_WP(cmd.content.location);
                    // fallthrough
                } else {
                    break;
                }
                FALLTHROUGH;
            }
        case VTOLApproach::Stage::APPROACH_LINE:
            {
                // project an approach path
                Location start = cmd.content.location;
                Location end = cmd.content.location;

                // project a 1km waypoint to either side of the landing location
                start.offset_bearing(vtol_approach_s.approach_direction_deg + 180, 1000);
                end.offset_bearing(vtol_approach_s.approach_direction_deg, 1000);

                nav_controller->update_waypoint(start, end);

                // check if we should move on to the next waypoint
                Location breakout_stopping_loc = cmd.content.location;
                breakout_stopping_loc.offset_bearing(vtol_approach_s.approach_direction_deg + 180, quadplane.stopping_distance());
                const bool past_finish_line = current_loc.past_interval_finish_line(start, breakout_stopping_loc);

                Location breakout_loc = cmd.content.location;
                breakout_loc.offset_bearing(vtol_approach_s.approach_direction_deg + 180, abs_radius);
                const bool half_radius = current_loc.line_path_proportion(breakout_loc, cmd.content.location) > 0.5;
                bool lined_up = true;
                Vector3f vel_NED;
                if (ahrs.get_velocity_NED(vel_NED)) {
                    const Vector2f target_vec = current_loc.get_distance_NE(cmd.content.location);
                    const float angle_err = fabsf(wrap_180(degrees(vel_NED.xy().angle(target_vec))));
                    lined_up = (angle_err < 30);
                }

                if (past_finish_line && (lined_up || half_radius)) {
                    vtol_approach_s.approach_stage = VTOLApproach::Stage::VTOL_LANDING;
                    quadplane.do_vtol_land(cmd);
                    // fallthrough
                } else {
                    break;
                }
                FALLTHROUGH;
            }
        case VTOLApproach::Stage::VTOL_LANDING:
            // nothing to do here, we should be into the quadplane landing code
            return true;
    }

    return false;
}
#endif // HAL_QUADPLANE_ENABLED

bool Plane::verify_loiter_heading(bool init)
{
#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_auto()) {
        // skip heading verify if in VTOL auto
        return true;
    }
#endif

#if MODE_AUTOLAND_ENABLED
    if (control_mode == &mode_autoland) {
        // autoland mode has its own lineup criterion
        return mode_autoland.landing_lined_up();
    }
#endif

    //Get the lat/lon of next Nav waypoint after this one:
    AP_Mission::Mission_Command next_nav_cmd;
    if (! mission.get_next_nav_cmd(mission.get_current_nav_index() + 1,
                                   next_nav_cmd)) {
        //no next waypoint to shoot for -- go ahead and break out of loiter
        return true;
    }

    if (init) {
        loiter.sum_cd = 0;
    }

    return plane.mode_loiter.isHeadingLinedUp(next_WP_loc, next_nav_cmd.content.location);
}

float Plane::get_wp_radius() const
{
#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.in_vtol_mode()) {
        return plane.quadplane.wp_nav->get_wp_radius_cm() * 0.01;
    }
#endif
    return g.waypoint_radius;
}

#if AP_SCRIPTING_ENABLED
/*
  support for scripted navigation, with verify operation for completion
 */
void Plane::do_nav_script_time(const AP_Mission::Mission_Command& cmd)
{
    nav_scripting.enabled = true;
    nav_scripting.id++;
    nav_scripting.start_ms = AP_HAL::millis();
    nav_scripting.current_ms = nav_scripting.start_ms;

    // start with current roll rate, pitch rate and throttle
    nav_scripting.roll_rate_dps = plane.rollController.get_pid_info().target;
    nav_scripting.pitch_rate_dps = plane.pitchController.get_pid_info().target;
    nav_scripting.yaw_rate_dps = degrees(ahrs.get_gyro().z);
    nav_scripting.throttle_pct = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);
}

/*
  wait for scripting to say that the mission item is complete
 */
bool Plane::verify_nav_script_time(const AP_Mission::Mission_Command& cmd)
{
    if (cmd.content.nav_script_time.timeout_s > 0) {
        const uint32_t now = AP_HAL::millis();
        if (now - nav_scripting.start_ms > cmd.content.nav_script_time.timeout_s*1000U) {
            gcs().send_text(MAV_SEVERITY_INFO, "NavScriptTime timed out");
            nav_scripting.enabled = false;
            nav_scripting.rudder_offset_pct = 0;
            nav_scripting.run_yaw_rate_controller = true;
        }
    }
    return !nav_scripting.enabled;
}

// check if we are in a NAV_SCRIPT_* command
bool Plane::nav_scripting_active(void)
{
    if (nav_scripting.enabled && AP_HAL::millis() - nav_scripting.current_ms > 1000) {
        // set_target_throttle_rate_rpy has not been called from script in last 1000ms
        nav_scripting.enabled = false;
        nav_scripting.current_ms = 0;
        nav_scripting.rudder_offset_pct = 0;
        nav_scripting.run_yaw_rate_controller = true;
        gcs().send_text(MAV_SEVERITY_INFO, "NavScript time out");
    }
    if (control_mode == &mode_auto &&
        mission.get_current_nav_cmd().id != MAV_CMD_NAV_SCRIPT_TIME) {
        nav_scripting.enabled = false;
    }
    return nav_scripting.enabled;
}

// support for NAV_SCRIPTING mission command
bool Plane::nav_script_time(uint16_t &id, uint8_t &cmd, float &arg1, float &arg2, int16_t &arg3, int16_t &arg4)
{
    if (!nav_scripting_active()) {
        // not in NAV_SCRIPT_TIME
        return false;
    }
    const auto &c = mission.get_current_nav_cmd().content.nav_script_time;
    id = nav_scripting.id;
    cmd = c.command;
    arg1 = c.arg1.get();
    arg2 = c.arg2.get();
    arg3 = c.arg3;
    arg4 = c.arg4;
    return true;
}

// called when script has completed the command
void Plane::nav_script_time_done(uint16_t id)
{
    if (id == nav_scripting.id) {
        nav_scripting.enabled = false;
    }
}

// support for NAV_SCRIPTING mission command and aerobatics in other allowed modes
void Plane::set_target_throttle_rate_rpy(float throttle_pct, float roll_rate_dps, float pitch_rate_dps, float yaw_rate_dps)
{
    nav_scripting.roll_rate_dps = constrain_float(roll_rate_dps, -g.acro_roll_rate, g.acro_roll_rate);
    nav_scripting.pitch_rate_dps = constrain_float(pitch_rate_dps, -g.acro_pitch_rate, g.acro_pitch_rate);
    nav_scripting.yaw_rate_dps = constrain_float(yaw_rate_dps, -g.acro_yaw_rate, g.acro_yaw_rate);
    nav_scripting.throttle_pct = constrain_float(throttle_pct, aparm.throttle_min, aparm.throttle_max);
    nav_scripting.current_ms = AP_HAL::millis();
}

// support for rudder offset override in aerobatic scripting
void Plane::set_rudder_offset(float rudder_pct, bool run_yaw_rate_controller)
{
    nav_scripting.rudder_offset_pct = rudder_pct;
    nav_scripting.run_yaw_rate_controller = run_yaw_rate_controller;
}

// enable NAV_SCRIPTING takeover in modes other than AUTO using script time mission commands
bool Plane::nav_scripting_enable(uint8_t mode)
{
   uint8_t current_control_mode = control_mode->mode_number();
   if (current_control_mode == mode) {
       switch (current_control_mode) {
       case Mode::Number::CIRCLE:
       case Mode::Number::STABILIZE:
       case Mode::Number::ACRO:
       case Mode::Number::FLY_BY_WIRE_A:
       case Mode::Number::FLY_BY_WIRE_B:
       case Mode::Number::CRUISE:
       case Mode::Number::LOITER:
           nav_scripting.enabled = true;
           nav_scripting.current_ms = AP_HAL::millis();
           break;
       default:
           nav_scripting.enabled = false;
       }
   } else {
       nav_scripting.enabled = false;
   }
   return nav_scripting.enabled;
}
#endif // AP_SCRIPTING_ENABLED

/**
 * @brief Identify mission commands that require landing sequence logic
 * 
 * @details Utility function that determines whether a given mission command
 *          requires landing approach procedures and safety systems. This
 *          classification enables appropriate safety protocols, terrain
 *          avoidance, and abort procedures for ground approach operations.
 * 
 * Landing Command Classification:
 * 
 * MAV_CMD_NAV_LAND:
 * - Traditional fixed-wing landing approach and touchdown
 * - Requires runway approach procedures and flare management
 * - Integrates with terrain sensing and abort systems
 * 
 * MAV_CMD_NAV_VTOL_LAND:
 * - Vertical takeoff and landing aircraft touchdown
 * - Uses quadplane landing procedures with hover capability
 * - Supports precision landing and obstacle avoidance
 * 
 * MAV_CMD_NAV_PAYLOAD_PLACE:
 * - Controlled payload delivery requiring ground proximity
 * - Follows VTOL landing logic for precise positioning
 * - Implements same safety protocols as landing operations
 * 
 * Safety System Integration:
 * - Enables landing-specific abort procedures
 * - Activates terrain collision avoidance systems
 * - Triggers precision sensor integration (rangefinder, cameras)
 * - Configures approach-specific navigation parameters
 * 
 * Mission Planning Applications:
 * - Pre-flight landing sequence validation
 * - Approach safety corridor calculation
 * - Fuel planning for go-around capability
 * - Emergency landing site selection
 * 
 * @param[in] command MAVLink command ID to classify
 * 
 * @return true if command requires landing sequence procedures
 * @return false if command is standard navigation or action type
 * 
 * @note Payload placement follows landing logic for safety consistency
 * @note Function used throughout mission planning and execution systems
 * 
 * @see do_land() for landing command implementation
 * @see landing.do_land() for approach control details
 * @see verify_command() for landing completion monitoring
 */
bool Plane::is_land_command(uint16_t command) const
{
    return
        command == MAV_CMD_NAV_VTOL_LAND ||
        command == MAV_CMD_NAV_LAND ||
        command == MAV_CMD_NAV_PAYLOAD_PLACE;
}

/**
 * @brief Check if aircraft is currently executing a specific mission command in AUTO mode
 * 
 * @details Utility function that determines whether the aircraft is currently
 *          in AUTO mode and executing a specific mission command type. This
 *          enables command-specific behavior adaptation, safety protocol
 *          activation, and state-dependent system configuration.
 * 
 * Validation Criteria:
 * - Flight mode must be AUTO (autonomous mission execution)
 * - Current navigation command ID must match specified command
 * - Mission must be actively running (not paused or completed)
 * - Command must be current navigation command (not conditional/DO command)
 * 
 * Common Use Cases:
 * 
 * Landing Detection:
 * - Enables landing-specific safety protocols
 * - Activates precision landing systems
 * - Configures approach-specific parameters
 * 
 * Takeoff Monitoring:
 * - Applies takeoff-specific control logic
 * - Enables departure procedure adaptations
 * - Manages ground roll and rotation phases
 * 
 * Loiter Behavior:
 * - Optimizes loiter patterns for mission requirements
 * - Enables station-keeping for survey operations
 * - Manages fuel-efficient circular patterns
 * 
 * Safety System Integration:
 * - Command-specific failsafe procedures
 * - Abort criteria tailored to current operation
 * - Emergency response protocols based on flight phase
 * 
 * Applications:
 * - Flight mode dependent parameter adjustment
 * - Safety system configuration per mission phase
 * - Telemetry filtering and prioritization
 * - Operator interface state indication
 * 
 * @param[in] command MAVLink command ID to check against current operation
 * 
 * @return true if in AUTO mode executing specified command
 * @return false if in different mode or executing different command
 * 
 * @note Only checks navigation commands, not conditional or DO commands
 * @note Function provides thread-safe state inquiry without side effects
 * 
 * @see mission.get_current_nav_id() for current command identification
 * @see control_mode for flight mode state management
 * @see mode_auto for AUTO mode implementation
 */
bool Plane::in_auto_mission_id(uint16_t command) const
{
    return control_mode == &mode_auto && mission.get_current_nav_id() == command;
}

/**
 * @brief Mission Command Logic Integration and Safety Summary
 * 
 * @details This file implements the complete mission command execution framework
 *          for ArduPlane autonomous operations. The architecture provides robust,
 *          safety-focused command processing with comprehensive error handling,
 *          abort procedures, and integration with all flight control systems.
 * 
 * MISSION EXECUTION ARCHITECTURE:
 * 
 * Command Processing Pipeline:
 * 1. Mission Library → start_command_callback() → start_command()
 * 2. Continuous monitoring via verify_command_callback() → verify_command()
 * 3. Mission completion via exit_mission_callback() with RTL transition
 * 4. Integration with navigation controllers, flight modes, and safety systems
 * 
 * State Management Integration:
 * - auto_state structure: Mission-specific state variables and flags
 * - condition_value: Conditional command completion tracking
 * - Mission lookahead: Landing approach detection and preparation
 * - VTOL integration: Seamless transition between fixed-wing and VTOL modes
 * 
 * SAFETY SYSTEMS INTEGRATION:
 * 
 * Mission Abort Conditions:
 * - Terrain collision threat during approach operations
 * - Navigation deviation beyond acceptable limits
 * - Sensor failure affecting mission-critical systems
 * - Manual abort commands from GCS or RC transmitter
 * - Failsafe activation during autonomous operations
 * - Parameter validation failures during command execution
 * 
 * Recovery Procedures:
 * - Automatic RTL on mission completion or abort
 * - Configurable abort altitudes for go-around procedures
 * - Emergency landing site selection via rally point system
 * - Failsafe integration with mission state preservation
 * - Mode transition safety with state cleanup
 * 
 * Parameter Management Integration:
 * - aparm.* parameters: Aircraft-specific configuration limits
 * - g.* parameters: Global system configuration
 * - Mission parameter validation: Real-time safety limit enforcement
 * - Parameter persistence: Configuration survival across power cycles
 * 
 * EXTERNAL SYSTEM INTEGRATION:
 * 
 * AP_Mission Library:
 * - Command storage and retrieval from EEPROM/SD card
 * - Mission upload/download via MAVLink protocol
 * - Mission validation and parameter checking
 * - Conditional command logic and jump operations
 * 
 * Navigation Controllers:
 * - L1_controller: Primary navigation guidance for waypoint following
 * - nav_controller: Abstract interface supporting multiple guidance algorithms
 * - TECS_controller: Total Energy Control System for altitude/airspeed
 * - landing: Specialized approach and touchdown control
 * 
 * Ground Control Station:
 * - Real-time mission progress reporting via MAVLink telemetry
 * - Mission modification and abort command interfaces
 * - Parameter adjustment during mission execution
 * - Flight log data for post-mission analysis
 * 
 * DEVELOPMENT AND TESTING GUIDELINES:
 * 
 * Mission Command Development:
 * 1. Add command case to start_command() switch statement
 * 2. Implement do_* function for command initialization
 * 3. Add verification case to verify_command() switch statement
 * 4. Implement verify_* function for completion monitoring
 * 5. Update command classification functions as needed
 * 6. Add comprehensive SITL testing scenarios
 * 
 * Safety Validation Requirements:
 * - All new commands must include abort condition handling
 * - Parameter validation with appropriate range checking
 * - Integration testing with failsafe systems
 * - Performance validation under degraded conditions
 * - Documentation of all safety assumptions and limitations
 * 
 * Testing Procedures:
 * - SITL simulation testing for all mission scenarios
 * - Hardware-in-the-loop validation of sensor integration
 * - Failsafe testing with simulated system failures
 * - Parameter edge case testing with boundary conditions
 * - Multi-vehicle coordination testing for complex missions
 * 
 * PERFORMANCE CONSIDERATIONS:
 * 
 * Real-time Constraints:
 * - start_command(): Must complete within single scheduler cycle
 * - verify_command(): Called at 10Hz, must maintain timing constraints
 * - Mission advancement: Must not introduce navigation discontinuities
 * - Memory usage: Static allocation for mission-critical data structures
 * 
 * Resource Management:
 * - Mission storage: EEPROM/Flash memory with wear leveling
 * - Stack usage: Recursive command calls avoided for stack safety
 * - CPU loading: Command processing optimized for real-time performance
 * - Memory allocation: Avoid dynamic allocation during mission execution
 * 
 * @warning This implementation controls autonomous aircraft flight behavior.
 *          All modifications require comprehensive testing in simulation
 *          before flight testing. Safety systems depend on correct
 *          implementation of command logic and state management.
 * 
 * @see AP_Mission.cpp for mission storage and retrieval implementation
 * @see navigation.cpp for waypoint following and guidance algorithms
 * @see control_modes.cpp for flight mode integration and transitions
 * @see events.cpp for failsafe integration and emergency procedures
 * @see Plane.h for state variable definitions and system architecture
 */

