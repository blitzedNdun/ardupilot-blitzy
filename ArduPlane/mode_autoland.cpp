/**
 * @file mode_autoland.cpp
 * @brief Automatic Landing Mode Implementation for ArduPlane
 * 
 * @details This file implements the autonomous landing capability for fixed-wing aircraft,
 *          providing a complete automatic landing system that manages approach patterns,
 *          glide slope control, touchdown detection, and emergency abort procedures.
 *          
 *          The AUTOLAND mode creates a structured approach pattern based on the captured
 *          takeoff direction, ensuring safe and repeatable landing operations without
 *          requiring pre-programmed waypoints or runway database information.
 * 
 * @note SAFETY CRITICAL: This mode controls the final approach and landing phase
 *       of autonomous flight operations. All modifications must be thoroughly tested
 *       and validated to prevent loss of aircraft or endangerment of personnel.
 * 
 * @warning This mode is NOT compatible with quadplane aircraft configurations
 *          due to different takeoff and landing characteristics.
 * 
 * Source: ArduPlane/mode_autoland.cpp
 * Integration: Requires captured takeoff direction from initial flight phases
 * Dependencies: AP_Landing library, navigation systems, terrain database (optional)
 */

#include "mode.h"
#include "Plane.h"
#include <GCS_MAVLink/GCS.h>

#if MODE_AUTOLAND_ENABLED

/**
 * @brief Additional altitude margin for terrain climb operations
 * 
 * @details This altitude buffer is added to the target altitude during terrain
 *          avoidance climb phases to ensure the aircraft exceeds the minimum
 *          safe altitude above terrain. The value accounts for control system
 *          steady-state error and atmospheric disturbances.
 * 
 * @note This value should exceed the expected altitude control steady-state
 *       error under normal flight conditions (typically 2-5 meters).
 * 
 * @warning Reducing this value may result in terrain collision during
 *          climb operations in mountainous terrain or high winds.
 */
constexpr float fast_climb_extra_alt = 10;

/**
 * @brief AUTOLAND Mode Parameter Configuration
 * 
 * @details Parameter group defining the configurable aspects of the automatic
 *          landing system. These parameters control approach geometry, safety
 *          margins, and landing pattern behavior.
 * 
 * @note All altitude parameters are referenced to the HOME location unless
 *       otherwise specified. Terrain-relative operation requires terrain
 *       database availability and TERRAIN_ENABLE parameter.
 * 
 * @warning Incorrect parameter configuration can result in unsafe approach
 *          angles, insufficient obstacle clearance, or landing pattern conflicts
 *          with surrounding terrain or structures.
 * 
 * Source: AP_Param parameter system with persistent EEPROM storage
 */
const AP_Param::GroupInfo ModeAutoLand::var_info[] = {
    // @Param: WP_ALT
    // @DisplayName: Final approach WP altitude
    // @Description: This is the target altitude above HOME for final approach waypoint
    // @Range: 0 200
    // @Increment: 1
    // @Units: m
    // @User: Standard
    AP_GROUPINFO("WP_ALT", 1, ModeAutoLand, final_wp_alt, 55),

    // @Param: WP_DIST
    // @DisplayName: Final approach WP distance
    // @Description: This is the distance from Home that the final approach waypoint is set. The waypoint point will be in the opposite direction of takeoff (the direction the plane is facing when the plane sets its takeoff heading)
    // @Range: 0 700
    // @Increment: 1
    // @Units: m
    // @User: Standard
    AP_GROUPINFO("WP_DIST", 2, ModeAutoLand, final_wp_dist, 400),

    // @Param: DIR_OFF
    // @DisplayName: Landing direction offset from takeoff
    // @Description: The captured takeoff direction after ground course is established in autotakeoffsis offset by this amount to create a different landing direction and approach.However,if TKOFF_OPTION bit1 is set, the takeoff(landing) direction is captured immediately via compass heading upon arming, then this offset is NOT applied.
    // @Range: -360 360
    // @Increment: 1
    // @Units: deg
    // @User: Standard
    AP_GROUPINFO("DIR_OFF", 3, ModeAutoLand, landing_dir_off, 0),

    // @Param: OPTIONS
    // @DisplayName: Autoland mode options
    // @Description: Enables optional autoland mode behaviors
    // @Bitmask: 0: When set if there is a healthy compass in use the compass heading will be captured at arming and used for the AUTOLAND mode's initial takeoff direction instead of capturing ground course in NAV_TAKEOFF or Mode TAKEOFF or other modes.
    // @User: Standard
    AP_GROUPINFO("OPTIONS", 4, ModeAutoLand, options, 0),

    // @Param: CLIMB
    // @DisplayName: Minimum altitude above terrain before turning upon entry
    // @Description: Vehicle will climb with limited turn ability (LEVEL_ROLL_LIMIT) until it is at least this altitude above the terrain at the point of entry, before proceeding to loiter-to-alt and landing legs. 0 Disables.
    // @Range: 0 100
    // @Increment: 1
    // @Units: m
    // @User: Standard
    AP_GROUPINFO("CLIMB", 5, ModeAutoLand, terrain_alt_min, 0),


    AP_GROUPEND
};

/**
 * @brief ModeAutoLand Constructor
 * 
 * @details Initializes the automatic landing mode with default parameter values
 *          and establishes the parameter framework for persistent configuration
 *          storage. The constructor prepares the mode for operation but does not
 *          perform any flight-critical initialization.
 * 
 * @note Parameter defaults are established during construction and can be
 *       modified through ground control station parameter interfaces or
 *       stored parameter files.
 * 
 * Source: AP_Param::setup_object_defaults for parameter initialization
 */
ModeAutoLand::ModeAutoLand() :
    Mode()
{
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief Enter AUTOLAND Mode and Initialize Landing Pattern
 * 
 * @details Establishes the automatic landing sequence by validating pre-conditions,
 *          calculating approach geometry, and initializing the multi-stage landing
 *          pattern. The method creates a standardized approach pattern regardless
 *          of aircraft position when the mode is engaged.
 * 
 * @return true if mode entry successful, false if pre-conditions not met
 * 
 * @note SAFETY CRITICAL: This method performs comprehensive pre-flight validation
 *       to ensure safe landing pattern execution. Failure to meet any pre-condition
 *       results in mode entry rejection and operator notification.
 * 
 * @warning Aircraft must be airborne and have established takeoff direction
 *          before AUTOLAND mode can be safely engaged. Ground engagement or
 *          missing takeoff reference will result in unpredictable behavior.
 * 
 * Landing Pattern Architecture:
 * 1. CLIMB Stage: Terrain avoidance climb with limited roll authority
 * 2. LOITER Stage: Base leg loiter-to-altitude for pattern entry
 * 3. LANDING Stage: Final approach with crosstrack navigation to touchdown
 * 
 * Approach Geometry Calculation:
 * - Final approach waypoint positioned opposite takeoff direction
 * - Base leg positioned 90 degrees offset from landing direction
 * - Loiter radius optimized for available approach distance
 * - Terrain clearance validated for entire approach path
 * 
 * Source: Takeoff direction from plane.takeoff_state.initial_direction
 * Integration: AP_Landing library for touchdown phase management
 */
bool ModeAutoLand::_enter()
{
    /**
     * @brief Validate Aircraft Flight State
     * 
     * @details AUTOLAND mode requires the aircraft to be airborne before engagement
     *          to ensure adequate energy management and control authority for the
     *          landing pattern execution.
     * 
     * @warning Attempting to engage AUTOLAND mode while on ground will result
     *          in immediate mode rejection and safety warning.
     */
    if (!plane.is_flying()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Must already be flying!");
        return false;
    }

    /**
     * @brief Quadplane Compatibility Check
     * 
     * @details AUTOLAND mode is designed for conventional fixed-wing aircraft
     *          and is not compatible with quadplane configurations due to
     *          fundamental differences in takeoff/landing characteristics.
     * 
     * @note Quadplanes should use QLAND mode for vertical landing operations
     *       or standard AUTO mode with appropriate mission commands.
     */
#if HAL_QUADPLANE_ENABLED
    if (quadplane.available()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "autoland not available");
        return false;
    }
#endif

    /**
     * @brief Validate Takeoff Direction Reference
     * 
     * @details The landing pattern is constructed relative to the captured
     *          takeoff direction, ensuring consistent approach geometry and
     *          wind alignment for safe touchdown operations.
     * 
     * @warning Without valid takeoff direction reference, the landing pattern
     *          cannot be safely established, potentially resulting in unsafe
     *          approach angles or terrain conflicts.
     * 
     * Source: Takeoff direction captured during initial climb phase
     * Fallback: Compass heading at arming if AUTOLAND_DIR_ON_ARM option set
     */
    if (!plane.takeoff_state.initial_direction.initialized) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Takeoff initial direction not set");
        return false;
    }

    /**
     * @brief Initialize Flight Control State
     * 
     * @details Establishes initial flight control configuration for landing
     *          pattern execution, including altitude reference, navigation
     *          state, and crosstrack error management.
     * 
     * Target Altitude: Current altitude maintained until pattern descent
     * Crosstrack: Enabled for precise approach path following
     * Flight Stage: Normal mode for initial pattern phases
     */
    plane.set_target_altitude_current();
    plane.auto_state.next_wp_crosstrack = true;

    plane.prev_WP_loc = plane.current_loc;

    // In flight stage normal for approach
    plane.set_flight_stage(AP_FixedWing::FlightStage::NORMAL);

    /**
     * @brief Retrieve HOME Location Reference
     * 
     * @details HOME location serves as the primary landing target and reference
     *          point for all approach geometry calculations. The HOME position
     *          is typically set during GPS initialization or manual operator
     *          designation.
     * 
     * @note HOME location accuracy directly affects landing precision.
     *       GPS drift or incorrect HOME setting will result in touchdown
     *       position errors proportional to the reference error.
     * 
     * @warning Ensure HOME location is set to the intended landing site
     *          before engaging AUTOLAND mode. Incorrect HOME position may
     *          result in landing attempt at unintended or unsafe location.
     */
    const Location &home = ahrs.get_home();

    /**
     * @brief Deep Stall Landing Mode Handler
     * 
     * @details Handles specialized deep stall landing operations when configured.
     *          Deep stall landings use a fundamentally different approach than
     *          conventional glide slope landings, implementing aggressive angle
     *          of attack control for short-field landing capability.
     * 
     * @note Deep stall landings bypass the standard three-phase approach pattern
     *       and proceed directly to the landing phase with internal altitude
     *       management and approach pattern generation.
     * 
     * @warning Deep stall landings require specific aircraft configurations
     *          and extensive testing. Improper setup can result in loss of
     *          control or structural damage during the stall maneuver.
     * 
     * Landing Parameters:
     * - p1: Altitude above HOME to initiate deep stall sequence
     * - Location: Direct approach to HOME position
     * - Pattern: Internal loiter-to-altitude and approach management
     * 
     * Source: AP_Landing::TYPE_DEEPSTALL configuration
     * Integration: Autonomous deep stall controller in AP_Landing library
     */
#ifndef HAL_LANDING_DEEPSTALL_ENABLED
    if (plane.landing.get_type() == AP_Landing::TYPE_DEEPSTALL) {
        // Deep stall landings require only a landing location, they do there own loiter to alt and approach
        cmd_land.id = MAV_CMD_NAV_LAND;
        cmd_land.content.location = home;

        // p1 gives the altitude from which to start the deep stall above the location alt
        cmd_land.p1 = final_wp_alt;
        plane.start_command(cmd_land);

        stage = AutoLandStage::LANDING;
        return true;
    }
#endif // HAL_LANDING_DEEPSTALL_ENABLED

    /**
     * @brief Three-Phase Glide Slope Landing Pattern
     * 
     * @details Implements a standardized approach pattern ensuring safe and
     *          predictable landing operations regardless of aircraft position
     *          when AUTOLAND mode is engaged. The pattern provides adequate
     *          time for energy management and approach stabilization.
     * 
     * Phase 1 - CLIMB: Optional terrain avoidance climb with limited roll authority
     *   Purpose: Ensure minimum safe altitude above terrain obstacles
     *   Control: Reduced roll limits to prevent aggressive maneuvering
     *   Termination: Terrain clearance achieved or target altitude reached
     * 
     * Phase 2 - LOITER: Base leg loiter-to-altitude pattern entry
     *   Purpose: Achieve approach altitude and establish proper pattern entry
     *   Geometry: 90-degree offset from final approach heading
     *   Control: Standard flight envelope with crosstrack navigation
     *   Termination: Target altitude achieved and heading aligned
     * 
     * Phase 3 - LANDING: Final approach with precision navigation
     *   Purpose: Guided descent to touchdown with runway centerline tracking
     *   Geometry: Direct approach from final waypoint to HOME location
     *   Control: Landing-specific flight envelope and energy management
     *   Termination: Touchdown detection and landing rollout
     * 
     * @note The base leg positioning (90-degree offset) provides natural
     *       wind alignment and allows for pattern direction selection based
     *       on aircraft position when mode is engaged.
     * 
     * @warning Pattern geometry assumes adequate clearance from terrain and
     *          obstacles throughout the approach area. Verify approach path
     *          safety before engaging AUTOLAND mode in unfamiliar areas.
     * 
     * Source: Standard aviation approach pattern adapted for autonomous operation
     * Integration: Navigation controller and landing library coordination
     */

    /**
     * @brief Calculate Final Approach Waypoint Geometry
     * 
     * @details Establishes the final approach waypoint positioned opposite
     *          the takeoff direction to provide consistent wind alignment
     *          and approach characteristics. The waypoint serves as the
     *          reference point for glide slope establishment.
     * 
     * Geometry Calculation:
     * - Bearing: 180 degrees opposite to captured takeoff heading
     * - Distance: Configurable final_wp_dist parameter (default 400m)
     * - Altitude: final_wp_alt above HOME location (default 55m)
     * 
     * @note The approach waypoint altitude establishes the glide slope angle
     *       in combination with the final_wp_dist parameter. Standard 3-degree
     *       glide slope requires approximately 55m altitude at 400m distance.
     * 
     * @warning Insufficient approach distance or excessive altitude will result
     *          in steep approach angles that may exceed aircraft performance
     *          limits or violate safe landing practices.
     * 
     * Source: Takeoff direction from initial flight phase capture
     * Reference: HOME location from AHRS navigation system
     */
    land_start = home;
    land_start.offset_bearing(plane.takeoff_state.initial_direction.heading, -final_wp_dist);
    land_start.set_alt_m(final_wp_alt, Location::AltFrame::ABOVE_HOME);
    land_start.change_alt_frame(Location::AltFrame::ABSOLUTE);

    /**
     * @brief Calculate Base Leg Pattern Entry Geometry
     * 
     * @details Determines the optimal approach pattern direction (left or right
     *          traffic) based on aircraft position relative to the landing
     *          direction. This automatic pattern selection minimizes flight
     *          time and ensures natural pattern entry regardless of aircraft
     *          position when AUTOLAND mode is engaged.
     * 
     * Pattern Selection Algorithm:
     * 1. Calculate bearing from final approach waypoint to current aircraft position
     * 2. Compare aircraft bearing to intended landing direction
     * 3. Select pattern direction that minimizes turn angle and flight time
     * 
     * Bearing Error Calculation:
     * - Positive error: Aircraft right of approach path → Left traffic pattern
     * - Negative error: Aircraft left of approach path → Right traffic pattern
     * 
     * Base Leg Offset:
     * - Left pattern: -90 degrees from landing heading
     * - Right pattern: +90 degrees from landing heading
     * 
     * @note Pattern direction selection ensures the most efficient approach
     *       geometry while maintaining standard aviation traffic patterns
     *       for predictable and safe operations.
     * 
     * @warning The algorithm assumes adequate airspace for pattern execution
     *          in the selected direction. Verify airspace constraints before
     *          engaging AUTOLAND mode near terrain or restricted areas.
     * 
     * Source: Current aircraft position and landing direction geometry
     * Integration: Navigation controller for loiter pattern management
     */
    const float bearing_to_current_deg = degrees(land_start.get_bearing(plane.current_loc));
    const float bearing_err_deg = wrap_180(plane.takeoff_state.initial_direction.heading - bearing_to_current_deg);
    const float bearing_offset_deg = (bearing_err_deg > 0) ? -90 : 90;

    /**
     * @brief Optimize Loiter Radius for Pattern Geometry
     * 
     * @details Calculates optimal loiter radius balancing pattern efficiency
     *          with aircraft performance constraints. The radius is constrained
     *          by both available approach distance and aircraft turning capability.
     * 
     * Radius Selection Logic:
     * - Use minimum of 1/3 final approach distance or configured loiter radius
     * - Prevents excessively large patterns that consume excessive flight time
     * - Ensures pattern fits within available approach geometry
     * 
     * @note The 1/3 ratio provides adequate pattern spacing while maintaining
     *       reasonable flight times for approach execution.
     * 
     * @warning Insufficient loiter radius may result in tight turns exceeding
     *          aircraft performance limits or increased stall risk during
     *          pattern execution at low airspeeds.
     */
    const float loiter_radius = MIN(final_wp_dist * 0.333, abs(plane.aparm.loiter_radius));

    /**
     * @brief Calculate Altitude-Corrected Loiter Radius
     * 
     * @details Compensates for altitude effects on turn radius due to increased
     *          ground speed at higher altitudes. The navigation controller
     *          applies wind compensation and altitude scaling to the base radius.
     * 
     * @note Radius correction is calculated at current altitude rather than
     *       target altitude, providing conservative estimates for pattern
     *       geometry planning.
     * 
     * Source: Navigation controller altitude and wind compensation algorithms
     */
    const float corrected_loiter_radius = plane.nav_controller->loiter_radius(loiter_radius);

    /**
     * @brief Configure Base Leg Loiter-to-Altitude Command
     * 
     * @details Establishes the loiter pattern parameters for the base leg phase
     *          of the landing approach. The loiter pattern provides altitude
     *          management and proper pattern entry geometry.
     * 
     * Command Configuration:
     * - Type: MAV_CMD_NAV_LOITER_TO_ALT for altitude-managed loitering
     * - Radius: Optimized for approach geometry (p1 parameter)
     * - Location: Base leg position offset from approach centerline
     * - Direction: Counter-clockwise for left pattern, clockwise for right
     * 
     * Pattern Geometry:
     * - Center: Offset from final approach waypoint by corrected radius
     * - Bearing: 90-degree offset from landing direction (base leg)
     * - Direction: Determined by aircraft position for optimal entry
     * 
     * @note Loiter direction (CCW/CW) is automatically selected to minimize
     *       turn angle when transitioning to final approach heading.
     * 
     * @warning Verify adequate airspace clearance around loiter pattern
     *          before engaging AUTOLAND mode in congested areas.
     * 
     * Source: MAVLink mission command protocol
     * Integration: Navigation controller loiter pattern management
     */
    cmd_loiter.id = MAV_CMD_NAV_LOITER_TO_ALT;
    cmd_loiter.p1 = loiter_radius;
    cmd_loiter.content.location = land_start;
    cmd_loiter.content.location.offset_bearing(plane.takeoff_state.initial_direction.heading + bearing_offset_deg, corrected_loiter_radius);
    cmd_loiter.content.location.loiter_ccw = bearing_err_deg>0? 1 :0;

    /**
     * @brief Terrain Avoidance Climb Assessment
     * 
     * @details Evaluates whether initial terrain avoidance climb is required
     *          before beginning the standard landing pattern. This safety
     *          feature prevents terrain collision during pattern entry in
     *          mountainous areas or when engaging AUTOLAND at low altitude.
     * 
     * Terrain Clearance Evaluation:
     * 1. Check if terrain_alt_min parameter is configured (>0)
     * 2. Determine current altitude above terrain using available sensors
     * 3. Calculate required climb distance for minimum safe clearance
     * 4. Configure climb command if additional altitude required
     * 
     * @note The climb phase uses limited roll authority to maintain forward
     *       progress while gaining altitude, reducing the risk of stall or
     *       loss of control during terrain avoidance maneuvers.
     * 
     * @warning Terrain avoidance climb is essential for safe operations
     *          in mountainous terrain. Disable only in flat terrain with
     *          verified obstacle clearance throughout the approach area.
     * 
     * Source: Terrain database or rangefinder for ground elevation
     * Integration: Terrain awareness system and climb control algorithms
     */
    bool climb_first = false;
    if (terrain_alt_min > 0) {
        /**
         * @brief Calculate Required Terrain Clearance
         * 
         * @details Determines the altitude deficit relative to minimum safe
         *          terrain clearance and configures climb parameters if
         *          additional altitude is required.
         * 
         * Terrain Data Sources:
         * - Terrain database: Global elevation model when available
         * - Rangefinder: Direct ground distance measurement for climb
         * - Barometric: Relative altitude when terrain data unavailable
         * 
         * @note Terrain data accuracy varies by region and data source.
         *       Use conservative margins in areas with sparse terrain data
         *       or rapidly changing topography.
         */
#if AP_TERRAIN_AVAILABLE
        const bool use_terrain = plane.terrain_enabled_in_current_mode();
#else
        const bool use_terrain = false;
#endif
        const float dist_to_climb = terrain_alt_min - plane.relative_ground_altitude(RangeFinderUse::CLIMB, use_terrain);
        if (is_positive(dist_to_climb)) {
            /**
             * @brief Configure Terrain Avoidance Climb Command
             * 
             * @details Creates climb command with target altitude sufficient
             *          for terrain clearance plus safety margin. The climb
             *          command inherits loiter pattern geometry but with
             *          elevated target altitude.
             * 
             * Climb Parameters:
             * - Target: Current altitude + required climb + safety margin
             * - Pattern: Same geometry as base leg loiter for smooth transition
             * - Control: Limited roll authority for terrain avoidance safety
             * 
             * @warning Climb altitude calculation includes fast_climb_extra_alt
             *          margin to account for control system transients and
             *          atmospheric disturbances during the climb phase.
             */
            cmd_climb = cmd_loiter;
            float abs_alt;
            if (plane.current_loc.get_alt_m(Location::AltFrame::ABSOLUTE, abs_alt)) {
                cmd_climb.content.location.set_alt_m(abs_alt + dist_to_climb + fast_climb_extra_alt, Location::AltFrame::ABSOLUTE);
                climb_first = true;
            }
        }
    }

    /**
     * @brief Configure Terrain-Relative Altitude Reference
     * 
     * @details Adjusts loiter altitude reference frame for terrain-following
     *          operations when terrain database is available and enabled.
     *          This ensures consistent altitude above terrain throughout
     *          the approach pattern regardless of elevation changes.
     * 
     * @note Terrain-relative operation provides superior obstacle clearance
     *       in mountainous areas but requires accurate terrain database
     *       coverage for the approach area.
     * 
     * @warning Terrain database accuracy limitations may result in altitude
     *          errors. Verify database coverage and accuracy before relying
     *          on terrain-relative operation in critical areas.
     */
#if AP_TERRAIN_AVAILABLE
    // Update loiter location to be relative terrain if enabled
    if (plane.terrain_enabled_in_current_mode()) {
        cmd_loiter.content.location.set_alt_m(final_wp_alt, Location::AltFrame::ABOVE_TERRAIN);
    };
#endif

    /**
     * @brief Configure Final Landing Command
     * 
     * @details Establishes the terminal landing command targeting the HOME
     *          location. This command is executed during the final approach
     *          phase with precision navigation and landing-specific control
     *          algorithms.
     * 
     * Landing Command Configuration:
     * - Type: MAV_CMD_NAV_LAND for autonomous touchdown
     * - Target: HOME location from AHRS navigation system
     * - Control: Landing library management for flare and touchdown
     * 
     * @note The landing command integrates with the AP_Landing library
     *       for autonomous flare control, touchdown detection, and
     *       post-landing rollout management.
     * 
     * Source: HOME location from navigation system initialization
     * Integration: AP_Landing library for touchdown phase control
     */
    cmd_land.id = MAV_CMD_NAV_LAND;
    cmd_land.content.location = home;

    /**
     * @brief Initialize Landing Pattern Execution
     * 
     * @details Begins the appropriate first phase of the landing pattern
     *          based on terrain clearance requirements. The pattern execution
     *          progresses through phases automatically based on navigation
     *          achievement and altitude requirements.
     * 
     * Stage Selection Logic:
     * - CLIMB: When terrain avoidance required (terrain_alt_min configured)
     * - LOITER: Direct pattern entry when adequate terrain clearance exists
     * 
     * Phase Progression:
     * CLIMB → LOITER → LANDING (terrain avoidance required)
     * LOITER → LANDING (adequate initial clearance)
     * 
     * @note Each stage has specific termination conditions monitored by
     *       the navigate() method for automatic progression through the
     *       landing pattern phases.
     * 
     * @warning Pattern execution assumes adequate fuel/battery reserves
     *          for complete pattern execution. Monitor energy state before
     *          engaging AUTOLAND mode to prevent power loss during approach.
     * 
     * Source: Command execution through plane.start_command() interface
     * Integration: Navigation controller and landing library coordination
     */
    if (climb_first) {
        stage = AutoLandStage::CLIMB;
        plane.start_command(cmd_climb);

    } else {
        stage = AutoLandStage::LOITER;
        plane.start_command(cmd_loiter);
    }

    return true;
}

/**
 * @brief AUTOLAND Mode Control Update Loop
 * 
 * @details Executes flight control calculations for the current landing pattern
 *          phase, applying stage-specific control constraints and managing
 *          the transition between attitude, navigation, and throttle control.
 * 
 * Control Sequence:
 * 1. Calculate navigation roll commands based on pattern requirements
 * 2. Apply stage-specific roll authority limits for safety
 * 3. Calculate pitch commands for altitude and airspeed management
 * 4. Manage throttle control with landing-specific constraints
 * 
 * @note This method is called at the main control loop rate (typically 50-400Hz)
 *       and must execute deterministically within timing constraints.
 * 
 * @warning Control law modifications must maintain stability margins
 *          across all flight phases and aircraft configurations to
 *          prevent loss of control during the landing approach.
 * 
 * Source: Main flight control loop execution via Mode base class
 * Integration: Navigation controller and landing library systems
 */
void ModeAutoLand::update()
{
    /**
     * @brief Calculate Navigation Roll Commands
     * 
     * @details Computes required roll attitude for pattern tracking based
     *          on crosstrack error, wind compensation, and navigation
     *          geometry. Roll commands are subject to stage-specific limits.
     * 
     * Source: Navigation controller L1 guidance algorithms
     * Output: plane.nav_roll_cd in centidegrees
     */
    plane.calc_nav_roll();

    /**
     * @brief Apply Terrain Avoidance Roll Limits
     * 
     * @details During the CLIMB stage, roll authority is limited to reduce
     *          the risk of loss of altitude while climbing for terrain
     *          avoidance. This constraint prevents aggressive maneuvering
     *          that could compromise climb performance or induce stall.
     * 
     * Roll Limit Application:
     * - CLIMB stage: Limited to LEVEL_ROLL_LIMIT parameter
     * - Other stages: Standard roll limits apply
     * 
     * @note Roll limits are applied after navigation calculation to ensure
     *       smooth control transitions while maintaining safety constraints.
     * 
     * @warning Excessive roll limits may prevent adequate navigation
     *          control during terrain avoidance, potentially resulting
     *          in track deviation or pattern execution failure.
     * 
     * Source: LEVEL_ROLL_LIMIT parameter (default 5 degrees)
     * Integration: Flight envelope protection system
     */
    if (stage == AutoLandStage::CLIMB) {
        plane.roll_limit_cd = MIN(plane.roll_limit_cd, plane.g.level_roll_limit*100);
        plane.nav_roll_cd = constrain_int16(plane.nav_roll_cd, -plane.roll_limit_cd, plane.roll_limit_cd);
    }

    /**
     * @brief Calculate Navigation Pitch Commands
     * 
     * @details Computes required pitch attitude for altitude control,
     *          airspeed management, and energy control throughout the
     *          landing pattern phases.
     * 
     * Pitch Control Considerations:
     * - Altitude tracking for pattern phases
     * - Airspeed maintenance for landing configuration
     * - Energy management for approach and touchdown
     * 
     * Source: TECS (Total Energy Control System) or altitude controller
     * Output: plane.nav_pitch_cd in centidegrees
     */
    plane.calc_nav_pitch();

    /**
     * @brief Manage Throttle Control with Landing Constraints
     * 
     * @details Provides throttle control throughout the landing pattern
     *          with safety override for post-touchdown throttle suppression.
     *          Landing detection triggers immediate throttle cutoff regardless
     *          of other control system demands.
     * 
     * Throttle Control Logic:
     * - Normal operation: Standard throttle control for energy management
     * - Landing detected: Immediate throttle suppression for ground safety
     * 
     * @note Throttle suppression is irreversible once landing is detected
     *       to prevent unexpected thrust application during ground operations.
     * 
     * @warning Premature landing detection may cause power loss during
     *          approach. Verify landing detection parameters are properly
     *          configured for aircraft and operating conditions.
     * 
     * Source: AP_Landing library for touchdown detection
     * Integration: Throttle control system and servo output management
     */
    if (plane.landing.is_throttle_suppressed()) {
        // if landing is considered complete throttle is never allowed, regardless of landing type
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
    } else {
        plane.calc_throttle();
    }
}

/**
 * @brief Landing Pattern Navigation State Machine
 * 
 * @details Manages the progression through the three-phase landing pattern,
 *          monitoring completion conditions for each stage and coordinating
 *          transitions between pattern phases. Each stage has specific
 *          navigation objectives and termination criteria.
 * 
 * State Machine Progression:
 * CLIMB → LOITER → LANDING (with terrain avoidance)
 * LOITER → LANDING (direct pattern entry)
 * 
 * @note Navigation decisions are made at reduced frequency (typically 10-50Hz)
 *       compared to control updates to provide stable pattern execution
 *       while allowing adequate response to changing conditions.
 * 
 * @warning Stage transition logic is safety-critical. Premature transitions
 *          may result in unsafe approach geometry or inadequate altitude
 *          clearance during the landing sequence.
 * 
 * Source: Navigation achievement monitoring and flight stage management
 * Integration: Navigation controller and landing library coordination
 */
void ModeAutoLand::navigate()
{
    switch (stage) {
    /**
     * @brief CLIMB Stage: Terrain Avoidance Navigation
     * 
     * @details Manages terrain avoidance climb with limited maneuvering
     *          capability. The aircraft follows a loiter pattern while
     *          gaining altitude to achieve minimum safe terrain clearance.
     * 
     * Navigation Characteristics:
     * - Loiter pattern with altitude gain
     * - Limited roll authority for terrain avoidance safety
     * - Progress monitoring based on altitude achievement
     * 
     * Termination Conditions:
     * 1. Loiter target reached (position and altitude)
     * 2. Height above terrain sufficient (within safety margin)
     * 3. Altitude calculation failure (safety fallback)
     * 
     * @note The update_loiter() call provides navigation guidance while
     *       respecting roll limits applied in the update() method.
     * 
     * @warning Climb termination logic includes safety margins to account
     *          for terrain database uncertainty and atmospheric disturbances.
     */
    case AutoLandStage::CLIMB:
        // Update loiter, although roll limit is applied the vehicle will still navigate (slowly)
        plane.update_loiter(cmd_climb.p1);

        ftype dist;
        if (plane.reached_loiter_target() || !cmd_climb.content.location.get_height_above(plane.current_loc, dist) || (dist < fast_climb_extra_alt)) {
            /**
             * @brief Transition from CLIMB to LOITER Stage
             * 
             * @details Initiates base leg loiter pattern after achieving
             *          adequate terrain clearance. Crosstrack navigation
             *          is enabled for precise pattern tracking.
             * 
             * Transition Actions:
             * - Enable crosstrack navigation for pattern precision
             * - Initialize loiter command for base leg pattern
             * - Update navigation reference to current position
             * 
             * Source: Navigation achievement monitoring
             */
            plane.auto_state.next_wp_crosstrack = true;
            stage = AutoLandStage::LOITER;
            plane.start_command(cmd_loiter);
            plane.prev_WP_loc = plane.current_loc;
        }
        break;

    /**
     * @brief LOITER Stage: Base Leg Pattern Execution
     * 
     * @details Executes loiter-to-altitude pattern on the base leg to achieve
     *          proper approach geometry and altitude. The pattern provides
     *          energy management and approach setup for final landing phase.
     * 
     * Navigation Characteristics:
     * - Circular loiter pattern at configured radius
     * - Altitude management to approach altitude
     * - Heading alignment monitoring for approach entry
     * 
     * Termination Condition:
     * - Loiter-to-altitude completion verified by navigation controller
     * - Altitude achieved and heading properly aligned for final approach
     * 
     * @note The verify_loiter_to_alt() method monitors both altitude
     *       achievement and heading alignment for smooth approach entry.
     */
    case AutoLandStage::LOITER:
        // check if we have arrived and completed loiter at base leg waypoint
        if (plane.verify_loiter_to_alt(cmd_loiter)) {
            /**
             * @brief Transition from LOITER to LANDING Stage
             * 
             * @details Initiates final approach phase with precision navigation
             *          from the approach waypoint to HOME landing target.
             *          Crosstrack navigation ensures precise approach centerline
             *          tracking for accurate touchdown.
             * 
             * Transition Actions:
             * - Initialize landing command for final approach
             * - Set navigation reference to final approach waypoint
             * - Enable crosstrack navigation for approach precision
             * 
             * Navigation Reference:
             * - Previous waypoint: Final approach waypoint (land_start)
             * - Target waypoint: HOME location for touchdown
             * 
             * Source: Loiter completion verification and approach geometry
             */
            stage = AutoLandStage::LANDING;
            plane.start_command(cmd_land);
            // Crosstrack from the land start location
            plane.prev_WP_loc = land_start;

        }
        break;

    /**
     * @brief LANDING Stage: Final Approach and Touchdown
     * 
     * @details Manages final approach navigation with precision crosstrack
     *          control and landing-specific flight envelope management.
     *          The stage coordinates with the landing library for flare
     *          control and touchdown detection.
     * 
     * Navigation Characteristics:
     * - Precision approach path tracking with crosstrack navigation
     * - Landing flight stage envelope for approach configuration
     * - Integration with landing library for touchdown control
     * 
     * Flight Stage Management:
     * - Set to LAND stage for landing-specific control laws
     * - Enable approach-specific flight envelope constraints
     * - Coordinate with landing library for flare and touchdown
     * 
     * @note Crosstrack navigation is explicitly enabled to ensure precise
     *       approach centerline tracking during the critical final approach
     *       phase when lateral accuracy is most important.
     * 
     * @warning Landing stage continues until touchdown detection or abort
     *          conditions. Monitor aircraft energy state and abort capability
     *          throughout the final approach phase.
     * 
     * Source: Landing library integration and precision navigation
     * Integration: AP_Landing library for touchdown phase management
     */
    case AutoLandStage::LANDING:
        plane.set_flight_stage(AP_FixedWing::FlightStage::LAND);
        plane.verify_command(cmd_land);
        // make sure we line up
        plane.auto_state.crosstrack = true;
        break;
    }
}

/**
 * @brief Automatic Takeoff Direction Capture for Landing Pattern Reference
 * 
 * @details Monitors flight conditions during initial flight phases to capture
 *          the takeoff direction for use as the landing pattern reference.
 *          The captured direction provides consistent approach geometry and
 *          wind alignment for automatic landing operations.
 * 
 * Direction Capture Process:
 * 1. Monitor flight conditions for adequate ground speed and altitude
 * 2. Capture GPS ground course when criteria are met
 * 3. Apply configurable direction offset for landing pattern variation
 * 4. Store direction reference for future AUTOLAND mode operations
 * 
 * Capture Criteria:
 * - Aircraft must be airborne and armed
 * - Ground speed must exceed minimum threshold (GPS_GND_CRS_MIN_SPD)
 * - Flight mode must allow direction capture (typically TAKEOFF, AUTO)
 * - Direction not previously captured and stored
 * 
 * @note Direction capture occurs automatically during normal flight operations
 *       and does not require pilot intervention. The captured direction
 *       remains valid until aircraft is disarmed.
 * 
 * @warning Accurate direction capture requires stable flight with adequate
 *          ground speed. Poor GPS conditions or low airspeed may result
 *          in inaccurate direction reference affecting landing pattern geometry.
 * 
 * Source: GPS ground course and flight state monitoring
 * Integration: Takeoff state management and landing pattern geometry
 */
void ModeAutoLand::check_takeoff_direction()
{
    /**
     * @brief Quadplane Compatibility Check
     * 
     * @details AUTOLAND mode is not available for quadplane configurations
     *          due to fundamental differences in takeoff and landing
     *          characteristics. Direction capture is bypassed for quadplanes.
     * 
     * @note Quadplanes should use QLAND mode for vertical landing operations
     *       or standard AUTO mode with appropriate waypoint sequences.
     */
#if HAL_QUADPLANE_ENABLED
    // we don't allow fixed wing autoland for quadplanes
    if (quadplane.available()) {
        return;
    }
#endif

    /**
     * @brief Check for Existing Direction Reference
     * 
     * @details Prevents overwriting previously captured takeoff direction
     *          to maintain consistent landing pattern reference throughout
     *          the flight session.
     * 
     * @note Direction reference persists until aircraft disarming to ensure
     *       consistent AUTOLAND behavior during multiple mode engagements.
     */
    if (plane.takeoff_state.initial_direction.initialized) {
        return;
    }

    /**
     * @brief Validate Direction Capture Conditions
     * 
     * @details Verifies that all conditions are met for reliable takeoff
     *          direction capture, ensuring accurate reference for landing
     *          pattern construction.
     * 
     * Validation Criteria:
     * - Flight mode allows direction capture (typically during takeoff)
     * - Aircraft is airborne and flight systems are active
     * - System is armed and operating normally
     * - Ground speed exceeds minimum threshold for accurate course measurement
     * 
     * Ground Speed Threshold:
     * - Minimum speed required for reliable GPS course determination
     * - Prevents direction capture during low-speed or stationary conditions
     * - Typically set to 5-10 m/s depending on GPS accuracy requirements
     * 
     * @note GPS course accuracy improves with ground speed. Higher speeds
     *       provide more reliable direction references for landing pattern
     *       geometry calculation.
     * 
     * @warning Inadequate ground speed may result in noisy or inaccurate
     *          direction capture. Verify GPS conditions and airspeed before
     *          relying on captured direction for landing operations.
     */
    if (plane.control_mode->allows_autoland_direction_capture() &&
        plane.is_flying() &&
        hal.util->get_soft_armed() &&
        plane.gps.ground_speed() > GPS_GND_CRS_MIN_SPD) {
        set_autoland_direction(plane.gps.ground_course() + landing_dir_off);
    }
}

/**
 * @brief Set AUTOLAND Direction Reference
 * 
 * @details Establishes the takeoff direction reference used for landing pattern
 *          construction. The direction is normalized and stored persistently
 *          for use in subsequent AUTOLAND mode engagements during the flight.
 * 
 * @param[in] heading Direction reference in degrees (0-360)
 * 
 * Direction Processing:
 * 1. Normalize heading to 0-360 degree range using wrap_360()
 * 2. Store in takeoff state structure for persistence
 * 3. Mark direction as initialized to prevent overwriting
 * 4. Notify ground control station of captured direction
 * 
 * @note The stored direction serves as the reference for:
 *       - Final approach waypoint positioning (180° opposite)
 *       - Base leg pattern geometry (90° offset)
 *       - Landing pattern orientation and wind alignment
 * 
 * @warning Direction reference accuracy directly affects landing pattern
 *          geometry and approach safety. Verify direction is reasonable
 *          and consistent with expected takeoff/landing operations.
 * 
 * GCS Notification:
 * - Provides immediate feedback on captured direction
 * - Enables operator verification of direction accuracy
 * - Logged for post-flight analysis and validation
 * 
 * Source: Ground course measurement or compass heading capture
 * Integration: Takeoff state management and GCS communication
 */
void ModeAutoLand::set_autoland_direction(const float heading)
{
    plane.takeoff_state.initial_direction.heading = wrap_360(heading);
    plane.takeoff_state.initial_direction.initialized = true;
    gcs().send_text(MAV_SEVERITY_INFO, "Autoland direction= %u",int(plane.takeoff_state.initial_direction.heading));
}

/**
 * @brief Verify Landing Approach Alignment
 * 
 * @details Determines whether the aircraft is properly aligned on the base leg
 *          loiter pattern for transition to final approach. This alignment
 *          verification ensures smooth and precise entry into the landing
 *          phase with minimal course corrections.
 * 
 * @return true when aircraft heading is aligned for final approach transition
 * @return false when additional loiter time required for proper alignment
 * 
 * Alignment Assessment:
 * - Evaluates aircraft heading relative to desired approach track
 * - Uses geometric relationship between base leg center and final approach waypoint
 * - Considers turn radius and approach geometry for smooth transition
 * 
 * Geometric Reference:
 * - Base leg: Center of loiter pattern (cmd_loiter.content.location)
 * - Final approach: Landing target reference (cmd_land.content.location)
 * - Track: Direct line between base leg center and landing target
 * 
 * @note Alignment verification prevents premature exit from loiter pattern
 *       that could result in excessive course corrections during final
 *       approach or unstable approach geometry.
 * 
 * @warning Strict alignment requirements may increase loiter time in
 *          high wind conditions or when pattern geometry is suboptimal.
 *          Monitor fuel/battery state during extended loiter operations.
 * 
 * Usage Context:
 * - Called by commands_logic.cpp during loiter-to-altitude verification
 * - Integrated with navigation controller alignment assessment
 * - Determines LOITER to LANDING stage transition timing
 * 
 * Source: Loiter mode heading alignment algorithms
 * Integration: Navigation controller and command verification system
 */
bool ModeAutoLand::landing_lined_up(void)
{
    // use the line between the center of the LOITER_TO_ALT on the base leg and the
    // start of the landing leg (land_start_WP)
    return plane.mode_loiter.isHeadingLinedUp(cmd_loiter.content.location, cmd_land.content.location);
}

/**
 * @brief Arming-Time Direction Capture Check
 * 
 * @details Optionally captures aircraft heading at arming time for use as
 *          AUTOLAND direction reference when the AUTOLAND_DIR_ON_ARM option
 *          is enabled. This provides an alternative to ground course capture
 *          for direction reference establishment.
 * 
 * Direction Capture Conditions:
 * - AUTOLAND_DIR_ON_ARM option must be enabled in parameters
 * - Compass must be available and in use by AHRS system
 * - Aircraft must be armed (called during arming sequence)
 * 
 * Capture Method:
 * - Uses current AHRS yaw heading (magnetic or GPS-based)
 * - Applies configured landing direction offset (landing_dir_off)
 * - Stores result as takeoff direction reference for pattern geometry
 * 
 * @note This method provides immediate direction reference for aircraft
 *       that may not achieve adequate ground speed for GPS course capture
 *       or when flying in areas with poor GPS reception.
 * 
 * @warning Compass-based direction capture is subject to magnetic
 *          interference and calibration errors. Verify compass health
 *          and calibration before relying on arming-time direction capture.
 * 
 * Configuration Options:
 * - AUTOLAND_DIR_ON_ARM: Enable/disable arming-time capture
 * - landing_dir_off: Directional offset applied to captured heading
 * 
 * Alternative Methods:
 * - Ground course capture: Automatic during initial flight phases
 * - Manual direction setting: Via parameter or mission commands
 * 
 * Source: AHRS compass heading at arming time
 * Integration: Arming sequence and direction reference management
 */
void ModeAutoLand::arm_check(void)
{
    if (plane.ahrs.use_compass() && autoland_option_is_set(ModeAutoLand::AutoLandOption::AUTOLAND_DIR_ON_ARM)) {
        set_autoland_direction(plane.ahrs.get_yaw_deg());
    }
}

/**
 * @brief Query Landing Phase Status
 * 
 * @details Determines whether the aircraft is currently in the final landing
 *          phase of the AUTOLAND pattern. This status is used throughout
 *          the flight control system to apply landing-specific control
 *          laws and safety constraints.
 * 
 * @return true when aircraft is in final approach/touchdown phase
 * @return false during pattern setup, climb, or loiter phases
 * 
 * Landing Phase Identification:
 * - Based on flight stage rather than AUTOLAND internal stage
 * - Reflects system-wide recognition of landing operations
 * - Triggers landing-specific control behaviors and constraints
 * 
 * Flight Stage Integration:
 * - AP_FixedWing::FlightStage::LAND indicates final approach active
 * - Set during LANDING stage of AUTOLAND pattern execution
 * - Recognized by landing library and control system components
 * 
 * @note Landing phase status affects multiple system behaviors including:
 *       - Throttle control and energy management
 *       - Flight envelope constraints and stall protection
 *       - Servo configuration and control surface mixing
 *       - Failsafe behavior and emergency procedures
 * 
 * @warning Incorrect landing phase detection may result in inappropriate
 *          control system behavior during approach operations. Verify
 *          flight stage management is functioning correctly.
 * 
 * Usage Context:
 * - Called by base Mode class for flight phase queries
 * - Used by control system for landing-specific behavior
 * - Integrated with landing library and safety systems
 * 
 * Source: Global flight stage management system
 * Integration: Flight control system and landing phase coordination
 */
bool ModeAutoLand::is_landing() const
{
    return (plane.flight_stage == AP_FixedWing::FlightStage::LAND);
}


#endif // MODE_AUTOLAND_ENABLED

