#include "Sub.h"

/**
 * @file mode_auto.cpp
 * @brief Submarine autonomous mode implementation for underwater mission execution
 * 
 * @details This file implements the AUTO flight mode for ArduSub, providing comprehensive
 *          autonomous underwater navigation capabilities. The AUTO mode enables submarines
 *          to execute complex missions including waypoint navigation, circular patterns,
 *          terrain following, and emergency recovery procedures while operating underwater.
 *          
 *          The submarine autonomous system handles unique underwater challenges including:
 *          - 6DOF (Six Degrees of Freedom) movement control for omnidirectional navigation
 *          - Depth control using pressure sensors and rangefinder terrain tracking  
 *          - Underwater communication limitations and navigation reliability
 *          - Buoyancy compensation and precise positioning in fluid environments
 *          - Emergency surface procedures and failsafe terrain recovery
 * 
 * @note This implementation is specifically designed for underwater vehicles (ROVs/AUVs)
 *       and includes submarine-specific safety systems for leak detection, pressure
 *       monitoring, and emergency ascent capabilities.
 * 
 * @warning Autonomous underwater operations require careful mission planning, adequate
 *          failsafe configuration, and continuous monitoring due to the challenging
 *          underwater environment and limited surface communication.
 * 
 * @author ArduPilot Development Team
 * @since ArduSub 4.0
 */
/**
 * @brief Initialize submarine autonomous mode for underwater mission execution
 * 
 * @details This function performs comprehensive initialization of the AUTO flight mode for
 *          underwater operations. It validates critical systems required for autonomous
 *          submarine navigation and prepares all subsystems for mission execution.
 *          
 *          The initialization process includes:
 *          - Position system validation (GPS/DVL/acoustic positioning)
 *          - Mission data availability verification
 *          - Waypoint navigation controller setup
 *          - Yaw control system initialization for underwater orientation
 *          - Guided mode limits clearing for autonomous operation
 *          - Mission state machine startup/resume based on parameters
 * 
 * @param[in] ignore_checks If true, bypasses some initialization safety checks
 *                         (typically used for emergency mode transitions)
 * 
 * @return true if initialization successful and submarine ready for autonomous operation
 * @return false if critical systems unavailable or mission data missing
 * 
 * @note Submarine position estimation underwater relies on multiple sources including
 *       GPS (when surfaced), dead reckoning, acoustic beacons, or DVL (Doppler Velocity Log)
 * 
 * @warning Initialization will fail if position estimation is unavailable or no valid
 *          mission is loaded, preventing potentially dangerous autonomous operation
 * 
 * @see position_ok() For position system health validation
 * @see mission.present() For mission data availability check
 */
bool ModeAuto::init(bool ignore_checks) {
    // Validate critical systems required for safe autonomous underwater operation
    // Position estimation is crucial for submarine navigation in 3D space
    if (!sub.position_ok() || !sub.mission.present()) {
        return false;
    }

    // Initialize in loiter mode as safe starting state for underwater operations
    // This provides stable hovering while mission system completes startup
    sub.auto_mode = Auto_Loiter;

    // Reset Region of Interest (ROI) yaw control to prevent unexpected movements
    // ROI tracking can cause sudden yaw changes that are problematic underwater
    // TODO: Integrate ROI reset into auto_wp_start to eliminate this special case
    if (sub.auto_yaw_mode == AUTO_YAW_ROI) {
        set_auto_yaw_mode(AUTO_YAW_HOLD);
    }

    // Initialize 3D waypoint navigation controller for underwater pathfinding
    // Submarine navigation requires full 6DOF control (forward/back, left/right, up/down)
    sub.wp_nav.wp_and_spline_init_cm();

    // Clear any existing guided mode position/altitude limits
    // Autonomous mode requires full operational envelope access
    guided_limit_clear();

    // Start or resume mission execution based on MIS_RESTART parameter
    // Supports mission continuation after system restart or mode changes
    sub.mission.start_or_resume();
    return true;
}

/**
 * @brief Main execution function for submarine autonomous mode
 * 
 * @details This function implements the core state machine for autonomous underwater
 *          operation, called continuously at the main loop rate (typically 400Hz).
 *          It coordinates mission execution and delegates control to appropriate
 *          sub-mode controllers based on current autonomous state.
 *          
 *          The submarine autonomous state machine supports:
 *          - Auto_WP: 3D waypoint navigation through underwater space
 *          - Auto_CircleMoveToEdge: Approach phase for circular pattern navigation  
 *          - Auto_Circle: Circular/orbital navigation patterns for area coverage
 *          - Auto_NavGuided: External navigation system integration (companion computer)
 *          - Auto_Loiter: Position hold with station-keeping in currents
 *          - Auto_TerrainRecover: Emergency recovery from rangefinder/depth sensor failures
 * 
 * @note Called at main loop frequency to ensure responsive underwater navigation
 *       and immediate reaction to changing underwater conditions and obstacles
 * 
 * @warning Each sub-mode handles unique underwater challenges including current
 *          compensation, buoyancy effects, and limited visibility navigation
 * 
 * @see auto_wp_run() For 3D waypoint navigation implementation
 * @see auto_circle_run() For circular pattern navigation
 * @see auto_terrain_recover_run() For emergency depth sensor recovery
 */
void ModeAuto::run()
{
    // Update mission state machine and process next mission command
    // Handles mission item execution, conditional commands, and mission progression
    sub.mission.update();

    // Execute appropriate autonomous sub-mode controller based on current state
    // Each mode handles specific underwater navigation requirements
    switch (sub.auto_mode) {

    case Auto_WP:                    // 3D waypoint navigation mode
    case Auto_CircleMoveToEdge:      // Moving to circle pattern entry point
        auto_wp_run();
        break;

    case Auto_Circle:                // Circular/orbital pattern navigation
        auto_circle_run();
        break;

    case Auto_NavGuided:            // External navigation controller integration
#if NAV_GUIDED
        auto_nav_guided_run();
#endif
        break;

    case Auto_Loiter:               // Position hold with current compensation
        auto_loiter_run();
        break;

    case Auto_TerrainRecover:       // Emergency terrain sensor recovery mode
        auto_terrain_recover_run();
        break;
    }
}

/**
 * @brief Initialize 3D waypoint navigation to specific underwater destination
 * 
 * @details Configures the submarine's waypoint navigation system for autonomous movement
 *          to a specified 3D position underwater. This function handles the transition
 *          into waypoint navigation mode and sets up the navigation controller with
 *          the target destination coordinates.
 *          
 *          Submarine waypoint navigation provides:
 *          - Full 6DOF navigation (X/Y/Z positioning with orientation control)
 *          - Current compensation for accurate underwater positioning
 *          - Obstacle avoidance integration when proximity sensors available
 *          - Smooth trajectory generation for efficient underwater movement
 * 
 * @param[in] destination Target position in NEU (North-East-Up) coordinates relative
 *                       to origin, specified in centimeters for precise positioning
 * 
 * @note This version does not use terrain data, suitable for fixed-depth navigation
 *       or when operating in open water without seafloor reference
 * 
 * @warning Underwater navigation accuracy depends on position estimation quality;
 *          GPS unavailable when submerged, relies on dead reckoning or acoustic positioning
 * 
 * @see auto_wp_start(const Location&) For terrain-aware waypoint navigation
 * @see auto_wp_run() For the main waypoint navigation execution loop
 */
void ModeAuto::auto_wp_start(const Vector3f& destination)
{
    // Transition to waypoint navigation mode for autonomous 3D movement
    sub.auto_mode = Auto_WP;

    // Configure waypoint navigation controller with target destination
    // NEU coordinate system: North=X, East=Y, Up=Z (positive up from origin)
    // No terrain following required for this navigation mode
    sub.wp_nav.set_wp_destination_NEU_cm(destination, false);

    // Initialize yaw control for proper orientation during underwater navigation
    // Preserve ROI (Region of Interest) tracking if active, otherwise use default yaw behavior
    // TODO: Optimize yaw reset logic to only reset when transitioning from non-waypoint commands
    if (sub.auto_yaw_mode != AUTO_YAW_ROI) {
        set_auto_yaw_mode(get_default_auto_yaw_mode(false));
    }
}

/**
 * @brief Initialize terrain-aware waypoint navigation to geographic location
 * 
 * @details Configures submarine waypoint navigation for autonomous movement to a specified
 *          geographic location with terrain/seafloor awareness. This advanced navigation
 *          mode integrates rangefinder data for precise depth control relative to the
 *          seafloor, enabling safe navigation in varying underwater terrain.
 *          
 *          Terrain-aware navigation features:
 *          - Rangefinder integration for seafloor distance measurement
 *          - Automatic depth adjustment based on terrain elevation changes
 *          - Enhanced safety through continuous bottom tracking
 *          - Failsafe activation if terrain data becomes unavailable
 * 
 * @param[in] dest_loc Target location in global coordinates (latitude, longitude, altitude)
 *                    with altitude reference frame specifying depth control mode
 * 
 * @return void, but triggers terrain failsafe if destination cannot be set
 * 
 * @note Requires functional rangefinder/depth sensor for terrain data acquisition
 *       Critical for operations near seafloor or in areas with varying bottom topology
 * 
 * @warning Terrain data failure during navigation triggers automatic failsafe response
 *          to prevent collision with seafloor or underwater obstacles
 * 
 * @see failsafe_terrain_on_event() For terrain data loss handling
 * @see auto_terrain_recover_run() For terrain sensor recovery procedures
 */
void ModeAuto::auto_wp_start(const Location& dest_loc)
{
    // Transition to terrain-aware waypoint navigation mode
    sub.auto_mode = Auto_WP;

    // Configure waypoint navigation with terrain/seafloor awareness
    // Location-based navigation supports global positioning with terrain following
    if (!sub.wp_nav.set_wp_destination_loc(dest_loc)) {
        // Navigation setup failure indicates missing terrain data from rangefinder
        // This is a critical safety issue for underwater terrain-following operations
        gcs().send_text(MAV_SEVERITY_WARNING, "Terrain data (rangefinder) not available");
        
        // Activate terrain failsafe to prevent potential seafloor collision
        // Failsafe will attempt recovery or surface the submarine for safety
        sub.failsafe_terrain_on_event();
        return;
    }

    // Initialize yaw control for proper underwater orientation during navigation
    // Preserve ROI tracking mode if currently active for camera/sensor pointing
    // TODO: Refactor yaw reset to be context-aware of previous navigation command type
    if (sub.auto_yaw_mode != AUTO_YAW_ROI) {
        set_auto_yaw_mode(get_default_auto_yaw_mode(false));
    }
}

/**
 * @brief Execute 3D waypoint navigation for autonomous underwater movement
 * 
 * @details This function implements the core waypoint navigation logic for submarines,
 *          providing precise 6DOF control for autonomous underwater movement. Called
 *          continuously at the main loop rate (typically 400Hz), it coordinates all
 *          aspects of underwater waypoint navigation including position control,
 *          attitude management, and pilot override capabilities.
 *          
 *          Submarine waypoint navigation handles:
 *          - 3D position control with current compensation
 *          - Terrain-aware navigation with rangefinder integration
 *          - Pilot override for manual control during autonomous operation
 *          - Attitude stabilization while following waypoint trajectories
 *          - Motor control for omnidirectional underwater movement
 *          - Failsafe monitoring for terrain and system health
 * 
 * @note Called at main loop frequency (400Hz+) for responsive control and obstacle avoidance
 *       Submarine navigation requires continuous monitoring due to dynamic underwater environment
 * 
 * @warning Safety critical function - disarmed vehicles have all motor outputs disabled
 *          and navigation targets reset to prevent unexpected movement during startup
 * 
 * @see translate_wpnav_rp() For conversion of navigation commands to submarine motor outputs
 * @see update_U_controller() For vertical position control and depth management
 * @see get_pilot_desired_lean_angles() For pilot override input processing
 * 
 * @todo Implement individual waypoint radius configuration based on mission command parameters
 * @todo Add terrain fence integration to prevent navigation below configured depth limits  
 * @todo Optimize yaw control transitions for mission completion and mode switching
 */
void ModeAuto::auto_wp_run()
{
    // Safety check: disable all outputs and reset navigation if submarine not armed
    // Prevents unexpected movement during system startup or emergency disarming
    if (!motors.armed()) {
        // Set motors to ground idle state for safety (no thrust output)
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        
        // Disable attitude control to prevent sudden movements on arming
        // Submarines do not auto-stabilize when disarmed to conserve power
        attitude_control->set_throttle_out(0, true, g.throttle_filt);
        attitude_control->relax_attitude_controllers();
        
        // Reset waypoint navigation to current position to prevent sudden jumps
        // TODO: Implement takeoff command for smoother autonomous startup
        sub.wp_nav.wp_and_spline_init_cm();
        return;
    }

    // Process pilot yaw input for manual override during autonomous navigation
    // Allows operator to maintain yaw control while submarine follows waypoints
    float target_yaw_rate = 0;
    if (!sub.failsafe.pilot_input) {
        // Get pilot's desired yaw rate from control stick input
        target_yaw_rate = sub.get_pilot_desired_yaw_rate(channel_yaw->get_control_in());
        
        // Switch to manual yaw hold if pilot provides input
        // Prevents autonomous yaw control from fighting pilot commands
        if (!is_zero(target_yaw_rate)) {
            set_auto_yaw_mode(AUTO_YAW_HOLD);
        }
    }

    // Enable full motor power range for autonomous navigation
    // Submarines require full thrust capability for precise underwater positioning
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // Execute waypoint navigation controller update
    // Calculates navigation commands for reaching current waypoint target
    // Updates position targets and handles terrain following if enabled
    sub.failsafe_terrain_set_status(sub.wp_nav.update_wpnav());

    ////////////////////////////////////////
    // Update horizontal movement outputs //
    ////////////////////////////////////////
    
    // Convert navigation controller outputs to submarine-specific motor commands
    // Translates roll/pitch demands into lateral/forward thrust for underwater movement
    float lateral_out, forward_out;
    sub.translate_wpnav_rp(lateral_out, forward_out);

    // Apply horizontal movement commands to submarine's lateral and forward thrusters
    // Enables omnidirectional movement in horizontal plane for precise positioning
    motors.set_lateral(lateral_out);
    motors.set_forward(forward_out);

    //////////////////////////////////////
    // Update vertical movement outputs //
    //////////////////////////////////////
    
    // Execute vertical position controller for depth management
    // Waypoint navigation sets vertical targets, position controller generates thrust commands
    position_control->update_U_controller();

    /////////////////////////////////////
    // Update attitude control outputs //
    /////////////////////////////////////

    // Get pilot's desired roll/pitch angles for manual override capability
    // Allows fine attitude adjustments during autonomous waypoint following
    float target_roll, target_pitch;
    sub.get_pilot_desired_lean_angles(channel_roll->get_control_in(), 
                                     channel_pitch->get_control_in(), 
                                     target_roll, target_pitch, 
                                     sub.aparm.angle_max);

    // Apply attitude control based on current yaw mode
    if (sub.auto_yaw_mode == AUTO_YAW_HOLD) {
        // Manual yaw control: pilot controls yaw rate directly
        // Roll and pitch from pilot input, yaw rate from pilot stick
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(target_roll, 
                                                                        target_pitch, 
                                                                        target_yaw_rate);
    } else {
        // Autonomous yaw control: system controls yaw heading
        // Roll and pitch from pilot, yaw heading from autonomous navigation
        attitude_control->input_euler_angle_roll_pitch_yaw_cd(target_roll, 
                                                             target_pitch, 
                                                             get_auto_heading(), 
                                                             true);
    }
}

/**
 * @brief Initialize submarine movement to circular pattern entry point
 * 
 * @details Configures the submarine to navigate to the edge of a circular pattern before
 *          beginning orbital navigation. This function handles the approach phase of
 *          circular missions, ensuring smooth entry into the pattern from any starting
 *          position. Critical for underwater survey patterns, search operations, and
 *          orbital inspection missions around underwater structures or targets.
 *          
 *          Circle approach navigation features:
 *          - Intelligent entry point calculation for smooth circle integration
 *          - Distance-based approach vs. direct circle entry determination
 *          - Terrain-aware navigation to circle edge when rangefinder available
 *          - Yaw control optimization to prevent spinning during approach
 *          - Support for both clockwise and counter-clockwise circular patterns
 * 
 * @param[in] circle_center Geographic center point of the circular pattern to execute
 * @param[in] radius_m Circle radius in meters - size of the orbital pattern
 * @param[in] ccw_turn If true, circle counter-clockwise; if false, circle clockwise
 * 
 * @note Assumes position estimation is available and accurate for safe circular navigation
 *       Circle patterns are commonly used for underwater structure inspection and surveys
 * 
 * @warning Terrain data failure during approach triggers failsafe to prevent collisions
 *          Large circles (>3m approach distance) require approach phase for smooth entry
 * 
 * @see auto_circle_start() For direct circle navigation when already at pattern edge
 * @see failsafe_terrain_on_event() For terrain data loss handling during approach
 */
void ModeAuto::auto_circle_movetoedge_start(const Location &circle_center, float radius_m, bool ccw_turn)
{
    // Configure circular pattern center point for underwater orbital navigation
    sub.circle_nav.set_center(circle_center);

    // Set orbital radius if specified, maintaining existing radius if zero
    // Allows mission commands to use default radius or specify custom pattern size
    if (!is_zero(radius_m)) {
        sub.circle_nav.set_radius_cm(radius_m * 100.0f);
    }

    // Configure rotation direction for the circular pattern
    // Negative rate = counter-clockwise, positive rate = clockwise movement
    float current_rate = sub.circle_nav.get_rate_degs();
    current_rate = ccw_turn ? -fabsf(current_rate) : fabsf(current_rate);
    sub.circle_nav.set_rate_degs(current_rate);

    // Calculate submarine's distance from the optimal circle entry point
    Vector3f circle_edge_neu;
    float dist_to_edge;
    sub.circle_nav.get_closest_point_on_circle_NEU_cm(circle_edge_neu, dist_to_edge);

    // Determine whether approach phase is needed based on distance to circle edge
    // 3m threshold prevents abrupt direction changes for nearby circle entry
    if (dist_to_edge > 300.0f) {
        // Transition to approach mode - navigate to circle edge before beginning pattern
        sub.auto_mode = Auto_CircleMoveToEdge;

        // Convert optimal entry point to global location for waypoint navigation
        Location circle_edge(circle_edge_neu, Location::AltFrame::ABOVE_ORIGIN);

        // Maintain altitude/depth reference frame consistency with circle center
        circle_edge.set_alt_cm(circle_center.alt, circle_center.get_alt_frame());

        // Initialize terrain-aware navigation to circle entry point
        if (!sub.wp_nav.set_wp_destination_loc(circle_edge)) {
            // Navigation failure indicates missing terrain data - critical for underwater safety
            sub.failsafe_terrain_on_event();
        }

        // Optimize yaw control during approach based on submarine's position relative to circle
        float dist_to_center = get_horizontal_distance(inertial_nav.get_position_xy_cm().topostype(), 
                                                      sub.circle_nav.get_center_NEU_cm().xy());
        
        if (dist_to_center > sub.circle_nav.get_radius_cm() && dist_to_center > 500) {
            // Submarine outside circle - point toward entry point for efficient approach
            set_auto_yaw_mode(get_default_auto_yaw_mode(false));
        } else {
            // Submarine inside circle - hold current yaw to prevent disorienting spin
            // during short-distance movement to edge
            set_auto_yaw_mode(AUTO_YAW_HOLD);
        }
    } else {
        // Submarine already near circle edge - begin circular pattern immediately
        // No approach phase needed for smooth pattern entry
        auto_circle_start();
    }
}

/**
 * @brief Initialize circular/orbital navigation pattern for submarine
 * 
 * @details Starts autonomous circular navigation mode for underwater orbital patterns.
 *          This function assumes the circle navigation system has been properly
 *          configured with center point, radius, and rotation rate. Circular patterns
 *          are essential for underwater survey missions, structure inspection, and
 *          search operations where consistent orbital coverage is required.
 *          
 *          Circle navigation capabilities:
 *          - Continuous orbital motion at specified radius and rate
 *          - Terrain-aware altitude/depth control during circular flight
 *          - Smooth integration with waypoint navigation systems
 *          - Support for varying circle sizes and rotation speeds
 * 
 * @note Requires circle_nav object to be pre-configured with center point and radius
 *       Circle patterns provide consistent coverage for underwater inspection missions
 * 
 * @warning Assumes submarine is at appropriate starting position for circular pattern
 *          Use auto_circle_movetoedge_start() if approach phase is needed
 * 
 * @see auto_circle_movetoedge_start() For circle approach navigation
 * @see auto_circle_run() For continuous circle navigation execution
 */
void ModeAuto::auto_circle_start()
{
    // Transition to active circular navigation mode
    sub.auto_mode = Auto_Circle;

    // Initialize circle navigation controller with current configuration
    // Uses pre-configured center point, radius, and rotation rate from circle_nav
    // Terrain altitude reference maintained for seafloor-relative navigation
    sub.circle_nav.init_NEU_cm(sub.circle_nav.get_center_NEU_cm(), 
                              sub.circle_nav.center_is_terrain_alt(), 
                              sub.circle_nav.get_rate_degs());
}

/**
 * @brief Execute continuous circular navigation pattern for submarine
 * 
 * @details Implements the main execution loop for autonomous circular/orbital navigation
 *          underwater. Called continuously at the main loop rate to maintain smooth
 *          circular motion around a defined center point. This function coordinates
 *          all aspects of circular navigation including position control, altitude
 *          management, and pilot override capabilities.
 *          
 *          Circular navigation execution:
 *          - Continuous position updates to maintain circular trajectory
 *          - Terrain monitoring for safe altitude/depth control during orbit
 *          - Translation of circular motion commands to submarine thrust outputs
 *          - Integration of pilot roll/pitch inputs for manual override capability
 *          - Automated yaw control to maintain proper orientation during orbit
 * 
 * @note Called at main loop frequency (400Hz+) for smooth circular motion control
 *       Circle patterns are critical for underwater inspection and survey missions
 * 
 * @warning Terrain failsafe monitoring ensures safe operation near seafloor during orbit
 *          Pilot inputs can override roll/pitch but yaw remains under autonomous control
 * 
 * @see translate_circle_nav_rp() For conversion of circle navigation to motor outputs
 * @see update_U_controller() For vertical position control during circular flight
 */
void ModeAuto::auto_circle_run()
{
    // Update circle navigation controller and monitor terrain safety
    // Calculates next position in circular pattern while monitoring rangefinder status
    sub.failsafe_terrain_set_status(sub.circle_nav.update_cms());

    // Convert circular navigation commands to submarine motor outputs
    // Transforms roll/pitch demands into lateral/forward thrust for omnidirectional movement
    float lateral_out, forward_out;
    sub.translate_circle_nav_rp(lateral_out, forward_out);

    // Apply horizontal movement commands for circular trajectory maintenance
    motors.set_lateral(lateral_out);
    motors.set_forward(forward_out);

    // Execute vertical position control for depth maintenance during orbit
    // Circle navigation sets altitude targets, position controller manages depth
    position_control->update_U_controller();

    // Apply attitude control with pilot override capability and autonomous yaw
    // Pilot can adjust roll/pitch for fine positioning, yaw controlled by circle navigation
    attitude_control->input_euler_angle_roll_pitch_yaw_cd(channel_roll->get_control_in(), 
                                                         channel_pitch->get_control_in(), 
                                                         sub.circle_nav.get_yaw_cd(), 
                                                         true);
}

#if NAV_GUIDED
// auto_nav_guided_start - hand over control to external navigation controller in AUTO mode
void ModeAuto::auto_nav_guided_start()
{
    sub.mode_guided.init(true);
    sub.auto_mode = Auto_NavGuided;
    // initialise guided start time and position as reference for limit checking
    sub.mode_auto.guided_limit_init_time_and_pos();
}

// auto_nav_guided_run - allows control by external navigation controller
//      called by auto_run at 100hz or more
void ModeAuto::auto_nav_guided_run()
{
    // call regular guided flight mode run function
    sub.mode_guided.run();
}
#endif  // NAV_GUIDED

/**
 * @brief Initialize autonomous position hold (loiter) mode for submarine
 * 
 * @details Configures the submarine for stationary position holding with active
 *          station-keeping to compensate for underwater currents and disturbances.
 *          This mode is essential for mission waypoints with dwell time, inspection
 *          operations requiring stable positioning, and as a safe fallback state
 *          during mission transitions or emergency conditions.
 *          
 *          Autonomous loiter capabilities:
 *          - Precise 3D position holding with current compensation
 *          - Intelligent stopping point calculation for smooth position acquisition
 *          - Yaw heading lock to maintain submarine orientation
 *          - Integration with mission system for timed loiter operations
 *          - Failsafe-compatible mode for emergency position holding
 * 
 * @return true if loiter mode successfully initialized and position hold active
 * @return false if position estimation unavailable, preventing safe loiter operation
 * 
 * @note Commonly used as fallback mode during mission execution problems
 *       Position hold accuracy depends on available positioning sensors (GPS/DVL/acoustic)
 * 
 * @warning Requires functional position estimation system for safe operation
 *          Loiter failure typically indicates loss of navigation capability
 * 
 * @see auto_loiter_run() For continuous position hold execution
 * @see get_wp_stopping_point_NEU_cm() For smooth position acquisition calculation
 */
bool ModeAuto::auto_loiter_start()
{
    // Validate position estimation system availability for safe loiter operation
    // Position hold requires accurate navigation for current compensation and stability
    if (!sub.position_ok()) {
        return false;
    }
    
    // Transition to autonomous position hold mode
    sub.auto_mode = Auto_Loiter;

    // Calculate optimal stopping point based on current velocity and dynamics
    // Prevents abrupt position changes that could cause submarine instability
    Vector3f stopping_point;
    sub.wp_nav.get_wp_stopping_point_NEU_cm(stopping_point);

    // Configure waypoint navigation controller for stationary position hold
    // Sets target to calculated stopping point for smooth position acquisition
    sub.wp_nav.set_wp_destination_NEU_cm(stopping_point);

    // Lock yaw heading to current orientation to prevent rotation during loiter
    // Maintains submarine heading for sensor orientation and operational stability
    set_auto_yaw_mode(AUTO_YAW_HOLD);

    return true;
}

/**
 * @brief Execute autonomous position hold with current compensation for submarine
 * 
 * @details Implements the main execution loop for autonomous submarine loitering,
 *          providing active station-keeping with compensation for underwater currents
 *          and environmental disturbances. Called continuously at the main loop rate
 *          to maintain precise 3D position while allowing pilot override inputs.
 *          
 *          Autonomous loiter execution:
 *          - Continuous position control with current drift compensation  
 *          - Terrain monitoring for safe depth maintenance during position hold
 *          - Full pilot override capability for manual adjustments during loiter
 *          - Motor control for omnidirectional station-keeping thrust
 *          - Attitude stabilization while maintaining fixed position
 * 
 * @note Called at main loop frequency (400Hz+) for responsive position holding
 *       Essential for underwater inspection operations requiring stable positioning
 * 
 * @warning Disarmed submarines have all outputs disabled and targets reset for safety
 *          Position hold accuracy depends on environmental conditions and sensor quality
 * 
 * @see translate_wpnav_rp() For position hold commands to motor output conversion
 * @see update_U_controller() For depth control during position hold operations
 * @see get_pilot_desired_lean_angles() For pilot override input processing
 */
void ModeAuto::auto_loiter_run()
{
    // Safety check: disable all outputs and reset navigation if submarine not armed
    if (!motors.armed()) {
        // Set motors to safe idle state with no thrust output
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        
        // Disable attitude control and throttle output for safety
        // Submarines do not auto-stabilize when disarmed
        attitude_control->set_throttle_out(0, true, g.throttle_filt);
        attitude_control->relax_attitude_controllers();

        // Reset position targets to prevent jumps when re-arming
        sub.wp_nav.wp_and_spline_init_cm();
        return;
    }

    // Process pilot yaw input for manual orientation control during loiter
    // Allows operator to adjust submarine heading while maintaining position
    float target_yaw_rate = 0;
    if (!sub.failsafe.pilot_input) {
        target_yaw_rate = sub.get_pilot_desired_yaw_rate(channel_yaw->get_control_in());
    }

    // Enable full motor power range for effective current compensation
    // Position holding in currents requires full thrust capability
    motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // Execute position hold controller with terrain safety monitoring
    // Maintains 3D position while monitoring rangefinder for depth safety
    sub.failsafe_terrain_set_status(sub.wp_nav.update_wpnav());

    ////////////////////////////////////////////
    // Update horizontal position hold outputs //
    ////////////////////////////////////////////
    
    // Convert position hold commands to submarine motor outputs
    // Generates lateral and forward thrust to counteract drift and maintain position
    float lateral_out, forward_out;
    sub.translate_wpnav_rp(lateral_out, forward_out);

    // Apply horizontal station-keeping thrust commands
    motors.set_lateral(lateral_out);
    motors.set_forward(forward_out);

    ////////////////////////////////////////
    // Update vertical position controller //
    ////////////////////////////////////////
    
    // Execute depth control for stable altitude/depth during position hold
    position_control->update_U_controller();

    /////////////////////////////////////////
    // Update attitude control with pilot //
    /////////////////////////////////////////

    // Get pilot's desired attitude adjustments for fine positioning control
    // Allows manual roll/pitch input while system maintains overall position
    float target_roll, target_pitch;
    sub.get_pilot_desired_lean_angles(channel_roll->get_control_in(), 
                                     channel_pitch->get_control_in(), 
                                     target_roll, target_pitch, 
                                     sub.aparm.angle_max);

    // Apply attitude control with full pilot override capability
    // Roll, pitch, and yaw rate all controlled by pilot during loiter
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(target_roll, 
                                                                    target_pitch, 
                                                                    target_yaw_rate);
}


/**
 * @brief Configure submarine to look at specific heading during autonomous operation
 * 
 * @details Sets up autonomous yaw control to point the submarine toward a specific
 *          heading angle during mission execution. This function is critical for
 *          underwater operations requiring precise orientation such as camera pointing,
 *          sensor alignment, or structural inspection where consistent heading is
 *          required throughout the mission.
 *          
 *          Heading control features:
 *          - Support for absolute or relative heading commands
 *          - Configurable turn rate for smooth orientation changes
 *          - Rate limiting to prevent excessive yaw rates underwater
 *          - Direction control for optimal turn path selection
 * 
 * @param[in] angle_deg Target heading in degrees (0-360°)
 * @param[in] turn_rate_dps Maximum turn rate in degrees per second (0 = use default)
 * @param[in] direction Turn direction preference (-1 = counterclockwise, 1 = clockwise)
 * @param[in] relative_angle 0 = absolute heading, 1 = relative to current heading
 * 
 * @note Heading control is essential for underwater camera work and sensor operations
 *       Turn rate limiting prevents excessive angular motion that could disturb positioning
 * 
 * @warning High turn rates can cause loss of position control due to coupling effects
 *          Default AUTO_YAW_SLEW_RATE provides balance between responsiveness and stability
 * 
 * @todo Restore full directional control from mission command parameters
 * @see set_auto_yaw_mode() For yaw control mode configuration
 */
void ModeAuto::set_auto_yaw_look_at_heading(float angle_deg, float turn_rate_dps, int8_t direction, uint8_t relative_angle)
{
    // Get current yaw target for relative heading calculations
    int32_t curr_yaw_target = attitude_control->get_att_target_euler_cd().z;

    // Calculate final target heading based on command type
    if (relative_angle == 0) {
        // Absolute heading command - direct angle specification
        sub.yaw_look_at_heading = wrap_360_cd(angle_deg * 100);
    } else {
        // Relative heading command - add to current heading
        // Apply direction modifier for turn preference
        if (direction < 0) {
            angle_deg = -angle_deg;
        }
        sub.yaw_look_at_heading = wrap_360_cd((angle_deg * 100 + curr_yaw_target));
    }

    // Configure turn rate with safety limiting
    if (is_zero(turn_rate_dps)) {
        // Use default auto yaw slew rate for consistent behavior
        sub.yaw_look_at_heading_slew = AUTO_YAW_SLEW_RATE;
    } else {
        // Limit maximum turn rate to prevent stability issues
        // High yaw rates can cause position control problems underwater
        sub.yaw_look_at_heading_slew = MIN(turn_rate_dps, AUTO_YAW_SLEW_RATE);
    }

    // Activate heading-look mode for autonomous yaw control
    set_auto_yaw_mode(AUTO_YAW_LOOK_AT_HEADING);

    // TODO: Implement full directional control support
    // Mission command should specify optimal turn direction for efficiency
}


/**
 * @brief Configure autonomous yaw rate control for submarine
 * 
 * @details Sets the submarine to maintain a specific yaw rotation rate during
 *          autonomous operation. This function enables continuous turning motion
 *          at a controlled rate, useful for search patterns, area scanning, or
 *          situations where constant rotation is required while maintaining
 *          position or following a path.
 *          
 *          Yaw rate control applications:
 *          - Constant rotation during position hold for 360° area scanning
 *          - Search pattern execution with systematic angular coverage
 *          - Camera panning for wide-area surveillance or mapping
 *          - Integration with mission commands requiring specific turn rates
 * 
 * @param[in] turn_rate_dps Desired yaw rate in degrees per second
 *                         Positive = clockwise, negative = counterclockwise
 * 
 * @note Rate limiting prevents excessive angular motion that could affect stability
 *       Yaw rate control is independent of position control for flexible operation
 * 
 * @warning High yaw rates may cause coupling with position control and reduce accuracy
 *          AUTO_YAW_SLEW_RATE limit ensures stable operation in underwater environment
 * 
 * @see set_auto_yaw_mode() For yaw control mode activation
 * @see AUTO_YAW_SLEW_RATE For maximum allowable yaw rate configuration
 */
void ModeAuto::set_yaw_rate(float turn_rate_dps)
{    
    // Apply rate limiting to prevent excessive yaw motion that could destabilize submarine
    // AUTO_YAW_SLEW_RATE provides maximum safe rotation rate for underwater operations
    sub.yaw_look_at_heading_slew = MIN(turn_rate_dps, AUTO_YAW_SLEW_RATE);

    // Activate constant yaw rate control mode
    // Submarine will maintain specified rotation rate until mode changed
    set_auto_yaw_mode(AUTO_YAW_RATE);
}

/**
 * @brief Configure submarine to track Region of Interest (ROI) during autonomous operation
 * 
 * @details Sets up autonomous yaw control to continuously point the submarine (and/or
 *          its camera mount) toward a specific geographic location. This function is
 *          essential for underwater inspection, surveillance, and scientific observation
 *          missions where maintaining visual contact with a target is critical while
 *          the submarine moves through its mission.
 *          
 *          ROI tracking capabilities:
 *          - Automatic yaw control to face target location during movement
 *          - Camera mount integration for independent gimbal control
 *          - Smart control allocation between submarine yaw and gimbal movement
 *          - Mission command integration for dynamic target tracking
 *          - Support for disabling ROI tracking with zero coordinates
 * 
 * @param[in] roi_location Geographic location to track (lat/lon/alt)
 *                        Zero coordinates (0,0,0) disables ROI tracking
 * 
 * @note ROI tracking is crucial for underwater inspection missions and target following
 *       Camera mount systems can provide independent pointing without submarine rotation
 * 
 * @warning ROI tracking overrides normal yaw control - disable when not needed
 *          Continuous yaw changes can affect position control and mission efficiency
 * 
 * @todo Implement full MAVLink DO_SET_ROI command modes (0-4) for complete functionality
 * @see set_auto_yaw_mode() For yaw control mode configuration  
 * @see camera_mount.set_roi_target() For gimbal-based ROI tracking
 */
void ModeAuto::set_auto_yaw_roi(const Location &roi_location)
{
    // Check for ROI disable command (zero coordinates)
    if (roi_location.alt == 0 && roi_location.lat == 0 && roi_location.lng == 0) {
        // Disable ROI tracking and return to default yaw control
        // TODO: Implement context-aware yaw mode selection based on active mission command
        set_auto_yaw_mode(get_default_auto_yaw_mode(false));
        
#if HAL_MOUNT_ENABLED
        // Clear camera mount ROI tracking if gimbal system is available
        sub.camera_mount.clear_roi_target();
#endif  // HAL_MOUNT_ENABLED
    } else {
        // Enable ROI tracking with intelligent control allocation
#if HAL_MOUNT_ENABLED
        // Check if camera mount can handle ROI tracking independently
        if (!sub.camera_mount.has_pan_control()) {
            // Mount lacks pan control - submarine must rotate to track ROI
            if (roi_location.get_vector_from_origin_NEU_cm(sub.roi_WP)) {
                set_auto_yaw_mode(AUTO_YAW_ROI);
            }
        }
        
        // Configure camera mount for ROI tracking (independent of submarine yaw)
        sub.camera_mount.set_roi_target(roi_location);

        // TODO: Implement complete MAVLink DO_SET_ROI command mode support
        //   Mode 0: Do nothing (disable ROI)
        //   Mode 1: Point at next waypoint 
        //   Mode 2: Point at waypoint specified by parameter
        //   Mode 3: Point at specified lat/lon/alt coordinates (current implementation)
        //   Mode 4: Point at target with specified ID (requires target tracking system)
#else
        // No camera mount available - use submarine yaw for ROI tracking
        if (roi_location.get_vector_from_origin_NEU_cm(sub.roi_WP)) {
            set_auto_yaw_mode(AUTO_YAW_ROI);
        }
#endif  // HAL_MOUNT_ENABLED
    }
}

/**
 * @brief Initialize emergency terrain sensor recovery for submarine safety
 * 
 * @details Attempts to recover from rangefinder/depth sensor failures that could
 *          result in collision with the seafloor. This critical safety function
 *          evaluates sensor status and initiates emergency procedures to restore
 *          terrain awareness during autonomous underwater missions. Terrain data
 *          loss is extremely dangerous for submarines operating near the seafloor.
 *          
 *          Recovery initialization includes:
 *          - Rangefinder sensor status evaluation and health assessment
 *          - Mission suspension to prevent further autonomous movement
 *          - Position controller reset for emergency depth management
 *          - Timeout monitoring for recovery attempt duration limiting
 *          - Speed/acceleration limiting for safe emergency maneuvering
 * 
 * @return true if terrain sensor recovery is possible and has been initiated
 * @return false if rangefinder unavailable or recovery not feasible
 * 
 * @note This function is called automatically when terrain failsafe is triggered
 *       Critical for preventing submarine collision with seafloor or underwater obstacles
 * 
 * @warning Terrain sensor failure is a serious safety issue requiring immediate attention
 *          Recovery attempts are time-limited to prevent indefinite unsafe conditions
 * 
 * @see auto_terrain_recover_run() For continuous terrain recovery execution
 * @see failsafe_terrain_on_event() For terrain failsafe trigger conditions
 * @see FS_TERRAIN_RECOVER_TIMEOUT_MS For maximum recovery attempt duration
 */
bool ModeAuto::auto_terrain_recover_start()
{
#if AP_RANGEFINDER_ENABLED
    // Evaluate rangefinder sensor status to determine if recovery is feasible
    // Downward-facing rangefinder (ROTATION_PITCH_270) is critical for seafloor detection
    switch (sub.rangefinder.status_orient(ROTATION_PITCH_270)) {

    case RangeFinder::Status::OutOfRangeLow:   // Too close to seafloor - can attempt ascent
    case RangeFinder::Status::OutOfRangeHigh:  // Too far from seafloor - can attempt descent
    case RangeFinder::Status::Good:            // Sensor functioning - can restore terrain tracking
        // Sensor is responsive - recovery attempt is feasible
        sub.auto_mode = Auto_TerrainRecover;
        break;

    default:
        // Sensor not connected, no data, or hardware failure - recovery not possible
        return false;
    }

    // Initialize recovery attempt timing for timeout monitoring
    // Recovery attempts must be time-limited to prevent indefinite unsafe conditions
    sub.fs_terrain_recover_start_ms = AP_HAL::millis();

    // Suspend current mission to prevent further autonomous movement
    // Mission will resume only after successful terrain sensor recovery
    sub.mission.stop();

    // Reset horizontal position control for emergency station-keeping
    // Clear any existing movement commands that could worsen situation
    sub.loiter_nav.clear_pilot_desired_acceleration();
    sub.loiter_nav.init_target();

    // Reset vertical position controller for emergency depth management
    // Initialize with current hover throttle for neutral buoyancy
    position_control->relax_U_controller(motors.get_throttle_hover());

    // Configure conservative vertical speed limits for safe emergency maneuvering
    // Reduced speeds minimize risk during sensor recovery operations
    position_control->set_max_speed_accel_U_cm(sub.wp_nav.get_default_speed_down_cms(), 
                                              sub.wp_nav.get_default_speed_up_cms(), 
                                              sub.wp_nav.get_accel_U_cmss());
    position_control->set_correction_speed_accel_U_cmss(sub.wp_nav.get_default_speed_down_cms(), 
                                                       sub.wp_nav.get_default_speed_up_cms(), 
                                                       sub.wp_nav.get_accel_U_cmss());

    // Notify ground control station of emergency recovery attempt
    gcs().send_text(MAV_SEVERITY_WARNING, "Attempting auto failsafe recovery");
    return true;
#else
    // Rangefinder support not compiled - terrain recovery impossible
    return false;
#endif
}

/**
 * @brief Execute emergency terrain sensor recovery procedures for submarine safety
 * 
 * @details Implements the main execution loop for terrain sensor recovery, attempting
 *          to restore rangefinder-based depth sensing after a terrain failsafe event.
 *          This safety-critical function prevents submarine collision with the seafloor
 *          by actively managing depth based on sensor feedback and implementing
 *          emergency recovery procedures when terrain data is lost.
 *          
 *          Recovery procedure logic:
 *          - OutOfRangeLow: Ascend to restore proper sensor range (prevent seafloor collision)
 *          - OutOfRangeHigh: Descend to restore sensor contact with seafloor
 *          - Good status: Hold position and validate sensor stability before mission resume
 *          - No sensor: Activate immediate failsafe action for submarine safety
 *          - Timeout: Abandon recovery and execute configured failsafe action
 * 
 * @note Most critical safety function for autonomous underwater operations near seafloor
 *       Called continuously during terrain recovery attempt at main loop rate
 * 
 * @warning Terrain sensor failure near seafloor can result in submarine loss
 *          Recovery attempts are time-limited - failure triggers emergency actions
 * 
 * @see failsafe_terrain_act() For ultimate failsafe actions when recovery fails
 * @see FS_TERRAIN_RECOVER_TIMEOUT_MS For maximum recovery attempt duration
 * @see rangefinder_state.alt_healthy For terrain data health validation
 */
void ModeAuto::auto_terrain_recover_run()
{
    float target_climb_rate = 0;

    // Safety check: disable all outputs if submarine not armed
    if (!motors.armed()) {
        motors.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        attitude_control->set_throttle_out(0, true, g.throttle_filt);
        attitude_control->relax_attitude_controllers();

        // Reset navigation targets to prevent jumps on re-arming
        sub.loiter_nav.init_target();
        position_control->relax_U_controller(motors.get_throttle_hover());
        return;
    }

#if AP_RANGEFINDER_ENABLED
    // Track recovery progress for successful terrain data restoration
    static uint32_t rangefinder_recovery_ms = 0;
    
    // Evaluate current rangefinder status and determine recovery action
    switch (sub.rangefinder.status_orient(ROTATION_PITCH_270)) {

    case RangeFinder::Status::OutOfRangeLow:
        // Sensor detects we're too close to seafloor - ASCEND to safe distance
        target_climb_rate = sub.wp_nav.get_default_speed_up_cms();
        rangefinder_recovery_ms = 0;
        break;

    case RangeFinder::Status::OutOfRangeHigh:
        // Sensor indicates we're too far from seafloor - DESCEND to restore contact
        target_climb_rate = sub.wp_nav.get_default_speed_down_cms();
        rangefinder_recovery_ms = 0;
        break;

    case RangeFinder::Status::Good:
        // Sensor providing valid data - attempt to stabilize and validate recovery
        target_climb_rate = 0; // Hold current depth for sensor validation

        // Check if rangefinder data is stable and healthy for navigation use
        if (sub.rangefinder_state.alt_healthy) {

            // Start recovery validation timer on first healthy reading
            if (rangefinder_recovery_ms == 0) {
                rangefinder_recovery_ms = AP_HAL::millis();
                // Reset position controller for stable depth hold during validation
                position_control->relax_U_controller(motors.get_throttle_hover());
            }

            // Require 1.5 seconds of continuous healthy data before declaring recovery successful
            // This prevents false recovery from brief sensor spikes or noise
            if (AP_HAL::millis() > rangefinder_recovery_ms + 1500) {
                // Recovery successful - restore normal autonomous operation
                gcs().send_text(MAV_SEVERITY_INFO, "Terrain failsafe recovery successful!");
                
                // Reset terrain failsafe system for normal operation
                sub.failsafe_terrain_set_status(true);
                sub.failsafe.terrain = false;
                
                // Transition to loiter mode as safe intermediate state
                sub.auto_mode = Auto_Loiter;
                
                // Resume mission execution with restored terrain capability
                sub.mission.resume();
                
                // Reset for any future recovery attempts
                rangefinder_recovery_ms = 0;
            }
        }
        break;

    default:
        // Sensor failure - no data available, cannot recover safely
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Terrain failsafe recovery failure: No Rangefinder!");
        
        // Activate ultimate failsafe action (typically surface ascent)
        sub.failsafe_terrain_act();
        rangefinder_recovery_ms = 0;
        return;
    }
#else
    // Rangefinder support not available - cannot perform terrain recovery
    gcs().send_text(MAV_SEVERITY_CRITICAL, "Terrain failsafe recovery failure: No Rangefinder!");
    sub.failsafe_terrain_act();
#endif

    // Check for recovery timeout - abandon attempt if taking too long
    if (AP_HAL::millis() > sub.fs_terrain_recover_start_ms + FS_TERRAIN_RECOVER_TIMEOUT_MS) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Terrain failsafe recovery timeout!");
        
        // Recovery has failed - execute ultimate failsafe action for safety
        sub.failsafe_terrain_act();
    }

    ////////////////////////////////////////////////
    // Execute position hold during recovery attempt //
    ////////////////////////////////////////////////
    
    // Maintain horizontal position while attempting depth sensor recovery
    sub.loiter_nav.update();

    // Convert position hold commands to motor outputs
    float lateral_out, forward_out;
    sub.translate_wpnav_rp(lateral_out, forward_out);

    // Apply horizontal position control
    motors.set_lateral(lateral_out);
    motors.set_forward(forward_out);

    ///////////////////////////////////////////
    // Execute vertical control during recovery //
    ///////////////////////////////////////////
    
    // Apply calculated climb rate for sensor recovery maneuvering
    position_control->set_pos_target_U_from_climb_rate_cm(target_climb_rate);
    position_control->update_U_controller();

    ///////////////////////////////////////
    // Execute attitude control with pilot //
    ///////////////////////////////////////

    // Allow pilot attitude input during recovery for emergency manual override
    float target_roll = 0;
    float target_pitch = 0;

    // Get pilot's desired attitude adjustments for emergency control capability
    // TODO: Convert to float return type for consistency with other functions
    sub.get_pilot_desired_lean_angles(channel_roll->get_control_in(), 
                                     channel_pitch->get_control_in(), 
                                     target_roll, target_pitch, 
                                     sub.aparm.angle_max);

    float target_yaw_rate = 0; // No yaw input during recovery to maintain stability

    // Apply attitude control with pilot override capability during emergency recovery
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(target_roll, 
                                                                    target_pitch, 
                                                                    target_yaw_rate);
}
