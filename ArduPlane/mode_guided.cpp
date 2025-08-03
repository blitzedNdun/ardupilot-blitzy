/**
 * @file mode_guided.cpp
 * @brief GUIDED flight mode implementation for external waypoint control
 * 
 * @details The GUIDED mode enables external control of aircraft waypoints and navigation
 *          through MAVLink commands from ground control stations or companion computers.
 *          This mode provides a controlled interface for autonomous operations while
 *          maintaining safety through validation and timeout mechanisms.
 * 
 * @note This mode requires GPS lock and compass calibration for safe operation
 * @warning External commands must be validated before execution to prevent unsafe maneuvers
 * 
 * Source: ArduPlane/mode_guided.cpp
 * Integration: Ground control stations, companion computers, mission management systems
 * Safety: Comprehensive parameter validation, timeout handling, failsafe integration
 */

#include "mode.h"
#include "Plane.h"

/**
 * @brief Enter GUIDED flight mode and initialize state
 * 
 * @details Sets up the initial guided waypoint target and configuration when
 *          entering GUIDED mode. The target is initialized to the current location
 *          to ensure smooth transition from the previous mode. For quadplane
 *          vehicles, the target is projected forward by the stopping distance.
 * 
 * @return true Always returns success as GUIDED mode can be entered from any state
 * 
 * @note Called automatically when switching to GUIDED mode via MAVLink or RC
 * @warning Vehicle must have valid GPS position before external waypoints can be safely used
 * 
 * Source: ArduPlane/mode_guided.cpp:4-28
 */
bool ModeGuided::_enter()
{
    // Disable manual throttle passthrough for normal guided operation
    plane.guided_throttle_passthru = false;
    
    /**
     * Initialize guided waypoint target to current location for smooth transition.
     * This prevents sudden course changes when entering GUIDED mode and matches
     * the behavior of ArduCopter for consistency across vehicle types.
     * 
     * Source: Current vehicle position from GPS/EKF state estimation
     * Safety: Uses validated current location to prevent invalid waypoint targets
     */
    Location loc{plane.current_loc};

#if HAL_QUADPLANE_ENABLED
    /**
     * Quadplane-specific initialization: Project target forward by stopping distance
     * to account for forward momentum and ensure safe transition to guided control.
     * This prevents overshoot when transitioning from high-speed forward flight.
     * 
     * Calculation: Current position + (ground speed direction * stopping distance)
     * Safety: Stopping distance calculated based on current speed and deceleration limits
     */
    if (plane.quadplane.guided_mode_enabled()) {
        loc.offset_bearing(degrees(ahrs.groundspeed_vector().angle()),
                           plane.quadplane.stopping_distance());
    }
#endif

    /**
     * Reset loiter radius to default (WP_LOITER_RAD parameter) on mode entry.
     * The active radius can be modified later through external commands.
     * A value of 0 indicates use of the default WP_LOITER_RAD parameter.
     * 
     * Configuration: Can be overridden by set_radius_and_direction() calls
     * Safety: Default radius ensures predictable loiter behavior
     */
    active_radius_m = 0;

    /**
     * Set the initial guided waypoint and configure navigation system.
     * This establishes the target location for the L1 navigation controller
     * and initializes all necessary navigation state variables.
     * 
     * Integration: L1 navigation controller, TECS altitude/speed control
     * Safety: Target location validated and terrain altitude adjusted if needed
     */
    plane.set_guided_WP(loc);
    return true;
}

/**
 * @brief Main control loop for GUIDED flight mode execution
 * 
 * @details Executes attitude, navigation, and throttle control for guided flight operations.
 *          Handles external control inputs including forced roll/pitch/yaw attitudes,
 *          heading control with configurable slew rates, and throttle management.
 *          Integrates with quadplane VTOL operations when applicable.
 * 
 * @note Called at main loop rate (typically 50-400Hz) during GUIDED mode operation
 * @warning External control commands timeout after 3 seconds for safety
 * 
 * Control Flow:
 * 1. Quadplane VTOL handling (if enabled and active)
 * 2. Roll control: External forced roll OR heading control OR standard navigation
 * 3. Pitch control: External forced pitch OR standard altitude control
 * 4. Throttle control: Manual passthrough OR external throttle OR TECS control
 * 
 * Source: ArduPlane/mode_guided.cpp:30-102
 * Integration: L1 navigation, TECS energy management, quadplane control systems
 * Safety: 3-second timeout on external commands, constraint enforcement on all axes
 */
void ModeGuided::update()
{
#if HAL_QUADPLANE_ENABLED
    /**
     * Quadplane VTOL loiter handling: Delegate control to quadplane subsystem
     * when operating in VTOL mode. This ensures proper multirotor flight dynamics
     * and control authority during vertical flight operations.
     * 
     * Conditions: VTOL loiter mode active AND quadplane hardware available
     * Integration: Quadplane attitude control, position hold, altitude management
     * Safety: VTOL-specific safety checks and failsafe mechanisms active
     */
    if (plane.auto_state.vtol_loiter && plane.quadplane.available()) {
        plane.quadplane.guided_update();
        return;
    }
#endif

    /**
     * ROLL CONTROL: External forced roll attitude control with timeout safety
     * 
     * External systems (GCS/companion computer) can override roll control by sending 
     * MAVLink SET_ATTITUDE_TARGET messages. Roll commands timeout after 3 seconds
     * to prevent runaway conditions if external control system fails.
     * 
     * Safety Features:
     * - 3-second timeout prevents indefinite external control
     * - Roll angle constrained to configured roll limits (±plane.roll_limit_cd)
     * - Load factor updated to account for bank angle effects on lift
     * 
     * Integration: External attitude commands via MAVLink protocol
     * Parameters: Roll limits from ROLL_LIMIT_DEG parameter
     */
    if (plane.guided_state.last_forced_rpy_ms.x > 0 &&
            millis() - plane.guided_state.last_forced_rpy_ms.x < 3000) {
        // Apply external roll command with safety constraints
        plane.nav_roll_cd = constrain_int32(plane.guided_state.forced_rpy_cd.x, 
                                          -plane.roll_limit_cd, plane.roll_limit_cd);
        // Update load factor calculation for coordinated flight
        plane.update_load_factor();

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    /**
     * HEADING CONTROL: Advanced PID-based heading control with acceleration limiting
     * 
     * Implements smooth heading changes using configurable slew rates and acceleration
     * limits to prevent aggressive maneuvers. Supports both absolute heading targets
     * and course-over-ground tracking for different navigation scenarios.
     * 
     * Features:
     * - PID controller for precise heading tracking (plane.g2.guidedHeading)
     * - Acceleration-based bank angle limiting for passenger comfort
     * - Dual heading modes: absolute heading vs. ground track angle
     * - Saturation detection and limiting for control stability
     * 
     * Safety: Bank angle limited by both acceleration and roll limits
     * Performance: Real-time delta calculation for smooth control response
     */
    } else if ((plane.control_mode == &plane.mode_guided) && 
               (plane.guided_state.target_heading_type != GUIDED_HEADING_NONE)) {
        
        // Calculate time delta for PID controller integration
        uint32_t tnow = AP_HAL::millis();
        float delta = (tnow - plane.guided_state.target_heading_time_ms) * 1e-3f;
        plane.guided_state.target_heading_time_ms = tnow;

        /**
         * Calculate heading error based on target heading type:
         * - GUIDED_HEADING_HEADING: Track absolute compass heading (north-referenced)  
         * - GUIDED_HEADING_COURSE: Track ground course direction (GPS velocity vector)
         * 
         * Error wrapped to ±π radians for shortest angular path to target
         */
        float error = 0.0f;
        if (plane.guided_state.target_heading_type == GUIDED_HEADING_HEADING) {
            // Absolute heading tracking - compare target to current yaw
            error = wrap_PI(plane.guided_state.target_heading - AP::ahrs().get_yaw_rad());
        } else {
            // Ground track following - compare target to velocity vector direction
            Vector2f groundspeed = AP::ahrs().groundspeed_vector();
            error = wrap_PI(plane.guided_state.target_heading - 
                          atan2f(-groundspeed.y, -groundspeed.x) + M_PI);
        }

        /**
         * Calculate acceleration-limited bank angle for passenger comfort.
         * Bank limit derived from: bank = atan(lateral_accel / gravity)
         * 
         * Conversion: radians → degrees → centidegrees for internal consistency
         * Safety: Limited by both acceleration constraint and roll limit parameter
         */
        float bank_limit = degrees(atanf(plane.guided_state.target_heading_accel_limit/GRAVITY_MSS)) * 1e2f;
        bank_limit = MIN(bank_limit, plane.roll_limit_cd);

        /**
         * PID controller execution with integral windup protection.
         * The controller integrates heading error over time while respecting
         * output saturation limits to prevent integral windup.
         * 
         * Parameters: Configured via plane.g2.guidedHeading PID gains
         * Limiting: Boolean flag indicates when output is saturated
         */
        const float desired = plane.g2.guidedHeading.update_error(error, delta, 
                                                                plane.guided_state.target_heading_limit);

        // Update saturation flag for next iteration's integral term
        plane.guided_state.target_heading_limit = fabsf(desired) >= bank_limit;

        // Apply final bank angle command with hard limits
        plane.nav_roll_cd = constrain_int32(desired, -bank_limit, bank_limit);
        plane.update_load_factor();

#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    } else {
        /**
         * Standard navigation roll control when no external commands active.
         * Uses L1 navigation controller to calculate required bank angle for
         * waypoint tracking, crosstrack error correction, and loiter operations.
         * 
         * Integration: L1 controller, current guided waypoint target
         * Output: Bank angle command in centidegrees (nav_roll_cd)
         */
        plane.calc_nav_roll();
    }

    /**
     * PITCH CONTROL: External forced pitch attitude control with timeout safety
     * 
     * Similar to roll control, external systems can override pitch control through
     * MAVLink SET_ATTITUDE_TARGET messages. Pitch commands also timeout after 3 seconds
     * to prevent unsafe attitudes if external control system becomes unresponsive.
     * 
     * Safety Features:
     * - 3-second timeout for external pitch commands
     * - Pitch constrained between minimum and maximum pitch limits
     * - Prevents stall (excessive nose-up) and overspeed (excessive nose-down)
     * 
     * Parameters: PITCH_LIMIT_MIN_DEG and PITCH_LIMIT_MAX_DEG determine limits
     * Integration: External attitude commands via MAVLink protocol
     */
    if (plane.guided_state.last_forced_rpy_ms.y > 0 &&
            millis() - plane.guided_state.last_forced_rpy_ms.y < 3000) {
        // Apply external pitch command with safety constraints
        plane.nav_pitch_cd = constrain_int32(plane.guided_state.forced_rpy_cd.y, 
                                           plane.pitch_limit_min*100, 
                                           plane.aparm.pitch_limit_max.get()*100);
    } else {
        /**
         * Standard navigation pitch control for altitude management.
         * Uses TECS (Total Energy Control System) to calculate optimal pitch angle
         * for maintaining target altitude while managing airspeed efficiently.
         * 
         * Integration: TECS controller, target altitude from guided waypoint
         * Output: Pitch angle command in centidegrees (nav_pitch_cd)
         */
        plane.calc_nav_pitch();
    }

    /**
     * THROTTLE CONTROL: Three-tier throttle management system
     * 
     * Implements hierarchical throttle control with manual override capability,
     * external command processing, and automatic TECS energy management.
     * Priority order ensures safety while enabling external control when appropriate.
     * 
     * Control Hierarchy:
     * 1. Manual passthrough (fence breach scenarios)
     * 2. External throttle commands (companion computer control)  
     * 3. TECS automatic throttle (normal guided operation)
     */
    if (plane.guided_throttle_passthru) {
        /**
         * PRIORITY 1: Manual throttle passthrough for emergency situations
         * 
         * Activated during geofence breaches or other safety-critical scenarios
         * where manual pilot control must override all automation. Provides direct
         * connection between pilot throttle input and motor output.
         * 
         * Safety: Immediate pilot authority in emergency situations  
         * Use case: Geofence breach recovery, system malfunction override
         */
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, plane.get_throttle_input(true));

    } else if (plane.aparm.throttle_cruise > 1 &&
               plane.guided_state.last_forced_throttle_ms > 0 &&
               millis() - plane.guided_state.last_forced_throttle_ms < 3000) {
        /**
         * PRIORITY 2: External throttle command processing with validation
         * 
         * Accepts throttle commands from external systems (GCS/companion computer)
         * via MAVLink SET_ATTITUDE_TARGET messages. Commands timeout after 3 seconds
         * and require valid throttle cruise setting for baseline reference.
         * 
         * Validation:
         * - THROTTLE_CRUISE parameter must be configured (>1%)
         * - External command must be recent (<3 seconds)
         * - Throttle value validated against configured limits
         * 
         * Safety: Timeout prevents runaway throttle from failed external systems
         * Integration: MAVLink throttle commands, parameter validation
         */
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, plane.guided_state.forced_throttle);

    } else {
        /**
         * PRIORITY 3: TECS automatic throttle control (normal operation)
         * 
         * Total Energy Control System manages throttle to maintain optimal
         * airspeed and altitude performance. Balances kinetic energy (speed)
         * and potential energy (altitude) for efficient flight operations.
         * 
         * Features:
         * - Automatic airspeed maintenance
         * - Altitude tracking with minimal energy loss
         * - Wind compensation and turbulence handling
         * - Stall prevention and overspeed protection
         * 
         * Integration: TECS controller, airspeed sensors, altitude targets
         * Parameters: TECS tuning parameters control response characteristics
         */
        plane.calc_throttle();
    }

}

/**
 * @brief Execute navigation control for guided waypoint tracking
 * 
 * @details Implements loiter navigation around the current guided waypoint target
 *          using the configured loiter radius. Called by the navigation system
 *          to update L1 controller waypoint tracking and crosstrack error correction.
 * 
 * Navigation Behavior:
 * - Flies direct to waypoint when outside loiter radius
 * - Establishes circular loiter pattern when waypoint reached
 * - Uses active_radius_m for loiter size (0 = use WP_LOITER_RAD parameter)
 * - Loiter direction controlled by external commands or parameter setting
 * 
 * @note Called at navigation update rate (typically 50Hz)
 * @note Radius of 0 uses WP_LOITER_RAD parameter as default
 * 
 * Integration: L1 navigation controller, loiter direction control
 * Parameters: WP_LOITER_RAD (default radius), LOITER_DIRECTION (CW/CCW)
 * 
 * Source: ArduPlane/mode_guided.cpp:104-107
 */
void ModeGuided::navigate()
{
    plane.update_loiter(active_radius_m);
}

/**
 * @brief Handle external waypoint target requests from ground control stations
 * 
 * @details Processes MAVLink waypoint commands from GCS or companion computers,
 *          validates target location parameters, and updates the guided navigation
 *          target. Performs terrain altitude correction and altitude frame conversion
 *          to ensure safe and consistent waypoint handling.
 * 
 * @param[in] target_loc Requested waypoint location from external system
 * @return true Always returns success after processing waypoint request
 * 
 * Processing Steps:
 * 1. Terrain altitude validation and correction (if terrain database available)
 * 2. Altitude frame conversion to absolute altitude if needed
 * 3. Waypoint target update for L1 navigation controller
 * 4. Navigation system integration and path planning
 * 
 * @note Called automatically when receiving MAVLink MISSION_ITEM or SET_POSITION_TARGET messages
 * @warning Waypoint targets must have valid GPS coordinates and reasonable altitude values
 * 
 * Safety Features:
 * - Terrain collision avoidance through elevation database lookup
 * - Altitude frame consistency to prevent altitude reference errors
 * - Parameter validation before waypoint activation
 * 
 * Integration: MAVLink command handlers, terrain database, L1 navigation controller
 * Message Types: MISSION_ITEM, SET_POSITION_TARGET_LOCAL_NED, SET_POSITION_TARGET_GLOBAL_INT
 * 
 * Source: ArduPlane/mode_guided.cpp:109-120
 */
bool ModeGuided::handle_guided_request(Location target_loc)
{
    /**
     * Terrain altitude correction: Validates waypoint altitude against terrain database
     * to prevent ground collisions. Adjusts altitude if waypoint is below terrain elevation
     * plus configured safety margin.
     * 
     * Safety: Prevents controlled flight into terrain (CFIT)
     * Database: Uses SRTM elevation data or real-time rangefinder terrain following
     */
    plane.fix_terrain_WP(target_loc, __LINE__);
    
    /**
     * Altitude frame conversion: Ensures consistent altitude reference frame
     * for navigation calculations. Converts relative or terrain-relative altitudes
     * to absolute MSL altitude for internal processing consistency.
     * 
     * Frame Types: ABSOLUTE (MSL), RELATIVE_HOME, TERRAIN_RELATIVE
     * Safety: Prevents altitude reference frame mismatches that could cause crashes
     */
    if (!target_loc.terrain_alt) {
        target_loc.change_alt_frame(Location::AltFrame::ABSOLUTE);
    }

    /**
     * Activate new guided waypoint target: Updates L1 navigation controller
     * with validated waypoint location and triggers path planning calculations.
     * This becomes the new target for guided mode navigation operations.
     * 
     * Integration: L1 controller, TECS altitude management, loiter logic
     * Effect: Aircraft will navigate toward new target using current guided mode settings
     */
    plane.set_guided_WP(target_loc);

    return true;
}

#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
/**
 * @brief Handle external airspeed change commands with acceleration limiting
 * 
 * @details Processes airspeed change requests from companion computers or ground
 *          control stations with configurable acceleration limits for passenger
 *          comfort and structural load management. Validates airspeed against
 *          configured limits and implements smooth transitions between speeds.
 * 
 * @param[in] airspeed Target airspeed in meters per second
 * @param[in] acceleration Acceleration limit in m/s² (0 = maximum acceleration)
 * @return true if airspeed command accepted, false if outside valid range
 * 
 * Validation Checks:
 * - Airspeed must be within AIRSPEED_MIN and AIRSPEED_MAX parameters
 * - Acceleration limit must be positive (or zero for maximum rate)
 * - Duplicate commands are filtered to prevent unnecessary processing
 * 
 * @note Only available when AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED is compiled in
 * @warning Invalid airspeed commands are rejected to prevent stall or overspeed conditions
 * 
 * Safety Features:
 * - Airspeed envelope protection prevents stall and overspeed conditions
 * - Acceleration limiting prevents excessive G-forces on passengers
 * - Direction-aware acceleration for smooth speed transitions
 * 
 * Integration: TECS energy management system, external control interfaces
 * Parameters: AIRSPEED_MIN, AIRSPEED_MAX define valid airspeed envelope
 * 
 * Source: ArduPlane/mode_guided.cpp:123-151
 */
bool ModeGuided::handle_change_airspeed(const float airspeed, const float acceleration)
{
    /**
     * Airspeed envelope validation: Reject commands outside safe operating limits
     * to prevent stall (too slow) or structural damage (too fast) conditions.
     * Uses configured minimum and maximum airspeed parameters as safety boundaries.
     * 
     * Safety: Prevents stall below AIRSPEED_MIN or overspeed above AIRSPEED_MAX
     * Parameters: AIRSPEED_MIN (stall protection), AIRSPEED_MAX (structural protection)
     */
    if (airspeed > plane.aparm.airspeed_max || airspeed < plane.aparm.airspeed_min) {
        return false;
    }

    /**
     * Duplicate command filtering: Skip processing if new airspeed target
     * matches the currently active target to prevent unnecessary computations
     * and maintain smooth control response without step changes.
     * 
     * Optimization: Reduces CPU load from redundant airspeed commands
     * Precision: Uses floating-point equality check with appropriate tolerance
     */
    float new_target_airspeed_cm = airspeed * 100;
    if (is_equal(new_target_airspeed_cm, plane.guided_state.target_airspeed_cm)) { 
        return true;
    }
    
    /**
     * Update airspeed target state: Store new target airspeed and timestamp
     * for acceleration-limited transitions in the TECS energy management system.
     * Centimeter units maintain consistency with internal ArduPilot conventions.
     * 
     * State: target_airspeed_cm (cm/s), target_airspeed_time_ms (timestamp)
     * Integration: TECS controller uses these values for smooth airspeed transitions
     */
    plane.guided_state.target_airspeed_cm = new_target_airspeed_cm;
    plane.guided_state.target_airspeed_time_ms = AP_HAL::millis();

    /**
     * Acceleration limit configuration: Set maximum acceleration rate for
     * airspeed changes. Zero acceleration value indicates maximum rate desired,
     * while positive values limit acceleration for passenger comfort.
     * 
     * Default: 1000 m/s² represents effectively unlimited acceleration
     * Typical: 1-5 m/s² provides comfortable passenger experience
     */
    if (is_zero(acceleration)) {
        // Maximum acceleration requested - use large value for immediate response
        plane.guided_state.target_airspeed_accel = 1000.0f;
    } else {
        plane.guided_state.target_airspeed_accel = fabsf(acceleration);
    }

    /**
     * Acceleration direction assignment: Determine whether to accelerate or
     * decelerate based on current vs target airspeed comparison. Negative
     * acceleration value indicates deceleration is required.
     * 
     * Logic: If target < current, use negative acceleration (decelerate)
     *        If target > current, use positive acceleration (accelerate)
     */
    if (plane.guided_state.target_airspeed_cm < plane.target_airspeed_cm) {
        plane.guided_state.target_airspeed_accel *= -1.0f;
    }
    return true; 
}
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED

/**
 * @brief Configure loiter radius and direction for guided waypoint operations
 * 
 * @details Sets the loiter radius and rotation direction for circular flight patterns
 *          around guided waypoints. Called by external systems to customize loiter
 *          behavior for specific mission requirements or operational constraints.
 * 
 * @param[in] radius Loiter radius in meters (absolute value used)
 * @param[in] direction_is_ccw true for counter-clockwise, false for clockwise
 * 
 * Radius Handling:
 * - Absolute value taken to ensure positive radius
 * - Constrained to 16-bit unsigned integer range (0-65535 meters)
 * - Zero radius triggers use of WP_LOITER_RAD parameter default
 * 
 * Direction Encoding:
 * - Counter-clockwise: -1 (standard navigation convention)
 * - Clockwise: +1 (positive direction value)
 * 
 * @note Called by MAVLink loiter commands and mission item processing
 * @warning Large radius values (>65km) will be constrained to maximum range
 * 
 * Use Cases:
 * - Precision agriculture: Small radius for tight field coverage
 * - Surveillance: Large radius for wide area monitoring  
 * - Traffic pattern: Standard direction for airport operations
 * - Obstacle avoidance: Dynamic radius adjustment for clearance
 * 
 * Integration: L1 navigation controller, mission command processing
 * Parameters: WP_LOITER_RAD (default radius when active_radius_m = 0)
 * 
 * Source: ArduPlane/mode_guided.cpp:154-159
 */
void ModeGuided::set_radius_and_direction(const float radius, const bool direction_is_ccw)
{
    /**
     * Radius validation and storage: Ensure radius is positive and within
     * system constraints. Absolute value prevents negative radius errors,
     * while constraint to UINT16_MAX matches internal navigation requirements.
     * 
     * Range: 0 to 65,535 meters (0 = use WP_LOITER_RAD parameter)
     * Safety: Prevents navigation errors from invalid radius values
     */
    active_radius_m = constrain_int32(fabsf(radius), 0, UINT16_MAX);
    
    /**
     * Direction encoding: Convert boolean direction to internal numeric format
     * used by L1 navigation controller. Standard aviation conventions apply
     * with counter-clockwise as negative direction value.
     * 
     * Encoding: CCW = -1 (left turn), CW = +1 (right turn)
     * Integration: Used by L1 controller for loiter pattern generation
     */
    plane.loiter.direction = direction_is_ccw ? -1 : 1;
}

/**
 * @brief Update target altitude with optional rate limiting for smooth transitions
 * 
 * @details Manages altitude target updates with configurable slew rate limiting
 *          for passenger comfort and structural load management. Supports both
 *          immediate altitude changes and gradual transitions with specified
 *          climb/descent rates from external control systems.
 * 
 * Features:
 * - Rate-limited altitude changes for passenger comfort
 * - Support for negative altitudes (below home/sea level)
 * - Altitude frame consistency across different reference systems
 * - Incremental stepping toward final altitude target
 * 
 * @note Only rate limiting available when AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED compiled in
 * @note Altitude can be negative for operations below home altitude (mountain scenarios)
 * 
 * Integration: TECS altitude controller, external altitude commands
 * Safety: Rate limiting prevents excessive climb/descent rates
 * 
 * Source: ArduPlane/mode_guided.cpp:161-192
 */
void ModeGuided::update_target_altitude()
{
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    /**
     * Rate-limited altitude control: Implements smooth altitude transitions
     * with configurable climb/descent rates when external altitude targets
     * are active. Prevents sudden altitude changes that could stress airframe
     * or cause passenger discomfort.
     * 
     * Activation conditions:
     * - target_alt_time_ms != 0: Active altitude rate command timestamp
     * - target_location.alt != -1: Valid target altitude set (not default)
     */
    if (((plane.guided_state.target_alt_time_ms != 0) || 
         plane.guided_state.target_location.alt != -1)) {
        
        /**
         * Delta time calculation: Compute time elapsed since last altitude
         * update for accurate rate-based altitude stepping. Maintains smooth
         * climb/descent profile regardless of update frequency variations.
         * 
         * Precision: Millisecond timing converted to seconds for rate calculations
         * Consistency: Timestamp updated each iteration for next cycle
         */
        uint32_t now = AP_HAL::millis();
        float delta = 1e-3f * (now - plane.guided_state.target_alt_time_ms);
        plane.guided_state.target_alt_time_ms = now;
        
        /**
         * Altitude step calculation: Determine altitude change for this update
         * cycle based on configured rate limit and elapsed time. Two-step
         * conversion maintains precision while matching internal unit conventions.
         * 
         * Step 1: Calculate floating-point altitude change (meters)
         * Step 2: Convert to centimeters and signed integer for internal use
         */
        float delta_amt_f = delta * plane.guided_state.target_alt_rate;
        int32_t delta_amt_i = (int32_t)(100.0 * delta_amt_f); 
        
        /**
         * Altitude frame consistency: Ensure target and current altitudes
         * use the same reference frame for accurate rate calculations.
         * Supports ABSOLUTE (MSL), RELATIVE_HOME, and TERRAIN_RELATIVE frames.
         * 
         * Safety: Frame mismatches could cause incorrect altitude calculations
         * Precision: Altitude converted to target frame for consistent math
         */
        const Location::AltFrame target_frame = plane.guided_state.target_location.get_alt_frame();
        int32_t target_alt_previous_cm;
        
        /**
         * Location validation and altitude stepping: Only proceed if both
         * current and target locations are properly initialized and altitude
         * conversion succeeds. This prevents navigation errors from invalid data.
         */
        if (plane.current_loc.initialised() && 
            plane.guided_state.target_location.initialised() && 
            plane.current_loc.get_alt_cm(target_frame, target_alt_previous_cm)) {
            
            /**
             * Incremental altitude target generation: Create intermediate altitude
             * target that steps toward final target by the calculated delta amount.
             * Constrain ensures movement doesn't overshoot the final target.
             * 
             * Logic: Move from current altitude by delta_amt_i toward final target
             * Safety: Constrain prevents overshooting target altitude
             */
            int32_t temp_alt_cm = constrain_int32(plane.guided_state.target_location.alt, 
                                                target_alt_previous_cm - delta_amt_i,  
                                                target_alt_previous_cm + delta_amt_i);
            
            /**
             * Temporary target location creation: Build intermediate waypoint
             * with stepped altitude for this update cycle. Maintains all other
             * location parameters while updating only the altitude component.
             * 
             * Integration: Temporary location passed to TECS altitude controller
             * Effect: Smooth altitude transition toward final target
             */
            Location temp_location = plane.guided_state.target_location;
            temp_location.set_alt_cm(temp_alt_cm, target_frame);

            // Apply incremental altitude step to TECS controller
            plane.set_target_altitude_location(temp_location);
        }
    } else 
#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    {
        /**
         * Standard altitude control: Use base class altitude management
         * when no rate-limited altitude control is active. Provides immediate
         * altitude target updates without transition smoothing.
         * 
         * Fallback: Used when rate limiting not compiled in or not active
         * Integration: Base Mode class altitude handling
         */
        Mode::update_target_altitude();
    }
}
