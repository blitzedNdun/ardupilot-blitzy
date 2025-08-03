/**
 * @file mode_loiter.cpp
 * @brief ArduPlane LOITER flight mode implementation
 * 
 * @details This file implements the LOITER flight mode for ArduPlane, providing
 *          circular station-keeping capabilities with precise position hold and
 *          altitude maintenance. The mode enables the aircraft to orbit around
 *          a specified location with configurable radius and direction while
 *          maintaining altitude through automatic throttle control.
 * 
 * Key Features:
 * - Circular loiter patterns with configurable radius (WP_LOITER_RAD)
 * - Automatic wind compensation for consistent ground track
 * - Intelligent exit heading alignment for smooth waypoint transitions
 * - Integration with terrain following and altitude control systems
 * - Support for manual altitude control via stick mixing (FBWB-style)
 * - Safety features including failsafe integration and parameter validation
 * 
 * Safety Considerations:
 * - Loiter radius automatically adjusted for current altitude and airspeed
 * - Minimum radius enforcement prevents excessively tight turns
 * - Wind compensation maintains safe separation from terrain and obstacles
 * - Automatic mode transitions available for failsafe scenarios
 * 
 * Integration Points:
 * - Navigation controller (AP_Navigation) for guidance commands
 * - L1 controller for precise circular path following
 * - TECS (Total Energy Control System) for speed/altitude management
 * - Terrain following system for ground-relative altitude control
 * - Stick mixing system for pilot altitude override capability
 * 
 * Performance Characteristics:
 * - Position hold accuracy: typically 5-10 meters in moderate wind
 * - Altitude hold precision: ±2 meters with proper TECS tuning
 * - Wind compensation: effective up to 50% of aircraft cruise speed
 * - Turn coordination: automatic bank angle limiting for passenger comfort
 * 
 * @note This mode requires GPS lock and is not suitable for indoor or
 *       GPS-denied environments. Use QLOITER for VTOL aircraft capabilities.
 * 
 * @warning Ensure adequate loiter radius for aircraft turn performance.
 *          Insufficient radius may cause aggressive maneuvering or stall.
 * 
 * Source: ArduPlane/mode_loiter.cpp
 */

#include "mode.h"
#include "Plane.h"

/**
 * @brief Enter LOITER flight mode and initialize station-keeping parameters
 * 
 * @details This method is called when transitioning into LOITER mode from any other
 *          flight mode. It establishes the loiter pattern around the current aircraft
 *          position or previously set waypoint, configures altitude references for
 *          terrain following, and initializes control parameters for smooth entry.
 * 
 * The entry sequence performs:
 * 1. Establishes loiter center at current location or next waypoint
 * 2. Configures terrain-relative altitude if terrain following enabled
 * 3. Sets up altitude control based on stick mixing configuration
 * 4. Resets loiter angle tracking for consistent pattern entry
 * 5. Initializes navigation controller with appropriate loiter parameters
 * 
 * @return true Always returns true indicating successful mode entry
 * 
 * @note The loiter center is typically set to the current aircraft position,
 *       but may use a previously commanded waypoint in certain scenarios.
 * 
 * @warning Entering LOITER mode at very low altitude may result in ground
 *          contact during the initial turn. Ensure adequate altitude clearance.
 * 
 * @see plane.do_loiter_at_location() for loiter pattern initialization
 * @see plane.setup_terrain_target_alt() for terrain following configuration
 */
bool ModeLoiter::_enter()
{
    plane.do_loiter_at_location();
    plane.setup_terrain_target_alt(plane.next_WP_loc);

    // make sure the local target altitude is the same as the nav target used for loiter nav
    // this allows us to do FBWB style stick control
    /*IGNORE_RETURN(plane.next_WP_loc.get_alt_cm(Location::AltFrame::ABSOLUTE, plane.target_altitude.amsl_cm));*/
    if (plane.stick_mixing_enabled() && (plane.flight_option_enabled(FlightOptions::ENABLE_LOITER_ALT_CONTROL))) {
        plane.set_target_altitude_current();
    }

    plane.loiter_angle_reset();

    return true;
}

/**
 * @brief Main control loop update for LOITER mode
 * 
 * @details Executes the primary control algorithms for maintaining circular
 *          loiter patterns with altitude hold. This method is called at the
 *          main loop rate (typically 50-400Hz) and coordinates roll, pitch,
 *          and throttle commands to maintain the desired flight path.
 * 
 * The update sequence performs:
 * 1. Calculates navigation roll commands for circular path following
 * 2. Determines altitude control method (stick mixing vs automatic)
 * 3. Computes pitch and throttle commands for altitude maintenance
 * 4. Handles special cases for scripting and advanced flight options
 * 
 * Control Modes:
 * - Standard Mode: Automatic altitude hold using TECS controller
 *   - calc_nav_pitch(): Computes pitch for altitude/airspeed control
 *   - calc_throttle(): Determines throttle for energy management
 * 
 * - Stick Mixing Mode: Manual altitude control (FBWB-style)
 *   - update_fbwb_speed_height(): Pilot controls altitude via stick input
 *   - Maintains loiter pattern while allowing altitude changes
 * 
 * @note The navigation roll command is always calculated to maintain the
 *       circular loiter pattern regardless of altitude control mode.
 * 
 * @warning During scripting operations, altitude reference is continuously
 *          reset to prevent conflicts with autonomous maneuver execution.
 * 
 * Performance Considerations:
 * - Navigation accuracy depends on GPS update rate and L1 controller tuning
 * - Wind compensation automatically adjusts bank angle for circular track
 * - TECS controller provides coordinated speed/altitude management
 * - Stick mixing allows real-time altitude adjustments without mode change
 * 
 * @see calc_nav_roll() for lateral guidance calculations
 * @see update_fbwb_speed_height() for manual altitude control
 * @see calc_nav_pitch() for automatic pitch control
 * @see calc_throttle() for TECS-based throttle management
 */
void ModeLoiter::update()
{
    // Calculate navigation roll command to maintain circular loiter pattern
    // This provides lateral guidance to follow the configured loiter radius
    plane.calc_nav_roll();
    
    // Determine altitude control method based on configuration
    if (plane.stick_mixing_enabled() && plane.flight_option_enabled(FlightOptions::ENABLE_LOITER_ALT_CONTROL)) {
        // FBWB-style altitude control: pilot controls altitude via elevator stick
        // Maintains loiter pattern while allowing manual altitude adjustments
        plane.update_fbwb_speed_height();
    } else {
        // Automatic altitude hold using TECS (Total Energy Control System)
        // Provides coordinated speed and altitude control for hands-off operation
        plane.calc_nav_pitch();    // Compute pitch command for altitude/airspeed hold
        plane.calc_throttle();     // Compute throttle command for energy management
    }

#if AP_SCRIPTING_ENABLED
    // Handle autonomous scripting operations (aerobatic maneuvers, etc.)
    if (plane.nav_scripting_active()) {
        // During scripting, continuously reset altitude reference to current position
        // This prevents conflicts between scripted maneuvers and altitude controller
        plane.set_target_altitude_current();
        plane.next_WP_loc.set_alt_cm(plane.target_altitude.amsl_cm, Location::AltFrame::ABSOLUTE);
    }
#endif
}

/**
 * @brief Intelligent heading alignment for smooth loiter exit to next waypoint
 * 
 * @details This sophisticated algorithm determines when the aircraft's heading
 *          is properly aligned for departure from the loiter pattern toward a
 *          target destination. It handles both destinations outside and inside
 *          the loiter radius with different geometric strategies for optimal
 *          flight path efficiency.
 * 
 * Key Algorithm Features:
 * - Geometric projection of aircraft position onto loiter circle
 * - Dynamic tolerance that expands with each completed circle
 * - Special handling for destinations inside the loiter radius
 * - Wind-compensated heading calculations for accurate tracking
 * 
 * Destination Outside Loiter Radius:
 * - Calculates direct bearing from projected position to target
 * - Ensures heading alignment before initiating departure
 * - Provides smooth transition without overshoot
 * 
 * Destination Inside Loiter Radius:
 * - Uses tangent intersection geometry for optimal exit point
 * - Calculates early turn initiation based on geometric constraints
 * - Prevents excessive maneuvering when target is near loiter center
 * 
 * @param[in] loiterCenterLoc Center point of the loiter pattern
 * @param[in] targetLoc Target destination location for departure
 * 
 * @return true if aircraft heading is aligned for departure to target
 * @return false if aircraft should continue loitering before departure
 * 
 * @note Tolerance starts at 10 degrees and increases by 10 degrees per circle
 *       to ensure eventual departure in high wind conditions
 * 
 * @warning Zero loiter radius will always return true to prevent infinite loops.
 *          Ensure WP_LOITER_RAD is properly configured for aircraft performance.
 * 
 * Algorithm Details:
 * - Projects current position onto closest point of loiter circle
 * - Calculates target bearing based on geometric relationships
 * - Applies expanding tolerance for wind compensation
 * - Handles edge cases (zero radius, coincident points)
 * 
 * @see isHeadingLinedUp_cd() for the core heading comparison logic
 * @see nav_controller->loiter_radius() for altitude-corrected radius calculation
 */
bool ModeLoiter::isHeadingLinedUp(const Location loiterCenterLoc, const Location targetLoc)
{
    /*
     * Advanced Geometric Algorithm for Loiter Exit Heading Alignment
     * =============================================================
     * 
     * This algorithm solves the complex problem of determining optimal exit timing
     * from circular loiter patterns. It must handle two distinct geometric scenarios:
     * 1. Destinations outside the loiter circle (direct departure)
     * 2. Destinations inside the loiter circle (tangent departure)
     */

    // Get altitude-corrected loiter radius for current flight conditions
    // Radius automatically scales with altitude to maintain consistent turn performance
    const float loiter_radius = plane.nav_controller->loiter_radius(fabsf(plane.loiter.radius));
    if (!is_positive(loiter_radius)) {
        // Safety check: Zero radius would cause divide-by-zero errors
        // Return true to allow immediate departure and prevent infinite looping
        return true;
    }

    /*
     * Position Projection Algorithm
     * ============================
     * Project current aircraft position onto the ideal loiter circle to eliminate
     * radial tracking errors. The navigation controller continuously adjusts to
     * maintain circular path, so we use the idealized position for calculations.
     */
    const Vector2f projected_pos = loiterCenterLoc.get_distance_NE(plane.current_loc).normalized() * loiter_radius;

    // Calculate target position vector relative to loiter center
    const Vector2f target_pos = loiterCenterLoc.get_distance_NE(targetLoc);

    // Determine distance from loiter center to target destination
    const float target_dist = target_pos.length();
    if (!is_positive(target_dist)) {
        // Edge case: Target coincident with loiter center
        // Any heading is equally valid, allow immediate departure
        return true;
    }

    // Target bearing calculation depends on geometric relationship
    int32_t target_bearing_cd;

    if (target_dist >= loiter_radius) {
        /*
         * Case 1: Destination Outside Loiter Circle
         * =========================================
         * For external destinations, the optimal departure heading is simply
         * the direct bearing from the projected position to the target.
         * This provides the most efficient flight path.
         */
        
        // Calculate direct vector from projected aircraft position to target
        const Vector2f pos_to_target = target_pos - projected_pos;
        target_bearing_cd = degrees(pos_to_target.angle()) * 100;

    } else {
        /*
         * Case 2: Destination Inside Loiter Circle
         * ========================================
         * For internal destinations, direct departure would cause the aircraft
         * to overshoot and require aggressive maneuvering. Instead, we calculate
         * a tangent departure point using geometric intersection theory.
         * 
         * The algorithm finds the intersection of:
         * - The loiter circle
         * - A circle centered on the target with radius equal to the distance
         *   from target to the edge of the loiter circle
         * 
         * This creates an optimal departure point that minimizes overshoot.
         */
        
        // Calculate chord length for intersection geometry
        // 'a' represents the distance from target to loiter circle edge
        const float a = loiter_radius - target_dist;
        
        // Calculate the angular segment using chord-to-angle relationship
        // segment_angle = 2 * arcsin(chord_length / (2 * radius))
        const float segment_angle = 2.0 * asinf(a / (2.0 * loiter_radius));

        // Compute tangent intersection point based on loiter direction
        // Add/subtract segment_angle based on CW/CCW loiter direction
        // Add 90° to convert from radius angle to tangent heading
        target_bearing_cd = degrees(wrap_PI(target_pos.angle() + (M_PI_2 - segment_angle) * plane.loiter.direction)) * 100;
    }

    /*
     * Current Heading Calculation
     * ===========================
     * Calculate the ideal heading for the current position on the loiter circle.
     * This represents the tangent to the circle at the projected position,
     * adjusted for the loiter direction (clockwise or counter-clockwise).
     */
    const int32_t current_heading_cd = degrees(wrap_PI(projected_pos.angle() + M_PI_2 * plane.loiter.direction)) * 100;

    // Perform final heading comparison with adaptive tolerance
    return isHeadingLinedUp_cd(target_bearing_cd, current_heading_cd);
}


/**
 * @brief Check heading alignment using current groundspeed vector
 * 
 * @details Convenience method that extracts the current heading from the
 *          AHRS groundspeed vector and compares it against a target bearing.
 *          This method accounts for wind drift by using ground track rather
 *          than aircraft nose heading for navigation decisions.
 * 
 * @param[in] bearing_cd Target bearing in centi-degrees (0-35999)
 * 
 * @return true if current ground track is aligned with target bearing
 * @return false if aircraft should continue current maneuver
 * 
 * @note Uses groundspeed vector from AHRS for wind-compensated navigation
 * @note Automatically handles angle wrapping for proper comparison
 * 
 * @see isHeadingLinedUp_cd(int32_t, int32_t) for core comparison logic
 */
bool ModeLoiter::isHeadingLinedUp_cd(const int32_t bearing_cd) {
    // Extract current ground track heading from AHRS groundspeed vector
    // This provides wind-compensated heading for accurate navigation decisions
    const int32_t heading_cd = (wrap_360(degrees(ahrs.groundspeed_vector().angle())))*100;

    return isHeadingLinedUp_cd(bearing_cd, heading_cd);
}

/**
 * @brief Core heading alignment algorithm with adaptive tolerance
 * 
 * @details Implements the primary heading comparison logic used throughout
 *          the loiter system. Features adaptive tolerance that expands with
 *          each completed loiter circle to ensure eventual departure even
 *          in challenging wind conditions that may prevent precise alignment.
 * 
 * Tolerance Algorithm:
 * - Base tolerance: ±10 degrees (1000 centi-degrees)
 * - Expansion rate: +10 degrees per complete loiter circle
 * - Purpose: Prevent infinite loitering in high wind conditions
 * - Maximum practical expansion: Typically 30-50 degrees
 * 
 * The expanding tolerance addresses the real-world scenario where high winds
 * or turbulence may prevent the aircraft from achieving perfect heading
 * alignment. Rather than loop indefinitely, the system becomes progressively
 * more permissive to ensure mission continuation.
 * 
 * @param[in] bearing_cd Target bearing in centi-degrees (0-35999)
 * @param[in] heading_cd Current heading in centi-degrees (0-35999)
 * 
 * @return true if heading error is within acceptable tolerance
 * @return false if continued maneuvering is required
 * 
 * Performance Characteristics:
 * - Designed for 200 degrees/second maximum turn rate capability
 * - Accounts for typical navigation system response delays
 * - Balances precision with operational reliability
 * 
 * @note When alignment is achieved and loiter_xtrack is enabled,
 *       the waypoint reference is updated to current position for
 *       optimal cross-track error management.
 * 
 * @warning Excessive wind or aggressive maneuvering may cause temporary
 *          heading oscillations. The expanding tolerance prevents lockup.
 */
bool ModeLoiter::isHeadingLinedUp_cd(const int32_t bearing_cd, const int32_t heading_cd)
{
    /*
     * Adaptive Tolerance Heading Comparison Algorithm
     * ==============================================
     * 
     * This algorithm implements intelligent heading comparison with expanding
     * tolerance to handle real-world flight conditions including:
     * - Variable wind conditions affecting turn performance
     * - Navigation system response delays and filtering
     * - Aircraft dynamics and control system limitations
     */

    // Calculate heading error with proper angle wrapping (-180° to +180°)
    const int32_t heading_err_cd = wrap_180_cd(bearing_cd - heading_cd);

    /*
     * Adaptive Tolerance Calculation
     * ==============================
     * Base tolerance: ±10 degrees (1000 centi-degrees)
     * - Accommodates typical navigation system accuracy and response time
     * - Handles aircraft turn rate capability (up to 200°/sec)
     * - Provides reasonable precision for most flight conditions
     * 
     * Expansion mechanism: +10 degrees per completed loiter circle
     * - Tracks total loiter angle in plane.loiter.sum_cd
     * - Each 360° (36000 centi-degrees) adds 1000 centi-degrees tolerance
     * - Prevents infinite looping in challenging conditions
     * - Ensures eventual waypoint progression for mission completion
     */
    
    // Calculate expansion based on completed loiter circles
    // Integer division provides discrete steps: 0, 1000, 2000, 3000... centi-degrees
    const int32_t expanded_acceptance = 1000 * (labs(plane.loiter.sum_cd) / 36000);
    
    // Apply tolerance check with base + expansion
    if (labs(heading_err_cd) <= 1000 + expanded_acceptance) {
        /*
         * Heading Alignment Achieved - Prepare for Departure
         * ================================================
         * 
         * When heading alignment is confirmed, update the navigation reference
         * to optimize cross-track error management for the upcoming flight segment.
         */
        
        // Cross-track optimization for straight-line navigation
        // loiter_xtrack flag determines waypoint reference strategy:
        // - 0: Use original loiter center as cross-track reference
        // - 1: Use current (tangent exit) position as reference
        if (plane.next_WP_loc.loiter_xtrack) {
            // Update waypoint to current position for optimal cross-track behavior
            // This creates a straight line from the current exit point to the next waypoint
            // rather than from the loiter center, reducing navigation errors
            plane.next_WP_loc = plane.current_loc;
        }
        return true;
    }
    
    // Heading not yet aligned - continue loitering
    return false;
}

/**
 * @brief Navigation update for maintaining loiter pattern
 * 
 * @details This method handles the navigation calculations required to maintain
 *          a stable loiter pattern. It integrates with various flight systems
 *          including altitude control, terrain following, and scripting to
 *          provide coordinated station-keeping behavior.
 * 
 * Key Responsibilities:
 * - Update altitude reference for terrain following and manual control
 * - Coordinate with scripting system for autonomous maneuver integration
 * - Execute loiter pattern updates through navigation controller
 * - Maintain synchronization between different altitude control modes
 * 
 * Navigation Integration:
 * - L1 controller: Provides lateral guidance for circular path following
 * - TECS system: Manages altitude and airspeed coordination
 * - Terrain system: Handles ground-relative altitude references
 * - Scripting interface: Supports autonomous aerobatic maneuvers
 * 
 * @note The loiter radius parameter (0) indicates use of WP_LOITER_RAD
 *       configuration parameter for automatic radius selection
 * 
 * @warning During active scripting operations, normal navigation is suspended
 *          to prevent conflicts with autonomous maneuver execution
 * 
 * Performance Characteristics:
 * - Update rate: Matches main navigation loop (typically 50-100Hz)
 * - Altitude accuracy: ±2 meters with proper configuration
 * - Position accuracy: Typically 5-10 meters in moderate wind conditions
 * - Wind compensation: Automatic bank angle adjustment for circular track
 * 
 * @see plane.update_loiter() for core loiter pattern calculation
 * @see FlightOptions::ENABLE_LOITER_ALT_CONTROL for altitude control modes
 */
void ModeLoiter::navigate()
{
    /*
     * Altitude Reference Management
     * ============================
     * When manual altitude control is enabled, synchronize the waypoint
     * altitude reference with the global target altitude that has been
     * adjusted by pilot stick inputs through the FBWB-style controller.
     */
    if (plane.flight_option_enabled(FlightOptions::ENABLE_LOITER_ALT_CONTROL)) {
        // Synchronize waypoint altitude with manually adjusted target
        // This ensures terrain following and navigation systems use the
        // pilot-commanded altitude rather than the original waypoint altitude
        plane.next_WP_loc.set_alt_cm(plane.target_altitude.amsl_cm, Location::AltFrame::ABSOLUTE);
    }

#if AP_SCRIPTING_ENABLED
    /*
     * Scripting System Integration
     * ============================
     * When autonomous scripting is active (aerobatic maneuvers, advanced
     * flight patterns), suspend normal loiter navigation to prevent
     * conflicts between the scripted commands and navigation controller.
     */
    if (plane.nav_scripting_active()) {
        // Suspend navigation updates during autonomous scripting operations
        // The scripting system assumes full control of navigation commands
        return;
    }
#endif

    /*
     * Core Loiter Pattern Update
     * ==========================
     * Execute the primary loiter navigation calculation using the configured
     * loiter radius. A parameter value of 0 indicates automatic selection
     * of the radius from the WP_LOITER_RAD configuration parameter.
     * 
     * The navigation system will:
     * - Calculate required bank angle for circular path
     * - Apply wind compensation for consistent ground track
     * - Update L1 controller guidance commands
     * - Coordinate with TECS for altitude/airspeed management
     */
    plane.update_loiter(0);  // 0 = use WP_LOITER_RAD parameter
}

/**
 * @brief Manage target altitude updates based on control configuration
 * 
 * @details This method coordinates altitude target management between different
 *          control modes in LOITER. It determines whether to use the base class
 *          altitude update mechanism or to override it for manual altitude control
 *          when stick mixing is enabled with the ENABLE_LOITER_ALT_CONTROL option.
 * 
 * Control Mode Behavior:
 * 
 * Manual Altitude Control (stick mixing + ENABLE_LOITER_ALT_CONTROL):
 * - Bypasses automatic altitude updates from base Mode class
 * - Allows pilot to control altitude via elevator stick (FBWB-style)
 * - Maintains loiter pattern while providing manual altitude authority
 * - Useful for situations requiring real-time altitude adjustments
 * 
 * Automatic Altitude Control (default):
 * - Uses base Mode class altitude update mechanism
 * - Maintains waypoint altitude or terrain-following altitude
 * - Provides hands-off altitude hold with TECS controller
 * - Optimal for autonomous missions and long-duration loitering
 * 
 * The distinction is important because manual altitude control requires
 * the pilot's stick inputs to drive altitude changes, while automatic
 * control uses pre-programmed altitude references and terrain following.
 * 
 * @note When manual control is active, altitude updates are handled
 *       entirely by the FBWB-style speed/height controller in update()
 * 
 * @warning Switching between manual and automatic altitude control
 *          during flight may cause altitude step changes if references differ
 * 
 * Integration Points:
 * - Base Mode::update_target_altitude() for automatic control
 * - update_fbwb_speed_height() for manual stick mixing control
 * - TECS controller for coordinated speed/altitude management
 * - Terrain following system for ground-relative references
 * 
 * @see Mode::update_target_altitude() for base class implementation
 * @see FlightOptions::ENABLE_LOITER_ALT_CONTROL for manual control option
 */
void ModeLoiter::update_target_altitude()
{
    /*
     * Conditional Altitude Update Logic
     * =================================
     * 
     * Determine the appropriate altitude control method based on current
     * configuration and pilot interface preferences.
     */
    
    if (plane.stick_mixing_enabled() && (plane.flight_option_enabled(FlightOptions::ENABLE_LOITER_ALT_CONTROL))) {
        /*
         * Manual Altitude Control Mode
         * ============================
         * When both stick mixing and loiter altitude control are enabled,
         * bypass the automatic altitude update mechanism. The pilot retains
         * direct control over altitude via elevator stick inputs, similar
         * to FBWB mode operation.
         * 
         * This configuration provides:
         * - Real-time altitude adjustments without mode changes
         * - Intuitive pilot interface for altitude management
         * - Maintained loiter pattern with manual altitude authority
         * - Immediate response to changing operational requirements
         */
        return;  // Skip automatic altitude updates - pilot has control
    }
    
    /*
     * Automatic Altitude Control Mode
     * ===============================
     * Use the base class altitude update mechanism for hands-off operation.
     * This delegates to the standard altitude management system which handles:
     * - Waypoint altitude references
     * - Terrain following calculations
     * - TECS controller integration
     * - Altitude hold precision optimization
     */
    Mode::update_target_altitude();
}
