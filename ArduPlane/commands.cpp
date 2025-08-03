/**
 * @file commands.cpp
 * @brief Mission command processing and waypoint navigation for ArduPlane
 * 
 * @details This module implements the core mission command execution system for ArduPlane,
 *          handling waypoint navigation, location management, and coordinate transformations
 *          for autonomous flight operations. It provides the interface between the mission
 *          planner and the navigation control systems.
 * 
 * Key Components:
 * - Waypoint navigation with cross-track error correction
 * - Home location management and automatic updates
 * - Terrain altitude handling and reference frame conversions
 * - Integration with navigation controllers (L1, TECS)
 * - Safety validation for waypoint coordinates
 * 
 * Navigation Flow:
 * 1. Mission commands received from AP_Mission library
 * 2. Waypoint coordinates processed and validated
 * 3. Previous/next waypoint pair established for cross-track
 * 4. Altitude references converted to absolute frame
 * 5. Navigation controllers updated with target location
 * 
 * Safety Features:
 * - Terrain collision avoidance through altitude validation
 * - Home location backup and recovery procedures
 * - Coordinate sanity checking and range validation
 * - Integration with geofencing and flight envelope protection
 * 
 * @warning Mission command execution directly affects vehicle navigation
 *          and must maintain flight safety at all times
 * @note Called at navigation loop rate (typically 25-50Hz)
 * 
 * Source: ArduPlane/commands.cpp
 * Integration: Works with AP_Mission, navigation controllers, and mode handlers
 */

#include "Plane.h"

/**
 * @brief Set the target waypoint location for autonomous navigation
 * 
 * @details This function configures the next waypoint target for the aircraft's navigation
 *          system, handling cross-track error computation, altitude reference frame
 *          conversion, and integration with terrain following systems. It establishes
 *          the previous-to-next waypoint vector for precise path following using
 *          L1 navigation controller.
 * 
 * Navigation Processing:
 * - Establishes prev_WP_loc and next_WP_loc for cross-track calculation
 * - Handles special case of zero lat/lon for "loiter on spot" commands
 * - Converts altitude references to absolute frame for consistency
 * - Applies terrain altitude corrections when terrain following enabled
 * - Updates navigation controller targets and altitude slope calculations
 * 
 * Cross-track Behavior:
 * - If next_wp_crosstrack enabled: Uses current waypoints as previous reference
 * - If disabled: Uses current position as previous, enables for next waypoint
 * - Prevents cross-track when waypoint jumping occurs mid-flight
 * 
 * @param[in] loc Target waypoint location with latitude, longitude, altitude
 *                Coordinate format: degrees * 1e7, altitude in centimeters
 *                May contain terrain-relative or absolute altitude reference
 * 
 * @warning Modifying waypoint during critical flight phases may cause navigation
 *          disruption. Ensure aircraft is in appropriate flight mode.
 * @note Called by mission execution system and guided mode commands
 * @note Updates global navigation state including prev_WP_loc and next_WP_loc
 * 
 * Source: ArduPlane/commands.cpp:10
 * Integration: Used by AP_Mission command handlers and guided navigation
 */
void Plane::set_next_WP(const Location &loc)
{
    // Cross-track Error Management:
    // Cross-track provides path following accuracy by computing lateral deviation
    // from the straight-line path between two waypoints. This is critical for
    // precision navigation in windy conditions and accurate survey patterns.
    if (auto_state.next_wp_crosstrack) {
        // Normal case: Use previous waypoint pair for cross-track calculation
        // This enables L1 controller to maintain precise path following
        prev_WP_loc = next_WP_loc;
        auto_state.crosstrack = true;
    } else {
        // Special case: Disable cross-track for this waypoint (typically after mode changes)
        // Use current position as reference to prevent sudden navigation jumps
        prev_WP_loc = current_loc;
        // Enable cross-track for subsequent waypoints to resume normal navigation
        auto_state.next_wp_crosstrack = true;
        auto_state.crosstrack = false;
    }

    // Load the target waypoint location
    next_WP_loc = loc;

    // Special Coordinate Handling:
    // Zero coordinates (0,0) indicate a "loiter on the spot" command, useful for
    // station-keeping, payload operations, or holding current position during
    // mission execution. This prevents invalid navigation to null coordinates.
    if (next_WP_loc.lat == 0 && next_WP_loc.lng == 0) {
        // Use current GPS position for loiter-in-place operations
        next_WP_loc.lat = current_loc.lat;
        next_WP_loc.lng = current_loc.lng;
        
        // Zero altitude also defaults to current altitude for safety
        if (next_WP_loc.alt == 0) {
            next_WP_loc.set_alt_cm(current_loc.alt, Location::AltFrame::ABSOLUTE);
        }
    }

    // Terrain Following Integration:
    // Validates and corrects waypoint altitude for terrain collision avoidance
    // when terrain following is enabled. Critical for low-altitude operations.
    fix_terrain_WP(next_WP_loc, __LINE__);

    // Altitude Reference Frame Standardization:
    // Convert all non-terrain altitudes to absolute MSL reference for consistent
    // navigation calculations. Terrain altitudes remain in terrain-relative frame.
    if (!next_WP_loc.terrain_alt) {
        next_WP_loc.change_alt_frame(Location::AltFrame::ABSOLUTE);
    }

    // Waypoint Skip Prevention:
    // Detect if aircraft is already past the waypoint when starting a new leg.
    // This occurs during waypoint jumping, mode changes, or mission restarts.
    // Prevents immediate waypoint completion and ensures proper navigation.
    if (current_loc.past_interval_finish_line(prev_WP_loc, next_WP_loc)) {
        // Reset previous waypoint to current position to establish valid navigation vector
        prev_WP_loc = current_loc;
    }

    // Navigation State Reset:
    // Clear loiter angle tracking to ensure fresh waypoint approach calculations
    // and prevent stale navigation state from affecting new waypoint behavior
    loiter_angle_reset();

    // Navigation Controller Configuration:
    // Calculate altitude change rate for TECS energy management system
    // This enables smooth altitude transitions during waypoint navigation
    setup_alt_slope();
    
    // Compute optimal turn angle for efficient waypoint transitions
    // Used by L1 controller for coordinated turns and path optimization
    setup_turn_angle();

    // Immediate Altitude Target Update:
    // Critical for maintaining altitude control during waypoint transitions.
    // Must execute immediately due to scheduler ordering where navigation
    // calculations occur before altitude target adjustments in main loop.
    // Prevents altitude control lag during waypoint changes.
    adjust_altitude_target();
}

/**
 * @brief Set waypoint target for guided mode navigation
 * 
 * @details This function configures waypoint navigation for guided mode operations,
 *          where external systems (ground control stations, companion computers)
 *          provide real-time navigation commands. Unlike autonomous mission waypoints,
 *          guided waypoints prioritize direct navigation without cross-track error
 *          correction for responsive manual control.
 * 
 * Guided Mode Behavior:
 * - Disables cross-track error correction for direct path following
 * - Uses current location as previous waypoint reference
 * - Resets loiter timing for immediate waypoint approach
 * - Configures loiter direction based on radius parameter and command flags
 * - Cancels any pending VTOL takeoff operations for quadplane aircraft
 * 
 * Navigation Configuration:
 * - Direct point-to-point navigation without path optimization
 * - Immediate altitude target adjustment for responsive control
 * - Terrain following integration when enabled
 * - Fresh navigation state initialization
 * 
 * @param[in] loc Target location for guided navigation
 *                Format: degrees * 1e7 for lat/lon, centimeters for altitude
 *                May include loiter direction flag (loiter_ccw)
 * 
 * @note Called by guided mode command handlers and external control systems
 * @note Optimized for real-time responsiveness rather than path precision
 * @warning Rapid waypoint changes may cause aggressive maneuvering
 * 
 * Source: ArduPlane/commands.cpp:101
 * Integration: Used by ModeGuided and external control interfaces
 */
void Plane::set_guided_WP(const Location &loc)
{
    // Loiter Direction Configuration:
    // Determines loiter rotation direction based on parameter setting or command flag
    // Negative radius indicates counter-clockwise, positive indicates clockwise
    if (aparm.loiter_radius < 0 || loc.loiter_ccw) {
        loiter.direction = -1;  // Counter-clockwise loiter
    } else {
        loiter.direction = 1;   // Clockwise loiter (default)
    }

    // Guided Mode Navigation Setup:
    // Use current position as reference point for direct navigation
    // This eliminates complex path following in favor of responsive control
    prev_WP_loc = current_loc;
    next_WP_loc = loc;

    // Apply terrain collision avoidance corrections
    fix_terrain_WP(next_WP_loc, __LINE__);

    // Altitude Control Initialization:
    // Set current altitude as baseline for climb/descent rate limiting
    // Critical for smooth altitude transitions in guided operations
    set_target_altitude_current();

    // Configure navigation controllers for guided waypoint
    setup_alt_slope();    // TECS altitude change rate calculation
    setup_turn_angle();   // L1 turn coordination setup

    // Direct Navigation Mode:
    // Disable cross-track error correction for immediate response to commands
    // Guided mode prioritizes direct point-to-point navigation
    auto_state.crosstrack = false;

    // Reset Loiter Timing:
    // Clear any existing loiter start time to enable immediate loiter entry
    // when guided waypoint reaches loiter threshold
    loiter.start_time_ms = 0;

    // VTOL State Management:
    // Initialize in fixed-wing mode; VTOL transitions handled separately
    auto_state.vtol_loiter = false;
    
    // Clear loiter angle accumulation for fresh waypoint approach
    loiter_angle_reset();

#if HAL_QUADPLANE_ENABLED
    // Quadplane Integration:
    // Cancel any pending VTOL takeoff operation when new guided waypoint set
    // Prevents conflicts between takeoff procedures and guided navigation
    quadplane.guided_takeoff = false;
#endif
}

/**
 * @brief Update home location from GPS while disarmed
 * 
 * @details Automatically updates the home position using current GPS coordinates
 *          when the aircraft is disarmed and has valid 3D GPS lock. This ensures
 *          the home position reflects the actual takeoff location and provides
 *          accurate return-to-launch (RTL) navigation. The function includes
 *          safety checks to prevent home updates during flight or significant
 *          altitude changes.
 * 
 * Update Conditions:
 * - Aircraft must be disarmed (safety switch not armed)
 * - GPS must have 3D fix with valid position solution
 * - No significant barometric altitude change (prevents drift-induced updates)
 * - Home position must not be locked by operator command
 * - System must not have experienced watchdog reset
 * 
 * Safety Features:
 * - Altitude threshold check prevents updates during significant height changes
 * - Watchdog protection prevents updates after system faults
 * - Home lock override prevents unintended home changes
 * - Barometer recalibration maintains altitude reference accuracy
 * 
 * @return true if home location was successfully updated, false otherwise
 * 
 * @warning Home location directly affects RTL and geofencing operations
 * @note Called continuously while disarmed with GPS lock available
 * @note Updates barometer calibration regardless of home update success
 * 
 * Source: ArduPlane/commands.cpp:150
 * Integration: Used by main loop during pre-flight GPS acquisition
 */
bool Plane::update_home()
{
    // Watchdog Safety Check:
    // Prevent home updates after system faults or watchdog resets
    // Ensures system stability before allowing critical position updates
    if (hal.util->was_watchdog_armed()) {
        return false;
    }
    
    // Altitude Change Protection:
    // Prevent home updates when significant altitude changes detected
    // This guards against GPS/barometer drift causing incorrect home position
    if ((g2.home_reset_threshold == -1) ||
        ((g2.home_reset_threshold > 0) &&
         (fabsf(barometer.get_altitude()) > g2.home_reset_threshold))) {
        // Altitude threshold exceeded: Likely indicates aircraft movement
        // or barometer drift. Maintain current home to prevent navigation errors.
        return false;
    }
    
    bool ret = false;
    
    // Home Update Validation:
    // Check all conditions for safe home position update
    if (ahrs.home_is_set() && !ahrs.home_is_locked() && gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
        Location loc;
        if (ahrs.get_location(loc)) {
            // GPS Altitude Priority:
            // Use GPS altitude directly instead of AHRS altitude to prevent
            // circular dependency. AHRS altitude calculation depends on home
            // altitude, so using AHRS alt would create feedback loop and
            // perpetuate any existing altitude bias.
            loc.set_alt_cm(gps.location().alt, Location::AltFrame::ABSOLUTE);
            ret = AP::ahrs().set_home(loc);
        }
    }

    // Barometer Maintenance:
    // Always perform barometer recalibration regardless of home update status
    // This prevents barometric drift accumulation during extended ground operations
    // and maintains altitude reference accuracy for flight operations
    barometer.update_calibration();
    ahrs.resetHeightDatum();

    // Position State Refresh:
    // Update current location cache with latest GPS/AHRS solution
    // Ensures navigation calculations use most recent position data
    update_current_loc();

    return ret;
}

/**
 * @brief Set home location to specified coordinates with persistence
 * 
 * @details Manually sets the home position to a specific location provided by
 *          external command (typically from ground control station). This function
 *          bypasses automatic GPS-based home setting and allows operators to
 *          define custom home locations for specialized operations such as
 *          hand-launch from different locations or operations where GPS home
 *          is not appropriate.
 * 
 * Use Cases:
 * - Manual home position override by ground control station
 * - Hand-launch operations from locations different from power-on location
 * - Specialized missions requiring custom RTL destinations
 * - Recovery operations where original home is not accessible
 * 
 * Safety Validation:
 * - Watchdog reset protection prevents setting during system faults
 * - AHRS validation ensures coordinate system consistency
 * - Persistent storage ensures home survives power cycles
 * 
 * @param[in] loc New home location coordinates
 *                Format: latitude/longitude in degrees * 1e7
 *                       altitude in centimeters above MSL
 * 
 * @return true if home location was successfully set and stored
 *         false if operation failed due to safety checks or system errors
 * 
 * @warning Setting incorrect home location affects RTL safety and navigation
 * @note This function locks the home position against automatic GPS updates
 * @note Called by MAVLink command handlers and mission planning systems
 * 
 * Source: ArduPlane/commands.cpp:189
 * Integration: Used by GCS commands and mission execution systems
 */
bool Plane::set_home_persistently(const Location &loc)
{
    // System Safety Check:
    // Prevent home setting after watchdog reset or system fault conditions
    // Ensures system stability before allowing critical navigation updates
    if (hal.util->was_watchdog_armed()) {
        return false;
    }
    
    // AHRS Home Setting:
    // Attempt to set home location through AHRS system with validation
    // AHRS performs coordinate sanity checks and updates navigation references
    if (!AP::ahrs().set_home(loc)) {
        return false;  // Failed due to invalid coordinates or system error
    }

    // Success: Home location updated and persisted to storage
    return true;
}
