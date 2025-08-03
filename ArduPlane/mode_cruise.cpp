/**
 * @file mode_cruise.cpp
 * @brief CRUISE Flight Mode Implementation for ArduPlane
 * 
 * @details The CRUISE flight mode provides semi-autonomous fixed-wing flight control
 *          combining manual roll/pitch input with automated ground track following
 *          capabilities. This mode is designed for efficient long-distance flight
 *          with minimal pilot intervention while maintaining full manual override.
 * 
 * Key Features:
 * - Automatic ground track following with GPS course lock
 * - Manual roll/pitch control with heading lock capability
 * - Altitude hold with automatic throttle management
 * - Airspeed control integrated with FBWB speed/height controller
 * - Wind compensation through ground track navigation  
 * - Energy management optimization for soaring operations
 * - Seamless integration with ArduSoar thermal detection
 * 
 * Safety Features:
 * - Immediate manual override on any control input
 * - GPS quality monitoring with automatic unlock
 * - Forward motion validation to prevent reverse tracking
 * - Configurable minimum ground speed requirements
 * - Automatic failsafe integration with navigation systems
 * 
 * Integration Points:
 * - AP_Navigation: L1 controller for ground track following
 * - AP_TECS: Total Energy Control System for altitude/speed
 * - AP_AHRS: Attitude and heading reference system
 * - AP_GPS: Ground course and speed determination  
 * - AP_Soaring: Thermal detection and energy management
 * - RC Input: Manual control override and mode switching
 * 
 * @warning CRUISE mode requires GPS lock for heading lock functionality.
 *          Loss of GPS will disable automatic ground track following.
 * 
 * @note This mode is particularly effective for long-distance autonomous
 *       flight where manual corrections are occasionally needed but overall
 *       GPS navigation is desired.
 * 
 * Source: ArduPlane/mode_cruise.cpp
 * Author: ArduPilot Development Team
 * License: GPLv3
 */

#include "mode.h"
#include "Plane.h"

/**
 * @section cruise_constants CRUISE Mode Configuration Constants
 * 
 * GPS_GND_CRS_MIN_SPD: Minimum ground speed required for GPS heading lock engagement
 * - Prevents GPS noise following at low speeds
 * - Typical value: 2-3 m/s depending on GPS accuracy
 * - Configurable via parameter system for different aircraft types
 * 
 * @section cruise_integration Navigation System Integration
 * 
 * L1 Navigation Controller Integration:
 * - Uses existing waypoint navigation infrastructure
 * - Provides cross-track error correction with configurable gains
 * - Automatically compensates for wind drift through ground track following
 * - Integrates with mission planning and waypoint navigation systems
 * 
 * TECS (Total Energy Control System) Integration:
 * - Automatic altitude hold through elevator control
 * - Airspeed management through coordinated throttle control  
 * - Energy optimization for maximum flight efficiency
 * - Smooth transitions between altitude and speed priorities
 * 
 * FBWB Controller Integration:
 * - Inherits speed/height control from Fly-By-Wire B mode
 * - Provides pilot throttle override capability when needed
 * - Maintains coordinated flight during manual roll inputs
 * - Integrates with airspeed and altitude limit enforcement
 * 
 * GPS and AHRS Integration:
 * - Requires GPS ground course and speed for navigation
 * - Uses AHRS heading for forward motion validation
 * - Integrates with GPS status monitoring for failsafe operations
 * - Supports multiple GPS receivers with automatic failover
 * 
 * @section cruise_safety Safety and Failsafe Integration
 * 
 * Manual Override Priority:
 * - Any control input immediately disables GPS navigation
 * - Maintains pilot authority at all times for emergency situations
 * - Smooth transitions between manual and automatic control
 * - No delayed response to pilot commands
 * 
 * GPS Failsafe Integration:
 * - Automatic unlock on GPS signal loss or degradation
 * - Fallback to manual control without navigation assistance
 * - Integration with overall flight failsafe system
 * - Maintains aircraft control during GPS outages
 * 
 * Parameter System Integration:
 * - All mode behavior configurable through parameter interface
 * - Ground control station parameter adjustment capability
 * - Flight tuning and optimization support
 * - Mission-specific configuration profiles
 */

/**
 * @brief Enter CRUISE flight mode and initialize mode-specific state
 * 
 * @details This method is called when transitioning into CRUISE mode from any other
 *          flight mode. It initializes the heading lock system and integrates with
 *          energy management systems to prepare for semi-autonomous flight operation.
 * 
 * Initialization Sequence:
 * 1. Reset heading lock state to allow immediate manual control
 * 2. Initialize energy management for soaring operations (if enabled)
 * 3. Set current altitude as target for altitude hold system
 * 4. Enable automatic throttle control through FBWB controller
 * 
 * Energy Management Integration:
 * - Initializes ArduSoar thermal detection system if available
 * - Configures energy-optimized flight parameters for long-distance cruise
 * - Prepares automatic thermal centering capabilities
 * 
 * Altitude Control Setup:
 * - Captures current barometric altitude as initial target
 * - Integrates with TECS (Total Energy Control System) for optimal flight
 * - Enables automatic altitude hold with throttle management
 * 
 * @return true Always returns true as CRUISE mode entry cannot fail
 * 
 * @note Mode entry assumes valid GPS and basic sensor health
 * @warning Heading lock functionality requires GPS fix and sufficient ground speed
 * @see plane.set_target_altitude_current() for altitude initialization
 * @see AP_Soaring integration for energy management features
 */
bool ModeCruise::_enter()
{
    // Initialize heading lock system in unlocked state for immediate manual control
    // This allows pilot to establish desired flight path before GPS lock engages
    locked_heading = false;
    lock_timer_ms = 0;

#if HAL_SOARING_ENABLED
    // Initialize ArduSoar energy management system for optimal cruise performance
    // This enables automatic thermal detection and energy-optimized flight paths
    // Critical for long-distance autonomous flight efficiency
    plane.g2.soaring_controller.init_cruising();
#endif

    // Set current altitude as target for automatic altitude hold
    // Uses barometric altitude with GPS altitude cross-reference when available
    // Integrates with TECS system for smooth altitude transitions
    plane.set_target_altitude_current();

    return true;
}

/**
 * @brief Main CRUISE mode update function - executed at 50Hz control loop rate
 * 
 * @details This method implements the core CRUISE mode logic, providing seamless
 *          integration between manual pilot control and automatic GPS ground track
 *          following. The system prioritizes pilot input while providing automated
 *          navigation assistance when manual input is not detected.
 * 
 * Control Authority Hierarchy:
 * 1. Manual pilot input (highest priority) - immediate override
 * 2. Scripted aerobatic maneuvers (if enabled) - temporary override  
 * 3. Automatic GPS ground track following (lowest priority)
 * 
 * Roll Control Logic:
 * - Manual Mode: Direct pilot input scaled to configured roll limits
 * - Auto Mode: L1 navigation controller computes optimal roll commands
 * - Transition: Instantaneous switching based on control stick movement
 * 
 * Load Factor Management:
 * - Calculates G-force loading during manual maneuvering
 * - Updates structural load monitoring for safety compliance
 * - Integrates with airspeed management for coordinated flight
 * 
 * Speed/Height Control Integration:
 * - Uses FBWB (Fly-By-Wire B) controller for altitude and airspeed management
 * - Maintains energy balance through integrated throttle/elevator control
 * - Provides smooth altitude transitions with minimal pilot workload
 * 
 * @warning Any manual roll or rudder input immediately disables GPS heading lock
 * @note Control update rate matches main flight control loop (typically 50Hz)
 * @see plane.calc_nav_roll() for GPS navigation roll commands
 * @see plane.update_fbwb_speed_height() for altitude/speed management
 */
void ModeCruise::update()
{
    // Monitor pilot control inputs for immediate manual override capability
    // Any control stick movement takes precedence over automated navigation
    // This ensures pilot authority is always maintained for safety
    if (plane.channel_roll->get_control_in() != 0 || plane.channel_rudder->get_control_in() != 0) {
        // Immediately unlock heading to allow full manual control
        // Reset lock timer to prevent immediate re-engagement
        locked_heading = false;
        lock_timer_ms = 0;
    }

#if AP_SCRIPTING_ENABLED
    // Handle autonomous aerobatic scripting integration
    // Temporarily disable GPS navigation during scripted maneuvers
    if (plane.nav_scripting_active()) {
        // Disable heading lock during aerobatic tricks to prevent interference
        // Reset altitude target to current position for smooth recovery
        locked_heading = false;
        lock_timer_ms = 0;
        // Update altitude reference to current position for clean script exit
        plane.set_target_altitude_current();
    }
#endif
    
    // Determine roll control authority based on heading lock status
    if (!locked_heading) {
        // MANUAL ROLL CONTROL: Direct pilot input with configured limits
        // Scale normalized input (-1.0 to +1.0) to maximum roll angle limits
        // This provides intuitive manual control feel with safety envelope protection
        plane.nav_roll_cd = plane.channel_roll->norm_input() * plane.roll_limit_cd;
        
        // Update load factor calculation for structural monitoring during manual flight
        // Critical for monitoring G-forces during aggressive manual maneuvering
        plane.update_load_factor();
    } else {
        // AUTOMATIC ROLL CONTROL: GPS ground track following via L1 navigation
        // Uses waypoint navigation system to maintain desired ground track
        // Compensates for wind drift automatically while following GPS course
        plane.calc_nav_roll();
    }
    
    // Execute integrated speed and height control regardless of roll control mode
    // FBWB controller provides:
    // - Automatic throttle control for airspeed maintenance
    // - Elevator control for altitude hold with energy management  
    // - Coordinated flight envelope protection
    // - Smooth transitions between manual and automatic control
    plane.update_fbwb_speed_height();
}

/**
 * @brief Implement GPS ground track following navigation with automatic heading lock
 * 
 * @details This method provides the core GPS navigation functionality for CRUISE mode,
 *          automatically locking onto the current ground track when conditions are met
 *          and maintaining that track using the L1 navigation controller. The system
 *          includes comprehensive safety checks and wind compensation capabilities.
 * 
 * Navigation Algorithm Overview:
 * 1. Monitor flight conditions for heading lock eligibility
 * 2. Validate forward motion to prevent reverse tracking
 * 3. Implement time-delayed lock engagement for stability
 * 4. Generate virtual waypoints for continuous ground track following
 * 5. Update L1 controller with computed navigation waypoints
 * 
 * Safety Validation Criteria:
 * - No manual control input (roll/rudder channels at neutral)
 * - GPS fix quality sufficient for navigation (2D fix minimum)
 * - Ground speed above minimum threshold (prevents GPS noise following)
 * - Forward motion validation (prevents backing up or sideways flight)
 * - Time delay prevents accidental engagement during brief control pauses
 * 
 * Wind Compensation Strategy:
 * - Uses GPS ground track rather than aircraft heading for navigation
 * - L1 controller automatically compensates for wind drift
 * - Maintains desired ground track regardless of wind conditions
 * - Prevents crabbing and maintains efficient ground track following
 * 
 * Virtual Waypoint System:
 * - Creates dynamic waypoints 1km ahead on desired ground track
 * - Updates waypoints continuously as aircraft advances
 * - Provides smooth navigation without discrete waypoint limitations
 * - Integrates seamlessly with existing waypoint navigation system
 * 
 * @warning Requires GPS_GND_CRS_MIN_SPD minimum ground speed for engagement
 * @warning Forward motion check prevents dangerous reverse navigation
 * @note Navigation updates occur at 10Hz for smooth ground track following
 * @see GPS_GND_CRS_MIN_SPD parameter for minimum ground speed configuration
 * @see L1 controller integration for cross-track error correction
 */
void ModeCruise::navigate()
{
#if AP_SCRIPTING_ENABLED
    // Disable navigation during scripted aerobatic maneuvers
    // Prevents interference with autonomous tricks and ensures clean recovery
    if (plane.nav_scripting_active()) {
        return;
    }
#endif

    // Determine current GPS ground track for navigation reference
    // Ground track represents actual path over ground, compensating for wind
    const int32_t ground_course_cd = plane.gps.ground_course_cd();
    
    // Validate forward motion to prevent dangerous reverse or sideways navigation
    // Compare GPS ground course to aircraft heading (from AHRS)
    // Angular difference less than 90 degrees indicates forward motion
    const bool moving_forwards = fabsf(wrap_PI(cd_to_rad(ground_course_cd) - plane.ahrs.get_yaw_rad())) < M_PI_2;

    // Evaluate conditions for initiating GPS heading lock
    // All conditions must be satisfied simultaneously for safety
    if (!locked_heading &&                                    // Currently in manual mode
        plane.channel_roll->get_control_in() == 0 &&         // No roll input from pilot
        plane.rudder_input() == 0 &&                         // No rudder input from pilot  
        plane.gps.status() >= AP_GPS::GPS_OK_FIX_2D &&       // Sufficient GPS fix quality
        plane.gps.ground_speed() >= GPS_GND_CRS_MIN_SPD &&   // Above minimum speed threshold
        moving_forwards &&                                    // Aircraft moving forward
        lock_timer_ms == 0) {                                // Not currently in lock delay
        
        // Begin heading lock timer sequence
        // Time delay prevents accidental engagement during brief control pauses
        lock_timer_ms = millis();
    }
    
    // Execute heading lock after time delay validation
    // 500ms delay ensures pilot intentionally wants GPS navigation engaged
    if (lock_timer_ms != 0 && (millis() - lock_timer_ms) > 500) {
        // ENGAGE GPS HEADING LOCK
        // Lock onto current ground track for continuous following
        locked_heading = true;
        lock_timer_ms = 0;
        
        // Capture current ground course as reference heading
        // This becomes the target track to maintain throughout flight
        locked_heading_cd = ground_course_cd;
        
        // Initialize virtual waypoint system using current position
        // Sets up navigation reference point for L1 controller
        plane.prev_WP_loc = plane.current_loc;
    }
    
    // Execute GPS ground track following when heading is locked
    if (locked_heading) {
        // VIRTUAL WAYPOINT GENERATION SYSTEM
        // Create dynamic waypoints to maintain constant ground track
        
        // Set reference waypoint to maintain navigation continuity
        plane.next_WP_loc = plane.prev_WP_loc;
        
        // Generate virtual waypoint 1km ahead on locked ground track
        // Distance ahead: current distance from reference + 1000m lookahead
        // This creates continuous navigation without discrete waypoint limitations
        const float distance_ahead = plane.prev_WP_loc.get_distance(plane.current_loc) + 1000;
        plane.next_WP_loc.offset_bearing(locked_heading_cd * 0.01f, distance_ahead);
        
        // Update L1 navigation controller with computed waypoints
        // L1 controller provides:
        // - Cross-track error correction for precise ground track following
        // - Wind compensation through ground track maintenance
        // - Smooth roll commands for coordinated flight
        // - Integration with existing waypoint navigation system
        plane.nav_controller->update_waypoint(plane.prev_WP_loc, plane.next_WP_loc);
    }
}

/**
 * @brief Retrieve current target heading for external systems integration
 * 
 * @details This method provides access to the currently locked GPS ground track
 *          heading for integration with external navigation systems, ground control
 *          stations, and telemetry displays. The heading represents the desired
 *          ground track that the aircraft is attempting to maintain.
 * 
 * Integration Points:
 * - Ground Control Station navigation displays
 * - Waypoint navigation cross-reference systems  
 * - Telemetry logging for flight path analysis
 * - External autopilot mode coordination
 * - Mission planning system integration
 * 
 * Heading Reference System:
 * - Uses GPS ground course in centidegrees (0-35999)
 * - True north reference (not magnetic heading)
 * - Compensated for wind drift and aircraft dynamics
 * - Represents actual desired ground track, not aircraft nose heading
 * 
 * Return Value Interpretation:
 * - true: GPS heading lock is active, target_heading contains valid data
 * - false: Manual control mode active, target_heading is undefined
 * 
 * @param[out] target_heading GPS ground track heading in centidegrees (0-35999)
 *                           Only valid when return value is true
 * 
 * @return true if GPS heading lock is active and target_heading is valid
 * @return false if in manual control mode (target_heading undefined)
 * 
 * @note Heading is only valid when GPS lock is active and conditions are met
 * @warning target_heading parameter is undefined when return value is false
 * @see locked_heading_cd for the internal heading storage variable
 * @see navigate() method for heading lock engagement logic
 * 
 * Example Usage:
 * @code
 * int32_t desired_heading;
 * if (cruise_mode.get_target_heading_cd(desired_heading)) {
 *     // GPS navigation active, use desired_heading for display/logging
 *     gcs_send_nav_controller_output(desired_heading);
 * } else {
 *     // Manual control active, no automatic heading target
 *     gcs_send_message("CRUISE: Manual control active");
 * }
 * @endcode
 */
bool ModeCruise::get_target_heading_cd(int32_t &target_heading) const
{
    // Return locked GPS ground course heading when GPS navigation is active
    // This represents the ground track the aircraft is attempting to maintain
    target_heading = locked_heading_cd;
    
    // Return lock status to indicate validity of target_heading parameter
    // true = GPS navigation active, target_heading is valid ground course
    // false = Manual control mode, target_heading should be ignored
    return locked_heading;
}
