/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "Plane.h"

/**
 * @file altitude.cpp
 * @brief Comprehensive altitude control and barometric systems for ArduPlane
 * 
 * @details This module provides the core altitude control algorithms for fixed-wing
 *          aircraft, implementing both barometric altitude control and terrain following
 *          capabilities. The system integrates multiple altitude sources including:
 *          - Barometric pressure sensors for MSL altitude control
 *          - GPS altitude for absolute positioning and RTK precision
 *          - Terrain database for ground-relative altitude control
 *          - Rangefinder sensors for precision landing and ground proximity
 *          - External HAGL (Height Above Ground Level) sources
 * 
 * @section altitude_architecture Architecture Overview
 * 
 * The altitude control system operates through several interconnected subsystems:
 * 
 * 1. **Target Altitude Management**: Maintains AMSL and terrain-relative targets
 * 2. **Altitude Error Calculation**: Computes deviations for TECS controller
 * 3. **Terrain Following**: Implements ground-relative navigation using terrain data
 * 4. **Rangefinder Integration**: Provides precision altitude for landing operations
 * 5. **Safety Systems**: Enforces altitude limits and ground collision avoidance
 * 6. **Mission Integration**: Handles waypoint altitude transitions and slope calculations
 * 
 * @section altitude_safety Safety Systems and Constraints
 * 
 * Critical safety features implemented:
 * - Fence altitude limits (minimum/maximum) with configurable margins
 * - Ground collision avoidance through multiple sensor fusion
 * - Terrain following safety with automatic fallback to barometric control
 * - Rangefinder validation and fault detection for landing operations
 * - Altitude slope limiting to prevent excessive climb/descent rates
 * 
 * @section altitude_integration Navigation System Integration
 * 
 * The altitude control system integrates with:
 * - TECS (Total Energy Control System) for airspeed/altitude coordination
 * - L1 navigation controller for waypoint tracking with altitude transitions
 * - Mission planning system for automated altitude profile execution  
 * - Failsafe systems for emergency altitude recovery procedures
 * - EKF (Extended Kalman Filter) for sensor fusion and state estimation
 * 
 * @warning Altitude control is safety-critical. Improper configuration can result
 *          in ground collision, fence violations, or loss of aircraft control.
 *          Always validate altitude parameters and limits before flight operations.
 * 
 * @note This system operates at main loop frequency (typically 400Hz) for attitude
 *       control integration, with altitude updates at 50Hz for navigation control.
 * 
 * Source: ArduPlane/altitude.cpp
 * Integration: ArduPlane/Plane.h - target_altitude structure and method declarations
 * Dependencies: AP_TECS, AP_Terrain, AP_RangeFinder, AP_Navigation subsystems
 */

/**
 * @brief Adjust altitude target based on current flight mode requirements
 * 
 * @details This function delegates altitude target management to the active flight mode,
 *          allowing each mode to implement its specific altitude control behavior.
 *          Different flight modes handle altitude targets as follows:
 *          - AUTO: Uses mission waypoint altitudes with slope calculations
 *          - FBWB/CRUISE: Maintains pilot-commanded altitude with elevator input
 *          - RTL: Climbs to RTL_ALTITUDE parameter then descends for landing
 *          - LOITER: Holds current altitude or mission-specified altitude
 *          - GUIDED: Accepts external altitude commands from GCS/companion computer
 * 
 * @note Called at main loop rate (400Hz) to ensure responsive altitude control
 *       during flight mode transitions and dynamic altitude adjustments
 * 
 * @warning Flight mode transitions may cause sudden altitude target changes.
 *          The TECS controller smooths these transitions to prevent excessive
 *          pitch attitudes that could stall the aircraft.
 * 
 * Source: Plane.h:897 - adjust_altitude_target() method declaration
 * Integration: Called from main control loop in Plane.cpp update_flight_control()
 */
void Plane::adjust_altitude_target()
{
    control_mode->update_target_altitude();
}

/**
 * @brief Monitor and compensate for home altitude changes during flight
 * 
 * @details Detects changes in the home location altitude (typically from GPS updates
 *          or manual home relocation) and adjusts the TECS controller to maintain
 *          consistent relative altitude references. This is critical for long-duration
 *          flights where barometric pressure changes or GPS accuracy improvements
 *          can cause apparent altitude shifts.
 * 
 * @algorithm
 * 1. Compare current home altitude with previously stored value
 * 2. Calculate altitude change offset if armed and change detected
 * 3. Apply terrain waypoint validation for consistency
 * 4. Offset TECS field elevation estimate to maintain flight altitude
 * 5. Update stored home altitude for next comparison cycle
 * 
 * @note Only processes altitude changes when aircraft is armed to prevent
 *       ground-based GPS variations from affecting flight parameters
 * 
 * @warning Home altitude changes during flight can indicate GPS accuracy
 *          improvements or failures. Large changes (>10m) should be investigated
 *          as potential GPS malfunctions or barometer drift.
 * 
 * @see fix_terrain_WP() for terrain waypoint validation procedures
 * @see TECS_controller.offset_altitude() for energy management compensation
 * 
 * Source: auto_state.last_home_alt_cm tracking variable in Plane.h:564
 * Integration: Called from navigation update loop to maintain altitude references
 */
void Plane::check_home_alt_change(void)
{
    int32_t home_alt_cm = ahrs.get_home().alt;
    if (home_alt_cm != auto_state.last_home_alt_cm && hal.util->get_soft_armed()) {
        // cope with home altitude changing
        const int32_t alt_change_cm = home_alt_cm - auto_state.last_home_alt_cm;
        fix_terrain_WP(next_WP_loc, __LINE__);

        // reset TECS to force the field elevation estimate to reset
        TECS_controller.offset_altitude(alt_change_cm * 0.01f);
    }
    auto_state.last_home_alt_cm = home_alt_cm;
}

/**
 * @brief Configure altitude slope calculations for smooth waypoint transitions
 * 
 * @details Establishes altitude transition profiles between waypoints to ensure
 *          smooth flight paths and prevent excessive pitch attitudes. The system
 *          calculates gradual altitude slopes for specific flight modes while
 *          maintaining safety margins for obstacle avoidance and energy management.
 * 
 * @algorithm
 * 1. Calculate distance and proportion along current waypoint segment
 * 2. Update TECS controller with path proportion for energy management
 * 3. Determine flight stage for appropriate altitude handling
 * 4. Apply mode-specific altitude slope logic:
 *    - RTL/GUIDED/AVOID_ADSB: Gradual descent, rapid ascent for safety
 *    - AUTO: Obstacle-aware altitude transitions with 20m safety margin
 *    - Other modes: Direct altitude targeting without slope calculations
 * 
 * @section altitude_slope_modes Flight Mode Altitude Behavior
 * 
 * **RTL/GUIDED/AVOID_ADSB Modes:**
 * - Gradual descent when above target (prevent dive attitudes)
 * - Rapid ascent when below target (safety priority for obstacle clearance)
 * - Addresses GitHub issue #39 regarding altitude transition safety
 * 
 * **AUTO Mode:**
 * - IMMEDIATE_CLIMB_IN_AUTO option: Direct climb without slope when below target
 * - 20m minimum altitude threshold for slope calculations (obstacle avoidance)
 * - Gradual slopes above 20m or when descending to prevent terrain conflicts
 * 
 * @safety Ground Collision Avoidance
 * The 20-meter threshold in AUTO mode prevents slow altitude gains at low
 * altitudes where obstacles may be present. Below this threshold, the aircraft
 * climbs directly to target altitude for maximum obstacle clearance.
 * 
 * @note Path proportion calculations enable TECS energy management optimization
 *       for coordinated airspeed and altitude control during waypoint transitions
 * 
 * @warning Altitude slope calculations affect aircraft energy state. Improper
 *          slope configuration can cause airspeed deviations or pitch attitudes
 *          that may compromise flight safety or performance.
 * 
 * @see set_offset_altitude_location() for slope calculation implementation
 * @see reset_offset_altitude() for direct altitude targeting
 * @see above_location_current() for altitude comparison logic
 * 
 * Source: auto_state.wp_distance and wp_proportion tracking in Plane.h:508-511
 * Integration: Called during waypoint transitions in navigation update cycle
 */
void Plane::setup_alt_slope(void)
{
    // establish the distance we are travelling to the next waypoint,
    // for calculating out rate of change of altitude
    auto_state.wp_distance = current_loc.get_distance(next_WP_loc);
    auto_state.wp_proportion = current_loc.line_path_proportion(prev_WP_loc, next_WP_loc);
    TECS_controller.set_path_proportion(auto_state.wp_proportion);
    update_flight_stage();

    /*
      work out if we will gradually change altitude, or try to get to
      the new altitude as quickly as possible.
     */
    switch (control_mode->mode_number()) {
#if MODE_AUTOLAND_ENABLED
    case Mode::Number::AUTOLAND:
#endif
    case Mode::Number::RTL:
    case Mode::Number::AVOID_ADSB:
    case Mode::Number::GUIDED:
        /* glide down slowly if above target altitude, but ascend more
           rapidly if below it. See
           https://github.com/ArduPilot/ardupilot/issues/39
        */
        if (above_location_current(next_WP_loc)) {
            set_offset_altitude_location(prev_WP_loc, next_WP_loc);
        } else {
            reset_offset_altitude();
        }
        break;

    case Mode::Number::AUTO:
        // climb without doing slope if option is enabled
        if (!above_location_current(next_WP_loc) && plane.flight_option_enabled(FlightOptions::IMMEDIATE_CLIMB_IN_AUTO)) {
            reset_offset_altitude();
            break;
        }

        // we only do glide slide handling in AUTO when above 20m or
        // when descending. The 20 meter threshold is arbitrary, and
        // is basically to prevent situations where we try to slowly
        // gain height at low altitudes, potentially hitting
        // obstacles.
        if (adjusted_relative_altitude_cm() > 2000 || above_location_current(next_WP_loc)) {
            set_offset_altitude_location(prev_WP_loc, next_WP_loc);
        } else {
            reset_offset_altitude();
        }
        break;
    default:
        reset_offset_altitude();
        break;
    }
}

/**
 * @brief Calculate Return-to-Launch altitude in AMSL centimeters
 * 
 * @details Determines the target altitude for RTL operations based on the
 *          RTL_ALTITUDE parameter configuration. Supports both fixed altitude
 *          and current altitude modes for flexible RTL behavior.
 * 
 * @return int32_t RTL target altitude in centimeters above mean sea level (AMSL)
 * 
 * @algorithm
 * - If RTL_ALTITUDE < 0: Maintain current altitude throughout RTL sequence
 * - If RTL_ALTITUDE ≥ 0: Climb to specified altitude above home location
 * 
 * @section rtl_altitude_modes RTL Altitude Configuration Modes
 * 
 * **Current Altitude Mode (RTL_ALTITUDE = -1):**
 * - Aircraft maintains current altitude during RTL navigation
 * - Useful for maintaining separation from terrain or other aircraft
 * - Provides energy-efficient RTL when already at appropriate altitude
 * 
 * **Fixed Altitude Mode (RTL_ALTITUDE ≥ 0):**
 * - Aircraft climbs to specified altitude above home location
 * - Ensures consistent obstacle clearance regardless of RTL initiation altitude
 * - Standard configuration for automated mission operations
 * 
 * @note RTL altitude is specified relative to home location altitude,
 *       automatically compensating for field elevation differences
 * 
 * @warning RTL altitude must provide adequate terrain and obstacle clearance
 *          for the entire return flight path. Insufficient altitude may result
 *          in ground collision during autonomous navigation.
 * 
 * @param None
 * 
 * @see g.RTL_altitude parameter configuration in Parameters.cpp
 * @see home.alt for reference elevation from AHRS home location
 * 
 * Source: RTL_ALTITUDE parameter definition in AP_Param configuration
 * Integration: Used by RTL mode and emergency return procedures
 */
int32_t Plane::get_RTL_altitude_cm() const
{
    if (g.RTL_altitude < 0) {
        return current_loc.alt;
    }
    return g.RTL_altitude*100 + home.alt;
}

/**
 * @brief Calculate relative altitude above ground using multi-source sensor fusion
 * 
 * @details Provides height above ground level (AGL) using a prioritized hierarchy
 *          of altitude sources for maximum accuracy and reliability. The function
 *          selects the most appropriate altitude source based on availability,
 *          accuracy, and operational context.
 * 
 * @param[in] use_rangefinder Configuration for rangefinder usage (landing, all operations, etc.)
 * @param[in] use_terrain_if_available Enable terrain database usage when available
 * 
 * @return float Height above ground level in meters
 * 
 * @algorithm Altitude Source Priority (highest to lowest):
 * 1. **External HAGL** - MAVLink-provided height above ground (highest accuracy)
 * 2. **Rangefinder** - Direct ground distance measurement (precision landing)
 * 3. **Terrain Database** - Pre-loaded elevation data (terrain following)
 * 4. **QuadPlane Landing** - Waypoint-relative height for VTOL operations
 * 5. **Barometric Altitude** - Home-relative altitude fallback
 * 
 * @section altitude_sources Altitude Source Characteristics
 * 
 * **External HAGL (Height Above Ground Level):**
 * - Provided via MAV_CMD_SET_HAGL MAVLink command
 * - Highest priority for precision operations
 * - Used for external sensor integration and RTK-GPS systems
 * 
 * **Rangefinder Integration:**
 * - Direct ground distance measurement using lidar/sonar
 * - Attitude-corrected for accurate vertical distance
 * - Validated through in-range checks and consistency verification
 * - Special handling for quadplane VTOL landing operations
 * 
 * **Terrain Database:**
 * - Uses pre-loaded terrain elevation data
 * - Provides ground-relative altitude for terrain following
 * - Requires terrain database loaded and position accuracy
 * 
 * @section safety_considerations Safety and Validation
 * 
 * - Rangefinder out-of-range-low condition returns 0 for landing safety
 * - Terrain database requires OK status before usage
 * - Multiple fallback sources ensure altitude availability
 * - QuadPlane landing uses waypoint reference for consistency
 * 
 * @note This function is critical for ground collision avoidance and precision
 *       landing operations. Sensor validation and fallback logic ensure
 *       reliable altitude information under all flight conditions.
 * 
 * @warning Ground altitude accuracy depends on sensor health and environmental
 *          conditions. Always validate sensor operation before critical
 *          low-altitude operations.
 * 
 * @see rangefinder_use() for rangefinder configuration validation
 * @see get_external_HAGL() for MAVLink HAGL source integration
 * @see terrain.height_above_terrain() for terrain database interface
 * 
 * Source: rangefinder_state structure in Plane.h:221 (AP_FixedWing::Rangefinder_State)
 * Integration: Used by landing systems, terrain following, and obstacle avoidance
 */
float Plane::relative_ground_altitude(enum RangeFinderUse use_rangefinder, bool use_terrain_if_available)
{
#if AP_MAVLINK_MAV_CMD_SET_HAGL_ENABLED
   float height_AGL;
   // use external HAGL if available
   if (get_external_HAGL(height_AGL)) {
       return height_AGL;
   }
#endif // AP_MAVLINK_MAV_CMD_SET_HAGL_ENABLED

#if AP_RANGEFINDER_ENABLED
   if (rangefinder_use(use_rangefinder) && rangefinder_state.in_range) {
        return rangefinder_state.height_estimate;
   }
#endif

#if HAL_QUADPLANE_ENABLED && AP_RANGEFINDER_ENABLED
   if (rangefinder_use(use_rangefinder) && quadplane.in_vtol_land_final() &&
       rangefinder.status_orient(rangefinder_orientation()) == RangeFinder::Status::OutOfRangeLow) {
       // a special case for quadplane landing when rangefinder goes
       // below minimum. Consider our height above ground to be zero
       return 0;
   }
#endif

#if AP_TERRAIN_AVAILABLE
    float altitude;
    if (use_terrain_if_available &&
        terrain.status() == AP_Terrain::TerrainStatusOK &&
        terrain.height_above_terrain(altitude, true)) {
        return altitude;
    }
#endif

#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_land_descent() &&
        !quadplane.landing_with_fixed_wing_spiral_approach()) {
        // when doing a VTOL landing we can use the waypoint height as
        // ground height. We can't do this if using the
        // LAND_FW_APPROACH as that uses the wp height as the approach
        // height
        return height_above_target();
    }
#endif

    return relative_altitude;
}

/**
 * @brief Determine if rangefinder should be used for specific operational context
 * 
 * @details Evaluates rangefinder usage policy based on parameter configuration
 *          and operational requirements. Supports selective rangefinder usage
 *          for different flight phases to optimize performance and safety.
 * 
 * @param[in] use_rangefinder Specific use case context for rangefinder evaluation
 *                           (TAKEOFF_LANDING, ALL, NONE)
 * 
 * @return bool True if rangefinder should be used in the specified context
 * 
 * @algorithm Usage Policy Evaluation:
 * 1. Check if rangefinder is globally disabled (NONE setting)
 * 2. Check if rangefinder is enabled for all operations (ALL bit set)
 * 3. Evaluate specific use case against configured bitmask
 * 
 * @section rangefinder_use_cases Rangefinder Use Case Configuration
 * 
 * **RangeFinderUse::NONE:**
 * - Completely disables rangefinder usage
 * - Returns false for all operational contexts
 * - Used when rangefinder is unreliable or not installed
 * 
 * **RangeFinderUse::ALL:**
 * - Enables rangefinder for all flight operations
 * - Overrides specific use case restrictions
 * - Provides continuous ground proximity information
 * 
 * **RangeFinderUse::TAKEOFF_LANDING:**
 * - Selective usage during critical low-altitude operations
 * - Balances accuracy needs with computational efficiency
 * - Standard configuration for most applications
 * 
 * @note Parameter g.rangefinder_landing provides bitmask configuration
 *       allowing selective enablement of rangefinder functionality
 *       based on operational requirements and sensor reliability
 * 
 * @warning Incorrect rangefinder usage configuration can affect landing
 *          precision and terrain following accuracy. Validate rangefinder
 *          operation before enabling for critical flight phases.
 * 
 * @see g.rangefinder_landing parameter in Parameters.cpp for configuration options
 * @see enum RangeFinderUse in AP_FixedWing for available use case definitions
 * 
 * Source: g.rangefinder_landing parameter configuration
 * Integration: Used by altitude calculation and landing systems
 */
bool Plane::rangefinder_use(enum RangeFinderUse use_rangefinder) const
{
    const uint8_t use = uint8_t(g.rangefinder_landing.get());
    if (use == uint8_t(RangeFinderUse::NONE)) {
        return false;
    }
    if (use & uint8_t(RangeFinderUse::ALL)) {
        // if ALL bit is set then ignore other bits
        return true;
    }
    return (use & uint8_t(use_rangefinder)) != 0;
}

/**
 * @brief Calculate relative ground altitude with automatic terrain following detection
 * 
 * @details Simplified interface for relative ground altitude calculation that
 *          automatically determines terrain usage based on current flight mode
 *          and terrain following status. Provides convenient access to ground
 *          altitude without requiring explicit terrain preference specification.
 * 
 * @param[in] use_rangefinder Rangefinder usage configuration for ground proximity
 * 
 * @return float Height above ground level in meters
 * 
 * @algorithm Terrain Usage Decision:
 * - Uses target_altitude.terrain_following flag to determine terrain database usage
 * - Automatically adapts to current flight mode terrain following configuration
 * - Falls back to barometric altitude when terrain following is disabled
 * 
 * @section terrain_following_integration Terrain Following Integration
 * 
 * When target_altitude.terrain_following is active:
 * - Prioritizes terrain database for ground-relative altitude
 * - Provides consistent altitude reference for terrain following modes
 * - Enables smooth transitions between terrain and barometric altitude control
 * 
 * When terrain following is inactive:
 * - Uses barometric altitude relative to home location
 * - Maintains backward compatibility with non-terrain missions
 * - Reduces computational overhead for simple altitude operations
 * 
 * @note This overloaded method provides a convenient interface for systems
 *       that should automatically adapt to terrain following configuration
 *       without requiring explicit terrain preference management.
 * 
 * @see relative_ground_altitude(enum RangeFinderUse, bool) for full parameter control
 * @see target_altitude.terrain_following in Plane.h:792 for terrain following status
 * 
 * Source: target_altitude structure terrain_following flag
 * Integration: Used by control systems requiring automatic terrain adaptation
 */
float Plane::relative_ground_altitude(enum RangeFinderUse use_rangefinder)
{
#if AP_TERRAIN_AVAILABLE
    return relative_ground_altitude(use_rangefinder, target_altitude.terrain_following);
#else
    return relative_ground_altitude(use_rangefinder, false);
#endif
}


/**
 * @brief Set target altitude to current aircraft altitude for altitude hold operations
 * 
 * @details Captures the current aircraft altitude as the target for altitude hold
 *          modes, enabling smooth transitions from manual altitude control to
 *          automated altitude maintenance. Supports both barometric and terrain-
 *          relative altitude references based on current flight mode configuration.
 * 
 * @note This function is typically called when transitioning to altitude hold modes
 *       such as releasing elevator stick in CRUISE mode or entering FBWB mode
 * 
 * @algorithm Altitude Capture Process:
 * 1. Record current AMSL altitude as barometric target
 * 2. Reset altitude slope offsets for direct altitude targeting
 * 3. Evaluate terrain following requirements for current flight mode
 * 4. Configure terrain-relative target if terrain following is active and available
 * 5. Fall back to barometric altitude if terrain following is unavailable
 * 
 * @section altitude_hold_modes Altitude Hold Mode Integration
 * 
 * **CRUISE Mode:**
 * - Called when pilot releases elevator stick to center position
 * - Maintains current altitude while allowing manual roll/yaw control
 * - Provides stable altitude reference for level flight operations
 * 
 * **FBWB Mode:**
 * - Establishes initial altitude target upon mode entry
 * - Allows pilot altitude adjustment via elevator input
 * - Maintains altitude when elevator is neutral
 * 
 * **Terrain Following:**
 * - Attempts to establish terrain-relative altitude target when enabled
 * - Requires valid terrain database and current position accuracy
 * - Falls back to barometric altitude if terrain data unavailable
 * 
 * @warning Altitude hold accuracy depends on barometer calibration and
 *          GPS/terrain data availability. Verify sensor health before
 *          relying on altitude hold for extended operations.
 * 
 * @see reset_offset_altitude() for slope offset management
 * @see terrain_enabled_in_current_mode() for terrain following validation
 * @see target_altitude structure in Plane.h:780-810 for target altitude storage
 * 
 * Source: Used in CRUISE mode elevator release detection and FBWB initialization
 * Integration: Called from flight mode transition logic and pilot input processing
 */
void Plane::set_target_altitude_current(void)
{
    // record altitude above sea level at the current time as our
    // target altitude
    target_altitude.amsl_cm = current_loc.alt;

    // reset any altitude slope offset
    reset_offset_altitude();

#if AP_TERRAIN_AVAILABLE
    // also record the terrain altitude if possible
    float terrain_altitude;
    if (terrain_enabled_in_current_mode() && terrain.height_above_terrain(terrain_altitude, true) && !terrain_disabled()) {
        target_altitude.terrain_following = true;
        target_altitude.terrain_alt_cm = terrain_altitude*100;
    } else {
        // if terrain following is disabled, or we don't know our
        // terrain altitude when we set the altitude then don't
        // terrain follow
        target_altitude.terrain_following = false;        
    }
#endif
}

/**
 * @brief Set target altitude from waypoint or location specification
 * 
 * @details Configures altitude target based on mission waypoint or commanded
 *          location, handling both absolute and relative altitude references
 *          with terrain following support for ground-relative navigation.
 * 
 * @param[in] loc Location structure containing altitude target and reference frame
 * 
 * @algorithm Location Processing:
 * 1. Extract altitude value from location structure
 * 2. Convert relative altitude to AMSL by adding home altitude
 * 3. Handle terrain following pending state for delayed initialization
 * 4. Configure terrain-relative target if location specifies terrain altitude
 * 5. Fall back to barometric AMSL targeting if terrain unavailable
 * 
 * @section location_altitude_types Location Altitude Reference Types
 * 
 * **Absolute Altitude (loc.relative_alt = false):**
 * - Altitude specified as AMSL (above mean sea level)
 * - Direct altitude target without home reference adjustment
 * - Used for GPS waypoints with absolute altitude specification
 * 
 * **Relative Altitude (loc.relative_alt = true):**
 * - Altitude specified relative to home location
 * - Automatically adjusted for field elevation differences
 * - Standard format for mission planning and waypoint navigation
 * 
 * **Terrain Altitude (loc.terrain_alt = true):**
 * - Altitude specified relative to ground level at waypoint location
 * - Requires terrain database and current location terrain data
 * - Enables terrain following navigation for ground-relative missions
 * 
 * @section terrain_following_setup Terrain Following Configuration
 * 
 * The function handles terrain following setup with validation:
 * - Checks for pending terrain data from previous initialization attempts
 * - Validates current location terrain data availability before activation
 * - Maintains terrain altitude target for consistent ground clearance
 * - Falls back to barometric altitude if terrain data unavailable
 * 
 * @note Terrain following requires valid terrain database coverage and
 *       GPS position accuracy for reliable ground-relative navigation
 * 
 * @warning Terrain altitude accuracy depends on terrain database resolution
 *          and GPS positioning accuracy. Verify terrain coverage before
 *          using terrain-relative waypoints in critical areas.
 * 
 * @see setup_terrain_target_alt() for terrain following initialization
 * @see target_altitude.terrain_following_pending for delayed terrain setup
 * @see Location structure altitude reference flags for altitude type specification
 * 
 * Source: Used by mission navigation and guided mode altitude commands
 * Integration: Called during waypoint transitions and altitude command processing
 */
void Plane::set_target_altitude_location(const Location &loc)
{
    target_altitude.amsl_cm = loc.alt;
    if (loc.relative_alt) {
        target_altitude.amsl_cm += home.alt;
    }
#if AP_TERRAIN_AVAILABLE
    if (target_altitude.terrain_following_pending) {
        /* we didn't get terrain data to init when we started on this
           target, retry
        */
        setup_terrain_target_alt(next_WP_loc);
    }
    /*
      if this location has the terrain_alt flag set and we know the
      terrain altitude of our current location then treat it as a
      terrain altitude
     */
    float height;
    if (loc.terrain_alt && terrain.height_above_terrain(height, true)) {
        target_altitude.terrain_following = true;
        target_altitude.terrain_alt_cm = loc.alt;
    } else {
        target_altitude.terrain_following = false;
    }
#endif
}

/**
 * @brief Calculate target altitude relative to home for TECS energy management
 * 
 * @details Provides home-relative target altitude with comprehensive adjustments
 *          for terrain following, lookahead calculations, mission offsets, and
 *          rangefinder corrections. This function serves as the primary interface
 *          between the altitude control system and the TECS controller.
 * 
 * @return int32_t Target altitude in centimeters relative to home location
 * 
 * @algorithm Multi-Source Altitude Calculation:
 * 1. **Terrain Following Mode** (if active and data available):
 *    - Convert terrain-relative target to home-relative equivalent
 *    - Apply terrain lookahead adjustment for obstacle avoidance
 *    - Add rangefinder correction for precision altitude control
 * 2. **Barometric Mode** (fallback or non-terrain operations):
 *    - Calculate AMSL target relative to home altitude
 *    - Apply mission altitude offset for flight plan adjustments
 *    - Add rangefinder correction for ground proximity accuracy
 * 
 * @section terrain_following_integration Terrain Following Algorithm
 * 
 * **Terrain Database Processing:**
 * - Uses terrain.height_relative_home_equivalent() for coordinate conversion
 * - Maintains consistent altitude reference across terrain variations
 * - Provides smooth transitions between terrain and barometric control
 * 
 * **Lookahead Adjustment:**
 * - Calculates terrain-based altitude adjustments for obstacle avoidance
 * - Provides early climb commands for approaching terrain obstacles
 * - Optimized for aircraft climb performance and safety margins
 * 
 * **Rangefinder Integration:**
 * - Adds precision ground distance corrections during landing operations
 * - Compensates for terrain database inaccuracies near landing sites
 * - Provides final approach altitude accuracy for safe landings
 * 
 * @section tecs_integration TECS Controller Integration
 * 
 * This function provides the altitude target for TECS energy management:
 * - Home-relative altitude enables consistent energy calculations
 * - Smooth altitude transitions prevent excessive pitch attitudes
 * - Mission altitude offsets support long-duration flight operations
 * - Rangefinder corrections improve landing precision and safety
 * 
 * @note Called at 50Hz rate to provide smooth altitude control commands
 *       to the TECS controller for coordinated airspeed and altitude management
 * 
 * @warning Terrain following accuracy depends on terrain database resolution
 *          and GPS positioning quality. Monitor terrain following status and
 *          EKF health for reliable ground-relative navigation.
 * 
 * @see lookahead_adjustment() for terrain obstacle avoidance calculations
 * @see rangefinder_correction() for precision altitude adjustments
 * @see mission_alt_offset() for flight plan altitude modifications
 * @see TECS_controller interface for energy management integration
 * 
 * Source: target_altitude structure in Plane.h:780-810 for altitude state
 * Integration: Primary interface between altitude control and TECS energy management
 */
int32_t Plane::relative_target_altitude_cm(void)
{
#if AP_TERRAIN_AVAILABLE
    float relative_home_height;
    if (target_altitude.terrain_following && 
        terrain.height_relative_home_equivalent(target_altitude.terrain_alt_cm*0.01f,
                                                relative_home_height, true)) {
        // add lookahead adjustment the target altitude
        target_altitude.lookahead = lookahead_adjustment();
        relative_home_height += target_altitude.lookahead;

#if AP_RANGEFINDER_ENABLED
        // correct for rangefinder data
        relative_home_height += rangefinder_correction();
#endif

        // we are following terrain, and have terrain data for the
        // current location. Use it.
        return relative_home_height*100;
    }
#endif
    int32_t relative_alt = target_altitude.amsl_cm - home.alt;
    relative_alt += mission_alt_offset()*100;
#if AP_RANGEFINDER_ENABLED
    relative_alt += rangefinder_correction() * 100;
#endif
    return relative_alt;
}

/**
 * @brief Modify target altitude by specified amount for pilot input integration
 * 
 * @details Adjusts current altitude target by a relative amount, maintaining
 *          consistency between barometric and terrain-relative altitude references.
 *          This function enables pilot altitude control in CRUISE and FBWB modes
 *          while preserving the active altitude reference frame.
 * 
 * @param[in] change_cm Altitude change in centimeters (positive = climb, negative = descend)
 * 
 * @algorithm Altitude Adjustment Process:
 * 1. Apply altitude change to AMSL (barometric) altitude target
 * 2. If terrain following is active and enabled:
 *    - Apply same change to terrain-relative altitude target
 *    - Maintain consistency between altitude reference frames
 * 3. Preserve altitude reference frame (barometric vs terrain-relative)
 * 
 * @section pilot_altitude_control Pilot Altitude Control Integration
 * 
 * **CRUISE Mode Usage:**
 * - Pilot elevator input directly modifies altitude target
 * - Provides manual altitude adjustment while maintaining navigation
 * - Enables terrain following with pilot override capability
 * 
 * **FBWB Mode Usage:**
 * - Elevator input creates altitude rate commands
 * - Integrated altitude changes maintain target altitude reference
 * - Supports both barometric and terrain-relative altitude control
 * 
 * **Terrain Following Behavior:**
 * - Maintains terrain-relative altitude when terrain following is active
 * - Preserves ground clearance during pilot altitude adjustments
 * - Automatically disables if terrain system is disabled for safety
 * 
 * @section altitude_reference_consistency Reference Frame Consistency
 * 
 * The function maintains dual altitude references:
 * - **AMSL Reference**: Always updated for barometric altitude control
 * - **Terrain Reference**: Updated only when terrain following is active
 * - **Frame Switching**: Allows seamless transitions between reference types
 * 
 * @note This function preserves the altitude control mode (barometric vs terrain)
 *       while allowing pilot input to modify the altitude target within that mode
 * 
 * @warning Large altitude changes may exceed aircraft climb/descent performance
 *          limits. The TECS controller will limit actual altitude rates based
 *          on aircraft performance and energy management constraints.
 * 
 * @see target_altitude structure in Plane.h:780-810 for altitude target storage
 * @see terrain_disabled() for terrain following status validation
 * 
 * Source: Used in CRUISE and FBWB modes for pilot altitude input processing
 * Integration: Called from pilot input processing and altitude command handlers
 */
void Plane::change_target_altitude(int32_t change_cm)
{
    target_altitude.amsl_cm += change_cm;
#if AP_TERRAIN_AVAILABLE
    if (target_altitude.terrain_following && !terrain_disabled()) {
        target_altitude.terrain_alt_cm += change_cm;
    }
#endif
}

/**
 * @brief Set target altitude based on proportional position along waypoint segment
 * 
 * @details Calculates intermediate altitude targets during waypoint transitions
 *          using proportional interpolation between previous and next waypoint
 *          altitudes. Includes altitude slope reconstruction for missed altitude
 *          targets to ensure safe climb performance.
 * 
 * @param[in] loc Destination waypoint location with target altitude
 * @param[in] proportion Position along waypoint segment (0.0 = destination, 1.0 = start)
 * 
 * @algorithm Proportional Altitude Calculation:
 * 1. Set target altitude to destination waypoint altitude
 * 2. Calculate proportional offset from altitude slope difference
 * 3. Apply negative offset to work backwards from destination
 * 4. Handle altitude slope reconstruction for missed climb targets
 * 5. Adjust offset scaling for partial segment completion
 * 
 * @section altitude_interpolation Waypoint Altitude Interpolation
 * 
 * **Proportion Values:**
 * - **proportion = 0.0**: Aircraft has reached destination waypoint
 * - **proportion = 1.0**: Aircraft is at starting waypoint position  
 * - **proportion = 0.5**: Aircraft is halfway between waypoints
 * 
 * **Altitude Calculation:**
 * - Base altitude set to destination waypoint altitude
 * - Proportional adjustment applied based on altitude slope offset
 * - Negative scaling works backwards from destination to current position
 * 
 * @section altitude_slope_reconstruction Missed Altitude Recovery
 * 
 * **ALT_SLOPE_MAX_HEIGHT Parameter:**
 * - Defines maximum altitude error threshold for slope reconstruction
 * - Triggers altitude slope rebuilding when aircraft is significantly below target
 * - Prevents excessive climb demands that could cause stall conditions
 * 
 * **Recovery Algorithm:**
 * When altitude error exceeds threshold and climbing is required:
 * 1. Recalculate altitude slope from current position to destination
 * 2. Apply proportional offset for current position along segment
 * 3. Scale remaining offset to account for partial segment completion
 * 4. Maintain gradual climb profile within aircraft performance limits
 * 
 * @section navigation_integration Navigation System Integration
 * 
 * Used by landing system and navigation controllers for:
 * - Smooth altitude transitions during mission execution
 * - Landing approach altitude profile management
 * - Terrain following with waypoint altitude interpolation
 * - Energy-efficient flight path optimization
 * 
 * @note The proportion value typically comes from the navigation controller's
 *       line_path_proportion calculation based on current aircraft position
 * 
 * @warning Altitude slope reconstruction helps prevent dangerous climb attitudes
 *          but may result in missed waypoint altitudes. Monitor aircraft energy
 *          state and climb performance during steep altitude transitions.
 * 
 * @see set_target_altitude_location() for waypoint altitude configuration
 * @see set_offset_altitude_location() for altitude slope calculations
 * @see calc_altitude_error_cm() for altitude deviation measurement
 * @see g.alt_slope_max_height parameter for slope reconstruction threshold
 * 
 * Source: Used by AP_Landing system and navigation altitude management
 * Integration: Called during waypoint transitions with navigation controller proportion
 */
void Plane::set_target_altitude_proportion(const Location &loc, float proportion)
{
    set_target_altitude_location(loc);
    proportion = constrain_float(proportion, 0.0f, 1.0f);
    change_target_altitude(-target_altitude.offset_cm*proportion);

    // rebuild the altitude slope if we are above it and supposed to be climbing
    if (g.alt_slope_max_height > 0) {
        if (target_altitude.offset_cm > 0 && calc_altitude_error_cm() < -100 * g.alt_slope_max_height) {
            set_target_altitude_location(loc);
            set_offset_altitude_location(current_loc, loc);
            change_target_altitude(-target_altitude.offset_cm*proportion);
            // adjust the new target offset altitude to reflect that we are partially already done
            if (proportion > 0.0f)
                target_altitude.offset_cm = ((float)target_altitude.offset_cm)/proportion;
        }
    }
}

#if AP_TERRAIN_AVAILABLE
/**
 * @brief Set target altitude with terrain-relative interpolation between waypoints
 * 
 * @details Calculates intermediate terrain-relative altitude targets during
 *          waypoint transitions where the destination waypoint specifies terrain
 *          altitude. Provides smooth ground-relative altitude transitions while
 *          maintaining consistent terrain clearance.
 * 
 * @return bool True if terrain interpolation successful, false if terrain data unavailable
 * 
 * @algorithm Terrain Altitude Interpolation:
 * 1. Validate waypoint terrain altitude configuration and flags
 * 2. Retrieve terrain-relative altitude for previous waypoint location
 * 3. Retrieve terrain-relative altitude for destination waypoint location  
 * 4. Perform linear interpolation based on current waypoint segment proportion
 * 5. Configure interpolated altitude as new terrain-relative target
 * 6. Update altitude target with terrain-following enabled
 * 
 * @section terrain_interpolation_validation Input Validation
 * 
 * **Required Waypoint Configuration:**
 * - next_WP_loc.terrain_alt must be true (terrain-relative altitude specified)
 * - next_WP_loc.relative_alt must be true (home-relative altitude reference)
 * - Both waypoints must have valid terrain data available
 * 
 * **Error Handling:**
 * - Internal error logged if waypoint configuration is invalid
 * - Returns false if terrain data unavailable for either waypoint
 * - Allows altitude control fallback to barometric mode
 * 
 * @section terrain_altitude_calculation Terrain Altitude Processing
 * 
 * **Altitude Frame Conversion:**
 * - Uses Location::AltFrame::ABOVE_TERRAIN for consistent terrain referencing
 * - Handles terrain database coordinate system conversions automatically
 * - Maintains accuracy across varying terrain elevations
 * 
 * **Linear Interpolation:**
 * - Proportional blending based on auto_state.wp_proportion value
 * - Smooth altitude transitions prevent abrupt terrain following changes
 * - Maintains ground clearance throughout waypoint segment
 * 
 * @section terrain_following_integration Mission Planning Integration
 * 
 * Used during autonomous missions with terrain-relative waypoints:
 * - Enables smooth terrain following between waypoints at different ground elevations
 * - Maintains consistent ground clearance during terrain transitions
 * - Supports complex terrain-following flight plans
 * - Provides fail-safe fallback if terrain data becomes unavailable
 * 
 * @note This function requires terrain database coverage for both waypoints
 *       and valid GPS position accuracy for reliable terrain altitude calculation
 * 
 * @warning Terrain following accuracy depends on terrain database resolution
 *          and positioning accuracy. Monitor terrain following status during
 *          critical low-altitude operations over varying terrain.
 * 
 * @see auto_state.wp_proportion for current waypoint segment position
 * @see set_target_altitude_location() for terrain altitude target configuration
 * @see Location::get_alt_m() for terrain altitude frame conversion
 * 
 * Source: Used by mission navigation system for terrain-relative waypoint transitions
 * Integration: Called during AUTO mode terrain following operations
 */
bool Plane::set_target_altitude_proportion_terrain(void)
{
    if (!next_WP_loc.terrain_alt ||
        !next_WP_loc.relative_alt) {
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
        return false;
    }
    /*
      we first need to get the height of the terrain at prev_WP_loc
     */
    float prev_WP_height_terrain;
    if (!plane.prev_WP_loc.get_alt_m(Location::AltFrame::ABOVE_TERRAIN,
                                     prev_WP_height_terrain)) {
        return false;
    }
    // and next_WP_loc alt as terrain
    float next_WP_height_terrain;
    if (!plane.next_WP_loc.get_alt_m(Location::AltFrame::ABOVE_TERRAIN,
                                     next_WP_height_terrain)) {
        return false;
    }
    Location loc = next_WP_loc;
    const auto alt = linear_interpolate(prev_WP_height_terrain, next_WP_height_terrain,
                                        plane.auto_state.wp_proportion, 0, 1);

    loc.set_alt_m(alt, Location::AltFrame::ABOVE_TERRAIN);

    set_target_altitude_location(loc);

    return true;
}
#endif // AP_TERRAIN_AVAILABLE

/*
  constrain target altitude to be between two locations. Used to
  ensure we stay within two waypoints in altitude
 */
void Plane::constrain_target_altitude_location(const Location &loc1, const Location &loc2)
{
    if (loc1.alt > loc2.alt) {
        target_altitude.amsl_cm = constrain_int32(target_altitude.amsl_cm, loc2.alt, loc1.alt);
    } else {
        target_altitude.amsl_cm = constrain_int32(target_altitude.amsl_cm, loc1.alt, loc2.alt);
    }
}

/**
 * @brief Calculate altitude error for TECS controller feedback
 * 
 * @details Computes the difference between target and current altitude using
 *          the appropriate reference frame (terrain-relative or barometric).
 *          Includes terrain lookahead adjustments for obstacle avoidance and
 *          barometric adjustments for accurate altitude control.
 * 
 * @return int32_t Altitude error in centimeters (positive = above target, negative = below target)
 * 
 * @algorithm Altitude Error Calculation:
 * 
 * **Terrain Following Mode** (when active and terrain data available):
 * 1. Get current terrain-relative altitude from terrain database
 * 2. Add terrain lookahead adjustment for obstacle avoidance
 * 3. Calculate error against terrain-relative target altitude
 * 4. Return difference with lookahead compensation
 * 
 * **Barometric Mode** (fallback or non-terrain operations):
 * 1. Use AMSL target altitude as reference
 * 2. Compare against adjusted barometric altitude (with mission offsets)
 * 3. Return AMSL altitude error for TECS controller
 * 
 * @section error_calculation_modes Altitude Reference Modes
 * 
 * **Terrain Following Error:**
 * - Uses ground-relative altitude measurements for consistent terrain clearance
 * - Includes lookahead adjustment to prevent terrain collision
 * - Accounts for terrain database accuracy and GPS positioning errors
 * - Provides early climb commands for approaching terrain obstacles
 * 
 * **Barometric Error:**
 * - Uses pressure altitude relative to home location
 * - Includes mission altitude offsets for long-duration flight operations
 * - Compensates for barometric pressure changes during flight
 * - Standard altitude control for non-terrain operations
 * 
 * @section tecs_integration TECS Controller Integration
 * 
 * The altitude error feeds directly into TECS energy management:
 * - Positive error (above target): Reduce engine power, allow descent
 * - Negative error (below target): Increase engine power, command climb
 * - Error magnitude determines pitch attitude and throttle adjustments
 * - Smooth error transitions prevent excessive aircraft attitude changes
 * 
 * @note Called at high frequency (50-400Hz) to provide responsive altitude
 *       control feedback to the TECS energy management system
 * 
 * @warning Large altitude errors may indicate sensor failures, navigation
 *          problems, or inappropriate altitude targets. Monitor altitude
 *          error magnitude for system health assessment.
 * 
 * @see target_altitude.lookahead for terrain obstacle avoidance adjustment
 * @see adjusted_altitude_cm() for barometric altitude with mission offsets
 * @see terrain.height_above_terrain() for terrain-relative altitude measurement
 * 
 * Source: Primary feedback for TECS altitude control loop
 * Integration: Called by TECS controller for altitude error feedback
 */
int32_t Plane::calc_altitude_error_cm(void)
{
#if AP_TERRAIN_AVAILABLE
    float terrain_height;
    if (target_altitude.terrain_following && 
        terrain.height_above_terrain(terrain_height, true)) {
        return target_altitude.lookahead*100 + target_altitude.terrain_alt_cm - (terrain_height*100);
    }
#endif
    return target_altitude.amsl_cm - adjusted_altitude_cm();
}

/**
 * @brief Enforce altitude safety limits and fence boundaries for FBWB operations
 * 
 * @details Validates and constrains target altitude against configured safety
 *          limits including geofence boundaries and minimum cruise altitude.
 *          Provides critical safety enforcement for pilot-controlled altitude
 *          modes to prevent ground collision and airspace violations.
 * 
 * @algorithm Safety Limit Enforcement:
 * 1. Extract fence altitude limits (minimum and maximum) with safety margins
 * 2. Apply cruise altitude floor configuration for minimum safe altitude
 * 3. Determine highest priority minimum altitude from available sources
 * 4. Apply altitude constraints based on current altitude reference mode:
 *    - Terrain following: Constrain terrain-relative altitude targets
 *    - Barometric mode: Constrain AMSL altitude targets relative to home
 * 
 * @section safety_limit_sources Altitude Safety Limit Sources
 * 
 * **Geofence Altitude Limits (AP_FENCE_ENABLED):**
 * - AC_FENCE_TYPE_ALT_MIN: Minimum altitude fence with safety margin
 * - AC_FENCE_TYPE_ALT_MAX: Maximum altitude fence with safety margin  
 * - Includes buffer margins to account for altitude control accuracy
 * - Prevents airspace violations and regulatory compliance issues
 * 
 * **Cruise Altitude Floor (g.cruise_alt_floor):**
 * - Minimum altitude for cruise operations to ensure obstacle clearance
 * - Applied in addition to fence limits for conservative safety margin
 * - Prevents low-altitude flight in areas with unknown obstacles
 * - Takes precedence when higher than fence minimum altitude
 * 
 * @section altitude_constraint_application Constraint Application by Mode
 * 
 * **Terrain Following Mode:**
 * - Applies constraints to terrain-relative altitude targets
 * - Maintains consistent ground clearance while respecting limits
 * - Prevents terrain following below minimum safe altitude
 * - Ensures maximum altitude compliance with terrain variations
 * 
 * **Barometric Mode:**
 * - Applies constraints to AMSL altitude targets relative to home
 * - Provides consistent altitude limiting across flight areas
 * - Standard constraint application for non-terrain operations
 * - Compatible with traditional altitude control methods
 * 
 * @section fbwb_safety_integration FBWB Mode Safety Integration
 * 
 * Critical for FBWB mode operations where:
 * - Pilot has direct altitude control authority
 * - Altitude commands may exceed safe operational limits
 * - Automated enforcement prevents dangerous altitude selections
 * - Maintains flight safety without pilot intervention requirements
 * 
 * @note This function provides automated safety enforcement that operates
 *       transparently to prevent altitude limit violations while preserving
 *       pilot control authority within safe operational boundaries
 * 
 * @warning Altitude safety limits are critical for preventing ground collision
 *          and airspace violations. Ensure proper configuration of fence limits
 *          and cruise altitude floor for operational environment.
 * 
 * @see fence.get_safe_alt_min()/get_safe_alt_max() for geofence altitude limits
 * @see g.cruise_alt_floor parameter for minimum cruise altitude configuration
 * @see target_altitude structure for altitude target storage and constraint application
 * 
 * Source: Called from FBWB and CRUISE modes during altitude target updates
 * Integration: Essential safety system for pilot-controlled altitude modes
 */
void Plane::check_fbwb_altitude(void)
{
    float max_alt_cm = 0.0;
    float min_alt_cm = 0.0;
    bool should_check_max = false;
    bool should_check_min = false;

#if AP_FENCE_ENABLED
    // taking fence max and min altitude (with margin)
    const uint8_t enabled_fences = plane.fence.get_enabled_fences();
    if ((enabled_fences & AC_FENCE_TYPE_ALT_MIN) != 0) {
        min_alt_cm = plane.fence.get_safe_alt_min()*100.0;
        should_check_min = true;
    }
    if ((enabled_fences & AC_FENCE_TYPE_ALT_MAX) != 0) {
        max_alt_cm = plane.fence.get_safe_alt_max()*100.0;
        should_check_max = true;
    }
#endif

    if (g.cruise_alt_floor > 0) {
        // FBWB min altitude exists
        min_alt_cm = MAX(min_alt_cm, plane.g.cruise_alt_floor*100.0);
        should_check_min = true;
    }

    if (!should_check_min && !should_check_max) {
        return;
    }

//check if terrain following (min and max)
#if AP_TERRAIN_AVAILABLE
    if (target_altitude.terrain_following) {
        // set our target terrain height to be at least the min set
        if (should_check_max) {
            target_altitude.terrain_alt_cm = MIN(target_altitude.terrain_alt_cm, max_alt_cm);
        }
        if (should_check_min) {
            target_altitude.terrain_alt_cm = MAX(target_altitude.terrain_alt_cm, min_alt_cm);
        }
        return;
    }
#endif

    if (should_check_max) {
        target_altitude.amsl_cm = MIN(target_altitude.amsl_cm, home.alt + max_alt_cm);
    }
    if (should_check_min) {
        target_altitude.amsl_cm = MAX(target_altitude.amsl_cm, home.alt + min_alt_cm);
    }
}

/**
 * @brief Reset altitude slope offset for direct altitude targeting
 * 
 * @details Clears the altitude slope offset used for gradual altitude transitions
 *          between waypoints, causing the aircraft to target the destination
 *          altitude directly without slope calculations.
 * 
 * @note Used when immediate altitude changes are required or when altitude
 *       slope calculations are inappropriate for the current flight situation
 * 
 * Source: target_altitude.offset_cm in Plane.h:788
 */
void Plane::reset_offset_altitude(void)
{
    target_altitude.offset_cm = 0;
}


/**
 * @brief Calculate altitude slope offset between two waypoint locations
 * 
 * @details Computes the altitude difference between start and destination
 *          locations to establish gradual altitude transition slopes for
 *          smooth waypoint navigation and energy-efficient flight profiles.
 * 
 * @param[in] start_loc Starting waypoint location for altitude slope calculation
 * @param[in] destination_loc Destination waypoint location for altitude target
 * 
 * @algorithm Altitude Slope Calculation:
 * 1. Calculate altitude difference between destination and start locations
 * 2. Set positive offset for climbs, negative for descents
 * 3. Handle terrain-relative altitude calculations for terrain following
 * 4. Apply altitude slope minimum threshold to prevent micro-adjustments
 * 5. Disable slopes during landing operations for precision approach control
 * 
 * @section altitude_slope_behavior Altitude Slope Behavior
 * 
 * **Positive Offset (destination above start):**
 * - Gradual climb profile between waypoints
 * - Energy-efficient altitude gain over distance
 * - Prevents excessive pitch attitudes during climb
 * 
 * **Negative Offset (destination below start):**
 * - Gradual descent profile between waypoints
 * - Controlled energy dissipation during descent
 * - Smooth altitude transitions without dive attitudes
 * 
 * **Terrain Following Integration:**
 * - Uses terrain-relative altitude when terrain following is active
 * - Maintains consistent ground clearance during slope transitions
 * - Adapts to terrain variations between waypoint locations
 * 
 * @section slope_optimization Performance Optimization
 * 
 * **ALT_SLOPE_MIN Threshold:**
 * - Disables slopes below minimum altitude difference threshold
 * - Prevents unnecessary slope calculations for small altitude changes
 * - Improves waypoint tracking accuracy for precision missions
 * - Reduces computational overhead for minimal altitude adjustments
 * 
 * **Landing Operation Handling:**
 * - Disables altitude slopes during landing flight stage
 * - Ensures precision approach control without slope interference
 * - Maintains direct altitude targeting for landing accuracy
 * 
 * @note Altitude slopes provide energy-efficient flight paths while
 *       maintaining aircraft performance within safe operating limits
 * 
 * @warning Large altitude differences may create slopes exceeding aircraft
 *          climb/descent performance. Monitor TECS energy management during
 *          steep altitude transitions.
 * 
 * @see g.alt_slope_min parameter for minimum slope threshold configuration
 * @see target_altitude.offset_cm for altitude slope storage
 * @see AP_FixedWing::FlightStage::LAND for landing operation detection
 * 
 * Source: Used by waypoint navigation and altitude slope management systems
 * Integration: Called during waypoint transitions for smooth altitude profiles
 */
void Plane::set_offset_altitude_location(const Location &start_loc, const Location &destination_loc)
{
    ftype alt_difference_m = 0;
    if (destination_loc.get_height_above(start_loc, alt_difference_m)) {
        target_altitude.offset_cm = alt_difference_m * 100;
    } else {
        target_altitude.offset_cm = 0;
    }

#if AP_TERRAIN_AVAILABLE
    /*
      if this location has the terrain_alt flag set and we know the
      terrain altitude of our current location then treat it as a
      terrain altitude
     */
    float height;
    if (destination_loc.terrain_alt && 
        target_altitude.terrain_following &&
        terrain.height_above_terrain(height, true)) {
        target_altitude.offset_cm = target_altitude.terrain_alt_cm - (height * 100);
    }
#endif

    if (flight_stage != AP_FixedWing::FlightStage::LAND) {
        // if we are within ALT_SLOPE_MIN meters of the target altitude then
        // reset the offset to not use an altitude slope. This allows for more
        // accurate flight of missions where the aircraft may lose or gain a bit
        // of altitude near waypoint turn points due to local terrain changes
        if (g.alt_slope_min <= 0 ||
            labs(target_altitude.offset_cm)*0.01f < g.alt_slope_min) {
            target_altitude.offset_cm = 0;
        }
    }
}

/**
 * @brief Determine if current aircraft position is above specified location
 * 
 * @details Compares current aircraft altitude with specified location altitude
 *          using appropriate reference frame (terrain-relative or barometric).
 *          Critical for altitude slope decisions and flight safety assessments.
 * 
 * @param[in] loc Location to compare against current aircraft position
 * 
 * @return bool True if current position is above specified location
 * 
 * @algorithm Altitude Comparison Logic:
 * 
 * **Terrain Following Mode** (when loc.terrain_alt and terrain data available):
 * 1. Get current terrain-relative altitude from terrain database
 * 2. Convert location altitude to terrain-relative reference
 * 3. Account for relative/absolute altitude flag configuration
 * 4. Compare terrain-relative altitudes for ground-relative assessment
 * 
 * **Barometric Mode** (fallback or non-terrain operations):
 * 1. Convert location altitude to AMSL reference if relative flag set
 * 2. Compare barometric AMSL altitudes for pressure-based assessment
 * 3. Use direct altitude comparison for absolute altitude references
 * 
 * @section terrain_comparison_complexity Terrain Following Complexity
 * 
 * In terrain following mode, "above" has special meaning:
 * - **Ground-Relative Comparison**: Current altitude above terrain vs target altitude above terrain
 * - **Terrain Variation Handling**: Aircraft at lower pressure altitude may still be "above" target if over lower terrain
 * - **Mixed Reference Frames**: Handles comparison between terrain and barometric altitude references
 * 
 * Example Scenario:
 * - Aircraft at 1000m AMSL over 800m terrain = 200m AGL
 * - Target at 1100m AMSL over 900m terrain = 200m AGL  
 * - Aircraft is NOT above target (same ground clearance despite lower AMSL)
 * 
 * @section altitude_slope_integration Altitude Slope Integration
 * 
 * Used by altitude slope calculations to determine:
 * - Whether to apply gradual descent profiles (when above target)
 * - Whether to use rapid climb profiles (when below target)
 * - Flight mode altitude transition behavior optimization
 * - Energy management decisions for TECS controller
 * 
 * @note This function is critical for safe altitude slope calculations and
 *       ensures appropriate altitude transition behavior based on current
 *       aircraft position relative to navigation targets
 * 
 * @warning Terrain following comparisons depend on terrain database accuracy
 *          and GPS positioning quality. Invalid terrain data may result in
 *          incorrect altitude relationship assessments.
 * 
 * @see setup_alt_slope() for altitude slope decision making
 * @see terrain.height_above_terrain() for terrain-relative altitude measurement
 * @see Location altitude reference flags for altitude type specification
 * 
 * Source: Used by navigation and altitude control systems for position assessment
 * Integration: Critical for altitude slope logic and flight safety decisions
 */
bool Plane::above_location_current(const Location &loc)
{
#if AP_TERRAIN_AVAILABLE
    float terrain_alt;
    if (loc.terrain_alt && 
        terrain.height_above_terrain(terrain_alt, true)) {
        float loc_alt = loc.alt*0.01f;
        if (!loc.relative_alt) {
            loc_alt -= home.alt*0.01f;
        }
        return terrain_alt > loc_alt;
    }
#endif

    float loc_alt_cm = loc.alt;
    if (loc.relative_alt) {
        loc_alt_cm += home.alt;
    }
    return current_loc.alt > loc_alt_cm;
}

/*
  modify a destination to be setup for terrain following if
  TERRAIN_FOLLOW is enabled
 */
void Plane::setup_terrain_target_alt(Location &loc)
{
#if AP_TERRAIN_AVAILABLE
    if (terrain_enabled_in_current_mode()) {
        if (!loc.change_alt_frame(Location::AltFrame::ABOVE_TERRAIN)) {
            target_altitude.terrain_following_pending = true;
            return;
        }
    }
    target_altitude.terrain_following_pending = false;
#endif
}

/*
  return current_loc.alt adjusted for ALT_OFFSET
  This is useful during long flights to account for barometer changes
  from the GCS, or to adjust the flying height of a long mission
 */
int32_t Plane::adjusted_altitude_cm(void)
{
    return current_loc.alt - (mission_alt_offset()*100);
}

/*
  return home-relative altitude adjusted for ALT_OFFSET. This is useful
  during long flights to account for barometer changes from the GCS,
  or to adjust the flying height of a long mission.
 */
int32_t Plane::adjusted_relative_altitude_cm(void)
{
    return (relative_altitude - mission_alt_offset())*100;
}


/*
  return the mission altitude offset. This raises or lowers all
  mission items. It is primarily set using the ALT_OFFSET parameter,
  but can also be adjusted by the rangefinder landing code for a
  NAV_LAND command if we have aborted a steep landing
 */
float Plane::mission_alt_offset(void)
{
    float ret = g.alt_offset;
    if (control_mode == &mode_auto &&
            (flight_stage == AP_FixedWing::FlightStage::LAND || auto_state.wp_is_land_approach)) {
        // when landing after an aborted landing due to too high glide
        // slope we use an offset from the last landing attempt
        ret += landing.alt_offset;
    }
    return ret;
}

/*
  return the height in meters above the next_WP_loc altitude
 */
float Plane::height_above_target(void)
{
    float target_alt = next_WP_loc.alt*0.01;
    if (!next_WP_loc.relative_alt) {
        target_alt -= ahrs.get_home().alt*0.01f;
    }

#if AP_TERRAIN_AVAILABLE
    // also record the terrain altitude if possible
    float terrain_altitude;
    if (next_WP_loc.terrain_alt && 
        terrain.height_above_terrain(terrain_altitude, true)) {
        return terrain_altitude - target_alt;
    }
#endif

    return (adjusted_altitude_cm()*0.01f - ahrs.get_home().alt*0.01f) - target_alt;
}

/*
  work out target altitude adjustment from terrain lookahead
 */
float Plane::lookahead_adjustment(void)
{
#if AP_TERRAIN_AVAILABLE
    int32_t bearing_cd;
    int16_t distance;
    // work out distance and bearing to target
    if (control_mode == &mode_fbwb) {
        // there is no target waypoint in FBWB, so use yaw as an approximation
        bearing_cd = ahrs.yaw_sensor;
        distance = g.terrain_lookahead;
    } else if (!reached_loiter_target()) {
        bearing_cd = nav_controller->target_bearing_cd();
        distance = constrain_float(auto_state.wp_distance, 0, g.terrain_lookahead);
    } else {
        // no lookahead when loitering
        bearing_cd = 0;
        distance = 0;
    }
    if (distance <= 0) {
        // no lookahead
        return 0;
    }

    
    float groundspeed = ahrs.groundspeed();
    if (groundspeed < 1) {
        // we're not moving
        return 0;
    }
    // we need to know the climb ratio. We use 50% of the maximum
    // climb rate so we are not constantly at 100% throttle and to
    // give a bit more margin on terrain
    float climb_ratio = 0.5f * TECS_controller.get_max_climbrate() / groundspeed;

    if (climb_ratio <= 0) {
        // lookahead makes no sense for negative climb rates
        return 0;
    }
    
    // ask the terrain code for the lookahead altitude change
    float lookahead = terrain.lookahead(bearing_cd*0.01f, distance, climb_ratio);
    
    if (target_altitude.offset_cm < 0) {
        // we are heading down to the waypoint, so we don't need to
        // climb as much
        lookahead += target_altitude.offset_cm*0.01f;
    }

    // constrain lookahead to a reasonable limit
    return constrain_float(lookahead, 0, 1000.0f);
#else
    return 0;
#endif
}


#if AP_RANGEFINDER_ENABLED
/**
 * @brief Calculate rangefinder-based altitude correction for precision control
 * 
 * @details Provides altitude offset correction based on rangefinder ground
 *          distance measurements to improve altitude accuracy during landing
 *          operations. Critical for precision landings and ground proximity.
 * 
 * @return float Altitude correction in meters (positive = fly higher, negative = fly lower)
 * 
 * @algorithm Rangefinder Correction Logic:
 * 1. Validate rangefinder data freshness (5-second timeout)
 * 2. Check rangefinder usage policy and flight stage requirements
 * 3. Return stored correction value from rangefinder processing
 * 4. Return zero if rangefinder unavailable or inappropriate
 * 
 * @section correction_validation Data Validation
 * 
 * **Data Freshness Check:**
 * - 5-second timeout prevents use of stale rangefinder data
 * - Ensures altitude corrections based on current ground proximity
 * - Provides safety fallback when rangefinder becomes unavailable
 * 
 * **Usage Policy Validation:**
 * - Requires TAKEOFF_LANDING usage configuration
 * - Restricts correction to landing flight stage for safety
 * - Prevents inappropriate use during cruise or climb operations
 * 
 * @section precision_landing_integration Precision Landing Integration
 * 
 * The rangefinder correction system provides:
 * - Final approach altitude refinement for safe touchdown
 * - Compensation for terrain database inaccuracies near landing sites
 * - Real-time ground proximity feedback for landing controllers
 * - Automatic disengagement when rangefinder data becomes unreliable
 * 
 * **Safety Features:**
 * - Timeout protection prevents stale data usage
 * - Flight stage restriction prevents inappropriate corrections
 * - Gradual correction changes through low-pass filtering
 * - Automatic disengagement for large correction changes (>30m)
 * 
 * @note Rangefinder corrections are applied in addition to barometric and
 *       terrain-based altitude control to provide maximum landing accuracy
 * 
 * @warning Large correction values may indicate rangefinder malfunction or
 *          inappropriate terrain conditions. Monitor correction magnitude
 *          for system health assessment during landing operations.
 * 
 * @see rangefinder_state.correction for stored correction value
 * @see rangefinder_height_update() for correction calculation and validation
 * @see RangeFinderUse::TAKEOFF_LANDING for usage policy configuration
 * 
 * Source: rangefinder_state structure in Plane.h:221
 * Integration: Applied by altitude control system during precision landing
 */
float Plane::rangefinder_correction(void)
{
    if (millis() - rangefinder_state.last_correction_time_ms > 5000) {
        // we haven't had any rangefinder data for 5s - don't use it
        return 0;
    }

    // for now we only support the rangefinder for landing 
    bool using_rangefinder = (rangefinder_use(RangeFinderUse::TAKEOFF_LANDING) && flight_stage == AP_FixedWing::FlightStage::LAND);
    if (!using_rangefinder) {
        return 0;
    }

    return rangefinder_state.correction;
}

/*
  correct rangefinder data for terrain height difference between
  NAV_LAND point and current location
 */
void Plane::rangefinder_terrain_correction(float &height)
{
#if AP_TERRAIN_AVAILABLE
    if (!rangefinder_use(RangeFinderUse::TAKEOFF_LANDING) ||
        flight_stage != AP_FixedWing::FlightStage::LAND ||
        !terrain_enabled_in_current_mode()) {
        return;
    }
    float terrain_amsl1, terrain_amsl2;
    if (!terrain.height_amsl(current_loc, terrain_amsl1) ||
        !terrain.height_amsl(next_WP_loc, terrain_amsl2)) {
        return;
    }
    float correction = (terrain_amsl1 - terrain_amsl2);
    height += correction;
    auto_state.terrain_correction = correction;
#endif
}

/*
  update the offset between rangefinder height and terrain height
 */
void Plane::rangefinder_height_update(void)
{
    const auto orientation = rangefinder_orientation();
    bool range_ok = rangefinder.status_orient(orientation) == RangeFinder::Status::Good;
    float distance = rangefinder.distance_orient(orientation);
    float corrected_distance = distance;

    /*
      correct distance for attitude
     */
    if (range_ok) {
        // correct the range for attitude
        const auto &dcm = ahrs.get_rotation_body_to_ned();

        Vector3f v{corrected_distance, 0, 0};
        v.rotate(orientation);
        v = dcm * v;

        if (!is_positive(v.z)) {
            // not pointing at the ground
            range_ok = false;
        } else {
            corrected_distance = v.z;
        }
    }

    if (range_ok && ahrs.home_is_set()) {
        if (!rangefinder_state.have_initial_reading) {
            rangefinder_state.have_initial_reading = true;
            rangefinder_state.initial_range = distance;
        }
        rangefinder_state.height_estimate = corrected_distance;

        rangefinder_terrain_correction(rangefinder_state.height_estimate);

        // we consider ourselves to be fully in range when we have 10
        // good samples (0.2s) that are different by 5% of the maximum
        // range from the initial range we see. The 5% change is to
        // catch Lidars that are giving a constant range, either due
        // to misconfiguration or a faulty sensor
        if (rangefinder_state.in_range_count < 10) {
            if (!is_equal(distance, rangefinder_state.last_distance) &&
                fabsf(rangefinder_state.initial_range - distance) > 0.05f * rangefinder.max_distance_orient(rangefinder_orientation())) {
                rangefinder_state.in_range_count++;
            }
            if (fabsf(rangefinder_state.last_distance - distance) > rangefinder.max_distance_orient(rangefinder_orientation())*0.2) {
                // changes by more than 20% of full range will reset counter
                rangefinder_state.in_range_count = 0;
            }
        } else {
            rangefinder_state.in_range = true;
            bool flightstage_good_for_rangefinder_landing = false;
            if (flight_stage == AP_FixedWing::FlightStage::LAND) {
                flightstage_good_for_rangefinder_landing = true;
            }
#if HAL_QUADPLANE_ENABLED
            if (control_mode == &mode_qland ||
                control_mode == &mode_qrtl ||
                (control_mode == &mode_auto && quadplane.is_vtol_land(plane.mission.get_current_nav_cmd().id))) {
                flightstage_good_for_rangefinder_landing = true;
            }
#endif
            if (!rangefinder_state.in_use &&
                flightstage_good_for_rangefinder_landing &&
                rangefinder_use(RangeFinderUse::TAKEOFF_LANDING)) {
                rangefinder_state.in_use = true;
                gcs().send_text(MAV_SEVERITY_INFO, "Rangefinder engaged at %.2fm", (double)rangefinder_state.height_estimate);
            }
        }
        rangefinder_state.last_distance = distance;
    } else {
        rangefinder_state.in_range_count = 0;
        rangefinder_state.in_range = false;
    }

    if (rangefinder_state.in_range) {
        // If not using terrain data, we expect zero correction when our height above target is equal to our rangefinder measurement
        float correction = height_above_target() - rangefinder_state.height_estimate;

#if AP_TERRAIN_AVAILABLE
        // if we are terrain following then correction is based on terrain data
        float terrain_altitude;
        if ((target_altitude.terrain_following || terrain_enabled_in_current_mode()) && 
            terrain.height_above_terrain(terrain_altitude, true)) {
            correction = terrain_altitude - rangefinder_state.height_estimate;
        }
#endif    

        // remember the last correction. Use a low pass filter unless
        // the old data is more than 5 seconds old
        uint32_t now = millis();
        if (now - rangefinder_state.last_correction_time_ms > 5000) {
            rangefinder_state.correction = correction;
            rangefinder_state.initial_correction = correction;
            if (rangefinder_use(RangeFinderUse::TAKEOFF_LANDING)) {
                landing.set_initial_slope();
            }
            rangefinder_state.last_correction_time_ms = now;
        } else {
            rangefinder_state.correction = 0.8f*rangefinder_state.correction + 0.2f*correction;
            rangefinder_state.last_correction_time_ms = now;
            if (fabsf(rangefinder_state.correction - rangefinder_state.initial_correction) > 30) {
                // the correction has changed by more than 30m, reset use of Lidar. We may have a bad lidar
                if (rangefinder_state.in_use) {
                    gcs().send_text(MAV_SEVERITY_INFO, "Rangefinder disengaged at %.2fm", (double)rangefinder_state.height_estimate);
                }
                memset(&rangefinder_state, 0, sizeof(rangefinder_state));
            }
        }
        
    }
}
#endif  // AP_RANGEFINDER_ENABLED

/*
  determine if Non Auto Terrain Disable is active and allowed in present control mode
 */
bool Plane::terrain_disabled()
{
    return control_mode->allows_terrain_disable() && non_auto_terrain_disable;
}


/*
  Check if terrain following is enabled for the current mode
 */
#if AP_TERRAIN_AVAILABLE
const Plane::TerrainLookupTable Plane::Terrain_lookup[] = {
    {Mode::Number::FLY_BY_WIRE_B, terrain_bitmask::FLY_BY_WIRE_B},
    {Mode::Number::CRUISE, terrain_bitmask::CRUISE},
    {Mode::Number::AUTO, terrain_bitmask::AUTO},
    {Mode::Number::RTL, terrain_bitmask::RTL},
    {Mode::Number::AVOID_ADSB, terrain_bitmask::AVOID_ADSB},
    {Mode::Number::GUIDED, terrain_bitmask::GUIDED},
    {Mode::Number::LOITER, terrain_bitmask::LOITER},
    {Mode::Number::CIRCLE, terrain_bitmask::CIRCLE},
#if HAL_QUADPLANE_ENABLED
    {Mode::Number::QRTL, terrain_bitmask::QRTL},
    {Mode::Number::QLAND, terrain_bitmask::QLAND},
    {Mode::Number::QLOITER, terrain_bitmask::QLOITER},
#endif
#if MODE_AUTOLAND_ENABLED
    {Mode::Number::AUTOLAND, terrain_bitmask::AUTOLAND},
#endif
};

bool Plane::terrain_enabled_in_current_mode() const
{
    return terrain_enabled_in_mode(control_mode->mode_number());
}

bool Plane::terrain_enabled_in_mode(Mode::Number num) const
{
    // Global enable
    if ((g.terrain_follow.get() & int32_t(terrain_bitmask::ALL)) != 0) {
        return true;
    }

    // Specific enable
    for (const struct TerrainLookupTable entry : Terrain_lookup) {
        if (entry.mode_num == num) {
            if ((g.terrain_follow.get() & int32_t(entry.bitmask)) != 0) {
                return true;
            }
            break;
        }
    }

    return false;
}
#endif

#if AP_MAVLINK_MAV_CMD_SET_HAGL_ENABLED
/*
  handle a MAV_CMD_SET_HAGL request. The accuracy is ignored
 */
void Plane::handle_external_hagl(const mavlink_command_int_t &packet)
{
    auto &hagl = plane.external_hagl;
    hagl.hagl = packet.param1;
    hagl.last_update_ms = AP_HAL::millis();
    hagl.timeout_ms = uint32_t(packet.param3 * 1000);
}

/*
  get HAGL from external source if current
 */
bool Plane::get_external_HAGL(float &height_agl)
{
    auto &hagl = plane.external_hagl;
    if (hagl.last_update_ms != 0) {
        const uint32_t now_ms = AP_HAL::millis();
        if (now_ms - hagl.last_update_ms <= hagl.timeout_ms) {
            height_agl = hagl.hagl;
            return true;
        }
        hagl.last_update_ms = 0;
    }
    return false;
}
#endif // AP_MAVLINK_MAV_CMD_SET_HAGL_ENABLED

/*
  get height for landing. Set using_rangefinder to true if a rangefinder
  or external HAGL source is active
 */
float Plane::get_landing_height(bool &rangefinder_active)
{
    float height;

#if AP_MAVLINK_MAV_CMD_SET_HAGL_ENABLED
    // if external HAGL is active use that
    if (get_external_HAGL(height)) {
        // ensure no terrain correction is applied - that is the job
        // of the external system if it is wanted
        auto_state.terrain_correction = 0;

        // an external HAGL is considered to be a type of rangefinder
        rangefinder_active = true;
        return height;
    }
#endif

    // get basic height above target
    height = height_above_target();
    rangefinder_active = false;

#if AP_RANGEFINDER_ENABLED
    // possibly correct with rangefinder
    height -= rangefinder_correction();
    rangefinder_active = rangefinder_use(RangeFinderUse::TAKEOFF_LANDING) && rangefinder_state.in_range;
#endif

    return height;
}

/*
  if a terrain location doesn't have the relative_alt flag set
  then fix the alt and trigger a flow of control error
 */
void Plane::fix_terrain_WP(Location &loc, uint32_t linenum)
{
    if (loc.terrain_alt && !loc.relative_alt) {
        AP::internalerror().error(AP_InternalError::error_t::flow_of_control, linenum);
        /*
          we definitely have a bug, now we need to guess what was
          really meant. The lack of the relative_alt flag notionally
          means that home.alt has been added to loc.alt, so remove it,
          but only if it doesn't lead to a negative terrain altitude
         */
        if (loc.alt - home.alt > -500) {
            loc.alt -= home.alt;
        }
        loc.relative_alt = true;
    }
}
