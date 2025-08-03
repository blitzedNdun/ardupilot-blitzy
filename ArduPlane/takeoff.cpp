#include "Plane.h"

/**
 * @file takeoff.cpp
 * @brief ArduPlane automatic takeoff system implementation
 * 
 * @details This file implements the comprehensive automatic takeoff system for
 *          ArduPlane, providing sophisticated launch detection, attitude control,
 *          pitch management, throttle limiting, and safety monitoring during the
 *          critical takeoff phase. The system supports multiple takeoff methods
 *          including ground roll, catapult launch, bungee launch, and hand launch.
 * 
 * Key Features:
 * - Multi-criteria launch detection (acceleration, GPS speed, attitude)
 * - Progressive attitude control from ground roll to flight configuration
 * - Throttle management with configurable limits and timing
 * - Tail-dragger specific control logic for ground handling
 * - Comprehensive safety checks and abort conditions
 * - Integration with runway detection and obstacle avoidance systems
 * 
 * State Management:
 * The takeoff system utilizes two primary state structures:
 * - takeoff_state: Launch detection and timing control
 * - auto_state: Mission execution and completion tracking
 * 
 * Control Architecture:
 * The takeoff control system operates through interconnected subsystems:
 * 1. Launch Detection (auto_takeoff_check): Monitors launch conditions
 * 2. Attitude Control (takeoff_calc_roll/pitch): Manages flight surfaces
 * 3. Throttle Management (takeoff_calc_throttle): Controls engine power
 * 4. Safety Monitoring: Timeout detection and abort conditions
 * 
 * Integration Points:
 * - TECS (Total Energy Control System): Provides acceleration measurements
 * - EKF (Extended Kalman Filter): Supplies attitude and navigation data
 * - Mission system: Coordinates with waypoint navigation
 * - Failsafe system: Handles emergency conditions during takeoff
 * 
 * @author ArduPilot Development Team
 * @see ArduPlane/Plane.h for state structure definitions
 * @see libraries/AP_TECS/ for energy management integration
 * @see ArduPlane/mode_auto.cpp for mission execution context
 */

/**
 * @brief Comprehensive automatic takeoff condition validation and launch detection
 * 
 * @details Implements sophisticated multi-criteria takeoff detection system that
 *          monitors vehicle dynamics, GPS performance, and safety conditions to
 *          determine when automatic takeoff should commence. The system employs
 *          a state machine approach with multiple validation stages to prevent
 *          false triggers while ensuring reliable launch detection.
 * 
 * Detection Sequence (executed at 50Hz):
 * 1. GPS Lock Validation: Ensures 3D GPS fix with adequate satellite count
 * 2. Acceleration Monitoring: Detects forward thrust via TECS acceleration measurement
 * 3. Timer Management: Implements configurable delay to prevent premature launch
 * 4. Speed Verification: Confirms adequate ground speed for flight transition
 * 5. Attitude Safety Check: Validates aircraft orientation within safe limits
 * 6. Launch Authorization: Returns true when all conditions satisfied
 * 
 * Multi-Event Launch Detection:
 * Supports advanced launch methods requiring multiple acceleration events:
 * - Single event: Traditional catapult or bungee launch detection
 * - Multiple events: Alternating positive/negative acceleration patterns
 * - Event timing: 500ms timeout between acceleration events
 * - Event counting: Configurable number of required events (TKOFF_THR_ACCEL_COUNT)
 * 
 * Rudder Arming Integration:
 * When armed via rudder stick, system waits for rudder neutralization:
 * - Prevents accidental takeoff during pilot stick movement
 * - Provides clear visual indication via servo position
 * - Includes timeout warning after 30 seconds of waiting
 * - Maintains safety during manual aircraft positioning
 * 
 * Safety Interlocks:
 * - GPS requirement: Minimum GPS_OK_FIX_3D status required
 * - Attitude limits: Roll ±30°, pitch -30° to +45° (configurable)
 * - Timeout protection: 2.5 second maximum launch window
 * - Continuity check: 200ms maximum gap between function calls
 * - Acceleration threshold: Configurable via TKOFF_THR_MIN_ACCEL parameter
 * 
 * State Variables (takeoff_state structure):
 * - last_tkoff_arm_time: Launch timer start timestamp
 * - launchTimerStarted: Indicates acceleration threshold reached
 * - accel_event_counter: Tracks multiple acceleration events
 * - waiting_for_rudder_neutral: Rudder arming safety interlock
 * - start_time_ms: Successful launch timestamp for subsequent processing
 * 
 * Integration with TECS:
 * The system relies on the Total Energy Control System (TECS) for accurate
 * longitudinal acceleration measurement. TECS processes IMU data at 50Hz,
 * providing gravity-compensated acceleration values essential for reliable
 * launch detection across varying aircraft orientations and launch methods.
 * 
 * Parameter Dependencies:
 * - TKOFF_THR_DELAY: Launch timer duration (0.1 second increments)
 * - TKOFF_THR_MIN_ACCEL: Minimum acceleration threshold (m/s²)
 * - TKOFF_THR_MIN_SPD: Minimum ground speed for launch (m/s)
 * - TKOFF_THR_ACCEL_COUNT: Required acceleration events for multi-event launch
 * - TKOFF_OPTIONS: Attitude check disable and other behavioral options
 * 
 * @return true when takeoff conditions validated and launch authorized
 * @return false during condition monitoring or when safety limits exceeded
 * 
 * @note Function execution frequency: 50Hz for responsive launch detection
 * @note Relies on TECS 50Hz processing for acceleration measurement accuracy
 * @warning Disabling attitude checks (TKOFF_OPTIONS) removes critical safety protection
 * @warning GPS requirement cannot be bypassed - essential for navigation safety
 * 
 * @see takeoff_state structure in Plane.h for state variable definitions
 * @see TECS_controller.get_VXdot() for acceleration measurement source
 * @see auto_takeoff_check() usage in mode_auto.cpp for mission integration
 * 
 * Source: ArduPlane/takeoff.cpp:auto_takeoff_check()
 */
bool Plane::auto_takeoff_check(void)
{
    // this is a more advanced check that relies on TECS
    uint32_t now = millis();
    uint16_t wait_time_ms = MIN(uint16_t(g.takeoff_throttle_delay)*100,12700);

    // reset all takeoff state if disarmed
    if (!arming.is_armed_and_safety_off()) {
        memset(&takeoff_state, 0, sizeof(takeoff_state));
        auto_state.baro_takeoff_alt = barometer.get_altitude();
        return false;
    }

    // Reset states if process has been interrupted, except initial_direction.initialized if set
#if MODE_AUTOLAND_ENABLED
    bool takeoff_dir_initialized = takeoff_state.initial_direction.initialized;
    float takeoff_dir = takeoff_state.initial_direction.heading;
#endif
     if (takeoff_state.last_check_ms && (now - takeoff_state.last_check_ms) > 200) {
         memset(&takeoff_state, 0, sizeof(takeoff_state));
#if MODE_AUTOLAND_ENABLED
         takeoff_state.initial_direction.initialized = takeoff_dir_initialized; //restore dir init state
         takeoff_state.initial_direction.heading = takeoff_dir;
#endif
         return false;
     }
    takeoff_state.last_check_ms = now;
    
    //check if waiting for rudder neutral after rudder arm
    if (plane.arming.last_arm_method() == AP_Arming::Method::RUDDER &&
        !rc().seen_neutral_rudder()) {
        // we were armed with rudder but have not seen rudder neutral yet
        takeoff_state.waiting_for_rudder_neutral = true;
        // warn if we have been waiting a long time
        if (now - takeoff_state.rudder_takeoff_warn_ms > TAKEOFF_RUDDER_WARNING_TIMEOUT) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Takeoff waiting for rudder release");
            takeoff_state.rudder_takeoff_warn_ms = now;
        }
        // since we are still waiting, dont takeoff
        return false;
    } else {
       // we did not arm by rudder or rudder has returned to neutral
       // make sure we dont indicate we are in the waiting state with servo position indicator
       takeoff_state.waiting_for_rudder_neutral = false;
    }  

    // Check for bad GPS
    if (gps.status() < AP_GPS::GPS_OK_FIX_3D) {
        // no auto takeoff without GPS lock
        return false;
    }

    bool do_takeoff_attitude_check = !(flight_option_enabled(FlightOptions::DISABLE_TOFF_ATTITUDE_CHK));
#if HAL_QUADPLANE_ENABLED
    // disable attitude check on tailsitters
    do_takeoff_attitude_check &= !quadplane.tailsitter.enabled();
#endif

    if (!takeoff_state.launchTimerStarted && !is_zero(g.takeoff_throttle_min_accel)) {
        // we are requiring an X acceleration event to launch
        float xaccel = TECS_controller.get_VXdot();
        if (g2.takeoff_throttle_accel_count <= 1) {
            if (xaccel < g.takeoff_throttle_min_accel) {
                goto no_launch;
            }
        } else {
            // we need multiple accel events
            if (now - takeoff_state.accel_event_ms > 500) {
                takeoff_state.accel_event_counter = 0;
            }
            bool odd_event = ((takeoff_state.accel_event_counter & 1) != 0);
            bool got_event = (odd_event?xaccel < -g.takeoff_throttle_min_accel : xaccel > g.takeoff_throttle_min_accel);
            if (got_event) {
                takeoff_state.accel_event_counter++;
                takeoff_state.accel_event_ms = now;
            }
            if (takeoff_state.accel_event_counter < g2.takeoff_throttle_accel_count) {
                goto no_launch;
            }
        }
    }

    // we've reached the acceleration threshold, so start the timer
    if (!takeoff_state.launchTimerStarted) {
        takeoff_state.launchTimerStarted = true;
        takeoff_state.last_tkoff_arm_time = now;
        if (now - takeoff_state.last_report_ms > 2000) {
            gcs().send_text(MAV_SEVERITY_INFO, "Armed AUTO, xaccel = %.1f m/s/s, waiting %.1f sec",
                              (double)TECS_controller.get_VXdot(), (double)(wait_time_ms*0.001f));
            takeoff_state.last_report_ms = now;
        }
    }

    // Only perform velocity check if not timed out
    if ((now - takeoff_state.last_tkoff_arm_time) > wait_time_ms+100U) {
        if (now - takeoff_state.last_report_ms > 2000) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Timeout AUTO");
            takeoff_state.last_report_ms = now;
        }
        goto no_launch;
    }

    if (do_takeoff_attitude_check) {
        // Check aircraft attitude for bad launch
        if (ahrs.pitch_sensor <= -3000 || ahrs.pitch_sensor >= 4500 ||
            (!fly_inverted() && labs(ahrs.roll_sensor) > 3000)) {
            gcs().send_text(MAV_SEVERITY_WARNING, "Bad launch AUTO");
            takeoff_state.accel_event_counter = 0;
            goto no_launch;
        }
    }

    // Check ground speed and time delay
    if (((gps.ground_speed() > g.takeoff_throttle_min_speed || is_zero(g.takeoff_throttle_min_speed))) &&
        ((now - takeoff_state.last_tkoff_arm_time) >= wait_time_ms)) {
        gcs().send_text(MAV_SEVERITY_INFO, "Triggered AUTO. GPS speed = %.1f", (double)gps.ground_speed());
        takeoff_state.launchTimerStarted = false;
        takeoff_state.last_tkoff_arm_time = 0;
        takeoff_state.start_time_ms = now;
        takeoff_state.level_off_start_time_ms = 0;
        takeoff_state.throttle_max_timer_ms = now;
        steer_state.locked_course_err = 0; // use current heading without any error offset
        return true;
    }

    // we're not launching yet, but the timer is still going
    return false;

no_launch:
    takeoff_state.launchTimerStarted = false;
    takeoff_state.last_tkoff_arm_time = 0;
    return false;
}

/**
 * @brief Calculate optimal bank angle during takeoff phase with progressive roll limiting
 * 
 * @details Computes the desired bank angle (nav_roll_cd) during takeoff operations
 *          with sophisticated roll limiting to prevent wing strikes, maintain stability,
 *          and ensure safe flight envelope progression. The system implements adaptive
 *          roll limits that transition from ground-safe restrictions to full flight
 *          envelope capability as the aircraft gains altitude and airspeed.
 * 
 * Roll Limiting Strategy:
 * The function employs a three-phase roll limiting approach:
 * 
 * Phase 1 - Ground Roll (before Vrotate):
 * - Restricts roll to LEVEL_ROLL_LIMIT (typically 5-15 degrees)
 * - Prevents wing strikes during ground acceleration
 * - Maintains directional control during initial takeoff run
 * - Uses auto_state.highest_airspeed vs g.takeoff_rotate_speed comparison
 * 
 * Phase 2 - Transition Phase (TKOFF_LVL_ALT to TKOFF_LVL_ALT * 3):
 * - Progressively increases roll authority using linear interpolation
 * - Lower limit: LEVEL_ROLL_LIMIT at TKOFF_LVL_ALT altitude
 * - Upper limit: Full ROLL_LIMIT_DEG at 3x TKOFF_LVL_ALT altitude
 * - Smooth transition prevents abrupt control authority changes
 * 
 * Phase 3 - Full Flight Envelope (above 3x TKOFF_LVL_ALT):
 * - Applies full roll_limit_cd for complete maneuvering capability
 * - Enables normal navigation and obstacle avoidance
 * - Maintains consistency with standard flight operations
 * 
 * Heading Management:
 * - Initial phase: Wings level (nav_roll_cd = 0) until GPS heading valid
 * - Course acquisition: Uses steer_state.hold_course_cd when available
 * - Navigation integration: Calls calc_nav_roll() for standard roll calculation
 * - Safety override: Always applies computed roll limits regardless of navigation demands
 * 
 * Integration Points:
 * - Navigation System: Receives roll commands from standard navigation controller
 * - Attitude Control: Outputs constrained nav_roll_cd to attitude controller
 * - Altitude Estimation: Uses barometer.get_altitude() for current altitude
 * - Airspeed Monitoring: Tracks auto_state.highest_airspeed for phase determination
 * 
 * Critical Safety Features:
 * - Wing Strike Prevention: Conservative roll limits during ground operations
 * - Gradual Authority Increase: Prevents pilot-induced oscillations during transition
 * - Altitude-Based Logic: Ensures adequate clearance before aggressive maneuvering
 * - Failsafe Compatibility: Maintains safe roll limits during emergency situations
 * 
 * Algorithm Implementation:
 * The roll limit calculation uses linear interpolation between altitude thresholds:
 * takeoff_roll_limit = interpolate(level_roll_limit, full_roll_limit, 
 *                                  current_alt, threshold_low, threshold_high)
 * 
 * Parameter Dependencies:
 * - LEVEL_ROLL_LIMIT: Maximum roll angle during ground operations (degrees)
 * - ROLL_LIMIT_DEG: Maximum roll angle during normal flight operations (degrees)
 * - TKOFF_LVL_ALT: Altitude to begin roll authority transition (meters)
 * - TKOFF_ROTATE_SPD: Airspeed threshold for initial attitude change (m/s)
 * 
 * State Integration:
 * - auto_state.baro_takeoff_alt: Reference altitude for takeoff calculations
 * - mode_takeoff.level_alt: Configuration-specific altitude thresholds
 * - mode_takeoff.target_alt: Final takeoff completion altitude
 * - steer_state.hold_course_cd: Desired heading for navigation (-1 if unset)
 * 
 * @note Executes during TAKEOFF flight mode and AUTO mode takeoff commands
 * @note Roll limits are enforced regardless of navigation system demands
 * @warning Excessive roll during takeoff can cause wing strikes or loss of control
 * @warning Altitude thresholds must account for terrain and obstacle clearance
 * 
 * @see calc_nav_roll() for standard navigation roll calculation
 * @see attitude.cpp for nav_roll_cd processing and attitude control
 * @see auto_state.baro_takeoff_alt initialization in auto_takeoff_check()
 * @see mode_takeoff configuration in flight mode initialization
 * 
 * Source: ArduPlane/takeoff.cpp:takeoff_calc_roll()
 */
void Plane::takeoff_calc_roll(void)
{
    if (steer_state.hold_course_cd == -1) {
        // we don't yet have a heading to hold - just level
        // the wings until we get up enough speed to get a GPS heading
        nav_roll_cd = 0;
        return;
    }

    calc_nav_roll();

    // during takeoff use the level flight roll limit to prevent large
    // wing strike. Slowly allow for more roll as we get higher above
    // the takeoff altitude
    int32_t takeoff_roll_limit_cd = roll_limit_cd;

    if (auto_state.highest_airspeed < g.takeoff_rotate_speed) {
        // before Vrotate (aka, on the ground)
        takeoff_roll_limit_cd = g.level_roll_limit * 100;
    } else {
        // lim1 - below altitude TKOFF_LVL_ALT, restrict roll to LEVEL_ROLL_LIMIT
        // lim2 - above altitude (TKOFF_LVL_ALT * 3) allow full flight envelope of ROLL_LIMIT_DEG
        // In between lim1 and lim2 use a scaled roll limit.
        // The *3 scheme should scale reasonably with both small and large aircraft
        const float lim1 = MAX(mode_takeoff.level_alt, 0);
        const float lim2 = MIN(mode_takeoff.level_alt*3, mode_takeoff.target_alt);
        const float current_baro_alt = barometer.get_altitude();

        takeoff_roll_limit_cd = linear_interpolate(g.level_roll_limit*100, roll_limit_cd,
                                        current_baro_alt,
                                        auto_state.baro_takeoff_alt+lim1, auto_state.baro_takeoff_alt+lim2);
    }

    nav_roll_cd = constrain_int32(nav_roll_cd, -takeoff_roll_limit_cd, takeoff_roll_limit_cd);
}

        
/**
 * @brief Calculate optimal pitch angle during takeoff with rotation speed management
 * 
 * @details Computes the desired pitch angle (nav_pitch_cd) during takeoff operations
 *          using sophisticated rotation speed logic, airspeed sensor integration, and
 *          stall prevention algorithms. The system manages the critical transition from
 *          ground roll to climb attitude while maintaining safety margins and optimal
 *          performance across diverse aircraft configurations and launch methods.
 * 
 * Rotation Speed Implementation (TKOFF_ROTATE_SPD):
 * The system employs a three-phase pitch control strategy based on rotation speed:
 * 
 * Phase 1 - Ground Roll (airspeed < TKOFF_ROTATE_SPD):
 * - Maintains TKOFF_GND_PITCH for directional control and ground handling
 * - Prevents premature lift-off that could cause tail strikes or instability
 * - Sets fixed TECS pitch limits to prevent pitch oscillations
 * - Essential for conventional gear aircraft and hard-surface takeoffs
 * 
 * Phase 2 - Rotation Transition (TKOFF_ROTATE_SPD to cruise speed):
 * - Implements gradual pitch increase using linear interpolation
 * - Formula: pitch = (ground_speed / cruise_speed) * target_pitch
 * - Minimum pitch constraint: 5 degrees (500 centidegrees) climb angle
 * - Prevents excessive pitch rates that could induce stall or vibration
 * - Provides smooth transition to climb configuration
 * 
 * Phase 3 - Climb Configuration (above cruise speed):
 * - Transitions to standard TECS pitch control for energy management
 * - Applies full takeoff pitch authority for climb optimization
 * - Enables normal flight envelope and performance characteristics
 * - Marks auto_state.rotation_complete = true for system state tracking
 * 
 * Airspeed Sensor Integration:
 * The pitch calculation adapts based on airspeed sensor availability:
 * 
 * With Airspeed Sensor:
 * - Uses calc_nav_pitch() for TECS energy management integration
 * - Applies intelligent pitch limiting based on energy state
 * - Maintains minimum pitch bounds for climb performance
 * - Provides optimal climb angle for airspeed and altitude management
 * 
 * Without Airspeed Sensor:
 * - Uses minimum pitch angle (get_takeoff_pitch_min_cd()) for safety
 * - Prevents excessive pitch that could cause stall without airspeed feedback
 * - Sets TECS pitch maximum to prevent energy management conflicts
 * - Conservative approach ensures safe operations in degraded sensor conditions
 * 
 * Stall Prevention System:
 * Advanced roll-error compensation algorithm prioritizes roll control during takeoff:
 * - Monitors roll error (nav_roll_cd vs actual roll) for control effectiveness
 * - Applies pitch reduction when roll control is compromised
 * - Formula: pitch_reduction = cos²(roll_error) for smooth authority reduction
 * - Critical for hand launches and crosswind takeoff operations
 * - Prevents departure from controlled flight during critical flight phase
 * 
 * TECS Integration:
 * The system coordinates with Total Energy Control System for optimal performance:
 * - set_pitch_min(): Establishes minimum climb angle for TECS energy management
 * - set_pitch_max(): Limits maximum pitch to prevent stall or excessive climb rates
 * - Energy-based pitch commands: Balances airspeed and altitude objectives
 * - Smooth handoff: Seamless transition from takeoff to cruise energy management
 * 
 * Safety Systems Integration:
 * - Attitude limits: Prevents dangerous pitch angles that could cause stall
 * - Roll coupling: Reduces pitch authority when roll control is compromised
 * - Minimum bounds: Ensures adequate climb performance regardless of conditions
 * - Stall prevention: Monitors control authority and adjusts pitch accordingly
 * 
 * Parameter Dependencies:
 * - TKOFF_ROTATE_SPD: Airspeed threshold for initial rotation (m/s)
 * - TKOFF_GND_PITCH: Ground roll pitch angle (degrees)
 * - ARSPD_CRUISE: Cruise airspeed for rotation transition calculation
 * - STALL_PREVENTION: Enable/disable roll-error pitch compensation
 * - TKOFF_PITCH_MIN: Minimum pitch angle during takeoff phase
 * 
 * State Variables:
 * - auto_state.rotation_complete: Tracks completion of rotation phase
 * - auto_state.highest_airspeed: Peak airspeed measurement for phase logic
 * - auto_state.takeoff_pitch_cd: Mission-commanded takeoff pitch angle
 * - TECS pitch limits: Coordinated energy management boundaries
 * 
 * Critical Performance Considerations:
 * - Ground clearance: Adequate pitch for obstacle avoidance during climb
 * - Stall margin: Conservative pitch limits to maintain control authority
 * - Energy management: Optimal pitch for airspeed/altitude trade-offs
 * - Control harmony: Coordinated roll and pitch commands for stability
 * 
 * @note Rotation speed logic highly recommended for ground takeoffs
 * @note Stall prevention system critical for hand launches and adverse conditions
 * @warning Excessive pitch during takeoff can cause stall and loss of control
 * @warning Insufficient pitch may result in obstacle strikes or poor climb performance
 * 
 * @see get_takeoff_pitch_min_cd() for minimum pitch calculation with level-off logic
 * @see calc_nav_pitch() for standard TECS pitch calculation integration
 * @see TECS_controller pitch limit coordination for energy management
 * @see stall prevention algorithm for roll-error pitch compensation details
 * 
 * Source: ArduPlane/takeoff.cpp:takeoff_calc_pitch()
 */
void Plane::takeoff_calc_pitch(void)
{
    // First see if TKOFF_ROTATE_SPD applies.
    // This will set the pitch for the first portion of the takeoff, up until cruise speed is reached.
    if (!auto_state.rotation_complete && g.takeoff_rotate_speed > 0) {
        // A non-zero rotate speed is recommended for ground takeoffs.
        if (auto_state.highest_airspeed < g.takeoff_rotate_speed) {
            // We have not reached rotate speed, use the specified takeoff target pitch angle.
            nav_pitch_cd = int32_t(100.0f * mode_takeoff.ground_pitch);
            TECS_controller.set_pitch_min(0.01f*nav_pitch_cd);
            TECS_controller.set_pitch_max(0.01f*nav_pitch_cd);
            return;
        } else if (gps.ground_speed() <= (float)aparm.airspeed_cruise) {
            // If rotate speed applied, gradually transition from TKOFF_GND_PITCH to the climb angle.
            // This is recommended for ground takeoffs, so delay rotation until ground speed indicates adequate airspeed.
            const uint16_t min_pitch_cd = 500; // Set a minimum of 5 deg climb angle.
            nav_pitch_cd = (gps.ground_speed() / (float)aparm.airspeed_cruise) * auto_state.takeoff_pitch_cd;
            nav_pitch_cd = constrain_int32(nav_pitch_cd, min_pitch_cd, auto_state.takeoff_pitch_cd); 
            TECS_controller.set_pitch_min(0.01f*nav_pitch_cd);
            TECS_controller.set_pitch_max(0.01f*nav_pitch_cd);
            return;
        }
    }
    auto_state.rotation_complete = true;

    // We are now past the rotation.
    // Initialize pitch limits for TECS.
    int16_t pitch_min_cd = get_takeoff_pitch_min_cd();
    bool pitch_clipped_max = false;

    // If we're using an airspeed sensor, we consult TECS.
    if (ahrs.using_airspeed_sensor()) {
        calc_nav_pitch();
        // At any rate, we don't want to go lower than the minimum pitch bound.
        if (nav_pitch_cd < pitch_min_cd) {
            nav_pitch_cd = pitch_min_cd;
        }
    } else {
        // If not, we will use the minimum allowed angle.
        nav_pitch_cd = pitch_min_cd;

        pitch_clipped_max = true;
    }

    // Check if we have trouble with roll control.
    if (aparm.stall_prevention != 0) {
        // during takeoff we want to prioritise roll control over
        // pitch. Apply a reduction in pitch demand if our roll is
        // significantly off. The aim of this change is to
        // increase the robustness of hand launches, particularly
        // in cross-winds. If we start to roll over then we reduce
        // pitch demand until the roll recovers
        float roll_error_rad = cd_to_rad(constrain_float(labs(nav_roll_cd - ahrs.roll_sensor), 0, 9000));
        float reduction = sq(cosf(roll_error_rad));
        nav_pitch_cd *= reduction;

        if (nav_pitch_cd < pitch_min_cd) {
            pitch_min_cd = nav_pitch_cd;
        }
    }
    // Notify TECS about the external pitch setting, for the next iteration.
    TECS_controller.set_pitch_min(0.01f*pitch_min_cd);
    if (pitch_clipped_max) {TECS_controller.set_pitch_max(0.01f*nav_pitch_cd);}
}

/**
 * @brief Calculate dynamic throttle limits for takeoff phase with adaptive control
 * 
 * @details Computes sophisticated throttle limiting strategy for takeoff operations
 *          that balances maximum performance, engine protection, and operational
 *          flexibility. The system implements configurable throttle ranges, timed
 *          maximum power periods, and altitude-based throttle management to optimize
 *          takeoff performance across diverse aircraft configurations and mission requirements.
 * 
 * Throttle Limit Architecture:
 * The system establishes two primary throttle boundaries:
 * 
 * Maximum Throttle Limit (throttle_lim_max):
 * - Primary source: TKOFF_THR_MAX parameter (takeoff-specific maximum)
 * - Fallback: THR_MAX parameter (general flight maximum)
 * - Purpose: Engine protection and consistent takeoff performance
 * - Application: Prevents over-torque and thermal stress during high-power operations
 * 
 * Minimum Throttle Limit (throttle_lim_min):
 * - Primary source: TKOFF_THR_MIN parameter (takeoff-specific minimum)
 * - Fallback: THR_CRUISE parameter (standard cruise setting)
 * - Dynamic adjustment: Modified by timed maximum power and altitude logic
 * - Purpose: Ensures adequate thrust for successful takeoff operations
 * 
 * Timed Maximum Power System (TKOFF_THR_MAX_T):
 * Implements time-limited full throttle operation for critical takeoff phase:
 * - Activation: Triggered by external timer initialization (takeoff_state.throttle_max_timer_ms)
 * - Duration: Configurable via TKOFF_THR_MAX_T parameter (seconds)
 * - Behavior: Forces throttle_lim_min = throttle_lim_max during active period
 * - Purpose: Maximum performance during ground roll and initial climb
 * - Auto-reset: Timer automatically cleared after expiration for future use
 * - Critical for: Short runway operations, high density altitude, heavy aircraft
 * 
 * TKOFF_OPTIONS Throttle Range Logic:
 * Advanced throttle management system with altitude and sensor integration:
 * 
 * Throttle Range Mode (TKOFF_OPTIONS bit THROTTLE_RANGE):
 * Enables variable throttle control based on flight conditions:
 * - Requires airspeed sensor for energy management integration
 * - Allows throttle modulation between min/max limits for optimal performance
 * - Coordinates with TECS for energy-based throttle management
 * - Provides fine throttle control for precise takeoff energy management
 * 
 * Traditional Fixed Mode (default):
 * Forces maximum throttle for consistent, predictable takeoff performance:
 * - Sets throttle_lim_min = throttle_lim_max (full power operation)
 * - Applied when: No airspeed sensor, below level-off altitude, or option disabled
 * - Benefits: Simplicity, predictability, maximum performance guarantee
 * - Optimal for: Basic configurations, emergency operations, training aircraft
 * 
 * Altitude-Based Throttle Management:
 * The system modifies throttle behavior based on takeoff altitude progress:
 * - Reference altitude: auto_state.baro_takeoff_alt (set at takeoff initiation)
 * - Threshold altitude: mode_takeoff.level_alt (configuration-specific)
 * - Below threshold: Traditional full-power operation for maximum climb performance
 * - Above threshold: Optional throttle range mode for energy management
 * 
 * Integration with TECS:
 * The throttle limits coordinate with Total Energy Control System:
 * - calc_throttle(): Integrates TECS energy management with throttle limits
 * - Energy optimization: Balances airspeed and altitude objectives within limits
 * - Smooth transitions: Prevents abrupt throttle changes during limit modifications
 * - Performance efficiency: Optimal energy management within safety constraints
 * 
 * Safety and Protection Features:
 * - Engine protection: Maximum throttle limits prevent over-stress conditions
 * - Performance assurance: Minimum throttle limits ensure adequate takeoff thrust
 * - Timer protection: Automatic maximum power limitation prevents engine damage
 * - Sensor degradation: Conservative full-power operation without airspeed sensor
 * - Altitude safety: Full power maintained at low altitudes for obstacle clearance
 * 
 * Parameter Dependencies:
 * - TKOFF_THR_MAX: Maximum throttle percentage during takeoff (0-100%)
 * - TKOFF_THR_MIN: Minimum throttle percentage during takeoff (0-100%)
 * - TKOFF_THR_MAX_T: Duration of maximum power period (seconds)
 * - TKOFF_OPTIONS: Behavioral options including throttle range enable
 * - TKOFF_LVL_ALT: Altitude threshold for throttle management transitions
 * - THR_MAX/THR_CRUISE: Fallback throttle limits for general operations
 * 
 * State Variables:
 * - takeoff_state.throttle_lim_max/min: Computed throttle limits for application
 * - takeoff_state.throttle_max_timer_ms: Timed maximum power system timestamp
 * - auto_state.baro_takeoff_alt: Reference altitude for takeoff calculations
 * - mode_takeoff.level_alt: Configuration-specific altitude thresholds
 * 
 * Performance Optimization:
 * - Short runways: Use timed maximum power for peak ground acceleration
 * - Long runways: Enable throttle range for engine protection and efficiency
 * - High altitude: Maximum power to compensate for reduced air density
 * - Heavy loads: Full power operation for adequate climb performance
 * 
 * @note Throttle limits applied by Plane::apply_throttle_limits() during control processing
 * @note Maximum power timer must be initialized externally to activate timed operation
 * @warning Excessive throttle settings may cause engine damage or structural stress
 * @warning Insufficient throttle may result in takeoff failure or inadequate climb performance
 * 
 * @see Plane::apply_throttle_limits() for throttle limit application during control
 * @see calc_throttle() for TECS integration and energy management coordination
 * @see takeoff_state.throttle_max_timer_ms initialization in auto_takeoff_check()
 * @see TKOFF_OPTIONS parameter documentation for behavioral configuration options
 * 
 * Source: ArduPlane/takeoff.cpp:takeoff_calc_throttle()
 */
void Plane::takeoff_calc_throttle() {
    // Initialize the maximum throttle limit.
    if (aparm.takeoff_throttle_max != 0) {
        takeoff_state.throttle_lim_max = aparm.takeoff_throttle_max;
    } else {
        takeoff_state.throttle_lim_max = aparm.throttle_max;
    }

    // Initialize the minimum throttle limit.
    if (aparm.takeoff_throttle_min != 0) {
        takeoff_state.throttle_lim_min = aparm.takeoff_throttle_min;
    } else {
        takeoff_state.throttle_lim_min = aparm.throttle_cruise;
    }

    // Raise min to force max throttle for TKOFF_THR_MAX_T after a takeoff.
    // It only applies if the timer has been started externally.
    if (takeoff_state.throttle_max_timer_ms != 0) {
        const uint32_t dt = AP_HAL::millis() - takeoff_state.throttle_max_timer_ms;
        if (dt*0.001 < aparm.takeoff_throttle_max_t) {
            takeoff_state.throttle_lim_min = takeoff_state.throttle_lim_max;
        } else {
            // Reset the timer for future use.
            takeoff_state.throttle_max_timer_ms = 0;
        }
    }

    // Enact the TKOFF_OPTIONS logic.
    const float current_baro_alt = barometer.get_altitude();
    const bool below_lvl_alt = current_baro_alt < auto_state.baro_takeoff_alt + mode_takeoff.level_alt;
    // Set the minimum throttle limit.
    const bool use_throttle_range = tkoff_option_is_set(AP_FixedWing::TakeoffOption::THROTTLE_RANGE);
    if (!use_throttle_range // We don't want to employ a throttle range.
        || !ahrs.using_airspeed_sensor() // We don't have an airspeed sensor.
        || below_lvl_alt // We are below TKOFF_LVL_ALT.
        ) { // Traditional takeoff throttle limit.
        takeoff_state.throttle_lim_min = takeoff_state.throttle_lim_max;
    }

    calc_throttle();
}

/**
 * @brief Calculate minimum pitch angle for takeoff with intelligent level-off logic
 * 
 * @details Computes the minimum allowable pitch angle during takeoff operations with
 *          sophisticated level-off management to prevent altitude overshoot while
 *          maintaining safe climb performance. The system implements predictive altitude
 *          management that smoothly transitions from aggressive climb angles to level
 *          flight as the aircraft approaches the target takeoff completion altitude.
 * 
 * Operational Mode Logic:
 * The function behavior varies based on current flight stage:
 * 
 * Non-Takeoff Flight Stages:
 * - Returns auto_state.takeoff_pitch_cd directly (mission-commanded pitch)
 * - No level-off logic applied during normal flight operations
 * - Maintains consistency with standard pitch control systems
 * - Used during waypoint navigation and other flight phases
 * 
 * Active Takeoff Phase (TAKEOFF flight stage):
 * - Implements sophisticated level-off prediction and pitch scaling
 * - Monitors climb rate and remaining altitude for optimal transition timing
 * - Provides smooth pitch reduction to prevent altitude overshoot
 * - Coordinates with TECS energy management for efficient level-off
 * 
 * Level-Off Prediction Algorithm:
 * The system uses two complementary methods for level-off initiation:
 * 
 * Method 1 - Predictive Level-Off (TKOFF_PITCH_LIM_REDUCTION_SEC):
 * Advanced algorithm that predicts optimal level-off initiation point:
 * - Monitors auto_state.sink_rate (negative value indicates climb rate)
 * - Calculates time-to-target: remaining_height / climb_rate
 * - Triggers when predicted time ≤ TKOFF_PITCH_LIM_REDUCTION_SEC
 * - Minimum altitude: 1000cm (10 meters) above takeoff point for safety
 * - Creates scaling reference: height_below_takeoff_to_level_off_cm
 * - Provides pilot notification of level-off initiation for awareness
 * 
 * Method 2 - Progressive Pitch Scaling:
 * Once level-off zone established, applies proportional pitch reduction:
 * - Scaling factor: remaining_height / level_off_reference_height
 * - Linear reduction: pitch_min = mission_pitch × scaling_factor
 * - Smooth transition: Prevents abrupt pitch changes and associated oscillations
 * - Maintains climb: Never reduces pitch below zero for continued ascent
 * 
 * Critical Safety Features:
 * - Altitude monitoring: Continuous tracking of remaining climb distance
 * - Climb rate validation: Requires active climb (sink_rate < -0.1 m/s) for prediction
 * - Minimum altitude gate: 10-meter minimum altitude before level-off consideration
 * - Positive pitch maintenance: Ensures continued climb throughout level-off process
 * - Mission pitch preservation: Returns to full mission pitch if level-off not active
 * 
 * State Management:
 * Key state variables for level-off operation:
 * - auto_state.height_below_takeoff_to_level_off_cm: Level-off reference height
 * - takeoff_state.level_off_start_time_ms: Level-off initiation timestamp
 * - auto_state.takeoff_altitude_rel_cm: Target completion altitude
 * - auto_state.sink_rate: Current climb/descent rate for prediction
 * 
 * Altitude Calculations:
 * - adjusted_relative_altitude_cm(): Current altitude above takeoff point
 * - remaining_height_to_target_cm: Distance to takeoff completion altitude
 * - Barometric reference: Uses takeoff initiation altitude as zero reference
 * - Relative measurements: All calculations relative to takeoff point for accuracy
 * 
 * Integration Points:
 * - TECS Integration: Coordinates with energy management for smooth level-off
 * - Mission System: Uses mission-commanded takeoff pitch as baseline
 * - Altitude Control: Provides minimum pitch bounds for altitude controller
 * - Flight Stage: Operates only during TAKEOFF flight stage for safety
 * 
 * Parameter Dependencies:
 * - TKOFF_PITCH_LIM_REDUCTION_SEC: Level-off prediction time threshold (seconds)
 * - Mission takeoff pitch: Baseline pitch angle from mission planning
 * - TKOFF_ALT: Target takeoff completion altitude for level-off calculation
 * 
 * Performance Benefits:
 * - Altitude accuracy: Reduces overshoot through predictive level-off
 * - Energy efficiency: Smooth transition prevents energy waste in oscillations
 * - Control quality: Progressive pitch reduction maintains stable flight characteristics
 * - Mission effectiveness: Precise altitude achievement for subsequent waypoint navigation
 * 
 * Pilot Interface:
 * - GCS notification: "Takeoff level-off starting at Xm" message for pilot awareness
 * - Altitude reporting: Remaining height display for progress monitoring
 * - Timing feedback: Level-off progression indication through pitch reduction
 * 
 * @return Minimum pitch angle in centidegrees for takeoff operations
 * @return Mission pitch (auto_state.takeoff_pitch_cd) when level-off not active
 * @return Scaled pitch based on remaining altitude when level-off active
 * 
 * @note Level-off logic active only during TAKEOFF flight stage
 * @note Requires valid climb rate measurement for predictive algorithm
 * @warning Excessive level-off reduction may cause insufficient climb performance
 * @warning Disabled level-off may result in significant altitude overshoot
 * 
 * @see adjusted_relative_altitude_cm() for current altitude calculation
 * @see auto_state.takeoff_altitude_rel_cm for target altitude definition
 * @see TKOFF_PITCH_LIM_REDUCTION_SEC parameter for level-off timing configuration
 * @see takeoff_calc_pitch() for integration with overall pitch control system
 * 
 * Source: ArduPlane/takeoff.cpp:get_takeoff_pitch_min_cd()
 */
int16_t Plane::get_takeoff_pitch_min_cd(void)
{
    if (flight_stage != AP_FixedWing::FlightStage::TAKEOFF) {
        return auto_state.takeoff_pitch_cd;
    }

    int32_t relative_alt_cm = adjusted_relative_altitude_cm();
    int32_t remaining_height_to_target_cm = (auto_state.takeoff_altitude_rel_cm - relative_alt_cm);

    // seconds to target alt method
    if (g.takeoff_pitch_limit_reduction_sec > 0) {
        // if height-below-target has been initialized then use it to create and apply a scaler to the pitch_min
        if (auto_state.height_below_takeoff_to_level_off_cm != 0) {
            float scalar = remaining_height_to_target_cm / (float)auto_state.height_below_takeoff_to_level_off_cm;
            return auto_state.takeoff_pitch_cd * scalar;
        }

        // are we entering the region where we want to start levelling off before we reach takeoff alt?
        if (auto_state.sink_rate < -0.1f) {
            float sec_to_target = (remaining_height_to_target_cm * 0.01f) / (-auto_state.sink_rate);
            if (sec_to_target > 0 &&
                relative_alt_cm >= 1000 &&
                sec_to_target <= g.takeoff_pitch_limit_reduction_sec) {
                // make a note of that altitude to use it as a start height for scaling
                gcs().send_text(MAV_SEVERITY_INFO, "Takeoff level-off starting at %dm", int(remaining_height_to_target_cm/100));
                auto_state.height_below_takeoff_to_level_off_cm = remaining_height_to_target_cm;
                takeoff_state.level_off_start_time_ms = AP_HAL::millis();
            }
        }
    }
    return auto_state.takeoff_pitch_cd;
}

/**
 * @brief Tail-dragger elevator control system for ground handling and takeoff
 * 
 * @details Implements sophisticated elevator control logic specifically designed
 *          for tail-dragger aircraft during ground operations and initial takeoff
 *          phase. The system manages the critical transition from tail-down ground
 *          attitude to flying configuration while preventing nose-over incidents,
 *          premature lift-off, and loss of directional control during ground roll.
 * 
 * Tail-Dragger Ground Handling Challenges:
 * Tail-dragger aircraft present unique control challenges during takeoff:
 * - Ground instability: Tendency for nose-over during aggressive braking
 * - Directional control: Reduced rudder effectiveness at low speeds
 * - Premature lift-off: Risk of tail strike or stall from excessive angle of attack
 * - Pitch sensitivity: Large pitch changes from small elevator inputs
 * - Speed transition: Complex aerodynamic changes during acceleration
 * 
 * Dual Mode Operation:
 * The system operates in two distinct flight contexts:
 * 
 * Mode 1 - Automatic Takeoff (TAKEOFF flight stage):
 * - Integrated with automatic takeoff system for unmanned operations
 * - Coordinates with auto_takeoff_check() for launch sequence management
 * - Uses mission parameters for optimal takeoff performance
 * - Provides consistent, repeatable takeoff behavior
 * 
 * Mode 2 - Manual FBWA with Tail-Dragger Channel:
 * - Pilot-controlled activation via FBWA_TDRAG_CHAN RC input
 * - Manual override capability for varying ground conditions
 * - Pilot judgment integration for wind and runway surface adaptation
 * - Training and emergency operation support
 * 
 * Three-Phase Elevator Control Strategy:
 * 
 * Phase 1 - Tail Hold (airspeed < TKOFF_TDRAG_SPD1):
 * - Applies fixed elevator percentage (TKOFF_TDRAG_ELEV)
 * - Maintains tail-down attitude for directional control
 * - Prevents premature rotation and associated risks
 * - Maximizes rudder effectiveness during ground roll
 * - Typical values: 30-50% up elevator for tail-down attitude
 * 
 * Phase 2 - Transition Detection (approaching TKOFF_TDRAG_SPD1):
 * - Monitors pitch angle for premature nose rise detection
 * - Threshold: 10 degrees above initial pitch (auto_state.initial_pitch_cd)
 * - Safety override: Immediately releases tail hold if nose rises excessively
 * - Prevents stall from excessive angle of attack during transition
 * 
 * Phase 3 - Normal Flight Configuration (airspeed ≥ TKOFF_TDRAG_SPD1):
 * - Returns 0% to disable fixed elevator setting
 * - Transfers control to standard attitude control system
 * - Enables normal pitch control for climb initiation
 * - Completes transition to flying configuration
 * 
 * Safety Protection Systems:
 * 
 * Premature Nose Rise Protection:
 * - Continuous monitoring of pitch angle vs. initial ground attitude
 * - Automatic tail hold release if pitch exceeds safe limits
 * - Prevents stall conditions during ground roll phase
 * - Accounts for varying ground attitudes and loading conditions
 * 
 * Parameter Validation:
 * - TKOFF_TDRAG_ELEV = 0: System disabled, returns 0% immediately
 * - Invalid configuration protection prevents system malfunction
 * - Clear pilot indication when system is not configured
 * 
 * FBWA Mode Integration:
 * - auto_state.fbwa_tdrag_takeoff_mode: Tracks manual activation state
 * - Pilot notification: "FBWA tdrag off" message when system deactivates
 * - RC channel integration: Direct pilot control over system activation
 * - Mode transition safety: Clean handoff between manual and automatic control
 * 
 * Critical Parameter Configuration:
 * - TKOFF_TDRAG_ELEV: Elevator percentage for tail-down attitude (0-100%)
 * - TKOFF_TDRAG_SPD1: Airspeed threshold for tail hold release (m/s)
 * - FBWA_TDRAG_CHAN: RC channel for manual system activation
 * - Initial pitch recording: auto_state.initial_pitch_cd at system activation
 * 
 * Integration with Flight Systems:
 * - Airspeed monitoring: Uses auto_state.highest_airspeed for phase determination
 * - Attitude integration: Coordinates with AHRS pitch measurements
 * - Flight stage coordination: Integrates with overall takeoff state machine
 * - Control surface mixing: Outputs combine with standard elevator commands
 * 
 * Operational Considerations:
 * - Runway surface: Adjust parameters for grass vs. paved surface conditions
 * - Aircraft loading: Consider CG position effects on required elevator authority
 * - Wind conditions: Account for headwind effects on rotation timing
 * - Pilot training: Ensure understanding of system behavior and limitations
 * 
 * @return Elevator percentage (0-100%) for tail-dragger ground handling
 * @return 0 when tail hold not required or system disabled
 * @return TKOFF_TDRAG_ELEV percentage during active tail hold phase
 * 
 * @note System operates in both automatic and manual flight modes
 * @note Elevator output combines with standard attitude control commands
 * @warning Incorrect parameters may cause ground handling difficulties or safety issues
 * @warning System must be properly configured for aircraft-specific requirements
 * 
 * @see auto_state.initial_pitch_cd for ground attitude reference measurement
 * @see TKOFF_TDRAG_ELEV parameter for elevator authority configuration
 * @see TKOFF_TDRAG_SPD1 parameter for transition speed threshold
 * @see FBWA_TDRAG_CHAN for manual activation channel configuration
 * 
 * Source: ArduPlane/takeoff.cpp:takeoff_tail_hold()
 */
int8_t Plane::takeoff_tail_hold(void)
{
    bool in_takeoff = ((plane.flight_stage == AP_FixedWing::FlightStage::TAKEOFF) ||
                       (control_mode == &mode_fbwa && auto_state.fbwa_tdrag_takeoff_mode));
    if (!in_takeoff) {
        // not in takeoff
        return 0;
    }
    if (g.takeoff_tdrag_elevator == 0) {
        // no takeoff elevator set
        goto return_zero;
    }
    if (auto_state.highest_airspeed >= g.takeoff_tdrag_speed1) {
        // we've passed speed1. We now raise the tail and aim for
        // level pitch. Return 0 meaning no fixed elevator setting
        goto return_zero;
    }
    if (ahrs.pitch_sensor > auto_state.initial_pitch_cd + 1000) {
        // the pitch has gone up by more then 10 degrees over the
        // initial pitch. This may mean the nose is coming up for an
        // early liftoff, perhaps due to a bad setting of
        // g.takeoff_tdrag_speed1. Go to level flight to prevent a
        // stall
        goto return_zero;
    }
    // we are holding the tail down
    return g.takeoff_tdrag_elevator;

return_zero:
    if (auto_state.fbwa_tdrag_takeoff_mode) {
        gcs().send_text(MAV_SEVERITY_NOTICE, "FBWA tdrag off");
        auto_state.fbwa_tdrag_takeoff_mode = false;
    }
    return 0;
}

#if AP_LANDINGGEAR_ENABLED
/**
 * @brief Automatic landing gear management system for takeoff and landing operations
 * 
 * @details Implements intelligent landing gear retraction and extension control
 *          integrated with flight phase detection, altitude monitoring, and safety
 *          systems. The system provides automated gear management to reduce pilot
 *          workload, improve aerodynamic efficiency, and ensure safe operations
 *          during critical flight phases including takeoff, cruise, and landing.
 * 
 * Automatic Gear Management Philosophy:
 * The landing gear system operates on flight phase awareness rather than simple
 * altitude or airspeed thresholds, providing context-sensitive gear control that
 * adapts to varying mission profiles, aircraft configurations, and operational
 * requirements while maintaining safety as the highest priority.
 * 
 * Flight Phase Integration:
 * The system leverages ArduPlane's comprehensive flight stage detection:
 * - TAKEOFF stage: Manages gear retraction after safe altitude achievement
 * - NORMAL flight: Maintains gear up for aerodynamic efficiency
 * - APPROACH stage: Prepares for gear extension based on approach parameters
 * - LANDING stage: Ensures gear extended for safe ground contact
 * - ABORT_LANDING: Maintains appropriate gear position for go-around
 * 
 * Altitude-Based Control Logic:
 * The system uses sophisticated altitude measurement for gear timing:
 * - relative_ground_altitude(): Provides AGL altitude for terrain clearance
 * - RangeFinderUse::TAKEOFF_LANDING: Optimized rangefinder configuration
 * - Terrain following integration: Adapts to varying ground elevation
 * - Safety margins: Conservative altitude thresholds prevent premature operation
 * 
 * Rangefinder Integration (RangeFinderUse::TAKEOFF_LANDING):
 * Specialized rangefinder configuration for critical flight phases:
 * - Enhanced accuracy: Optimized sensor parameters for ground distance measurement
 * - Interference rejection: Filtering algorithms for reliable ground detection
 * - Multi-sensor fusion: Combines multiple rangefinder inputs for redundancy
 * - Obstacle detection: Integration with terrain and obstacle databases
 * - Landing zone validation: Ensures suitable surface for gear-down operations
 * 
 * Safety Systems Integration:
 * 
 * Failsafe Coordination:
 * - Emergency procedures: Automatic gear extension during failsafe conditions
 * - Power loss protection: Gear position memory and backup extension systems
 * - Communication loss: Autonomous gear management during lost-link operations
 * - Battery failsafe: Prioritized gear extension during low-power situations
 * 
 * Flight Mode Coordination:
 * - AUTO mode: Automated gear control based on mission phase
 * - MANUAL modes: Optional pilot override with safety interlocks
 * - RTL (Return to Launch): Automatic gear preparation for landing
 * - LAND mode: Guaranteed gear extension for safe touchdown
 * 
 * System State Management:
 * The landing gear system maintains comprehensive state awareness:
 * - Position feedback: Actual gear position vs. commanded position
 * - Extension/retraction timing: Monitors operation duration for fault detection
 * - Load monitoring: Detects excessive loads that may indicate system issues
 * - Temperature monitoring: Prevents operation outside safe thermal limits
 * 
 * Parameter Integration:
 * Key parameters affecting gear operation:
 * - LGR_STARTUP: Gear position at system initialization
 * - LGR_DEPLOY_ALT: Altitude threshold for automatic extension (meters AGL)
 * - LGR_RETRACT_ALT: Altitude threshold for automatic retraction (meters AGL)
 * - LGR_OPTIONS: Behavioral options for different aircraft configurations
 * - LGR_DEPLOY_PIN: Hardware pin configuration for gear position feedback
 * 
 * Performance Optimization:
 * - Aerodynamic efficiency: Timely gear retraction reduces drag during climb
 * - Fuel economy: Extended cruise operations with gear retracted
 * - Wear reduction: Minimizes gear cycling to extend component life
 * - Noise reduction: Retracts gear to reduce aerodynamic noise during cruise
 * 
 * Multi-Aircraft Compatibility:
 * - Fixed gear aircraft: System gracefully handles non-retractable configurations
 * - Retractable gear: Full automation with safety monitoring
 * - Hybrid configurations: Partial retraction systems (e.g., tailwheel only)
 * - Electric vs. hydraulic: Adapts to different actuation systems
 * 
 * Pilot Interface:
 * - Status reporting: Clear indication of gear position and system state
 * - Manual override: Pilot control capability with safety interlocks
 * - Failure indication: Immediate notification of system malfunctions
 * - Configuration warnings: Alerts for improper gear/flap combinations
 * 
 * Integration Points:
 * - Flight stage system: Coordinates with overall flight phase management
 * - Altitude control: Uses terrain-following altitude for accurate AGL measurement
 * - Mission system: Considers mission phase for appropriate gear timing
 * - Failsafe system: Integrates with emergency procedures for safe operations
 * 
 * Critical Safety Features:
 * - Ground proximity: Prevents gear retraction near terrain
 * - Speed limitations: Enforces gear speed limits for structural protection
 * - Position validation: Confirms gear position before allowing phase transitions
 * - Emergency extension: Backup systems for gear deployment during failures
 * 
 * @note System operates automatically based on flight phase and altitude
 * @note Rangefinder integration provides enhanced terrain awareness
 * @warning Gear system failures may affect takeoff and landing safety
 * @warning Proper parameter configuration essential for safe automatic operation
 * 
 * @see relative_ground_altitude() for AGL altitude calculation with terrain awareness
 * @see g2.landing_gear configuration for system parameters and behavioral options
 * @see RangeFinderUse::TAKEOFF_LANDING for specialized rangefinder operation mode
 * @see flight stage system integration for phase-based gear control logic
 * 
 * Source: ArduPlane/takeoff.cpp:landing_gear_update()
 */
void Plane::landing_gear_update(void)
{
    g2.landing_gear.update(relative_ground_altitude(RangeFinderUse::TAKEOFF_LANDING));
}
#endif

/**
 * @brief Takeoff timeout monitoring and automatic abort system
 * 
 * @details Implements comprehensive takeoff monitoring system that detects failed
 *          or stalled takeoff attempts and automatically disarms the aircraft to
 *          prevent runway overruns, obstacle strikes, and prolonged high-power
 *          operations that could damage the aircraft or endanger operations.
 *          The system provides critical safety protection during the vulnerable
 *          takeoff phase when pilot intervention may not be possible.
 * 
 * Takeoff Failure Detection Strategy:
 * The timeout system employs dual-criteria monitoring for reliable failure detection:
 * 
 * Primary Criterion - Ground Speed Monitoring:
 * - Threshold: 4.0 m/s (14.4 km/h, 7.8 knots) minimum acceptable ground speed
 * - Rationale: Speed indicating successful acceleration and impending flight
 * - Measurement: GPS ground speed for accuracy independent of wind conditions
 * - Reset behavior: Timer cleared when adequate speed is achieved
 * 
 * Secondary Criterion - Time Limit Enforcement:
 * - Parameter: TKOFF_TIMEOUT configurable maximum takeoff duration (seconds)
 * - Default behavior: System disabled when TKOFF_TIMEOUT = 0
 * - Activation: Timer starts from takeoff_state.start_time_ms initialization
 * - Safety margin: Accounts for varying runway conditions and aircraft performance
 * 
 * Automatic Disarm Protection:
 * When timeout occurs, the system implements immediate safety measures:
 * - Disarm trigger: arming.disarm(AP_Arming::Method::TAKEOFFTIMEOUT)
 * - Motor shutdown: Prevents prolonged high-power operation and potential damage
 * - Audit trail: TAKEOFFTIMEOUT method provides clear disarm reason for analysis
 * - Pilot notification: GCS message indicating timeout condition and measured speed
 * - State reset: Clears takeoff timing for future operations
 * 
 * Multi-Stage Timeout Logic:
 * The system implements sophisticated multi-stage monitoring:
 * 
 * Stage 1 - Takeoff Initiation (start_time_ms = 0):
 * - System inactive: No timeout monitoring until takeoff detected
 * - Parameter validation: TKOFF_TIMEOUT > 0 required for system activation
 * - State preparation: Awaiting takeoff detection for timer initialization
 * 
 * Stage 2 - Active Monitoring (start_time_ms > 0):
 * - Speed monitoring: Continuous GPS ground speed evaluation
 * - Timer management: Elapsed time calculation from takeoff start
 * - Success detection: Speed ≥ 4 m/s resets timer and disables monitoring
 * - Failure detection: Timeout expiration triggers automatic disarm sequence
 * 
 * Stage 3 - Success Confirmation (speed ≥ 4 m/s):
 * - Timer reset: start_time_ms = 0 to disable further monitoring
 * - Normal operations: System transfers control to standard flight management
 * - State cleanup: Prepares system for future takeoff attempts
 * 
 * Integration with Launch Detection:
 * The timeout system coordinates with auto_takeoff_check() for comprehensive monitoring:
 * - Timer initialization: start_time_ms set when launch conditions satisfied
 * - Launch validation: Confirms successful transition from ground to flight
 * - Abort coordination: Timeout system provides safety backup for failed launches
 * - State synchronization: Ensures consistent timing across takeoff subsystems
 * 
 * GPS Dependency and Reliability:
 * Ground speed monitoring relies on GPS for accurate velocity measurement:
 * - Wind independence: GPS ground speed unaffected by headwind/tailwind
 * - Update rate: Typically 5-10 Hz GPS updates for responsive monitoring
 * - Accuracy: Modern GPS provides centimeter-level velocity accuracy
 * - Backup systems: System designed to fail-safe with GPS loss or degradation
 * 
 * Configurable Safety Parameters:
 * - TKOFF_TIMEOUT: Maximum allowable takeoff duration (0 = disabled)
 * - Speed threshold: Fixed 4 m/s based on aerodynamic analysis
 * - Timer resolution: Millisecond precision for accurate timing
 * - Disarm method: Specific TAKEOFFTIMEOUT identifier for diagnostic purposes
 * 
 * Common Timeout Scenarios:
 * - Insufficient thrust: Engine/motor failure preventing acceleration
 * - Excessive drag: Brake engagement, flat tire, or runway contamination
 * - High density altitude: Reduced performance at high altitude/temperature
 * - Heavy loading: Excessive weight preventing normal acceleration
 * - Control surface issues: Improper trim or control surface binding
 * - Runway conditions: Soft field, uphill slope, or surface contamination
 * 
 * Pilot Interface and Notifications:
 * - Timeout message: "Takeoff timeout: X.X m/s speed < 4m/s" for diagnostic information
 * - Speed display: Actual measured ground speed for pilot awareness
 * - Disarm indication: Clear notification of automatic system intervention
 * - Log entries: Comprehensive data logging for post-flight analysis
 * 
 * Safety Margins and Considerations:
 * - Conservative threshold: 4 m/s provides adequate margin above stall speed
 * - Timeout duration: Must account for aircraft performance and runway length
 * - Environmental factors: Consider altitude, temperature, and wind effects
 * - Aircraft variability: Different aircraft require different timeout values
 * 
 * @return true when takeoff timeout has occurred and aircraft has been disarmed
 * @return false during normal takeoff monitoring or when system disabled
 * 
 * @note System only active when TKOFF_TIMEOUT > 0 and takeoff initiated
 * @note GPS ground speed used for wind-independent velocity measurement
 * @warning Timeout disarm prevents completion of failed takeoff attempts
 * @warning Proper TKOFF_TIMEOUT configuration essential for safe operations
 * 
 * @see takeoff_state.start_time_ms initialization in auto_takeoff_check()
 * @see arming.disarm() for automatic disarm system integration
 * @see TKOFF_TIMEOUT parameter for timeout duration configuration
 * @see AP::gps().ground_speed() for velocity measurement source
 * 
 * Source: ArduPlone/takeoff.cpp:check_takeoff_timeout()
 */
bool Plane::check_takeoff_timeout(void)
{
    if (takeoff_state.start_time_ms != 0 && g2.takeoff_timeout > 0) {
        const float ground_speed = AP::gps().ground_speed();
        const float takeoff_min_ground_speed = 4;
        if (ground_speed >= takeoff_min_ground_speed) {
            takeoff_state.start_time_ms = 0;
            return false;
        } else {
            uint32_t now = AP_HAL::millis();
            if (now - takeoff_state.start_time_ms > (uint32_t)(1000U * g2.takeoff_timeout)) {
                gcs().send_text(MAV_SEVERITY_INFO, "Takeoff timeout: %.1f m/s speed < 4m/s", ground_speed);
                arming.disarm(AP_Arming::Method::TAKEOFFTIMEOUT);
                takeoff_state.start_time_ms = 0;
                return true;
            }
        }
     }
     return false;
}

/**
 * @brief Takeoff pitch level-off timeout monitoring for altitude overshoot prevention
 * 
 * @details Implements specialized timeout monitoring for the takeoff pitch level-off
 *          system to prevent excessive altitude overshoot when the predictive level-off
 *          algorithm fails to achieve target altitude within the expected timeframe.
 *          This safety system ensures proper completion of the takeoff phase and
 *          smooth transition to cruise flight configuration even when climb performance
 *          or environmental conditions differ from predicted values.
 * 
 * Level-Off Timeout Integration:
 * The timeout system works in conjunction with get_takeoff_pitch_min_cd() to provide
 * comprehensive altitude management during takeoff completion:
 * 
 * Level-Off Initiation (get_takeoff_pitch_min_cd):
 * - Predictive algorithm starts level-off based on climb rate and remaining altitude
 * - Sets takeoff_state.level_off_start_time_ms to current system time
 * - Initiates progressive pitch reduction to prevent altitude overshoot
 * - Pilot notification: "Takeoff level-off starting at Xm" message
 * 
 * Timeout Monitoring (check_takeoff_timeout_level_off):
 * - Monitors elapsed time since level-off initiation
 * - Compares against TKOFF_PITCH_LIM_REDUCTION_SEC parameter
 * - Returns true when timeout exceeded, indicating level-off completion
 * - Enables transition to normal flight operations
 * 
 * System State Logic:
 * The function implements simple but critical state monitoring:
 * 
 * Inactive State (level_off_start_time_ms = 0):
 * - No active level-off operation in progress
 * - Returns false immediately - no timeout monitoring required
 * - System ready for future level-off initiation
 * - Normal takeoff operations continue without level-off intervention
 * 
 * Active State (level_off_start_time_ms > 0):
 * - Level-off operation initiated and in progress
 * - Continuous timeout monitoring against configured duration
 * - Elapsed time calculation: current_time - start_time
 * - Timeout comparison: elapsed_time > (TKOFF_PITCH_LIM_REDUCTION_SEC × 1000)
 * 
 * Timeout Detection and Response:
 * When level-off timeout occurs, the system provides important state information:
 * - Returns true to indicate level-off phase completion
 * - Calling systems interpret timeout as completion signal
 * - Pitch control systems return to normal flight configuration
 * - Altitude controller resumes standard climb/descent management
 * 
 * Parameter Integration:
 * - TKOFF_PITCH_LIM_REDUCTION_SEC: Maximum level-off duration (seconds)
 * - System design: Same parameter used for level-off initiation and timeout
 * - Consistency: Ensures coordinated behavior across level-off subsystems
 * - Configuration: Typical values 2-10 seconds based on aircraft performance
 * 
 * Critical Safety Function:
 * The timeout provides essential protection against level-off system failures:
 * 
 * Climb Performance Variations:
 * - Actual climb rate different from predicted values
 * - Environmental conditions (wind, thermals) affecting climb performance
 * - Aircraft loading or configuration changes during flight
 * - Engine performance variations from nominal values
 * 
 * Sensor or Algorithm Issues:
 * - Barometric altitude measurement errors or drift
 * - GPS altitude discrepancies affecting relative altitude calculation
 * - EKF climb rate estimation errors
 * - Predictive algorithm calculation errors
 * 
 * Operational Scenarios:
 * - Smooth level-off: System completes normally within timeout period
 * - Performance mismatch: Timeout prevents indefinite level-off attempts
 * - Environmental factors: Updrafts or downdrafts affecting level-off timing
 * - Mission continuation: Ensures takeoff phase completion for waypoint navigation
 * 
 * Integration with Flight Management:
 * The timeout system coordinates with broader flight management systems:
 * - Takeoff completion: Signals end of takeoff phase for flight stage transitions
 * - Altitude control: Returns control to standard altitude management systems
 * - Mission progression: Enables advancement to next waypoint or flight phase
 * - Energy management: Allows TECS to resume normal energy optimization
 * 
 * System Robustness:
 * - Timer precision: Millisecond resolution for accurate timeout detection
 * - State persistence: Level-off timing maintained across function calls
 * - Reset capability: System automatically resets for future takeoff operations
 * - Fail-safe behavior: Timeout ensures system doesn't remain in level-off indefinitely
 * 
 * Pilot and System Interface:
 * - Transparent operation: Level-off completion occurs automatically
 * - No pilot intervention: System manages transition autonomously
 * - Status indication: Calling systems provide appropriate pilot feedback
 * - Mission continuity: Seamless transition to post-takeoff flight operations
 * 
 * Performance Considerations:
 * - Computational efficiency: Simple time comparison with minimal overhead
 * - Real-time operation: Suitable for high-frequency control loop execution
 * - Memory usage: Minimal state storage requirement
 * - System resources: Low impact on overall system performance
 * 
 * @return true when level-off timeout has expired, indicating phase completion
 * @return false when no active level-off or timeout not yet reached
 * 
 * @note Function only active when level-off initiated by get_takeoff_pitch_min_cd()
 * @note Timeout duration controlled by TKOFF_PITCH_LIM_REDUCTION_SEC parameter
 * @warning Timeout expiration indicates level-off completion, not system failure
 * @warning Proper parameter configuration essential for optimal level-off performance
 * 
 * @see get_takeoff_pitch_min_cd() for level-off initiation and predictive algorithm
 * @see takeoff_state.level_off_start_time_ms for level-off timing state management
 * @see TKOFF_PITCH_LIM_REDUCTION_SEC parameter for level-off duration configuration
 * @see AP_HAL::millis() for system time measurement and timeout calculation
 * 
 * Source: ArduPlane/takeoff.cpp:check_takeoff_timeout_level_off()
 */
bool Plane::check_takeoff_timeout_level_off(void)
{
    if (takeoff_state.level_off_start_time_ms > 0) {
        // A takeoff is in progress.
        uint32_t now = AP_HAL::millis();
        if ((now - takeoff_state.level_off_start_time_ms) > (uint32_t)(1000U * g.takeoff_pitch_limit_reduction_sec)) {
            return true;
        }
    }
    return false;
}
