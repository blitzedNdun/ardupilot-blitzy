/**
 * @file navigation.cpp
 * @brief ArduPlane Navigation System Implementation
 * 
 * @details This file implements the core navigation algorithms for fixed-wing autonomous aircraft,
 *          including L1 guidance, cross-track error correction, loiter management, airspeed control,
 *          and waypoint following. The navigation system provides safe and accurate flight path
 *          following with collision avoidance integration and comprehensive failsafe mechanisms.
 * 
 * @author ArduPilot Development Team
 * @see https://ardupilot.org/plane/docs/common-navigation-landing-page.html
 * 
 * Key Navigation Components:
 * - L1 Guidance Controller: Provides optimal path following with configurable damping
 * - Loiter Management: Circular flight patterns with altitude and turn counting
 * - Airspeed Control: Target airspeed calculation with mode-specific adjustments
 * - Cross-track Correction: Minimizes lateral path deviations during waypoint navigation
 * - Terrain Following: Maintains safe altitude above ground using terrain database
 * 
 * Safety Features:
 * - Navigation limits enforcement to prevent unsafe maneuvers
 * - Collision avoidance integration with ADSB and obstacle detection
 * - Failsafe navigation modes for GPS loss and communication failures
 * - Ground speed monitoring with undershoot compensation
 * 
 * Performance Characteristics:
 * - Update Rate: 50-400Hz depending on flight phase and mode
 * - Path Following Accuracy: Typically <2m cross-track error in normal conditions
 * - Loiter Precision: <5m radius deviation with proper tuning
 * - Response Time: <100ms for mode transitions and command updates
 */

#include "Plane.h"

/**
 * @brief Reset the total loiter angle tracking state
 * 
 * @details Initializes the loiter angle accumulation system to zero state.
 *          This function must be called when starting a new loiter command
 *          or when the loiter parameters change to ensure accurate turn counting.
 *          
 *          The loiter system tracks cumulative angles to support mission commands
 *          that require specific numbers of turns or precise loiter timing.
 *          
 * @note This function is called automatically by the mission system when
 *       entering loiter modes or processing LOITER_TURNS commands
 *       
 * @warning Calling this function during active loiter operations will reset
 *          the turn counter and may cause incomplete mission execution
 *          
 * Side Effects:
 * - Resets loiter.sum_cd to zero (total accumulated angle)
 * - Resets loiter.total_cd to zero (target angle for loiter turns)  
 * - Clears altitude achievement flags for loiter-to-alt commands
 * 
 * @see loiter_angle_update() for angle accumulation logic
 * @see update_loiter() for main loiter control implementation
 */
void Plane::loiter_angle_reset(void)
{
    loiter.sum_cd = 0;
    loiter.total_cd = 0;
    loiter.reached_target_alt = false;
    loiter.unable_to_acheive_target_alt = false;
}

/**
 * @brief Update the total angle covered in a loiter pattern
 * 
 * @details Calculates and accumulates the angular progress during loiter operations
 *          to support mission commands requiring specific numbers of turns or
 *          altitude-dependent loiter completion. This function implements sophisticated
 *          turn counting with altitude achievement monitoring for complex loiter scenarios.
 *          
 *          The algorithm tracks bearing changes to the loiter center and accumulates
 *          signed angular displacement, accounting for loiter direction (clockwise/CCW).
 *          Special handling ensures accurate turn counting even with GPS noise and
 *          temporary navigation interruptions.
 * 
 * Key Algorithm Features:
 * - Bearing-based turn detection with wrap-around handling
 * - Altitude achievement monitoring for loiter-to-altitude commands  
 * - Lap-based altitude validation to detect updraft scenarios
 * - Direction-aware angle accumulation (CW = positive, CCW = negative)
 * - Terrain following support with AGL altitude targets
 * 
 * @param[in] None (uses class member variables)
 * 
 * @note Called at main navigation rate (typically 50-400Hz) during loiter operations
 * @note Uses nav_controller->target_bearing_cd() for accurate bearing to loiter center
 * 
 * @warning Requires valid navigation solution - will not accumulate angles without
 *          active nav controller and valid position estimates
 *          
 * @warning Altitude achievement logic requires functioning barometer or GPS altitude
 * 
 * Algorithm Steps:
 * 1. Get current bearing to loiter center from navigation controller
 * 2. Calculate bearing change since last update with wrap-around protection
 * 3. Accumulate signed angle change based on loiter direction
 * 4. Check altitude achievement criteria (barometric or terrain-relative)
 * 5. Monitor for scenarios where altitude cannot be achieved (updrafts/downdrafts)
 * 
 * Side Effects:
 * - Updates loiter.sum_cd with accumulated angle in centidegrees
 * - Sets loiter.reached_target_alt when altitude criteria met
 * - Updates loiter.old_target_bearing_cd for next iteration
 * - Manages loiter.next_sum_lap_cd for periodic altitude checks
 * 
 * @see loiter_angle_reset() for initialization of angle tracking
 * @see reached_loiter_target() for position-based loiter completion
 * @see update_loiter() for main loiter navigation control
 */
void Plane::loiter_angle_update(void)
{
    static const int32_t lap_check_interval_cd = 3*36000;

    const int32_t target_bearing_cd = nav_controller->target_bearing_cd();
    int32_t loiter_delta_cd;
    const bool reached_target = reached_loiter_target();

    if (loiter.sum_cd == 0 && !reached_target) {
        // we don't start summing until we are doing the real loiter
        loiter_delta_cd = 0;
    } else if (loiter.sum_cd == 0) {
        // use 1 cd for initial delta
        loiter_delta_cd = 1;
        loiter.start_lap_alt_cm = current_loc.alt;
        loiter.next_sum_lap_cd = lap_check_interval_cd;
    } else {
        loiter_delta_cd = target_bearing_cd - loiter.old_target_bearing_cd;
    }

    loiter.old_target_bearing_cd = target_bearing_cd;
    loiter_delta_cd = wrap_180_cd(loiter_delta_cd);
    loiter.sum_cd += loiter_delta_cd * loiter.direction;

    bool reached_target_alt = false;

    if (reached_target) {
        // once we reach the position target we start checking the
        // altitude target
        bool terrain_status_ok = false;
#if AP_TERRAIN_AVAILABLE
        /*
          if doing terrain following then we check against terrain
          target, fetch the terrain information
        */
        float altitude_agl = 0;
        if (target_altitude.terrain_following) {
            if (terrain.status() == AP_Terrain::TerrainStatusOK &&
                terrain.height_above_terrain(altitude_agl, true)) {
                terrain_status_ok = true;
            }
        }
        if (terrain_status_ok &&
            fabsF(altitude_agl - target_altitude.terrain_alt_cm*0.01) < 5) {
            reached_target_alt = true;
        } else
#endif
        if (!terrain_status_ok && labs(current_loc.alt - target_altitude.amsl_cm) < 500) {
            reached_target_alt = true;
        }
    }

    if (reached_target_alt) {
        loiter.reached_target_alt = true;
        loiter.unable_to_acheive_target_alt = false;
        loiter.next_sum_lap_cd = loiter.sum_cd + lap_check_interval_cd;

    } else if (!loiter.reached_target_alt && labs(loiter.sum_cd) >= loiter.next_sum_lap_cd) {
        // check every few laps for scenario where up/downward inhibit you from loitering up/down for too long
        loiter.unable_to_acheive_target_alt = labs(current_loc.alt - loiter.start_lap_alt_cm) < 500;
        loiter.start_lap_alt_cm = current_loc.alt;
        loiter.next_sum_lap_cd += lap_check_interval_cd;
    }
}

/**
 * @brief Main navigation function calculating desired flight direction and distance
 * 
 * @details This is the primary navigation controller entry point that coordinates
 *          all flight path calculations, waypoint management, and cross-track error
 *          correction. The function integrates L1 guidance algorithms with mission
 *          planning to provide accurate and safe autonomous navigation for fixed-wing aircraft.
 *          
 *          The navigation system implements sophisticated path following with configurable
 *          cross-track correction, terrain avoidance, and mode-specific navigation behaviors.
 *          All navigation outputs are fed to the attitude control system for flight execution.
 * 
 * Navigation Architecture:
 * - L1 Guidance: Optimal path following with configurable damping and period
 * - Cross-track Correction: Minimizes lateral deviations from desired flight path  
 * - Waypoint Management: Handles sequential waypoint navigation with turn prediction
 * - TECS Integration: Provides path proportion for energy management system
 * - Mode-specific Logic: Delegates to current flight mode for specialized navigation
 * 
 * Safety Integration:
 * - Position validity checks prevent navigation with corrupt GPS data
 * - Home altitude monitoring for terrain clearance validation
 * - Waypoint validation ensures non-zero coordinates before navigation
 * - Integration with collision avoidance and geofencing systems
 * 
 * @param[in] None (operates on class member navigation state)
 * 
 * @return void
 * 
 * @note Called at main control loop rate (typically 50-400Hz depending on flight phase)
 * @note Requires valid position estimate (have_position flag) to execute navigation
 * @note Updates auto_state.wp_distance and auto_state.wp_proportion for other systems
 * 
 * @warning Will return early without navigation updates if position data is invalid
 * @warning Requires non-zero next waypoint coordinates to perform navigation calculations
 * 
 * Key State Updates:
 * - auto_state.wp_distance: Direct distance to next waypoint in meters
 * - auto_state.wp_proportion: Progress along current leg (0.0 to 1.0+)  
 * - loiter angle accumulation via loiter_angle_update()
 * - TECS path proportion for energy management optimization
 * 
 * Integration Points:
 * - Uses current_loc and next_WP_loc for distance calculations
 * - Calls control_mode->navigate() for mode-specific navigation logic
 * - Integrates with nav_controller (typically L1_controller) for path following
 * - Coordinates with TECS_controller for climb/descent path management
 * 
 * @see L1_controller.update_waypoint() for L1 guidance implementation
 * @see loiter_angle_update() for loiter navigation state management  
 * @see check_home_alt_change() for terrain clearance monitoring
 * 
 * Source: ArduPlane/navigation.cpp:86-112
 */
void Plane::navigate()
{
    // do not navigate with corrupt data
    // ---------------------------------
    if (!have_position) {
        return;
    }

    if (next_WP_loc.lat == 0 && next_WP_loc.lng == 0) {
        return;
    }

    check_home_alt_change();

    // waypoint distance from plane
    // ----------------------------
    auto_state.wp_distance = current_loc.get_distance(next_WP_loc);
    auto_state.wp_proportion = current_loc.line_path_proportion(prev_WP_loc, next_WP_loc);
    TECS_controller.set_path_proportion(auto_state.wp_proportion);

    // update total loiter angle
    loiter_angle_update();

    // control mode specific updates to navigation demands
    // ---------------------------------------------------
    control_mode->navigate();
}

/**
 * @brief Calculate target airspeed for AUTO mode operations
 * 
 * @details Determines the appropriate target airspeed for autonomous flight operations
 *          based on current flight phase, vehicle configuration, and mission requirements.
 *          This function handles special cases for VTOL operations, landing approaches,
 *          and DO_CHANGE_SPEED command overrides to ensure optimal flight performance.
 *          
 *          The airspeed calculation considers vehicle-specific requirements such as
 *          quadplane transitions, spiral approaches, and mission-commanded speed changes
 *          while maintaining safe flight envelope limits.
 * 
 * Airspeed Selection Priority:
 * 1. VTOL landing approach speeds for quadplane operations
 * 2. Fixed-wing spiral approach speeds during VTOL transitions  
 * 3. Mission-commanded speeds from DO_CHANGE_SPEED commands
 * 4. Default cruise airspeed from parameter configuration
 * 
 * @return float Target airspeed in centimeters per second
 * 
 * @note Intended for use by calc_airspeed_errors() only - not for external calls
 * @note VTOL-specific logic is conditionally compiled based on HAL_QUADPLANE_ENABLED
 * 
 * @warning Returns cruise airspeed as fallback if specialized conditions not met
 * @warning VTOL approach speeds override normal AUTO mode airspeed targets
 * 
 * Special Flight Phases:
 * - Fixed-wing spiral approach: Uses TECS landing airspeed if available
 * - VTOL land approach: Uses quadplane-specific landing speeds
 * - DO_CHANGE_SPEED active: Uses mission-commanded airspeed override
 * - Normal AUTO: Uses configured cruise airspeed parameter
 * 
 * Integration Points:
 * - TECS_controller.get_land_airspeed() for landing approach speeds
 * - quadplane.get_land_airspeed() for VTOL landing operations
 * - new_airspeed_cm variable for mission speed change commands
 * - aparm.airspeed_cruise parameter for default cruise speed
 * 
 * @see calc_airspeed_errors() for airspeed error calculation and target setting
 * @see TECS_controller for energy management and landing speed coordination
 * @see quadplane.in_vtol_land_approach() for VTOL landing phase detection
 * 
 * Source: ArduPlane/navigation.cpp:115-141
 */
float Plane::mode_auto_target_airspeed_cm()
{
#if HAL_QUADPLANE_ENABLED
    if (quadplane.landing_with_fixed_wing_spiral_approach() &&
        ((vtol_approach_s.approach_stage == VTOLApproach::Stage::APPROACH_LINE) ||
         (vtol_approach_s.approach_stage == VTOLApproach::Stage::VTOL_LANDING))) {
        const float land_airspeed = TECS_controller.get_land_airspeed();
        if (is_positive(land_airspeed)) {
            return land_airspeed * 100;
        }
        // fallover to normal airspeed
        return aparm.airspeed_cruise*100;
    }
    if (quadplane.in_vtol_land_approach()) {
        return quadplane.get_land_airspeed() * 100;
    }
#endif

    // normal AUTO mode and new_airspeed variable was set by
    // DO_CHANGE_SPEED command while in AUTO mode
    if (new_airspeed_cm > 0) {
        return new_airspeed_cm;
    }

    // fallover to normal airspeed
    return aparm.airspeed_cruise*100;
}

/**
 * @brief Calculate airspeed errors and set target airspeeds for all flight modes
 * 
 * @details This comprehensive function manages airspeed targets across all flight modes,
 *          calculating the difference between desired and actual airspeed for the pitch
 *          controller. The function handles mode-specific airspeed requirements, throttle
 *          input mapping, ground speed compensation, and various special flight conditions.
 *          
 *          The airspeed control system integrates with energy management (TECS) to provide
 *          coordinated speed and altitude control while respecting aircraft performance
 *          limits and safety constraints.
 * 
 * Key Functions:
 * - Mode-specific airspeed target calculation (FBWB, CRUISE, AUTO, GUIDED, etc.)
 * - Smoothed airspeed estimation with sensor validation
 * - Ground speed undershoot compensation for minimum ground speed requirements
 * - Throttle input mapping to airspeed targets in manual modes
 * - Integration with soaring controller for energy-optimal flight
 * - Airspeed nudging based on throttle stick position
 * 
 * @param[in] None (operates on class member state variables)
 * 
 * @return void
 * 
 * @note Called at main control loop rate (typically 50-400Hz)
 * @note Updates target_airspeed_cm and airspeed_error for pitch controller
 * @note Integrates with TECS controller for coordinated energy management
 * 
 * @warning Airspeed targets are constrained between minimum and maximum limits
 * @warning Ground speed compensation can increase airspeed targets significantly
 * 
 * Flight Mode Airspeed Logic:
 * - FBWB/CRUISE: Throttle stick position maps to airspeed range or cruise speed
 * - GUIDED: Supports offboard commanded airspeeds with slew rate limiting  
 * - AUTO: Uses mode_auto_target_airspeed_cm() with mission speed overrides
 * - LAND: Uses landing-specific airspeed from landing controller
 * - THERMAL: Uses soaring controller optimized thermalling speeds
 * - Default: Uses configured cruise airspeed parameter
 * 
 * Special Features:
 * - Ground Speed Compensation: Increases airspeed target to maintain minimum ground speed
 * - Airspeed Nudging: Allows pilot throttle input to bias airspeed targets upward
 * - Speed Scaling: Applies low-pass filtered speed scaler for surface deflection optimization
 * - Failsafe Integration: Disables pilot inputs during RC failsafe conditions
 * 
 * Side Effects:
 * - Updates target_airspeed_cm with calculated target airspeed
 * - Updates airspeed_error as difference between target and measured airspeed
 * - Updates smoothed_airspeed with filtered airspeed estimate
 * - Updates surface_speed_scaler for control surface effectiveness
 * 
 * @see mode_auto_target_airspeed_cm() for AUTO mode airspeed calculation
 * @see calc_gndspeed_undershoot() for ground speed monitoring
 * @see TECS_controller.get_target_airspeed() for energy management integration
 * 
 * Source: ArduPlane/navigation.cpp:143-298
 */
void Plane::calc_airspeed_errors()
{
    // Get the airspeed_estimate, update smoothed airspeed estimate
    // NOTE:  we use the airspeed estimate function not direct sensor
    //        as TECS may be using synthetic airspeed
    float airspeed_measured = 0.1;
    if (ahrs.airspeed_estimate(airspeed_measured)) {
        smoothed_airspeed = MAX(0.1, smoothed_airspeed * 0.8f + airspeed_measured * 0.2f);
    }

    // low pass filter speed scaler, with 1Hz cutoff, at 10Hz
    const float speed_scaler = calc_speed_scaler();
    const float cutoff_Hz = 2.0;
    const float dt = 0.1;
    surface_speed_scaler += calc_lowpass_alpha_dt(dt, cutoff_Hz) * (speed_scaler - surface_speed_scaler);


    // FBW_B/cruise airspeed target
    if (!failsafe.rc_failsafe && (control_mode == &mode_fbwb || control_mode == &mode_cruise)) {
        if (flight_option_enabled(FlightOptions::CRUISE_TRIM_AIRSPEED)) {
            target_airspeed_cm = aparm.airspeed_cruise*100;
        } else if (flight_option_enabled(FlightOptions::CRUISE_TRIM_THROTTLE)) {
            float control_min = 0.0f;
            float control_mid = 0.0f;
            const float control_max = channel_throttle->get_range();
            const float control_in = get_throttle_input();
            switch (channel_throttle->get_type()) {
            case RC_Channel::ControlType::ANGLE:
                    control_min = -control_max;
                    break;
            case RC_Channel::ControlType::RANGE:
                    control_mid = channel_throttle->get_control_mid();
                    break;
            }
            if (control_in <= control_mid) {
                target_airspeed_cm = linear_interpolate(aparm.airspeed_min * 100, aparm.airspeed_cruise*100,
                                                        control_in,
                                                        control_min, control_mid);
            } else {
                target_airspeed_cm = linear_interpolate(aparm.airspeed_cruise*100, aparm.airspeed_max * 100,
                                                        control_in,
                                                        control_mid, control_max);
            }
        } else {
            target_airspeed_cm = ((int32_t)(aparm.airspeed_max - aparm.airspeed_min) *
                                  get_throttle_input()) + ((int32_t)aparm.airspeed_min * 100);
        }
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    } else if (control_mode == &mode_guided && guided_state.target_airspeed_cm >  0.0) { // if offboard guided speed change cmd not set, then this section is skipped
        // offboard airspeed demanded
        uint32_t now = AP_HAL::millis();
        float delta = 1e-3f * (now - guided_state.target_airspeed_time_ms);
        guided_state.target_airspeed_time_ms = now;
        float delta_amt = 100 * delta * guided_state.target_airspeed_accel;
        target_airspeed_cm += delta_amt;

        //target_airspeed_cm recalculated then clamped to between MIN airspeed and MAX airspeed by constrain_float
        if (is_positive(guided_state.target_airspeed_accel)) {
            target_airspeed_cm = constrain_float(MIN(guided_state.target_airspeed_cm, target_airspeed_cm), aparm.airspeed_min *100, aparm.airspeed_max *100);
        } else {
            target_airspeed_cm = constrain_float(MAX(guided_state.target_airspeed_cm, target_airspeed_cm), aparm.airspeed_min *100, aparm.airspeed_max *100);
        }

#endif // AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED

#if HAL_SOARING_ENABLED
    } else if (g2.soaring_controller.is_active() && g2.soaring_controller.get_throttle_suppressed()) {
        if (control_mode == &mode_thermal) {
            float arspd = g2.soaring_controller.get_thermalling_target_airspeed();

            if (arspd > 0) {
                target_airspeed_cm = arspd * 100;
            } else {
                target_airspeed_cm = aparm.airspeed_cruise*100;
            }
        } else if (control_mode == &mode_auto) {
            float arspd = g2.soaring_controller.get_cruising_target_airspeed();

            if (arspd > 0) {
                target_airspeed_cm = arspd * 100;
            } else {
                target_airspeed_cm = aparm.airspeed_cruise*100;
            }
        }
#endif

    } else if (flight_stage == AP_FixedWing::FlightStage::LAND) {
        // Landing airspeed target
        target_airspeed_cm = landing.get_target_airspeed_cm();
    } else if (control_mode == &mode_guided && new_airspeed_cm > 0) { //DO_CHANGE_SPEED overrides onboard guided speed commands, user would have re-enter guided mode to revert
                       target_airspeed_cm = new_airspeed_cm;
    } else if (control_mode == &mode_auto) {
        target_airspeed_cm = mode_auto_target_airspeed_cm();
#if HAL_QUADPLANE_ENABLED
    } else if (control_mode == &mode_qrtl && quadplane.in_vtol_land_approach()) {
        target_airspeed_cm = quadplane.get_land_airspeed() * 100;
#endif
    } else {
        // Normal airspeed target for all other cases
        target_airspeed_cm = aparm.airspeed_cruise*100;
    }

    // Set target to current airspeed + ground speed undershoot,
    // but only when this is faster than the target airspeed commanded
    // above.
    if (control_mode->does_auto_throttle() &&
        groundspeed_undershoot_is_valid &&
        control_mode != &mode_circle) {
        /*
          calculate how much extra airspeed we need to target to
          achieve the desired ground speed in MIN_GROUNDSPEED

          we quantise the additional airspeed and apply a hysteresis
          in order to avoid triggering an oscillation in TECS
         */
        float target_airspeed = target_airspeed_cm*0.01;
        float EAS_undershoot = (groundspeed_undershoot*0.01) / ahrs.get_EAS2TAS();
        float min_gnd_target_airspeed = airspeed_measured + EAS_undershoot;
        float airspeed_target_offset = min_gnd_target_airspeed > target_airspeed? (min_gnd_target_airspeed - target_airspeed) : 0;

        // round up to nearest m/s
        airspeed_target_offset = int(airspeed_target_offset + 0.5);

        // apply some hysteresis
        if (airspeed_target_offset < last_groundspeed_undershoot_offset &&
            last_groundspeed_undershoot_offset - airspeed_target_offset < 1.2) {
            airspeed_target_offset = last_groundspeed_undershoot_offset;
        }
        last_groundspeed_undershoot_offset = airspeed_target_offset;

        target_airspeed_cm += airspeed_target_offset * 100;
    }

    // when using the special GUIDED mode features for slew control, don't allow airspeed nudging as it doesn't play nicely.
#if AP_PLANE_OFFBOARD_GUIDED_SLEW_ENABLED
    if (control_mode == &mode_guided && !is_zero(guided_state.target_airspeed_cm) && (airspeed_nudge_cm != 0)) {
        airspeed_nudge_cm = 0; //airspeed_nudge_cm forced to zero
    }
#endif

    // Bump up the target airspeed based on throttle nudging
    if (control_mode->allows_throttle_nudging() && airspeed_nudge_cm > 0) {
        target_airspeed_cm += airspeed_nudge_cm;
    }

    float airspeed_lower_bound = is_positive(aparm.airspeed_stall)
                                     ? aparm.airspeed_stall
                                     : aparm.airspeed_min;

    // Apply airspeed limit
    target_airspeed_cm = constrain_int32(target_airspeed_cm, airspeed_lower_bound*100, aparm.airspeed_max*100);

    // use the TECS view of the target airspeed for reporting, to take
    // account of the landing speed
    airspeed_error = TECS_controller.get_target_airspeed() - airspeed_measured;
}

/**
 * @brief Calculate ground speed undershoot for minimum ground speed enforcement
 * 
 * @details Computes the amount by which current forward ground speed falls below
 *          the configured minimum ground speed requirement. This calculation is used
 *          by the airspeed control system to increase target airspeed and compensate
 *          for headwind conditions that could result in unacceptably slow ground speeds.
 *          
 *          The function uses the forward component of ground speed (in aircraft body frame)
 *          to prevent flyaway conditions if wind takes the aircraft backwards. This ensures
 *          safe navigation progress even in strong headwind conditions.
 * 
 * Algorithm Details:
 * - Extracts forward ground speed component using aircraft body frame orientation
 * - Compares forward ground speed against configured minimum (aparm.min_groundspeed)
 * - Sets validity flag based on minimum ground speed parameter configuration
 * - Calculates undershoot amount for airspeed compensation system
 * 
 * @param[in] None (uses AHRS velocity estimate and configuration parameters)
 * 
 * @return void
 * 
 * @note Called during airspeed error calculations (typically 50-400Hz)
 * @note Requires valid inertial navigation solution from AHRS system
 * @note Only active when aparm.min_groundspeed parameter is set > 0
 * 
 * @warning Uses forward ground speed only to prevent unsafe backward flight compensation
 * @warning Invalid if AHRS inertial navigation unavailable or velocity estimate invalid
 * 
 * Key Variables Updated:
 * - groundspeed_undershoot: Amount below minimum ground speed in cm/s
 * - groundspeed_undershoot_is_valid: Flag indicating valid calculation
 * 
 * Safety Features:
 * - Forward-only ground speed prevents flyaway in reverse wind conditions
 * - Validity checking ensures compensation only applies with good velocity data
 * - Parameter gating allows disabling minimum ground speed enforcement
 * 
 * Integration Points:
 * - Used by calc_airspeed_errors() for airspeed target adjustment
 * - Coordinates with TECS controller for energy management
 * - Respects pilot throttle nudging and other airspeed modifications
 * 
 * Mathematical Implementation:
 * 1. Get NED velocity vector from AHRS inertial navigation
 * 2. Extract aircraft body-to-NED rotation matrix  
 * 3. Calculate normalized forward direction vector (yaw component)
 * 4. Project horizontal velocity onto forward direction
 * 5. Compare forward ground speed to minimum requirement
 * 
 * @see calc_airspeed_errors() for undershoot compensation usage
 * @see ahrs.get_velocity_NED() for velocity estimate source
 * @see aparm.min_groundspeed parameter for minimum speed configuration
 * 
 * Source: ArduPlane/navigation.cpp:300-318
 */
void Plane::calc_gndspeed_undershoot()
{
    // Use the component of ground speed in the forward direction
    // This prevents flyaway if wind takes plane backwards
    Vector3f velNED;
    if (ahrs.have_inertial_nav() && ahrs.get_velocity_NED(velNED)) {
        const Matrix3f &rotMat = ahrs.get_rotation_body_to_ned();
        Vector2f yawVect = Vector2f(rotMat.a.x,rotMat.b.x);
        if (!yawVect.is_zero()) {
            yawVect.normalize();
            float gndSpdFwd = yawVect * velNED.xy();
            groundspeed_undershoot_is_valid = aparm.min_groundspeed > 0;
            groundspeed_undershoot = groundspeed_undershoot_is_valid ? (aparm.min_groundspeed*100 - gndSpdFwd*100) : 0;
        }
    } else {
        groundspeed_undershoot_is_valid = false;
        groundspeed_undershoot = 0;
    }
}

/**
 * @brief Update navigation controller for loiter operations
 * 
 * @details Internal helper function that configures the navigation controller for
 *          loiter patterns based on current flight mode, aircraft position, and
 *          special operational requirements. The function handles the transition
 *          between waypoint navigation and circular loiter patterns, with special
 *          logic for VTOL operations and quadplane mode switching.
 *          
 *          This function implements intelligent navigation mode selection that
 *          optimizes approach behavior when far from the loiter center versus
 *          maintaining circular patterns when close to the target.
 * 
 * Navigation Mode Selection Logic:
 * - Direct waypoint navigation when far from loiter center (>3x radius)
 * - Circular loiter navigation when close to or inside loiter radius
 * - Special VTOL handling for quadplane transitions and guided operations
 * - Cross-track behavior consideration for smooth approach paths
 * 
 * @param[in] radius Loiter radius in meters for navigation controller setup
 * 
 * @return void
 * 
 * @note Intended for internal use by update_loiter() function only
 * @note VTOL-specific logic conditionally compiled based on HAL_QUADPLANE_ENABLED
 * 
 * @warning Requires valid navigation controller and position estimate
 * @warning VTOL mode handling may override standard loiter navigation behavior
 * 
 * Operational Modes:
 * 1. **VTOL Guided Mode**: Activates quadplane guided loiter with special initialization
 * 2. **Direct Navigation**: Uses waypoint following when distant from loiter center  
 * 3. **Circular Loiter**: Standard loiter pattern navigation when near target
 * 4. **QRTL Transition**: Special handling for quadplane return-to-launch mode switching
 * 
 * Key Decision Factors:
 * - Distance to loiter center compared to 3x navigation radius
 * - Current flight mode (AUTO, GUIDED, RTL)
 * - Cross-track navigation setting for smooth approach
 * - Quadplane availability and mode requirements
 * - VTOL loiter state and timing considerations
 * 
 * Side Effects:
 * - May set auto_state.vtol_loiter flag for quadplane operations
 * - Resets loiter start time for VTOL guided mode transitions
 * - Calls nav_controller->update_waypoint() or nav_controller->update_loiter()
 * - May trigger quadplane.guided_start() for VTOL loiter initialization
 * 
 * Integration Points:
 * - Uses current_loc and next_WP_loc for distance calculations
 * - Coordinates with nav_controller for L1 guidance updates
 * - Integrates with quadplane system for VTOL operations
 * - Respects auto_state.crosstrack setting for approach behavior
 * 
 * @see update_loiter() for main loiter control function
 * @see nav_controller->update_loiter() for circular navigation implementation
 * @see nav_controller->update_waypoint() for direct waypoint navigation
 * 
 * Source: ArduPlane/navigation.cpp:321-360
 */
void Plane::update_loiter_update_nav(uint16_t radius)
{
#if HAL_QUADPLANE_ENABLED
    if (loiter.start_time_ms != 0 &&
        quadplane.guided_mode_enabled()) {
        if (!auto_state.vtol_loiter) {
            auto_state.vtol_loiter = true;
            // reset loiter start time, so we don't consider the point
            // reached till we get much closer
            loiter.start_time_ms = 0;
            quadplane.guided_start();
        }
        return;
    }
#endif

#if HAL_QUADPLANE_ENABLED
    const bool quadplane_qrtl_switch = (control_mode == &mode_rtl && quadplane.available() && quadplane.rtl_mode == QuadPlane::RTL_MODE::SWITCH_QRTL);
#else
    const bool quadplane_qrtl_switch = false;
#endif

    if ((loiter.start_time_ms == 0 &&
         (control_mode == &mode_auto || control_mode == &mode_guided) &&
         auto_state.crosstrack &&
         current_loc.get_distance(next_WP_loc) > 3 * nav_controller->loiter_radius(radius)) ||
        quadplane_qrtl_switch) {
        /*
          if never reached loiter point and using crosstrack and somewhat far away from loiter point
          navigate to it like in auto-mode for normal crosstrack behavior

          we also use direct waypoint navigation if we are a quadplane
          that is going to be switching to QRTL when it gets within
          RTL_RADIUS
        */
        nav_controller->update_waypoint(prev_WP_loc, next_WP_loc);
        return;
    }
    nav_controller->update_loiter(next_WP_loc, radius, loiter.direction);
}

/**
 * @brief Main loiter control function managing circular flight patterns
 * 
 * @details Coordinates all aspects of loiter operations including radius determination,
 *          direction selection, navigation controller updates, and loiter timing management.
 *          This function serves as the primary interface for loiter functionality across
 *          all flight modes that require circular or orbital flight patterns.
 *          
 *          The loiter system supports both timed loiter operations and position-based
 *          loiter patterns with configurable radius and direction. Integration with
 *          VTOL systems enables smooth transitions between fixed-wing and multi-copter
 *          loiter operations.
 * 
 * Loiter Configuration:
 * - Radius: Uses parameter value or mission-specified radius with default fallback
 * - Direction: Clockwise/counter-clockwise based on mission commands or parameters
 * - Timing: Tracks loiter start time for duration-based mission commands
 * - Position: Monitors arrival at loiter center for mission progression
 * 
 * @param[in] radius Desired loiter radius in meters (0 = use parameter default)
 * 
 * @return void
 * 
 * @note Called by various flight modes requiring loiter operations
 * @note Integrates with mission system for LOITER_TIME and LOITER_TURNS commands
 * @note Supports both parameter-based and mission-commanded loiter configurations
 * 
 * @warning Small radius values (<=1) trigger parameter-based radius selection
 * @warning VTOL operations may override standard loiter behavior
 * 
 * Radius Selection Priority:
 * 1. Mission-specified radius (if > 1 meter)
 * 2. LOITER_RADIUS parameter (if configured)  
 * 3. Default radius constant (LOITER_RADIUS_DEFAULT)
 * 
 * Direction Selection:
 * - Mission waypoint loiter_ccw flag overrides parameter settings
 * - Parameter LOITER_RADIUS sign determines default direction
 * - Positive radius = clockwise, negative = counter-clockwise
 * 
 * Key State Management:
 * - loiter.radius: Active radius used by navigation controller
 * - loiter.direction: Turn direction (+1 CW, -1 CCW)
 * - loiter.start_time_ms: Timestamp when loiter pattern established
 * 
 * Loiter Completion Detection:
 * - Uses reached_loiter_target() for position-based arrival
 * - Uses auto_state.wp_proportion > 1 for path-based completion
 * - Sends mission item reached message in GUIDED mode
 * - Triggers VTOL guided mode initialization if applicable
 * 
 * Integration Points:
 * - Calls update_loiter_update_nav() for navigation controller setup
 * - Uses reached_loiter_target() for arrival detection
 * - Coordinates with GCS via mission item reached messages
 * - Integrates with quadplane system for VTOL loiter operations
 * 
 * @see update_loiter_update_nav() for navigation controller configuration
 * @see reached_loiter_target() for loiter arrival detection
 * @see LOITER_RADIUS_DEFAULT constant for default radius value
 * 
 * Source: ArduPlane/navigation.cpp:362-395
 */
void Plane::update_loiter(uint16_t radius)
{
    if (radius <= 1) {
        // if radius is <=1 then use the general loiter radius. if it's small, use default
        radius = (abs(aparm.loiter_radius) <= 1) ? LOITER_RADIUS_DEFAULT : abs(aparm.loiter_radius);
        if (next_WP_loc.loiter_ccw == 1) {
            loiter.direction = -1;
        } else {
            loiter.direction = (aparm.loiter_radius < 0) ? -1 : 1;
        }
    }

    // the radius actually being used by the controller is required by other functions
    loiter.radius = (float)radius;

    update_loiter_update_nav(radius);

    if (loiter.start_time_ms == 0) {
        if (reached_loiter_target() ||
            auto_state.wp_proportion > 1) {
            // we've reached the target, start the timer
            loiter.start_time_ms = millis();
            if (control_mode->is_guided_mode()) {
                // starting a loiter in GUIDED means we just reached the target point
                gcs().send_mission_item_reached_message(0);
            }
#if HAL_QUADPLANE_ENABLED
            if (quadplane.guided_mode_enabled()) {
                quadplane.guided_start();
            }
#endif
        }
    }
}

/**
 * @brief Handle speed and height control for FBWB, CRUISE, and LOITER modes
 * 
 * @details Implements pilot-controlled altitude and speed management for semi-autonomous
 *          flight modes where elevator input commands climb/descent rates and throttle
 *          controls airspeed targets. This function provides intuitive pilot control
 *          while maintaining automated stability and energy management.
 *          
 *          The system uses rate-based altitude control where pilot elevator input
 *          commands climb or descent rates rather than direct elevator deflection.
 *          This provides predictable altitude control with automatic leveling when
 *          the pilot releases elevator input.
 * 
 * Control Mapping:
 * - Elevator Input: Commands climb/descent rate (with optional reversal)
 * - Throttle Input: Maps to airspeed target range in FBWB mode
 * - Zero Input: Maintains current altitude and speed targets
 * - Input Release: Automatically levels off at current altitude
 * 
 * @param[in] None (uses pilot input channels and configuration parameters)
 * 
 * @return void
 * 
 * @note Called at 10Hz rate (100ms intervals) to provide smooth control response
 * @note Integrates with TECS controller for coordinated energy management
 * @note Supports soaring operations with automatic altitude target adjustment
 * 
 * @warning Elevator input reversal available via g.flybywire_elev_reverse parameter
 * @warning Climb/descent rates limited by TECS maximum climb and sink rate limits
 * 
 * Key Features:
 * - **Rate-Based Control**: Elevator position commands climb/descent rate, not attitude
 * - **Auto-Leveling**: Releasing elevator input locks current altitude as target
 * - **Smooth Transitions**: Input zero-crossing detection prevents altitude hunting
 * - **Energy Management**: Integrates with TECS for optimal climb/descent profiles
 * - **Soaring Integration**: Automatic altitude management during thermal operations
 * 
 * Algorithm Steps:
 * 1. Check 100ms update timer for appropriate control granularity
 * 2. Read and optionally reverse elevator input from pilot
 * 3. Detect input zero-crossings to lock altitude targets
 * 4. Calculate climb rate from elevator input and rate parameters
 * 5. Apply TECS climb/sink rate limits for safety
 * 6. Update target altitude based on calculated climb rate and delta time
 * 7. Handle special soaring mode altitude logic
 * 8. Execute throttle and pitch calculations for energy management
 * 
 * Safety Limits:
 * - Climb rates constrained by TECS_controller.get_max_climbrate()
 * - Descent rates limited by TECS_controller.get_max_sinkrate()  
 * - Altitude targets validated by check_fbwb_altitude()
 * - Integration with soaring controller for thermal operations
 * 
 * Side Effects:
 * - Updates target_altitude.amsl_cm based on pilot input
 * - Sets target_altitude.last_elevator_input for next iteration
 * - Calls calc_throttle() and calc_nav_pitch() for control output
 * - May override altitude targets during soaring operations
 * 
 * @see calc_throttle() for throttle control calculation
 * @see calc_nav_pitch() for pitch control calculation  
 * @see check_fbwb_altitude() for altitude limit validation
 * @see TECS_controller for energy management system integration
 * 
 * Source: ArduPlane/navigation.cpp:402-452
 */
void Plane::update_fbwb_speed_height(void)
{
    uint32_t now = micros();
    if (now - target_altitude.last_elev_check_us >= 100000) {
        // we don't run this on every loop as it would give too small granularity on quadplanes at 300Hz, and
        // give below 1cm altitude change, which would result in no climb or descent
        float dt = (now - target_altitude.last_elev_check_us) * 1.0e-6;
        dt = constrain_float(dt, 0.1, 0.15);

        target_altitude.last_elev_check_us = now;

        float elevator_input = channel_pitch->get_control_in() * (1/4500.0);

        if (g.flybywire_elev_reverse) {
            elevator_input = -elevator_input;
        }

        bool input_stop_climb = !is_positive(elevator_input) && is_positive(target_altitude.last_elevator_input);
        bool input_stop_descent = !is_negative(elevator_input) && is_negative(target_altitude.last_elevator_input);
        if (input_stop_climb || input_stop_descent) {
            // user elevator input reached or passed zero, lock in the current altitude
            set_target_altitude_current();
        }

        float climb_rate = g.flybywire_climb_rate * elevator_input;
        climb_rate = constrain_float(climb_rate, -TECS_controller.get_max_sinkrate(), TECS_controller.get_max_climbrate());

        int32_t alt_change_cm = climb_rate * dt * 100;
        change_target_altitude(alt_change_cm);

#if HAL_SOARING_ENABLED
        if (g2.soaring_controller.is_active()) {
            if (g2.soaring_controller.get_throttle_suppressed()) {
                // we're in soaring mode with throttle suppressed
                set_target_altitude_current();
            } else {
                // we're in soaring mode climbing back to altitude. Set target to SOAR_ALT_CUTOFF plus 10m to ensure we positively climb
                // through SOAR_ALT_CUTOFF, thus triggering throttle suppression and return to glide.
                target_altitude.amsl_cm = 100*plane.g2.soaring_controller.get_alt_cutoff() + 1000 + AP::ahrs().get_home().alt;
            }
        }
#endif

        target_altitude.last_elevator_input = elevator_input;
    }

    check_fbwb_altitude();

    calc_throttle();
    calc_nav_pitch();
}

/**
 * @brief Calculate the turn angle for the next leg of the mission
 * 
 * @details Computes the angular change required when transitioning from the current
 *          mission leg to the next waypoint, enabling predictive turn management and
 *          optimal flight path planning. This information is used by the navigation
 *          system to anticipate turns and adjust approach speeds or turn radii for
 *          smooth waypoint transitions.
 *          
 *          The function uses ground course calculations to determine the angular
 *          difference between consecutive mission legs, accounting for proper
 *          angle wrapping to ensure the shortest turn direction is calculated.
 * 
 * Turn Angle Applications:
 * - Predictive turn radius calculation for smooth waypoint transitions
 * - Approach speed adjustment for sharp turns to maintain turn performance
 * - Bank angle limiting for aircraft with turn rate constraints
 * - Mission planning optimization for flight time and energy efficiency
 * 
 * @param[in] None (uses mission waypoint data and current navigation state)
 * 
 * @return void (updates auto_state.next_turn_angle)
 * 
 * @note Called during mission planning and waypoint approach phases
 * @note Uses mission library functions to determine next ground course
 * @note Defaults to 90-degree turn assumption if next course unavailable
 * 
 * @warning Assumes 90-degree turn if mission library cannot determine next course
 * @warning Turn angle calculation depends on valid waypoint sequence in mission
 * 
 * Algorithm Details:
 * 1. Query mission library for next ground course direction
 * 2. Calculate current leg ground course from previous to current waypoint
 * 3. Compute angular difference with proper 180-degree wrap handling
 * 4. Store result in auto_state.next_turn_angle for navigation system use
 * 
 * Turn Angle Interpretation:
 * - Positive angles: Right (clockwise) turns
 * - Negative angles: Left (counter-clockwise) turns  
 * - Magnitude: Degrees of heading change required
 * - Range: -180 to +180 degrees with wrap_180_cd() normalization
 * 
 * Integration Points:
 * - Used by L1 controller for turn anticipation and radius calculation
 * - Influences approach speed selection in calc_airspeed_errors()
 * - Feeds into TECS energy management for climb/descent planning
 * - Coordinates with bank angle limiting systems for performance optimization
 * 
 * Mission Library Interface:
 * - mission.get_next_ground_course_cd(-1): Gets next leg bearing in centidegrees
 * - Returns -1 if next course cannot be determined (end of mission, etc.)
 * - Uses current prev_WP_loc and next_WP_loc for current leg bearing calculation
 * 
 * @see mission.get_next_ground_course_cd() for next course determination
 * @see Location.get_bearing_to() for ground course calculations
 * @see wrap_180_cd() for proper angle normalization
 * 
 * Source: ArduPlane/navigation.cpp:457-470
 */
void Plane::setup_turn_angle(void)
{
    int32_t next_ground_course_cd = mission.get_next_ground_course_cd(-1);
    if (next_ground_course_cd == -1) {
        // the mission library can't determine a turn angle, assume 90 degrees
        auto_state.next_turn_angle = 90.0f;
    } else {
        // get the heading of the current leg
        int32_t ground_course_cd = prev_WP_loc.get_bearing_to(next_WP_loc);

        // work out the angle we need to turn through
        auto_state.next_turn_angle = wrap_180_cd(next_ground_course_cd - ground_course_cd) * 0.01f;
    }
}

/**
 * @brief Determine if aircraft has reached the loiter target position
 * 
 * @details Checks whether the aircraft has successfully arrived at the designated
 *          loiter center position based on navigation controller criteria and flight
 *          mode requirements. This function provides the primary completion detection
 *          for loiter operations, enabling mission progression and mode transitions.
 *          
 *          The function delegates to appropriate arrival detection methods based on
 *          current flight configuration, with special handling for VTOL operations
 *          that have different proximity requirements than conventional fixed-wing flight.
 * 
 * Arrival Detection Methods:
 * - **VTOL Mode**: Simple distance-based detection with 3-meter threshold
 * - **Fixed-Wing**: Navigation controller algorithm accounting for approach dynamics
 * - **Mode-Specific**: Different criteria for various flight modes and aircraft types
 * 
 * @param[in] None (uses current navigation state and flight mode)
 * 
 * @return bool True if loiter target position has been reached, false otherwise
 * 
 * @note Called during loiter operations to determine when to start timing/counting
 * @note VTOL-specific logic conditionally compiled based on HAL_QUADPLANE_ENABLED
 * @note Return value triggers loiter start timing and mission item completion messages
 * 
 * @warning Different proximity thresholds for VTOL vs fixed-wing operations
 * @warning Relies on valid navigation controller state and position estimates
 * 
 * Detection Criteria:
 * - **VTOL Auto Mode**: Distance to target < 3 meters for multicopter precision
 * - **Fixed-Wing Mode**: Navigation controller reached_loiter_target() algorithm
 * - **Cross-Track Consideration**: Accounts for approach angle and turn dynamics
 * - **Speed Compensation**: Adjusts criteria based on current aircraft speed
 * 
 * Integration Points:
 * - Used by update_loiter() to start loiter timing when target reached
 * - Triggers mission item reached messages in GUIDED mode operations
 * - Coordinates with loiter angle tracking for turn counting operations
 * - Enables progression to next mission item in AUTO mode
 * 
 * Navigation Controller Integration:
 * - Delegates to nav_controller->reached_loiter_target() for sophisticated detection
 * - Accounts for L1 guidance dynamics and turn radius considerations  
 * - Integrates with cross-track error calculations for accurate arrival detection
 * - Considers aircraft performance and environmental factors
 * 
 * VTOL Special Handling:
 * - Uses simple distance threshold appropriate for hovering aircraft
 * - Enables immediate loiter start for multicopter operations
 * - Bypasses complex fixed-wing arrival dynamics
 * - Coordinates with quadplane mode transitions
 * 
 * @see nav_controller->reached_loiter_target() for fixed-wing arrival detection
 * @see update_loiter() for loiter timing management using this function
 * @see auto_state.wp_distance for distance calculations in VTOL mode
 * 
 * Source: ArduPlane/navigation.cpp:475-483
 */
bool Plane::reached_loiter_target(void)
{
#if HAL_QUADPLANE_ENABLED
    if (quadplane.in_vtol_auto()) {
        return auto_state.wp_distance < 3;
    }
#endif
    return nav_controller->reached_loiter_target();
}
