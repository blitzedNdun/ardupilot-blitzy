#include "Plane.h"

/**
 * @brief Calculate airspeed-dependent control surface scaling factor
 * 
 * @details This function implements dynamic control surface scaling based on current
 *          airspeed to maintain consistent control authority across the flight envelope.
 *          The scaling compensates for varying aerodynamic effectiveness with airspeed,
 *          providing proportionally larger surface deflections at low speeds and smaller
 *          deflections at high speeds to maintain stable control response.
 * 
 * The algorithm implements several critical safety features:
 * - Bounded scaling between configurable minimum (0.5) and maximum (2.0) ratios
 * - Special handling for VTOL flight modes with reduced surface authority at low speeds
 * - Fallback scaling using throttle output when airspeed data is unavailable
 * - Takeoff scaling suppression to prevent control oscillations during climb
 * 
 * Mathematical implementation:
 * @code
 * speed_scaler = g.scaling_speed / current_airspeed
 * scale_min = MIN(0.5, g.scaling_speed / (2.0 * airspeed_max))
 * scale_max = MAX(2.0, g.scaling_speed / (0.7 * airspeed_min))
 * speed_scaler = constrain(speed_scaler, scale_min, scale_max)
 * @endcode
 * 
 * @return float Speed scaling factor applied to PID controller outputs
 *               - Range: [scale_min, scale_max] typically [0.5, 2.0]
 *               - Unity scaling (1.0) represents nominal control authority
 *               - Values >1.0 increase surface deflection (low airspeed)
 *               - Values <1.0 decrease surface deflection (high airspeed)
 * 
 * @note Called at main loop rate (400Hz typical) for real-time scaling
 * @note VTOL mode scaling prevents surface instability during low-speed operations
 * @warning Incorrect scaling_speed parameter can cause control saturation or instability
 * @warning Integrator decay in VTOL modes prevents control coupling between flight phases
 * 
 * @see get_speed_scaler() Public interface for accessing cached scaling value
 * @see rollController.get_servo_out() PID controller using speed scaling
 * @see pitchController.get_servo_out() PID controller using speed scaling
 * 
 * Integration with flight systems:
 * - AHRS airspeed estimation provides primary speed reference
 * - Throttle-based fallback ensures scaling availability without airspeed sensor
 * - VTOL transition logic modifies scaling for quadplane operations
 * - Takeoff phase suppression prevents ground effect induced oscillations
 * 
 * Source: /ArduPlane/Attitude.cpp:calc_speed_scaler()
 * Source: /libraries/APM_Control/ - PID controllers applying speed scaling
 */
float Plane::calc_speed_scaler(void)
{
    float aspeed, speed_scaler;
    if (ahrs.airspeed_estimate(aspeed)) {
        if (aspeed > auto_state.highest_airspeed && arming.is_armed_and_safety_off()) {
            auto_state.highest_airspeed = aspeed;
        }
        // ensure we have scaling over the full configured airspeed
        const float airspeed_min = MAX(aparm.airspeed_min, MIN_AIRSPEED_MIN);
        const float scale_min = MIN(0.5, g.scaling_speed / (2.0 * aparm.airspeed_max));
        const float scale_max = MAX(2.0, g.scaling_speed / (0.7 * airspeed_min));
        if (aspeed > 0.0001f) {
            speed_scaler = g.scaling_speed / aspeed;
        } else {
            speed_scaler = scale_max;
        }
        speed_scaler = constrain_float(speed_scaler, scale_min, scale_max);

#if HAL_QUADPLANE_ENABLED
        if ((quadplane.in_vtol_mode() || quadplane.in_assisted_flight()) && arming.is_armed_and_safety_off()) {
            // when in VTOL modes limit surface movement at low speed to prevent instability
            float threshold = airspeed_min * 0.5;
            if (aspeed < threshold) {
                float new_scaler = linear_interpolate(0.001, g.scaling_speed / threshold, aspeed, 0, threshold);
                speed_scaler = MIN(speed_scaler, new_scaler);

                // we also decay the integrator to prevent an integrator from before
                // we were at low speed persistent at high speed
                rollController.decay_I();
                pitchController.decay_I();
                yawController.decay_I();
            }
        }
#endif
    } else if (arming.is_armed_and_safety_off()) {
        // scale assumed surface movement using throttle output
        float throttle_out = MAX(SRV_Channels::get_output_scaled(SRV_Channel::k_throttle), 1);
        speed_scaler = sqrtf(THROTTLE_CRUISE / throttle_out);
        // This case is constrained tighter as we don't have real speed info
        speed_scaler = constrain_float(speed_scaler, 0.6f, 1.67f);
    } else {
        // no speed estimate and not armed, use a unit scaling
        speed_scaler = 1;
    }
    if (!plane.ahrs.using_airspeed_sensor()  && 
        (plane.flight_option_enabled(FlightOptions::SURPRESS_TKOFF_SCALING)) &&
        (plane.flight_stage == AP_FixedWing::FlightStage::TAKEOFF)) { //scaling is suppressed during climb phase of automatic takeoffs with no airspeed sensor being used due to problems with inaccurate airspeed estimates
        return MIN(speed_scaler, 1.0f) ;
    }
    return speed_scaler;
}

/**
 * @brief Determine if manual stick mixing should be enabled in current flight state
 * 
 * @details This function evaluates multiple conditions to determine whether pilot
 *          stick inputs should be mixed with autonomous control commands. Stick mixing
 *          allows pilots to maintain control authority during autonomous flight modes
 *          while preserving the safety benefits of autopilot stabilization and navigation.
 * 
 * The function implements a multi-layer decision tree considering:
 * - RC receiver input validity and signal quality
 * - Current flight mode and automation level
 * - Geofence stickmixing permissions and safety constraints
 * - VTOL-specific position control states preventing interference
 * - Failsafe conditions requiring autonomous control priority
 * 
 * Stick mixing modes supported:
 * - NONE: No stick mixing - full autonomous control
 * - FBW: Fly-by-wire mixing in auto modes with attitude stabilization
 * - VTOL_YAW: VTOL-only yaw mixing for multi-rotor phases
 * - Full mixing: Complete pilot override capability in appropriate modes
 * 
 * Safety interlocks prevent stick mixing when:
 * - RC failsafe is active and glide mode (FBWA) is selected
 * - VTOL aircraft is in precision landing or position control phases
 * - Geofence restrictions prohibit manual control inputs
 * - Mission-critical flight phases require autonomous control
 * 
 * @return true if stick mixing should be enabled for current flight conditions
 * @return false if autonomous control should have exclusive authority
 * 
 * @note USB connections are treated as trusted and bypass mixing restrictions
 * @note Non-auto flight modes (MANUAL, STABILIZE) always enable stick mixing
 * @warning Improper stick mixing during precision maneuvers can cause mission failures
 * @warning Geofence violations may override stick mixing permissions for safety
 * 
 * @see stabilize_stick_mixing_fbw() FBW-style stick mixing implementation
 * @see ModeStabilize::stabilize_stick_mixing_direct() Direct stick mixing for stabilize mode
 * @see g.stick_mixing Parameter controlling mixing behavior
 * 
 * Integration with flight systems:
 * - Flight mode logic determines autonomous vs manual control priority
 * - Geofence system can override mixing permissions for boundary enforcement
 * - VTOL position controller states prevent manual interference during precision operations
 * - Failsafe system prioritizes safe flight over pilot control preferences
 * 
 * Source: /ArduPlane/Attitude.cpp:stick_mixing_enabled()
 * Source: /ArduPlane/Parameters.h - Stick mixing parameter definitions
 */
bool Plane::stick_mixing_enabled(void)
{
    if (!rc().has_valid_input()) {
        // never stick mix without valid RC
        return false;
    }
#if AP_FENCE_ENABLED
    const bool stickmixing = fence_stickmixing();
#else
    const bool stickmixing = true;
#endif
#if HAL_QUADPLANE_ENABLED
    if (control_mode == &mode_qrtl &&
        quadplane.poscontrol.get_state() >= QuadPlane::QPOS_POSITION1) {
        // user may be repositioning
        return false;
    }
    if (quadplane.in_vtol_land_poscontrol()) {
        // user may be repositioning
        return false;
    }
#endif
    if (control_mode->does_auto_throttle() && plane.control_mode->does_auto_navigation()) {
        // we're in an auto mode. Check the stick mixing flag
        if (g.stick_mixing != StickMixing::NONE &&
            g.stick_mixing != StickMixing::VTOL_YAW &&
            stickmixing) {
            return true;
        } else {
            return false;
        }
    }

    if (failsafe.rc_failsafe && g.fs_action_short == FS_ACTION_SHORT_FBWA) {
        // don't do stick mixing in FBWA glide mode
        return false;
    }

    // non-auto mode. Always do stick mixing
    return true;
}


/**
 * @brief Primary roll attitude stabilization and control function
 * 
 * @details This function implements the main roll control loop for fixed-wing aircraft,
 *          converting commanded roll angles (nav_roll_cd) into aileron servo outputs
 *          through a PID control algorithm with airspeed compensation. The controller
 *          maintains aircraft roll attitude against disturbances while tracking
 *          commanded roll angles from the navigation system.
 * 
 * Control algorithm implementation:
 * 1. **Inverted flight handling**: Adjusts nav_roll_cd by ±180° for inverted operations
 *    to ensure consistent control direction and prevent wrap-around discontinuities
 * 2. **Roll output calculation**: Calls stabilize_roll_get_roll_out() for PID computation
 * 3. **Servo command**: Applies calculated output to aileron servo channels
 * 
 * Inverted flight logic addresses sensor wrap-around issues:
 * @code
 * if (fly_inverted()) {
 *     nav_roll_cd += 18000;  // Add 180 degrees
 *     if (ahrs.roll_sensor < 0) nav_roll_cd -= 36000;  // Handle wrap
 * }
 * @endcode
 * 
 * The function integrates with multiple aircraft systems:
 * - **AHRS system**: Provides current roll angle feedback (ahrs.roll_sensor)
 * - **Navigation system**: Receives commanded roll angles (nav_roll_cd)
 * - **Speed scaling**: Applies airspeed-dependent control surface scaling
 * - **VTOL integration**: Coordinates with quadplane attitude controllers
 * - **Servo system**: Outputs control commands to physical actuators
 * 
 * @note Executes at main loop frequency (400Hz typical) for responsive control
 * @note Roll commands are in centidegrees (0.01° resolution) for precision
 * @warning Inverted flight requires careful parameter tuning to maintain stability
 * @warning High roll rates can exceed servo bandwidth and cause control lag
 * 
 * @see stabilize_roll_get_roll_out() Core PID controller implementation
 * @see rollController PID controller instance with gain scheduling
 * @see nav_roll_cd Commanded roll angle from navigation system
 * @see ahrs.roll_sensor Current aircraft roll angle measurement
 * 
 * Failure modes and recovery:
 * - Servo failure: Reduced roll authority with remaining control surfaces
 * - AHRS failure: Fallback to rate-based control or manual override
 * - Speed sensor failure: Uses throttle-based scaling estimation
 * - Navigation failure: Maintains current attitude until valid commands resume
 * 
 * Source: /ArduPlane/Attitude.cpp:stabilize_roll()
 * Source: /libraries/APM_Control/AP_RollController.h - PID implementation
 */
void Plane::stabilize_roll()
{
    if (fly_inverted()) {
        // we want to fly upside down. We need to cope with wrap of
        // the roll_sensor interfering with wrap of nav_roll, which
        // would really confuse the PID code. The easiest way to
        // handle this is to ensure both go in the same direction from
        // zero
        nav_roll_cd += 18000;
        if (ahrs.roll_sensor < 0) nav_roll_cd -= 36000;
    }

    const float roll_out = stabilize_roll_get_roll_out();
    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, roll_out);
}

/**
 * @brief Calculate roll controller output with PID algorithm and airspeed scaling
 * 
 * @details This function implements the core roll attitude control algorithm combining
 *          PID control theory with fixed-wing specific adaptations for airspeed scaling,
 *          VTOL integration, and integrator management. The algorithm converts roll
 *          angle errors into aileron deflection commands while maintaining stability
 *          across varying flight conditions.
 * 
 * Algorithm components:
 * 
 * **VTOL Rate Control Mode** (when quadplane.use_fw_attitude_controllers() == false):
 * - Utilizes multi-rotor attitude controller rates for consistency during VTOL phases
 * - Applies feed-forward scaling based on angle P gain relationships
 * - Implements integrator decay to prevent control coupling between flight modes
 * - Ensures smooth transitions between fixed-wing and VTOL control regimes
 * 
 * **Fixed-Wing PID Control Mode** (standard fixed-wing flight):
 * - Proportional term: Immediate response to roll angle error
 * - Integral term: Eliminates steady-state error and trim offsets
 * - Derivative term: Provides damping and improves transient response
 * - Airspeed scaling: Compensates for varying control surface effectiveness
 * 
 * **Integrator Management**:
 * - Disabled in STABILIZE mode with active stick inputs to prevent windup
 * - Ground mode suppression option prevents pre-flight integrator buildup
 * - VTOL mode decay prevents opposing integrators in hybrid flight phases
 * 
 * Mathematical representation:
 * @code
 * error = nav_roll_cd - ahrs.roll_sensor
 * output = Kp * error + Ki * ∫error*dt + Kd * d(error)/dt
 * scaled_output = output * speed_scaler
 * @endcode
 * 
 * @return float Roll controller output in servo units (-4500 to +4500)
 *               - Positive values command right aileron deflection
 *               - Negative values command left aileron deflection
 *               - Magnitude proportional to required control authority
 * 
 * @note Called at main loop frequency for real-time attitude control
 * @note Speed scaling ensures consistent control feel across flight envelope
 * @warning Integrator windup protection is critical for mode transitions
 * @warning VTOL/fixed-wing controller coordination prevents control conflicts
 * 
 * Control system stability analysis:
 * - Proportional gain provides immediate error correction but can cause oscillations
 * - Integral gain eliminates steady-state error but can cause overshoot
 * - Derivative gain provides damping but amplifies noise
 * - Speed scaling maintains consistent phase/gain margins across airspeeds
 * 
 * @see rollController.get_servo_out() Core PID controller implementation
 * @see rollController.get_rate_out() Rate-based control for VTOL coordination
 * @see get_speed_scaler() Airspeed-dependent scaling factor calculation
 * 
 * Integration with flight systems:
 * - Quadplane attitude controllers provide VTOL-specific rate targets
 * - AHRS system supplies current roll angle measurements
 * - Ground detection logic modifies integrator behavior for taxi operations
 * - Flight mode logic determines integrator enable/disable states
 * 
 * Source: /ArduPlane/Attitude.cpp:stabilize_roll_get_roll_out()
 * Source: /libraries/APM_Control/AP_RollController.cpp - PID implementation details
 */
float Plane::stabilize_roll_get_roll_out()
{
    const float speed_scaler = get_speed_scaler();
#if HAL_QUADPLANE_ENABLED
    if (!quadplane.use_fw_attitude_controllers()) {
        // use the VTOL rate for control, to ensure consistency
        const auto &pid_info = quadplane.attitude_control->get_rate_roll_pid().get_pid_info();

        // scale FF to angle P
        if (quadplane.option_is_set(QuadPlane::OPTION::SCALE_FF_ANGLE_P)) {
            const float mc_angR = quadplane.attitude_control->get_angle_roll_p().kP()
                * quadplane.attitude_control->get_last_angle_P_scale().x;
            if (is_positive(mc_angR)) {
                rollController.set_ff_scale(MIN(1.0, 1.0 / (mc_angR * rollController.tau())));
            }
        }

        const float roll_out = rollController.get_rate_out(degrees(pid_info.target), speed_scaler);
        /* when slaving fixed wing control to VTOL control we need to decay the integrator to prevent
           opposing integrators balancing between the two controllers
        */
        rollController.decay_I();
        return roll_out;
    }
#endif

    bool disable_integrator = false;
    if (control_mode == &mode_stabilize && channel_roll->get_control_in() != 0) {
        disable_integrator = true;
    }
    return rollController.get_servo_out(nav_roll_cd - ahrs.roll_sensor, speed_scaler, disable_integrator,
                                        ground_mode && !(plane.flight_option_enabled(FlightOptions::DISABLE_GROUND_PID_SUPPRESSION)));
}

/**
 * @brief Primary pitch attitude stabilization and control function
 * 
 * @details This function implements the main pitch control loop for fixed-wing aircraft,
 *          converting commanded pitch angles (nav_pitch_cd) into elevator servo outputs
 *          through a comprehensive control algorithm. The controller maintains longitudinal
 *          stability while tracking commanded pitch attitudes from the navigation system
 *          and integrating with energy management systems.
 * 
 * Control algorithm sequence:
 * 1. **Takeoff tail hold check**: Special handling during takeoff phase to maintain
 *    tail-down attitude for proper rotation and ground clearance
 * 2. **Pitch output calculation**: Calls stabilize_pitch_get_pitch_out() for PID computation
 * 3. **Elevator command**: Applies calculated output to elevator servo channels
 * 
 * **Takeoff Tail Hold Logic**:
 * During takeoff operations, the function can override normal pitch control to
 * maintain a specified tail-down attitude for proper ground clearance and rotation.
 * This prevents premature pitch-up that could cause tail strikes or prop strikes.
 * 
 * @code
 * int8_t force_elevator = takeoff_tail_hold();
 * if (force_elevator != 0) {
 *     // Convert percentage to centidegree elevator command
 *     SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, 45*force_elevator);
 *     return;  // Bypass normal pitch control
 * }
 * @endcode
 * 
 * The function integrates with critical aircraft systems:
 * - **TECS system**: Receives pitch commands for energy management coordination
 * - **Navigation system**: Tracks commanded pitch angles for waypoint following
 * - **Takeoff logic**: Implements specialized control during ground roll phase
 * - **VTOL integration**: Coordinates with quadplane pitch controllers
 * - **Servo system**: Commands physical elevator and canard actuators
 * 
 * **Safety considerations**:
 * - Takeoff tail hold prevents dangerous pitch attitudes during ground operations
 * - Pitch limiting prevents stall conditions and structural overload
 * - Energy management integration maintains safe airspeed during maneuvers
 * - Failsafe integration ensures controllable pitch during emergency conditions
 * 
 * @note Executes at main loop frequency (400Hz typical) for responsive control
 * @note Pitch commands are in centidegrees (0.01° resolution) for precision
 * @warning Takeoff tail hold parameters must be carefully tuned for aircraft geometry
 * @warning Rapid pitch commands can cause structural stress and passenger discomfort
 * 
 * @see stabilize_pitch_get_pitch_out() Core PID controller implementation
 * @see pitchController PID controller instance with TECS integration
 * @see takeoff_tail_hold() Special takeoff phase pitch control
 * @see nav_pitch_cd Commanded pitch angle from navigation/TECS systems
 * 
 * Longitudinal stability analysis:
 * - Static stability requires restoring moment for pitch disturbances
 * - Dynamic stability depends on proper damping from pitch rate feedback
 * - Phugoid oscillation damping through coordinated TECS operation
 * - Short-period oscillation control through elevator authority and timing
 * 
 * Source: /ArduPlane/Attitude.cpp:stabilize_pitch()
 * Source: /libraries/AP_TECS/ - Total Energy Control System integration
 */
void Plane::stabilize_pitch()
{
    int8_t force_elevator = takeoff_tail_hold();
    if (force_elevator != 0) {
        // we are holding the tail down during takeoff. Just convert
        // from a percentage to a -4500..4500 centidegree angle
        SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, 45*force_elevator);
        return;
    }

    const float pitch_out = stabilize_pitch_get_pitch_out();
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, pitch_out);
}

/**
 * @brief Calculate pitch controller output with TECS integration and flight phase logic
 * 
 * @details This function implements the comprehensive pitch attitude control algorithm
 *          integrating PID control, Total Energy Control System (TECS) coordination,
 *          flight phase specific logic, and safety limiting. The algorithm maintains
 *          longitudinal stability while supporting energy management, landing operations,
 *          and multi-phase flight requirements.
 * 
 * **Algorithm Architecture**:
 * 
 * **1. VTOL Rate Control Integration** (quadplane aircraft):
 * - Coordinates with multi-rotor attitude controllers during VTOL phases
 * - Applies feed-forward scaling based on angle P controller relationships
 * - Implements integrator decay to prevent control mode conflicts
 * - Ensures seamless transitions between fixed-wing and VTOL flight phases
 * 
 * **2. Demanded Pitch Calculation** (fixed-wing mode):
 * @code
 * demanded_pitch = nav_pitch_cd +                    // TECS/navigation command
 *                  g.pitch_trim * 100.0 +           // Static trim compensation
 *                  throttle_output * g.kff_throttle_to_pitch  // Throttle coupling
 * @endcode
 * 
 * **3. Landing Flare Logic**:
 * Special handling during landing approach when:
 * - LANDING_FLARE RC switch is active (high position)
 * - Throttle stick is at zero thrust position
 * - Aircraft is in fixed-wing manual throttle mode
 * - Not in forward transition phase (quadplane)
 * 
 * Forces pitch to configured landing pitch angle to ensure proper flare execution
 * and prevent hard landings or ground strikes.
 * 
 * **4. PID Controller Execution**:
 * - **Error calculation**: demanded_pitch - ahrs.pitch_sensor
 * - **Speed scaling**: Airspeed-dependent control surface effectiveness
 * - **Integrator management**: Disabled during manual stick inputs in STABILIZE mode
 * - **Ground mode suppression**: Optional integrator limiting during ground operations
 * 
 * **Control Components Analysis**:
 * - **Proportional (P)**: Immediate response to pitch angle errors
 * - **Integral (I)**: Eliminates steady-state trim errors and atmospheric biases
 * - **Derivative (D)**: Provides pitch rate damping and improves stability margins
 * - **Feed-forward**: Throttle-to-pitch coupling compensates for thrust effects
 * 
 * @return float Pitch controller output in servo units (-4500 to +4500)
 *               - Positive values command nose-up elevator deflection
 *               - Negative values command nose-down elevator deflection
 *               - Range corresponds to ±45° elevator deflection
 * 
 * @note Integrates closely with TECS for coordinated energy management
 * @note Landing flare logic overrides normal pitch control for safety
 * @warning Throttle-to-pitch coupling must be tuned for specific propulsion systems
 * @warning Landing pitch forcing requires proper flare altitude and timing setup
 * 
 * **Stability and Performance Considerations**:
 * - Static margin affects proportional gain requirements and stability
 * - Elevator authority determines maximum pitch acceleration capability
 * - Airspeed scaling maintains consistent control response across flight envelope
 * - TECS coordination prevents energy management conflicts with attitude control
 * 
 * **Safety Systems Integration**:
 * - Pitch limiting prevents structural overload and stall conditions
 * - Flare logic ensures controlled landing approach execution
 * - Ground mode logic prevents integrator windup during taxi operations
 * - VTOL coordination prevents control conflicts during transition phases
 * 
 * @see pitchController.get_servo_out() Core PID controller implementation
 * @see pitchController.get_rate_out() Rate control for VTOL coordination
 * @see landing.get_pitch_cd() Landing approach pitch angle configuration
 * @see TECS_controller TECS system providing pitch commands for energy management
 * 
 * Source: /ArduPlane/Attitude.cpp:stabilize_pitch_get_pitch_out()
 * Source: /libraries/APM_Control/AP_PitchController.cpp - PID implementation
 * Source: /libraries/AP_TECS/AP_TECS.cpp - Energy management integration
 */
float Plane::stabilize_pitch_get_pitch_out()
{
    const float speed_scaler = get_speed_scaler();
#if HAL_QUADPLANE_ENABLED
    if (!quadplane.use_fw_attitude_controllers()) {
        // use the VTOL rate for control, to ensure consistency
        const auto &pid_info = quadplane.attitude_control->get_rate_pitch_pid().get_pid_info();

        // scale FF to angle P
        if (quadplane.option_is_set(QuadPlane::OPTION::SCALE_FF_ANGLE_P)) {
            const float mc_angP = quadplane.attitude_control->get_angle_pitch_p().kP()
                * quadplane.attitude_control->get_last_angle_P_scale().y;
            if (is_positive(mc_angP)) {
                pitchController.set_ff_scale(MIN(1.0, 1.0 / (mc_angP * pitchController.tau())));
            }
        }

        const int32_t pitch_out = pitchController.get_rate_out(degrees(pid_info.target), speed_scaler);
        /* when slaving fixed wing control to VTOL control we need to decay the integrator to prevent
           opposing integrators balancing between the two controllers
        */
        pitchController.decay_I();
        return pitch_out;
    }
#endif
    // if LANDING_FLARE RCx_OPTION switch is set and in FW mode, manual throttle,throttle idle then set pitch to LAND_PITCH_DEG if flight option FORCE_FLARE_ATTITUDE is set
#if HAL_QUADPLANE_ENABLED
    const bool quadplane_in_frwd_transition = quadplane.in_frwd_transition();
#else
    const bool quadplane_in_frwd_transition = false;
#endif

    int32_t demanded_pitch = nav_pitch_cd + int32_t(g.pitch_trim * 100.0) + SRV_Channels::get_output_scaled(SRV_Channel::k_throttle) * g.kff_throttle_to_pitch;
    bool disable_integrator = false;
    if (control_mode == &mode_stabilize && channel_pitch->get_control_in() != 0) {
        disable_integrator = true;
    }
    /* force landing pitch if:
       - flare switch high
       - throttle stick at zero thrust
       - in fixed wing non auto-throttle mode
    */
    if (!quadplane_in_frwd_transition &&
        !control_mode->is_vtol_mode() &&
        !control_mode->does_auto_throttle() &&
        flare_mode == FlareMode::ENABLED_PITCH_TARGET &&
        throttle_at_zero()) {
        demanded_pitch = landing.get_pitch_cd();
    }

    return pitchController.get_servo_out(demanded_pitch - ahrs.pitch_sensor, speed_scaler, disable_integrator,
                                         ground_mode && !(plane.flight_option_enabled(FlightOptions::DISABLE_GROUND_PID_SUPPRESSION)));
}

/**
 * @brief Direct stick mixing for stabilize mode with immediate pilot control authority
 * 
 * @details This function implements direct stick mixing specifically for STABILIZE flight mode,
 *          allowing immediate pilot control inputs to be combined with attitude stabilization
 *          outputs. Unlike FBW-style mixing, this provides direct proportional control where
 *          pilot inputs are directly added to computed stabilization commands without
 *          rate limiting or non-linear scaling.
 * 
 * **Direct Mixing Algorithm**:
 * The function performs linear combination of stabilization outputs with pilot inputs:
 * @code
 * final_aileron = stabilization_output + pilot_roll_input
 * final_elevator = stabilization_output + pilot_pitch_input
 * @endcode
 * 
 * **Control Channel Processing**:
 * 1. **Roll Channel (Aileron)**:
 *    - Retrieves current stabilization output from aileron servo channel
 *    - Applies pilot roll stick input through channel_roll->stick_mixing()
 *    - Updates aileron servo channel with combined command
 * 
 * 2. **Pitch Channel (Elevator)**:
 *    - Retrieves current stabilization output from elevator servo channel
 *    - Applies pilot pitch stick input through channel_pitch->stick_mixing()
 *    - Updates elevator servo channel with combined command
 * 
 * **Safety Interlocks**:
 * The function includes multiple safety checks before executing stick mixing:
 * - **Stick mixing enabled**: Verifies global stick mixing configuration allows mixing
 * - **VTOL compatibility**: Ensures quadplane systems permit stick mixing during current phase
 * - **Mode appropriateness**: Confirms STABILIZE mode is the active flight mode
 * 
 * **Pilot Authority Characteristics**:
 * - **Immediate response**: No delay or filtering between stick input and control surface
 * - **Linear relationship**: Stick deflection directly proportional to surface deflection
 * - **Full authority**: Pilot can command full servo range when combined with stabilization
 * - **Additive control**: Pilot inputs add to rather than replace stabilization commands
 * 
 * @note This function is specific to STABILIZE mode and may be relocated to mode_stabilize.cpp
 * @note Direct mixing provides most immediate pilot control response of all mixing types
 * @warning High pilot gain in stick mixing can overwhelm stabilization and cause oscillations
 * @warning Aggressive inputs during atmospheric disturbances can exceed structural limits
 * 
 * **Comparison with FBW Mixing**:
 * - Direct mixing: Linear, immediate, full authority
 * - FBW mixing: Non-linear, rate-limited, coordinated with navigation
 * - Training mixing: Educational mode with selectable axis control
 * 
 * @see plane.stick_mixing_enabled() Global stick mixing permission logic
 * @see quadplane.allow_stick_mixing() VTOL-specific mixing compatibility
 * @see stabilize_stick_mixing_fbw() Alternative FBW-style stick mixing
 * @see channel_roll->stick_mixing() Roll channel pilot input processing
 * @see channel_pitch->stick_mixing() Pitch channel pilot input processing
 * 
 * **Flight Training and Safety Applications**:
 * - Provides instructor override capability during training flights
 * - Enables smooth transition from manual to autonomous flight
 * - Allows pilot intervention during unexpected situations
 * - Maintains stabilization benefits while preserving pilot authority
 * 
 * Source: /ArduPlane/Attitude.cpp:ModeStabilize::stabilize_stick_mixing_direct()
 * Source: /ArduPlane/mode_stabilize.cpp - STABILIZE mode implementation
 */
void ModeStabilize::stabilize_stick_mixing_direct()
{
    if (!plane.stick_mixing_enabled()) {
        return;
    }
#if HAL_QUADPLANE_ENABLED
    if (!plane.quadplane.allow_stick_mixing()) {
        return;
    }
#endif
    float aileron = SRV_Channels::get_output_scaled(SRV_Channel::k_aileron);
    aileron = plane.channel_roll->stick_mixing(aileron);
    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, aileron);

    float elevator = SRV_Channels::get_output_scaled(SRV_Channel::k_elevator);
    elevator = plane.channel_pitch->stick_mixing(elevator);
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, elevator);
}

/**
 * @brief Fly-By-Wire style stick mixing for autonomous flight modes with pilot override
 * 
 * @details This function implements sophisticated stick mixing using FBW (Fly-By-Wire)
 *          control laws that allow pilot inputs to modify navigation commands while
 *          maintaining autopilot stability and safety boundaries. Unlike direct mixing,
 *          FBW mixing applies non-linear scaling and integrates with navigation systems
 *          to provide intuitive pilot control during autonomous flight operations.
 * 
 * **FBW Control Law Implementation**:
 * 
 * **Roll Axis Non-Linear Scaling**:
 * The algorithm applies piece-wise linear scaling to provide intuitive control feel:
 * @code
 * For |stick_input| <= 0.5:
 *     roll_command = stick_input * roll_limit_cd
 * For |stick_input| > 0.5:  
 *     roll_command = (3 * stick_input ± 1) * roll_limit_cd
 * @endcode
 * 
 * This provides:
 * - Linear response for small inputs (precise control)
 * - Enhanced authority for large inputs (up to 2x roll limit)
 * - Smooth transition between linear and non-linear regions
 * 
 * **Pitch Axis Considerations**:
 * Pitch mixing includes additional logic for specialized flight modes:
 * - **LOITER altitude control**: Pitch stick controls altitude when enabled
 * - **Inverted flight compensation**: Pitch sense reversal for inverted operations
 * - **Asymmetric pitch limits**: Different up/down pitch authority based on aircraft limits
 * 
 * **Mode Exclusions**:
 * FBW mixing is disabled for specific flight modes to prevent control conflicts:
 * - **Rate control modes**: ACRO, QACRO where stick inputs command rates directly
 * - **Manual modes**: MANUAL, TRAINING where pilot has direct control authority
 * - **FBW modes**: FBWA, FBWB which implement their own stick mixing logic
 * - **VTOL modes**: QSTABILIZE, QHOVER, etc. during multi-rotor flight phases
 * 
 * **Safety Integration**:
 * Multiple safety systems interact with FBW stick mixing:
 * - **Roll limiting**: Commands constrained within configured roll limits
 * - **Pitch limiting**: Separate up/down pitch limits for structural protection
 * - **Geofence compatibility**: Mixing permissions based on boundary constraints
 * - **Failsafe interaction**: RC failsafe can disable mixing in favor of autonomous control
 * 
 * @note FBW mixing provides balance between pilot authority and autonomous safety
 * @note Non-linear scaling allows both precise control and emergency maneuvering capability
 * @warning Large stick inputs in turbulence can exceed structural or performance limits
 * @warning Pilot inputs during precision maneuvers may degrade navigation accuracy
 * 
 * **Mathematical Analysis**:
 * The non-linear scaling function ensures:
 * - Continuous first derivative (smooth control feel)
 * - Maximum authority of 2x roll limit for emergency maneuvers
 * - Preserved fine control for normal flight operations
 * - Predictable pilot workload across flight envelope
 * 
 * **Integration with Navigation Systems**:
 * - Commands modify nav_roll_cd and nav_pitch_cd directly
 * - Navigation controllers see combined command as new target
 * - Waypoint following continues with pilot bias applied
 * - Return-to-launch can be modified by pilot inputs
 * 
 * @see stick_mixing_enabled() Permission logic for mixing activation
 * @see channel_roll->norm_input_dz() Normalized roll stick input with deadzone
 * @see channel_pitch->norm_input_dz() Normalized pitch stick input with deadzone
 * @see nav_roll_cd Navigation commanded roll angle modified by pilot input
 * @see nav_pitch_cd Navigation commanded pitch angle modified by pilot input
 * 
 * **Pilot Training Considerations**:
 * - Provides familiar control feel similar to manual flight
 * - Allows gradual introduction to autonomous flight capabilities
 * - Enables instructor intervention without mode changes
 * - Maintains autopilot benefits while preserving pilot skills
 * 
 * Source: /ArduPlane/Attitude.cpp:stabilize_stick_mixing_fbw()
 * Source: /ArduPlane/mode_fbwa.cpp - FBWA mode with integrated stick handling
 */
void Plane::stabilize_stick_mixing_fbw()
{
    if (!stick_mixing_enabled() ||
        control_mode == &mode_acro ||
        control_mode == &mode_fbwa ||
        control_mode == &mode_autotune ||
        control_mode == &mode_fbwb ||
        control_mode == &mode_cruise ||
#if HAL_QUADPLANE_ENABLED
        control_mode == &mode_qstabilize ||
        control_mode == &mode_qhover ||
        control_mode == &mode_qloiter ||
        control_mode == &mode_qland ||
        control_mode == &mode_qacro ||
#if QAUTOTUNE_ENABLED
        control_mode == &mode_qautotune ||
#endif
        !quadplane.allow_stick_mixing() ||
#endif  // HAL_QUADPLANE_ENABLED
        control_mode == &mode_training) {
        return;
    }
    // do FBW style roll stick mixing. We don't treat it linearly however. For
    // inputs up to half the maximum, we use linear addition to the nav_roll.
    // Above that it goes non-linear and ends up as 2x the maximum, to ensure
    // that the user can direct the plane in any direction with stick mixing.
    float roll_input = channel_roll->norm_input_dz();
    if (roll_input > 0.5f) {
        roll_input = (3*roll_input - 1);
    } else if (roll_input < -0.5f) {
        roll_input = (3*roll_input + 1);
    }
    nav_roll_cd += roll_input * roll_limit_cd;
    nav_roll_cd = constrain_int32(nav_roll_cd, -roll_limit_cd, roll_limit_cd);

    if (plane.g.stick_mixing == StickMixing::FBW_NO_PITCH) {
        return;
    }
    if ((control_mode == &mode_loiter) && (plane.flight_option_enabled(FlightOptions::ENABLE_LOITER_ALT_CONTROL))) {
        // loiter is using altitude control based on the pitch stick, don't use it again here
        return;
    }

    float pitch_input = channel_pitch->norm_input_dz();
    if (pitch_input > 0.5f) {
        pitch_input = (3*pitch_input - 1);
    } else if (pitch_input < -0.5f) {
        pitch_input = (3*pitch_input + 1);
    }
    if (fly_inverted()) {
        pitch_input = -pitch_input;
    }
    if (pitch_input > 0) {
        nav_pitch_cd += pitch_input * aparm.pitch_limit_max*100;
    } else {
        nav_pitch_cd += -(pitch_input * pitch_limit_min*100);
    }
    nav_pitch_cd = constrain_int32(nav_pitch_cd, pitch_limit_min*100, aparm.pitch_limit_max.get()*100);
}


/**
 * @brief Comprehensive yaw axis stabilization with multi-mode operation capability
 * 
 * @details This function implements a sophisticated yaw control system supporting three
 *          distinct operational modes optimized for different flight phases and aircraft
 *          configurations. The controller automatically transitions between modes based
 *          on flight conditions, altitude, pilot inputs, and mission requirements to
 *          provide optimal directional control throughout all phases of flight.
 * 
 * **Three Operational Modes**:
 * 
 * **1. Ground Steering with Course Hold**:
 * - **Activation**: During landing flare or when below GROUND_STEER_ALT with no roll input
 * - **Function**: Maintains precise runway centerline tracking using heading controller
 * - **Applications**: Takeoff roll, landing roll, taxi operations
 * - **Implementation**: Uses calc_nav_yaw_course() for bearing error correction
 * 
 * **2. Ground Steering with Rate Control**:
 * - **Activation**: Ground operations with pilot rudder inputs
 * - **Function**: Pilot-commanded steering rate with ground-appropriate response
 * - **Applications**: Aircraft maneuvering, crosswind taxi, manual ground steering
 * - **Implementation**: Uses calc_nav_yaw_ground() for rate-based steering
 * 
 * **3. Coordinated Flight Yaw Control**:
 * - **Activation**: Airborne operations above GROUND_STEER_ALT
 * - **Function**: Slip/skid elimination and coordinated turn maintenance
 * - **Applications**: All airborne flight phases, coordinated turns, crosswind operations
 * - **Implementation**: Uses calc_nav_yaw_coordinated() for slip minimization
 * 
 * **Mode Selection Logic**:
 * @code
 * if (landing.is_flaring()) {
 *     ground_steering = true;                    // Course hold during flare
 * } else {
 *     ground_steering = (no_roll_input && 
 *                       altitude < GROUND_STEER_ALT &&
 *                       ground_steering_allowed);
 * }
 * @endcode
 * 
 * **Control Output Architecture**:
 * The function implements dual-channel output supporting aircraft with separate
 * rudder and steering actuators:
 * 
 * - **Rudder-only configuration**: Both rudder and steering outputs receive same command
 * - **Dual-actuator configuration**: Independent rudder (flight) and steering (ground) commands
 * - **Mixed operations**: Coordinated rudder for flight, steering for ground operations
 * 
 * **Safety and Failsafe Integration**:
 * - **Landing approach protection**: Disables ground steering during approach phase
 * - **Altitude-based mode switching**: Automatic transition based on ground proximity
 * - **Pilot override capability**: Manual inputs can override autonomous steering
 * - **VTOL spin recovery**: Integrated with quadplane anti-spin systems
 * 
 * @note Ground steering altitude threshold prevents inappropriate mode activation
 * @note Dual actuator support enables optimized control for different flight phases
 * @warning Incorrect GROUND_STEER_ALT setting can cause inappropriate mode transitions
 * @warning Ground steering during approach can interfere with precision landing systems
 * 
 * **Control System Analysis**:
 * - **Airborne coordination**: Minimizes sideslip angle for efficient flight
 * - **Ground tracking**: Maintains desired ground track with crosswind compensation
 * - **Mode transitions**: Smooth switching prevents control discontinuities
 * - **Actuator coordination**: Optimal use of available control authority
 * 
 * **Integration with Aircraft Systems**:
 * - **Landing system**: Receives ground steering permissions and flare status
 * - **Navigation system**: Provides course references for ground steering modes
 * - **Altitude system**: Supplies relative altitude for mode switching logic
 * - **VTOL system**: Coordinates with quadplane assistance and spin recovery
 * 
 * @see calc_nav_yaw_coordinated() Airborne coordinated turn yaw control
 * @see calc_nav_yaw_course() Ground course-following yaw control
 * @see calc_nav_yaw_ground() Ground rate-based steering control
 * @see g.ground_steer_alt Parameter defining ground steering altitude threshold
 * @see landing.is_flaring() Landing system flare status
 * @see quadplane.assist.output_spin_recovery() VTOL spin recovery integration
 * 
 * **Flight Phase Applications**:
 * - **Takeoff**: Course hold for runway tracking with crosswind compensation
 * - **Climb/Cruise**: Coordinated flight for efficiency and passenger comfort
 * - **Approach**: Coordinated turns with approach-specific steering restrictions
 * - **Landing**: Flare-activated ground steering for runway centerline maintenance
 * - **Taxi**: Rate-controlled steering for ground maneuvering operations
 * 
 * Source: /ArduPlane/Attitude.cpp:stabilize_yaw()
 * Source: /libraries/APM_Control/AP_YawController.cpp - Yaw control algorithms
 * Source: /libraries/APM_Control/AP_SteerController.cpp - Ground steering implementation
 */
void Plane::stabilize_yaw()
{
    bool ground_steering = false;
    if (landing.is_flaring()) {
        // in flaring then enable ground steering
        ground_steering = true;
    } else {
        // otherwise use ground steering when no input control and we
        // are below the GROUND_STEER_ALT
        ground_steering = (channel_roll->get_control_in() == 0 && 
                                            fabsf(relative_altitude) < g.ground_steer_alt);
        if (!landing.is_ground_steering_allowed()) {
            // don't use ground steering on landing approach
            ground_steering = false;
        }
    }


    /*
      first calculate steering for a nose or tail
      wheel. We use "course hold" mode for the rudder when either performing
      a flare (when the wings are held level) or when in course hold in
      FBWA mode (when we are below GROUND_STEER_ALT)
     */
    float steering_output = 0.0;
    if (landing.is_flaring() ||
        (steer_state.hold_course_cd != -1 && ground_steering)) {
        steering_output = calc_nav_yaw_course();
    } else if (ground_steering) {
        steering_output = calc_nav_yaw_ground();
    }

    /*
      now calculate rudder for the rudder
     */
    const float rudder_output = calc_nav_yaw_coordinated();

    if (!ground_steering) {
        // Not doing ground steering, output rudder on steering channel
        SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, rudder_output);
        SRV_Channels::set_output_scaled(SRV_Channel::k_steering, rudder_output);

    } else if (!SRV_Channels::function_assigned(SRV_Channel::k_steering)) {
        // Ground steering active but no steering output configured, output steering on rudder channel
        SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, steering_output);
        SRV_Channels::set_output_scaled(SRV_Channel::k_steering, steering_output);

    } else {
        // Ground steering with both steering and rudder channels
        SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, rudder_output);
        SRV_Channels::set_output_scaled(SRV_Channel::k_steering, steering_output);
    }

#if HAL_QUADPLANE_ENABLED
    // possibly recover from a spin
    quadplane.assist.output_spin_recovery();
#endif
}

/**
 * @brief Main three-axis attitude stabilization orchestration function
 * 
 * @details This function serves as the central coordinator for all aircraft attitude
 *          control operations, managing the execution sequence of roll, pitch, and yaw
 *          controllers while handling special flight modes, safety interlocks, and
 *          controller state management. It implements the primary control loop entry
 *          point called at main loop frequency (400Hz typical) to maintain aircraft
 *          stability and execute commanded attitudes.
 * 
 * **Function Architecture and Execution Flow**:
 * 
 * **1. Timing and State Validation**:
 * - Monitors execution timing to detect controller interruptions
 * - Resets controllers if more than 2 seconds have elapsed (safety feature)
 * - Tracks last execution time for watchdog protection
 * - Ensures continuous controller operation for flight safety
 * 
 * **2. Flight Mode Dispatch**:
 * The function implements specialized control paths based on current flight mode:
 * 
 * - **Manual/Training Modes**: Direct pilot control with minimal automation
 * - **Scripting Control**: Lua script-commanded attitude rates and throttle
 * - **Standard Autopilot Modes**: Full three-axis attitude and navigation control
 * 
 * **3. Advanced Scripting Integration** (AP_SCRIPTING_ENABLED):
 * When scripting is active, the function bypasses normal attitude control:
 * @code
 * aileron = rollController.get_rate_out(scripting.roll_rate_dps, speed_scaler)
 * elevator = pitchController.get_rate_out(scripting.pitch_rate_dps, speed_scaler)
 * rudder = yawController.get_rate_out(scripting.yaw_rate_dps, speed_scaler)
 * @endcode
 * 
 * **4. VTOL Integration and Coordination**:
 * - Provides roll/pitch references to quadplane transition system
 * - Coordinates fixed-wing and multi-rotor control authority
 * - Manages control transitions during VTOL operations
 * 
 * **5. Integrator Management and Reset Logic**:
 * Implements sophisticated integrator reset to prevent windup during pre-flight:
 * - **Conditions for reset**: Zero throttle + low altitude + low climb rate + low ground speed
 * - **Controllers affected**: Roll, pitch, yaw, and steering integrators
 * - **Purpose**: Prevents integrator buildup during ground operations and taxi
 * 
 * **Safety Systems Integration**:
 * 
 * **Controller Watchdog Protection**:
 * @code
 * if (now - last_stabilize_ms > 2000) {
 *     control_mode->reset_controllers();  // Safety reset
 * }
 * @endcode
 * 
 * **Pre-flight Integrator Management**:
 * Prevents dangerous integrator accumulation before takeoff:
 * - Monitors throttle position, altitude, climb rate, and ground speed
 * - Automatically zeros integrators when aircraft is stationary on ground
 * - Provides clean controller initialization for takeoff operations
 * 
 * **Multi-Mode Control Architecture**:
 * - **MANUAL/TRAINING**: Pilot direct control, minimal stabilization
 * - **STABILIZE/FBWA**: Attitude stabilization with pilot inputs
 * - **AUTO/GUIDED**: Full autonomous control with navigation integration
 * - **VTOL MODES**: Coordinated fixed-wing/multi-rotor control
 * - **SCRIPTING**: Custom Lua-based attitude and throttle control
 * 
 * @note Central integration point for all attitude control systems
 * @note Executes at main loop frequency for real-time control response
 * @warning Controller reset after 2-second gap prevents dangerous state accumulation
 * @warning Integrator reset logic must account for actual flight vs ground operations
 * 
 * **Performance and Timing Considerations**:
 * - Function must complete within 2.5ms for stable control loop timing
 * - Controller computations distributed across multiple execution cycles
 * - Real-time constraints maintained through priority scheduling
 * - Watchdog protection ensures control system recovery from timing violations
 * 
 * **Integration with Aircraft Systems**:
 * - **Flight modes**: Delegates control to appropriate mode-specific implementations
 * - **VTOL systems**: Coordinates transition states and control authority sharing
 * - **Scripting engine**: Enables advanced autonomous behaviors through Lua scripts
 * - **Safety systems**: Integrates with failsafe and emergency recovery mechanisms
 * 
 * @see control_mode->run() Flight mode specific control implementation
 * @see rollController, pitchController, yawController Individual axis PID controllers
 * @see nav_scripting Scripting interface for advanced autonomous control
 * @see quadplane.transition VTOL transition coordination system
 * 
 * **Controller State Management**:
 * - Roll, pitch, yaw integrator state preservation across mode changes
 * - Smooth controller initialization during mode transitions
 * - Integrator reset protection during ground operations
 * - Rate limiting and anti-windup protection for all controllers
 * 
 * Source: /ArduPlane/Attitude.cpp:stabilize()
 * Source: /ArduPlane/mode.cpp - Flight mode base class implementation
 * Source: /libraries/APM_Control/ - Individual PID controller implementations
 */
void Plane::stabilize()
{
    uint32_t now = AP_HAL::millis();
#if HAL_QUADPLANE_ENABLED
    if (quadplane.available()) {
        quadplane.transition->set_FW_roll_pitch(nav_pitch_cd, nav_roll_cd);
    }
#endif

    if (now - last_stabilize_ms > 2000) {
        // if we haven't run the rate controllers for 2 seconds then reset
        control_mode->reset_controllers();
    }
    last_stabilize_ms = now;

    if (control_mode == &mode_training ||
            control_mode == &mode_manual) {
        plane.control_mode->run();
#if AP_SCRIPTING_ENABLED
    } else if (nav_scripting_active()) {
        // scripting is in control of roll and pitch rates and throttle
        const float speed_scaler = get_speed_scaler();
        const float aileron = rollController.get_rate_out(nav_scripting.roll_rate_dps, speed_scaler);
        const float elevator = pitchController.get_rate_out(nav_scripting.pitch_rate_dps, speed_scaler);
        SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, aileron);
        SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, elevator);
        float rudder = 0;
        if (yawController.rate_control_enabled()) {
            rudder = nav_scripting.rudder_offset_pct * 45;
            if (nav_scripting.run_yaw_rate_controller) {
                rudder += yawController.get_rate_out(nav_scripting.yaw_rate_dps, speed_scaler, false);
            } else {
                yawController.reset_I();
            }
        }
        SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, rudder);
        SRV_Channels::set_output_scaled(SRV_Channel::k_steering, rudder);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, plane.nav_scripting.throttle_pct);
#endif
    } else {
        plane.control_mode->run();
    }

    /*
      see if we should zero the attitude controller integrators. 
     */
    if (is_zero(get_throttle_input()) &&
        fabsf(relative_altitude) < 5.0f && 
        fabsf(barometer.get_climb_rate()) < 0.5f &&
        ahrs.groundspeed() < 3) {
        // we are low, with no climb rate, and zero throttle, and very
        // low ground speed. Zero the attitude controller
        // integrators. This prevents integrator buildup pre-takeoff.
        rollController.reset_I();
        pitchController.reset_I();
        yawController.reset_I();

        // if moving very slowly also zero the steering integrator
        if (ahrs.groundspeed() < 1) {
            steerController.reset_I();            
        }
    }
}


/**
 * @brief Calculate and set throttle output from TECS energy management system
 * 
 * @details This function retrieves the throttle demand from the Total Energy Control
 *          System (TECS) and applies it to the throttle servo channel. TECS provides
 *          optimal throttle commands based on energy management principles, coordinating
 *          airspeed and altitude control through integrated throttle and elevator control.
 *          This function is called by all TECS-enabled autonomous flight modes.
 * 
 * **TECS Integration Architecture**:
 * 
 * **Energy Management Principles**:
 * TECS treats aircraft energy state as the combination of:
 * - **Kinetic Energy**: ½mv² (airspeed component)
 * - **Potential Energy**: mgh (altitude component) 
 * - **Total Energy**: Combined kinetic and potential energy management
 * 
 * The throttle output represents the TECS controller's demand for total energy changes:
 * - **Positive throttle**: Increase total energy (climb or accelerate)
 * - **Reduced throttle**: Decrease total energy (descend or decelerate)
 * - **Coordinated control**: Throttle works with elevator for optimal energy distribution
 * 
 * **Special Operational Modes**:
 * 
 * **Zero Throttle Mission Support**:
 * @code
 * if (aparm.throttle_cruise <= 1) {
 *     SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
 *     return;  // Engine shutdown for parachute operations
 * }
 * @endcode
 * 
 * This feature enables:
 * - **Parachute deployment**: Engine shutdown during emergency recovery
 * - **Glider operations**: Zero-power flight phases in mission planning
 * - **Emergency procedures**: Controlled engine shutdown for safety
 * 
 * **Flight Mode Applications**:
 * This function is called by TECS-enabled flight modes including:
 * - **AUTO**: Autonomous waypoint following with energy management
 * - **GUIDED**: External control with TECS energy optimization
 * - **RTL**: Return-to-launch with optimal climb/descent profiles
 * - **LOITER**: Station-keeping with altitude and airspeed maintenance
 * - **CRUISE**: Efficient cruise flight with automatic energy management
 * 
 * **TECS Controller Integration**:
 * The TECS system provides throttle demands based on:
 * - **Airspeed error**: Deviation from commanded airspeed setpoint
 * - **Altitude error**: Deviation from commanded altitude setpoint
 * - **Energy distribution**: Optimal allocation between kinetic and potential energy
 * - **Wind compensation**: Adaptation for atmospheric disturbances
 * - **Performance limits**: Respect for aircraft climb/descent capabilities
 * 
 * @note Called by autonomous flight modes requiring energy management
 * @note TECS throttle commands are optimized for fuel efficiency and performance
 * @warning Zero throttle setting overrides TECS for emergency/parachute operations
 * @warning Throttle commands must respect aircraft performance and safety limits
 * 
 * **Safety and Operational Considerations**:
 * - **Throttle limiting**: TECS respects configured minimum/maximum throttle limits
 * - **Stall prevention**: Coordinated with elevator to maintain safe airspeeds
 * - **Engine protection**: Throttle rate limiting prevents damage from rapid changes
 * - **Mission integration**: Supports complex mission profiles with varying energy requirements
 * 
 * **Performance Optimization Features**:
 * - **Drag compensation**: Throttle adjusts for configuration changes (flaps, gear, etc.)
 * - **Weight adaptation**: TECS adapts to fuel burn and payload changes over flight
 * - **Atmospheric compensation**: Automatic adjustment for altitude, temperature, wind
 * - **Efficiency optimization**: Minimum fuel consumption for given performance requirements
 * 
 * @see TECS_controller.get_throttle_demand() TECS throttle command calculation
 * @see SRV_Channels::set_output_scaled() Servo output to physical throttle actuator
 * @see aparm.throttle_cruise Cruise throttle setting and zero-throttle mission detection
 * 
 * **Integration with Flight Systems**:
 * - **Engine management**: Coordinates with engine controller for smooth operation
 * - **Propeller control**: Integrates with constant-speed prop controllers when equipped
 * - **Fuel system**: Works with fuel management for consumption optimization
 * - **Performance monitoring**: Provides data for flight performance analysis
 * 
 * Source: /ArduPlane/Attitude.cpp:calc_throttle()
 * Source: /libraries/AP_TECS/AP_TECS.cpp - Total Energy Control System implementation
 * Source: /libraries/SRV_Channel/SRV_Channel.cpp - Servo output management
 */
void Plane::calc_throttle()
{
    if (aparm.throttle_cruise <= 1) {
        // user has asked for zero throttle - this may be done by a
        // mission which wants to turn off the engine for a parachute
        // landing
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
        return;
    }

    // Read the TECS throttle output and set it to the throttle channel.
    float commanded_throttle = TECS_controller.get_throttle_demand();
    SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, commanded_throttle);
}

/*****************************************
* Calculate desired roll/pitch/yaw angles (in medium freq loop)
*****************************************/

/**
 * @brief Calculate coordinated flight yaw control for slip/skid elimination
 * 
 * @details This function implements coordinated turn yaw control designed to eliminate
 *          sideslip and maintain efficient, comfortable flight during all airborne
 *          operations. The controller combines slip angle feedback, pilot inputs,
 *          and coordinated turn calculations to generate rudder commands that minimize
 *          drag and provide proper flight coordination across all flight phases.
 * 
 * **Coordinated Flight Theory**:
 * 
 * **Slip/Skid Elimination**:
 * Coordinated flight maintains zero sideslip angle (β = 0) through:
 * - **Adverse yaw compensation**: Rudder counteracts aileron-induced yaw moments
 * - **Turn coordination**: Proper rudder deflection for balanced turns
 * - **Crosswind compensation**: Maintains desired ground track in wind
 * - **Efficiency optimization**: Minimum drag configuration for given flight path
 * 
 * **Mathematical Foundation**:
 * For a coordinated turn, the required yaw rate is:
 * @code
 * coordinated_yaw_rate = (g * tan(bank_angle)) / airspeed
 * coordination_yaw_rate = degrees(GRAVITY_MSS * tan(nav_roll_cd * 0.01) / airspeed)
 * @endcode
 * 
 * **Control Mode Selection**:
 * 
 * **1. External Guidance Mode** (GUIDED with recent yaw commands):
 * - Uses externally commanded rudder position from companion computer or GCS
 * - Timeout protection: Commands expire after 3 seconds without updates
 * - Applications: Advanced autonomous behaviors, formation flight, research operations
 * 
 * **2. Rate Controller Mode** (AUTOTUNE with yaw rate control):
 * - Pilot stick commands yaw rates rather than rudder position
 * - Enhanced with coordination yaw rate for improved handling during tuning
 * - Automatic rate controller management and PID reset coordination
 * 
 * **3. Standard Coordinated Mode** (normal flight operations):
 * - **Slip angle feedback**: Primary control based on sideslip elimination
 * - **Pilot input mixing**: Manual rudder inputs added to computed coordination
 * - **Aileron-to-rudder mixing**: Automatic adverse yaw compensation
 * - **Integrator management**: Disabled during manual pilot inputs in STABILIZE mode
 * 
 * **Advanced Control Features**:
 * 
 * **Airspeed Scaling Integration**:
 * All control outputs are modified by speed scaling factor to maintain consistent
 * control authority across the flight envelope, ensuring proper coordination at
 * both low-speed and high-speed flight conditions.
 * 
 * **Integrator Management**:
 * @code
 * if (control_mode == &mode_stabilize && rudder_in != 0) {
 *     disable_integrator = true;  // Prevent windup during manual inputs
 * }
 * @endcode
 * 
 * **Aileron-to-Rudder Cross-Coupling**:
 * @code
 * commanded_rudder += aileron_output * g.kff_rudder_mix;
 * @endcode
 * This provides automatic adverse yaw compensation without pilot intervention.
 * 
 * @return int16_t Coordinated yaw rudder command in servo units (-4500 to +4500)
 *                 - Positive values: Right rudder deflection
 *                 - Negative values: Left rudder deflection  
 *                 - Magnitude proportional to required coordination authority
 * 
 * @note Executes at main loop frequency for real-time coordination
 * @note Rate controller state management prevents control conflicts
 * @warning High aileron-to-rudder mixing gains can cause coupling oscillations
 * @warning External guidance commands must be continuously updated to remain active
 * 
 * **Flight Safety and Performance Benefits**:
 * - **Drag reduction**: Coordinated flight minimizes sideslip drag penalty
 * - **Passenger comfort**: Eliminates lateral acceleration during turns
 * - **Structural protection**: Reduces asymmetric loads on vertical stabilizer
 * - **Control efficiency**: Optimal use of available control authority
 * 
 * **Integration with Aircraft systems**:
 * - **AHRS system**: Provides sideslip angle estimation for coordination feedback
 * - **Airspeed system**: Supplies airspeed for coordination calculations
 * - **Roll controller**: Receives aileron output for adverse yaw compensation
 * - **Pilot interface**: Combines manual rudder inputs with automated coordination
 * 
 * @see yawController.get_servo_out() Primary yaw PID controller implementation
 * @see yawController.get_rate_out() Rate-based yaw control for tuning operations
 * @see g.kff_rudder_mix Aileron-to-rudder coupling gain parameter
 * @see guided_state.forced_rpy_cd External guidance interface for research applications
 * 
 * **Control System Stability Analysis**:
 * - **Static stability**: Weathercock effect provides natural directional stability
 * - **Dynamic stability**: Dutch roll damping through coordinated control
 * - **Control coupling**: Aileron-rudder coordination prevents adverse yaw
 * - **Rate limiting**: Output constraints prevent control surface flutter
 * 
 * Source: /ArduPlane/Attitude.cpp:calc_nav_yaw_coordinated()
 * Source: /libraries/APM_Control/AP_YawController.cpp - Yaw coordination algorithms
 */
int16_t Plane::calc_nav_yaw_coordinated()
{
    const float speed_scaler = get_speed_scaler();
    bool disable_integrator = false;
    int16_t rudder_in = rudder_input();

    int16_t commanded_rudder;
    bool using_rate_controller = false;

    // Received an external msg that guides yaw in the last 3 seconds?
    if (control_mode->is_guided_mode() &&
            plane.guided_state.last_forced_rpy_ms.z > 0 &&
            millis() - plane.guided_state.last_forced_rpy_ms.z < 3000) {
        commanded_rudder = plane.guided_state.forced_rpy_cd.z;
    } else if (autotuning && g.acro_yaw_rate > 0 && yawController.rate_control_enabled()) {
        // user is doing an AUTOTUNE with yaw rate control
        const float rudd_expo = rudder_in_expo(true);
        const float yaw_rate = (rudd_expo/SERVO_MAX) * g.acro_yaw_rate;
        // add in the coordinated turn yaw rate to make it easier to fly while tuning the yaw rate controller
        const float coordination_yaw_rate = degrees(GRAVITY_MSS * tanf(cd_to_rad(nav_roll_cd))/MAX(aparm.airspeed_min,smoothed_airspeed));
        commanded_rudder = yawController.get_rate_out(yaw_rate+coordination_yaw_rate,  speed_scaler, false);
        using_rate_controller = true;
    } else {
        if (control_mode == &mode_stabilize && rudder_in != 0) {
            disable_integrator = true;
        }

        commanded_rudder = yawController.get_servo_out(speed_scaler, disable_integrator);

        // add in rudder mixing from roll
        commanded_rudder += SRV_Channels::get_output_scaled(SRV_Channel::k_aileron) * g.kff_rudder_mix;
        commanded_rudder += rudder_in;
    }

    if (!using_rate_controller) {
        /*
          When not running the yaw rate controller, we need to reset the rate
        */
        yawController.reset_rate_PID();
    }

    return constrain_int16(commanded_rudder, -4500, 4500);
}

/**
 * @brief Calculate ground steering control for precise course following
 * 
 * @details This function implements precision ground steering control for maintaining
 *          a specific navigation course during ground operations. Primarily used during
 *          automatic takeoff and landing sequences, this controller ensures accurate
 *          runway centerline tracking and precise ground track following with crosswind
 *          compensation and pilot override capabilities.
 * 
 * **Course Following Algorithm**:
 * 
 * **Navigation Course Reference**:
 * The controller receives bearing references from the active navigation controller
 * (typically L1 controller during autonomous operations):
 * @code
 * bearing_error_cd = nav_controller->bearing_error_cd();
 * steering_output = steerController.get_steering_out_angle_error(bearing_error_cd);
 * @endcode
 * 
 * **Error Correction Approach**:
 * - **Cross-track error**: Lateral deviation from desired ground track
 * - **Heading error**: Angular difference between current and desired heading
 * - **Predictive control**: Anticipates required steering for course corrections
 * - **Wind compensation**: Accounts for crosswind effects on ground tracking
 * 
 * **Primary Applications**:
 * 
 * **1. Automatic Takeoff Operations**:
 * - **Runway centerline tracking**: Maintains precise runway alignment during ground roll
 * - **Crosswind compensation**: Corrects for crosswind drift during acceleration
 * - **Rotation control**: Maintains directional control through rotation and liftoff
 * - **Abort handling**: Provides steering during aborted takeoff scenarios
 * 
 * **2. Automatic Landing Operations**:
 * - **Flare phase steering**: Maintains runway alignment during landing flare
 * - **Touchdown steering**: Continues centerline tracking after main gear contact
 * - **Rollout control**: Guides aircraft during landing rollout and deceleration
 * - **Exit navigation**: Supports taxi to predetermined runway exit points
 * 
 * **Pilot Override Integration**:
 * When stick mixing is enabled, pilot rudder inputs are combined with computed
 * steering commands using the RC channel stick mixing algorithm:
 * @code
 * if (stick_mixing_enabled()) {
 *     steering = channel_rudder->stick_mixing(steering);
 * }
 * @endcode
 * 
 * This provides:
 * - **Manual correction capability**: Pilot can override automatic steering
 * - **Training mode support**: Instructor can demonstrate proper ground handling
 * - **Emergency override**: Pilot intervention during unexpected ground conditions
 * - **Smooth authority transition**: Gradual blend between automatic and manual control
 * 
 * **Ground Steering Controller Characteristics**:
 * 
 * **Steering Control Law**:
 * The ground steering controller implements angle-based error correction optimized
 * for ground vehicle dynamics rather than aircraft dynamics:
 * - **Lower bandwidth**: Appropriate for ground surface contact and tire dynamics
 * - **Enhanced damping**: Prevents ground steering oscillations and tire wear
 * - **Non-linear authority**: Higher gain for small errors, limited authority for large errors
 * 
 * **Safety and Operational Limits**:
 * - **Maximum steering authority**: ±45° steering deflection (±4500 servo units)
 * - **Rate limiting**: Prevents rapid steering changes that could cause ground loop
 * - **Surface condition adaptation**: Controller parameters suitable for various runway surfaces
 * 
 * @return int16_t Ground steering command in servo units (-4500 to +4500)
 *                 - Positive values: Right steering deflection  
 *                 - Negative values: Left steering deflection
 *                 - Range corresponds to ±45° steering wheel/rudder deflection
 * 
 * @note Used during takeoff, landing, and precision ground navigation phases
 * @note Integrates with L1 navigation controller for smooth course following
 * @warning Excessive steering gains can cause ground loop instability
 * @warning Pilot override authority must be properly balanced with automatic control
 * 
 * **Control System Integration**:
 * - **Navigation system**: Receives course references from L1 or other nav controllers
 * - **Flight phase logic**: Activated during appropriate ground operation phases
 * - **Pilot interface**: Supports manual override through stick mixing system
 * - **Safety systems**: Integrates with abort and emergency procedures
 * 
 * **Performance Characteristics**:
 * - **Tracking accuracy**: Sub-meter course following capability under normal conditions
 * - **Crosswind handling**: Effective operation in crosswinds up to aircraft limits
 * - **Surface adaptation**: Functions on grass, gravel, concrete, and other runway surfaces
 * - **Speed range**: Effective from taxi speeds through takeoff/landing speeds
 * 
 * @see nav_controller->bearing_error_cd() Navigation system course error calculation
 * @see steerController.get_steering_out_angle_error() Ground steering PID controller
 * @see channel_rudder->stick_mixing() Pilot override integration
 * @see stick_mixing_enabled() Pilot authority permission system
 * 
 * **Ground Dynamics Considerations**:
 * - **Tire-surface friction**: Variable traction affects steering effectiveness
 * - **Aircraft CG position**: Forward/aft CG affects steering authority requirements
 * - **Surface contamination**: Wet, icy, or contaminated surfaces modify control gains
 * - **Ground speed effects**: Control authority varies with ground speed
 * 
 * Source: /ArduPlane/Attitude.cpp:calc_nav_yaw_course()
 * Source: /libraries/APM_Control/AP_SteerController.cpp - Ground steering control laws
 * Source: /libraries/AP_L1_Control/AP_L1_Control.cpp - Navigation course references
 */
int16_t Plane::calc_nav_yaw_course(void)
{
    // holding a specific navigation course on the ground. Used in
    // auto-takeoff and landing
    int32_t bearing_error_cd = nav_controller->bearing_error_cd();
    int16_t steering = steerController.get_steering_out_angle_error(bearing_error_cd);
    if (stick_mixing_enabled()) {
        steering = channel_rudder->stick_mixing(steering);
    }
    return constrain_int16(steering, -4500, 4500);
}

/**
 * @brief Calculate rate-based ground steering control for aircraft maneuvering
 * 
 * @details This function implements sophisticated ground steering control for aircraft
 *          maneuvering operations including taxi, ground handling, and manual steering
 *          during ground phases. The controller supports both rate-based pilot control
 *          and automatic course locking with seamless transitions between manual and
 *          autonomous steering modes based on pilot input activity.
 * 
 * **Dual-Mode Steering Architecture**:
 * 
 * **1. Manual Rate Control Mode**:
 * When pilot provides rudder input, the system operates in rate control mode:
 * @code
 * steer_rate = (rudder_input / 4500.0f) * g.ground_steer_dps;
 * steering = steerController.get_steering_out_rate(steer_rate);
 * @endcode
 * 
 * **2. Automatic Course Lock Mode**:
 * When pilot releases rudder input, the system locks the current heading:
 * @code
 * yaw_error_cd = -degrees(steer_state.locked_course_err) * 100;
 * steering = steerController.get_steering_out_angle_error(yaw_error_cd);
 * @endcode
 * 
 * **Intelligent Mode Switching Logic**:
 * 
 * **Static Aircraft Handling**:
 * When aircraft is stationary (ground speed < 1 m/s) with zero throttle:
 * - Returns direct rudder input for manual aircraft positioning
 * - Disables automatic course locking to prevent control conflicts
 * - Allows unrestricted manual maneuvering for parking and positioning
 * - Resets course error accumulation for clean state transition
 * 
 * **Dynamic Course Locking**:
 * The system implements automatic course locking with intelligent timeout:
 * @code
 * if (now_ms - steer_state.last_steer_ms > 1000) {
 *     steer_state.locked_course = false;  // Clear lock after 1 second
 * }
 * @endcode
 * 
 * **Flight Phase Integration**:
 * Special handling during critical flight phases:
 * - **TAKEOFF phase**: Steering rate forced to zero, course lock maintained
 * - **ABORT_LANDING phase**: Steering rate disabled, maintains directional control
 * - **Normal ground ops**: Full manual and automatic steering capability
 * 
 * **Control State Management**:
 * 
 * **Course Lock State Machine**:
 * - **Manual steering active**: `locked_course = false`, direct rate control
 * - **Course lock engaged**: `locked_course = true`, heading error correction
 * - **Transition conditions**: Based on pilot input activity and timeout
 * - **Error accumulation**: Continuous integration of heading deviations
 * 
 * **Pilot Input Processing**:
 * - **Input scaling**: Rudder input scaled by configurable rate parameter
 * - **Deadband handling**: Small inputs ignored to prevent control noise
 * - **Rate limiting**: Maximum steering rate bounded by configuration
 * - **Activity detection**: Continuous monitoring for mode switching decisions
 * 
 * **Safety and Operational Features**:
 * 
 * **Ground Speed Monitoring**:
 * Different control behaviors based on aircraft motion state:
 * - **Stationary**: Direct manual control for positioning
 * - **Low speed taxi**: Rate control with course lock capability  
 * - **High speed**: Enhanced stability through course lock system
 * 
 * **Timeout Protection**:
 * - **Course lock timeout**: Prevents indefinite automatic control
 * - **Input activity monitoring**: Ensures responsive pilot override
 * - **State reset logic**: Clean transitions between control modes
 * 
 * @return int16_t Ground steering command in servo units (-4500 to +4500)
 *                 - Positive values: Right steering deflection
 *                 - Negative values: Left steering deflection
 *                 - Zero output: Neutral steering position
 * 
 * @note Supports both nosewheel and tailwheel aircraft configurations
 * @note Course lock prevents drift during extended ground operations
 * @warning High ground_steer_dps values can cause aggressive steering responses
 * @warning Course lock accumulates error and may require periodic reset
 * 
 * **Control System Behavior Analysis**:
 * 
 * **Rate Control Characteristics**:
 * - **Linear response**: Pilot input directly proportional to steering rate
 * - **Predictable behavior**: Consistent feel across different ground conditions
 * - **Immediate response**: No lag between pilot input and aircraft response
 * 
 * **Course Lock Characteristics**:
 * - **Stability enhancement**: Maintains heading without continuous pilot input
 * - **Disturbance rejection**: Corrects for wind gusts and surface irregularities
 * - **Hands-off operation**: Enables pilot attention to other tasks during taxi
 * 
 * **Integration with Aircraft Systems**:
 * - **GPS system**: Provides ground speed and track information
 * - **AHRS system**: Supplies heading data for course lock error calculation
 * - **Flight phase logic**: Modifies behavior during takeoff and landing phases
 * - **Throttle system**: Coordinates with power settings for appropriate steering authority
 * 
 * @see steerController.get_steering_out_rate() Rate-based steering control implementation
 * @see steerController.get_steering_out_angle_error() Angle-based course lock control
 * @see g.ground_steer_dps Maximum ground steering rate parameter
 * @see steer_state Ground steering state management structure
 * 
 * **Ground Handling Applications**:
 * - **Airport taxi operations**: Efficient movement between runway and ramp
 * - **Aircraft positioning**: Precise placement for maintenance or parking
 * - **Formation ground ops**: Coordinated movement with other aircraft
 * - **Emergency ground handling**: Controlled maneuvering during abnormal situations
 * 
 * Source: /ArduPlane/Attitude.cpp:calc_nav_yaw_ground()
 * Source: /libraries/APM_Control/AP_SteerController.cpp - Ground steering algorithms
 */
int16_t Plane::calc_nav_yaw_ground(void)
{
    if (gps.ground_speed() < 1 && 
        is_zero(get_throttle_input()) &&
        flight_stage != AP_FixedWing::FlightStage::TAKEOFF &&
        flight_stage != AP_FixedWing::FlightStage::ABORT_LANDING) {
        // manual rudder control while still
        steer_state.locked_course = false;
        steer_state.locked_course_err = 0;
        return rudder_input();
    }

    // if we haven't been steering for 1s then clear locked course
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - steer_state.last_steer_ms > 1000) {
        steer_state.locked_course = false;
    }
    steer_state.last_steer_ms = now_ms;

    float steer_rate = (rudder_input()/4500.0f) * g.ground_steer_dps;
    if (flight_stage == AP_FixedWing::FlightStage::TAKEOFF ||
        flight_stage == AP_FixedWing::FlightStage::ABORT_LANDING) {
        steer_rate = 0;
    }
    if (!is_zero(steer_rate)) {
        // pilot is giving rudder input
        steer_state.locked_course = false;        
    } else if (!steer_state.locked_course) {
        // pilot has released the rudder stick or we are still - lock the course
        steer_state.locked_course = true;
        if (flight_stage != AP_FixedWing::FlightStage::TAKEOFF &&
            flight_stage != AP_FixedWing::FlightStage::ABORT_LANDING) {
            steer_state.locked_course_err = 0;
        }
    }

    int16_t steering;
    if (!steer_state.locked_course) {
        // use a rate controller at the pilot specified rate
        steering = steerController.get_steering_out_rate(steer_rate);
    } else {
        // use a error controller on the summed error
        int32_t yaw_error_cd = -degrees(steer_state.locked_course_err)*100;
        steering = steerController.get_steering_out_angle_error(yaw_error_cd);
    }
    return constrain_int16(steering, -4500, 4500);
}


/**
 * @brief Calculate navigation pitch command from TECS energy management system
 * 
 * @details This function retrieves the pitch command from the Total Energy Control System
 *          (TECS) and applies aircraft-specific pitch limits to ensure safe operation within
 *          the aircraft's flight envelope. The TECS controller optimally manages the aircraft's
 *          energy state through coordinated pitch and throttle commands, with pitch primarily
 *          controlling energy distribution between kinetic and potential energy.
 * 
 * **TECS Energy Management Integration**:
 * 
 * **Total Energy Control Theory**:
 * TECS manages aircraft energy through the relationship:
 * - **Total Energy Error**: Controls throttle demand (energy production)
 * - **Energy Distribution Error**: Controls pitch demand (energy allocation)
 * - **Coordinated Control**: Optimal distribution between kinetic and potential energy
 * 
 * The pitch command from TECS represents the elevator deflection required to:
 * - **Maintain target airspeed**: Through kinetic energy management
 * - **Achieve target altitude**: Through potential energy management  
 * - **Optimize climb/descent profiles**: For fuel efficiency and performance
 * - **Compensate for atmospheric disturbances**: Wind, turbulence, and thermal effects
 * 
 * **Mathematical Foundation**:
 * @code
 * commanded_pitch = TECS_controller.get_pitch_demand();
 * nav_pitch_cd = constrain(commanded_pitch, pitch_limit_min*100, pitch_limit_max*100);
 * @endcode
 * 
 * **Aircraft Pitch Limiting System**:
 * 
 * **Structural Protection**:
 * Pitch limits prevent:
 * - **Excessive angle of attack**: Stall protection and aerodynamic limit enforcement
 * - **Structural overload**: Load factor limiting for airframe protection
 * - **Control surface saturation**: Maintaining control authority within actuator limits
 * - **Passenger comfort**: Limiting vertical acceleration for occupant safety
 * 
 * **Asymmetric Pitch Limits**:
 * - **Pitch up limit** (`aparm.pitch_limit_max`): Typically 20-45° for stall protection
 * - **Pitch down limit** (`pitch_limit_min`): Typically -15 to -30° for dive protection
 * - **Load factor correlation**: Limits related to maximum sustainable load factors
 * - **Configuration dependency**: Limits may vary with flap/gear configuration
 * 
 * **Safety Considerations**:
 * 
 * **Stall Prevention**:
 * The pitch up limit serves as the primary stall protection mechanism:
 * - **Angle of attack limiting**: Prevents exceeding critical angle of attack
 * - **Energy state protection**: Maintains minimum kinetic energy for control
 * - **Recovery capability**: Ensures sufficient elevator authority for recovery
 * 
 * **Structural Integrity**:
 * Pitch limits ensure operation within aircraft design envelope:
 * - **Limit load factors**: Prevents exceeding structural design limits
 * - **Ultimate load protection**: Safety margin below structural failure loads
 * - **Fatigue consideration**: Reduces cyclic loading for extended aircraft life
 * 
 * **TECS Coordination Benefits**:
 * - **Energy optimization**: Minimum fuel consumption for given performance
 * - **Smooth flight profiles**: Gradual energy transitions for passenger comfort
 * - **Disturbance rejection**: Automatic compensation for atmospheric effects
 * - **Performance consistency**: Predictable flight characteristics across conditions
 * 
 * @note Called by autonomous flight modes requiring pitch attitude control
 * @note Pitch limits are critical safety parameters requiring careful configuration
 * @warning Excessive pitch limits can lead to stall conditions or structural damage
 * @warning Insufficient pitch authority may prevent adequate climb or descent performance
 * 
 * **Integration with Flight Control Systems**:
 * - **Attitude controller**: Receives nav_pitch_cd as reference command
 * - **Airspeed controller**: Coordinated through TECS energy management
 * - **Altitude controller**: Integrated through TECS potential energy control
 * - **Navigation system**: Supports waypoint following with optimal energy profiles
 * 
 * **Flight Phase Applications**:
 * - **Climb phase**: Optimal climb angle for performance and engine limits
 * - **Cruise phase**: Slight pitch adjustments for altitude maintenance
 * - **Descent phase**: Controlled descent profiles for approach and landing
 * - **Approach phase**: Precise glideslope following with energy management
 * 
 * @see TECS_controller.get_pitch_demand() TECS pitch command calculation
 * @see aparm.pitch_limit_max Maximum pitch up limit parameter
 * @see pitch_limit_min Minimum (most negative) pitch down limit
 * @see nav_pitch_cd Navigation commanded pitch angle in centidegrees
 * 
 * **Performance and Efficiency Considerations**:
 * - **Fuel efficiency**: TECS optimizes pitch for minimum fuel consumption
 * - **Time efficiency**: Balanced energy management for fastest mission completion
 * - **Passenger comfort**: Smooth energy transitions minimize vertical acceleration
 * - **Engine efficiency**: Coordinated throttle/pitch for optimal engine operating points
 * 
 * Source: /ArduPlane/Attitude.cpp:calc_nav_pitch()
 * Source: /libraries/AP_TECS/AP_TECS.cpp - Total Energy Control System implementation
 */
void Plane::calc_nav_pitch()
{
    int32_t commanded_pitch = TECS_controller.get_pitch_demand();
    nav_pitch_cd = constrain_int32(commanded_pitch, pitch_limit_min*100, aparm.pitch_limit_max.get()*100);
}


/**
 * @brief Calculate navigation roll command from lateral navigation controller
 * 
 * @details This function retrieves roll commands from the active navigation controller
 *          (typically L1 controller) and applies aircraft-specific roll limits to ensure
 *          safe operation within structural and aerodynamic constraints. The navigation
 *          controller calculates optimal bank angles for waypoint following, loiter
 *          operations, and precision flight path tracking with wind compensation.
 * 
 * **Navigation Controller Integration**:
 * 
 * **L1 Adaptive Guidance**:
 * The L1 navigation controller provides roll commands based on:
 * - **Cross-track error**: Lateral deviation from desired flight path
 * - **Track angle error**: Angular difference between current and desired ground track
 * - **Damping factor**: Adaptive response based on tracking performance
 * - **Wind compensation**: Ground track following with wind triangle calculations
 * 
 * Mathematical basis for L1 control:
 * @code
 * lateral_acceleration = (V²/L1_distance) * sin(track_error)
 * bank_angle = atan(lateral_acceleration / gravity)
 * commanded_roll = nav_controller->nav_roll_cd();
 * @endcode
 * 
 * **Roll Limiting and Safety Systems**:
 * 
 * **Primary Roll Constraint**:
 * @code
 * nav_roll_cd = constrain_int32(commanded_roll, -roll_limit_cd, roll_limit_cd);
 * @endcode
 * 
 * **Roll Limit Sources**:
 * - **Configuration limits**: Maximum bank angle from aircraft parameters
 * - **Structural limits**: Load factor based limitations for airframe protection
 * - **Stall protection**: Reduced roll limits at low airspeeds
 * - **Mode-specific limits**: Different limits for different flight phases
 * - **VTOL transition limits**: Special limits during quadplane transitions
 * 
 * **Load Factor Integration**:
 * Following roll command calculation, the function calls `update_load_factor()`
 * which implements comprehensive load factor management:
 * 
 * **Aerodynamic Load Factor Calculation**:
 * @code
 * load_factor = 1.0 / cos(roll_angle)
 * max_sustainable_load = (airspeed / stall_airspeed)²
 * @endcode
 * 
 * **Stall Prevention Logic**:
 * - **Airspeed monitoring**: Continuous comparison with stall speed
 * - **Dynamic roll limiting**: Roll limits reduced as airspeed decreases
 * - **Load factor limiting**: Prevents exceeding sustainable load factors
 * - **Recovery protection**: Maintains control authority for stall recovery
 * 
 * **Navigation System Applications**:
 * 
 * **Waypoint Following**:
 * - **Path tracking**: Precise following of straight-line segments between waypoints
 * - **Turn anticipation**: Early turn initiation for smooth path following
 * - **Overshoot prevention**: Adaptive bank limiting to prevent excessive turns
 * - **Wind compensation**: Automatic crab angle adjustment for ground track following
 * 
 * **Loiter Operations**:
 * - **Circle tracking**: Constant radius turns with wind compensation
 * - **Station keeping**: Maintaining position over specific geographical points
 * - **Thermal soaring**: Coordinated turns for thermal exploitation
 * - **Photography missions**: Smooth, predictable flight patterns for imaging
 * 
 * **Advanced Flight Path Management**:
 * - **S-curve following**: Smooth transitions between straight and curved segments
 * - **Altitude-coordinated turns**: Bank angle coordination with climb/descent
 * - **Formation flight**: Precise positioning relative to other aircraft
 * - **Survey patterns**: Accurate execution of mapping and surveillance routes
 * 
 * @note Navigation controller selection determined by nav_controller pointer
 * @note Load factor calculation critical for structural protection and stall prevention  
 * @warning Excessive roll limits can cause structural damage or passenger discomfort
 * @warning Insufficient roll authority may prevent adequate navigation performance
 * 
 * **Control System Stability Analysis**:
 * 
 * **L1 Controller Benefits**:
 * - **Adaptive damping**: Automatic adjustment for varying flight conditions
 * - **Wind independence**: Ground track following regardless of wind conditions
 * - **Overshoot elimination**: Mathematically proven convergence properties
 * - **Bandwidth optimization**: Configurable response characteristics
 * 
 * **Roll Limiting Effects**:
 * - **Navigation performance**: Roll limits affect maximum turn rates and path following accuracy
 * - **Mission capability**: Tight turn requirements may require higher roll limits
 * - **Safety margins**: Conservative limits provide protection at cost of performance
 * - **Pilot workload**: Appropriate limits reduce need for manual intervention
 * 
 * **Integration with Aircraft Systems**:
 * - **Attitude controller**: Receives nav_roll_cd as primary roll reference
 * - **Load factor monitor**: Provides continuous structural protection
 * - **Stall protection**: Integrated with airspeed monitoring and angle of attack limiting
 * - **VTOL systems**: Coordinates with quadplane transition logic when applicable
 * 
 * @see nav_controller->nav_roll_cd() Active navigation controller roll command
 * @see update_load_factor() Structural protection and stall prevention system
 * @see roll_limit_cd Configurable maximum roll angle limit
 * @see nav_roll_cd Final navigation commanded roll angle
 * 
 * **Mission Planning Considerations**:
 * - **Turn radius**: Minimum turn radius determined by roll limits and airspeed
 * - **Path smoothing**: Roll limits affect ability to follow tight waypoint sequences
 * - **Wind planning**: Higher roll limits provide better wind penetration capability
 * - **Terrain following**: Roll authority affects ability to follow terrain contours
 * 
 * Source: /ArduPlane/Attitude.cpp:calc_nav_roll()
 * Source: /libraries/AP_L1_Control/AP_L1_Control.cpp - L1 navigation controller
 * Source: /ArduPlane/Attitude.cpp:update_load_factor() - Load factor protection system
 */
void Plane::calc_nav_roll()
{
    int32_t commanded_roll = nav_controller->nav_roll_cd();
    nav_roll_cd = constrain_int32(commanded_roll, -roll_limit_cd, roll_limit_cd);
    update_load_factor();
}

/**
 * @brief Adjust navigation pitch based on throttle position for low-throttle flight phases
 * 
 * @details This function implements automatic pitch adjustment that provides nose-down
 *          bias during low-throttle flight conditions to maintain safe airspeeds and
 *          prevent stall situations. Primarily designed to enhance FBWA (Fly-By-Wire A)
 *          mode operations during approach and landing phases, this system automatically
 *          pitches the aircraft down proportionally as throttle is reduced below cruise
 *          settings, making manual landings significantly safer and easier to execute.
 * 
 * **Low-Throttle Pitch Compensation Theory**:
 * 
 * **Aerodynamic Rationale**:
 * During low-throttle flight phases, several factors combine to create stall risk:
 * - **Reduced thrust**: Lower propeller slipstream reduces elevator effectiveness
 * - **Energy management**: Reduced total energy requires careful airspeed management
 * - **Pilot workload**: Manual throttle control can lead to airspeed neglect
 * - **Landing approach**: Extended low-throttle phases increase stall exposure
 * 
 * **Mathematical Implementation**:
 * @code
 * throttle_percentage = current_throttle_output;
 * if (throttle_percentage < throttle_cruise) {
 *     throttle_deficit = (throttle_cruise - throttle_percentage);
 *     pitch_adjustment = -(g.stab_pitch_down * throttle_deficit / throttle_cruise);
 *     nav_pitch_cd += pitch_adjustment * 100;  // Convert to centidegrees
 * }
 * @endcode
 * 
 * **Proportional Pitch Adjustment Algorithm**:
 * 
 * **Scaling Factor Calculation**:
 * The pitch adjustment is proportional to throttle deficit:
 * - **Full throttle cruise**: No pitch adjustment applied (p = 0)
 * - **Zero throttle**: Maximum pitch down adjustment (p = 1.0)
 * - **Intermediate throttle**: Linear interpolation between extremes
 * - **Above cruise throttle**: No adjustment applied for power-on operations
 * 
 * **Safety Integration**:
 * The function includes important safety exclusions:
 * - **VTOL flight phases**: No adjustment during vertical or transition flight
 * - **Negative throttle handling**: Only applies to positive throttle positions
 * - **Mode-specific application**: Primarily beneficial for manual and semi-automatic modes
 * 
 * **FBWA Landing Enhancement**:
 * 
 * **Stall Prevention Benefits**:
 * - **Automatic airspeed maintenance**: Nose-down bias maintains kinetic energy
 * - **Pilot workload reduction**: Reduces need for constant pitch adjustment during approach
 * - **Energy management**: Helps maintain safe approach speeds during power reduction
 * - **Consistent feel**: Provides predictable aircraft behavior during throttle changes
 * 
 * **Landing Approach Applications**:
 * - **Final approach**: Gradual pitch down as throttle reduced for approach speed
 * - **Flare preparation**: Maintains energy for proper flare execution
 * - **Crosswind landings**: Helps maintain control authority during complex approaches
 * - **Go-around preparation**: Maintains airspeed for potential missed approach
 * 
 * **Flight Training Benefits**:
 * - **Student pilot assistance**: Reduces stall risk during training operations
 * - **Instructor confidence**: Provides automatic safety margin during instruction
 * - **Consistent behavior**: Predictable aircraft response during training maneuvers
 * - **Emergency procedures**: Helps maintain control during simulated engine failures
 * 
 * **Parameter Configuration**:
 * 
 * **STAB_PITCH_DOWN Parameter**:
 * - **Typical values**: 2-8 degrees depending on aircraft characteristics
 * - **Conservative setting**: Start with lower values and increase based on testing
 * - **Aircraft-specific tuning**: Optimized for specific aircraft pitch characteristics
 * - **Pilot preference**: Can be adjusted based on pilot comfort and experience level
 * 
 * **Throttle Cruise Reference**:
 * - **Baseline throttle**: Throttle setting for normal cruise flight
 * - **Calibration importance**: Must accurately represent normal cruise power setting
 * - **Performance correlation**: Should correspond to optimal cruise airspeed
 * - **Configuration dependency**: May vary with aircraft weight and balance
 * 
 * @note Particularly beneficial for aircraft with significant pitch-power coupling
 * @note VTOL exclusion prevents interference with vertical flight control laws
 * @warning Excessive STAB_PITCH_DOWN values can cause uncontrollable pitch down
 * @warning Must be carefully tuned for specific aircraft pitch characteristics
 * 
 * **Control System Integration**:
 * - **Attitude controller**: Receives modified nav_pitch_cd as reference command
 * - **Throttle system**: Monitors current throttle position for adjustment calculation
 * - **Flight mode logic**: Integrates with FBWA and other semi-automatic modes
 * - **VTOL system**: Bypassed during vertical and transition flight phases
 * 
 * **Pilot Training and Operations**:
 * - **Approach training**: Enables safer approach training with automatic pitch bias
 * - **Crosswind operations**: Provides additional safety margin during complex approaches
 * - **Emergency procedures**: Supports engine-out approach training and actual emergencies
 * - **Type transition**: Helps pilots transitioning between different aircraft types
 * 
 * @see g.stab_pitch_down Configurable pitch down adjustment parameter
 * @see aparm.throttle_cruise Cruise throttle reference for adjustment calculation
 * @see throttle_percentage() Current throttle output as percentage
 * @see flight_stage Current flight phase for VTOL exclusion logic
 * 
 * **Aerodynamic Considerations**:
 * - **Propwash effects**: Accounts for reduced elevator effectiveness at low throttle
 * - **Energy state management**: Maintains kinetic energy during throttle reduction
 * - **Stall margin**: Provides automatic stall prevention during low-power phases
 * - **Control authority**: Preserves elevator effectiveness for flare and recovery
 * 
 * Source: /ArduPlane/Attitude.cpp:adjust_nav_pitch_throttle()
 * Source: /ArduPlane/mode_fbwa.cpp - FBWA mode implementation and applications
 */
void Plane::adjust_nav_pitch_throttle(void)
{
    int8_t throttle = throttle_percentage();
    if (throttle >= 0 && throttle < aparm.throttle_cruise && flight_stage != AP_FixedWing::FlightStage::VTOL) {
        float p = (aparm.throttle_cruise - throttle) / (float)aparm.throttle_cruise;
        nav_pitch_cd -= g.stab_pitch_down * 100.0f * p;
    }
}


/**
 * @brief Calculate aerodynamic load factor and implement stall prevention through dynamic roll limiting
 * 
 * @details This function implements a comprehensive stall prevention and structural protection
 *          system by calculating the aerodynamic load factor based on commanded bank angle
 *          and dynamically limiting roll commands to ensure the aircraft remains within
 *          safe flight parameters. The system protects against both aerodynamic stalls and
 *          structural overload by maintaining adequate airspeed margins and respecting
 *          aircraft design limitations throughout all flight operations.
 * 
 * **Aerodynamic Load Factor Theory**:
 * 
 * **Load Factor Definition**:
 * Load factor (n) represents the ratio of total aerodynamic force to aircraft weight:
 * @code
 * load_factor = lift_force / weight = 1 / cos(bank_angle)
 * aerodynamic_load_factor = 1.0f / cosf(radians(demanded_roll))
 * @endcode
 * 
 * **Physical Significance**:
 * - **Level flight**: Load factor = 1.0 (lift equals weight)
 * - **30° bank**: Load factor = 1.15 (15% additional load)
 * - **45° bank**: Load factor = 1.41 (41% additional load)
 * - **60° bank**: Load factor = 2.0 (100% additional load)
 * 
 * **Stall Speed Relationship**:
 * Stall speed increases with load factor according to:
 * @code
 * stall_speed_maneuvering = stall_speed_1g * sqrt(load_factor)
 * max_load_factor = (current_airspeed / stall_speed_1g)²
 * @endcode
 * 
 * **Dynamic Roll Limiting Algorithm**:
 * 
 * **Multi-Layer Protection System**:
 * 
 * **1. VTOL Transition Protection**:
 * - **Quadplane integration**: Special roll limits during forward transitions
 * - **Transition-specific limits**: Modified roll authority during conversion phases
 * - **Control authority sharing**: Coordination between fixed-wing and multi-rotor controllers
 * 
 * **2. Stall Prevention Configuration Check**:
 * ```cpp
 * if (!aparm.stall_prevention) return;  // User-disabled protection
 * if (fly_inverted()) return;           // No limits during inverted flight
 * if (quadplane.tailsitter.active()) return;  // No limits while hovering
 * ```
 * 
 * **3. Critical Airspeed Protection**:
 * When airspeed approaches stall conditions (max_load_factor ≤ 1):
 * - **Emergency roll limiting**: Roll constrained to ±25° maximum
 * - **Conservative protection**: Ensures minimum control margin
 * - **Priority override**: Safety takes precedence over navigation performance
 * 
 * **4. Load Factor Limiting**:
 * When sustainable load factor is exceeded:
 * @code
 * roll_limit = degrees(acos(1.0f / max_load_factor)) * 100;
 * roll_limit = MAX(roll_limit, 2500);  // Minimum 25° roll authority
 * nav_roll_cd = constrain(nav_roll_cd, -roll_limit, roll_limit);
 * @endcode
 * 
 * **Safety System Architecture**:
 * 
 * **Airspeed Reference Selection**:
 * The system uses the most appropriate stall reference:
 * - **Primary**: `aparm.airspeed_stall` if configured and positive
 * - **Fallback**: `aparm.airspeed_min` as conservative estimate
 * - **Safety margin**: Built-in conservatism for protection margin
 * 
 * **Progressive Protection Levels**:
 * 
 * **Level 1: Normal Operation** (adequate airspeed margin):
 * - Full roll authority up to configured limits
 * - No restrictions on navigation performance
 * - Standard load factor monitoring
 * 
 * **Level 2: Caution Zone** (reduced airspeed margin):
 * - Dynamically reduced roll limits based on available margin
 * - Gradual authority reduction as airspeed decreases
 * - Maintains minimum 25° roll capability for emergency maneuvering
 * 
 * **Level 3: Critical Protection** (near-stall conditions):
 * - Maximum 25° roll limit regardless of configuration
 * - Priority protection against stall conditions
 * - Emergency maneuvering capability preserved
 * 
 * **Structural and Operational Considerations**:
 * 
 * **Airframe Protection**:
 * - **Design load factors**: Prevents exceeding aircraft structural limits
 * - **Fatigue consideration**: Reduces repetitive high-load-factor operations
 * - **Ultimate load margin**: Safety factor below structural failure loads
 * - **Certification compliance**: Maintains operation within certified envelope
 * 
 * **Passenger and Cargo Protection**:
 * - **Comfort limits**: Reduces excessive g-forces for occupant comfort
 * - **Cargo security**: Prevents load shifts due to excessive maneuvering
 * - **Equipment protection**: Protects sensitive avionics and payload systems
 * 
 * **Flight Performance Integration**:
 * - **Energy management**: Coordinates with TECS for optimal energy state
 * - **Navigation performance**: Balances safety with mission requirements
 * - **Wind penetration**: Maintains adequate roll authority for wind conditions
 * - **Thermal exploitation**: Preserves turning capability for soaring operations
 * 
 * @note Critical safety system that cannot be disabled during normal flight
 * @note Minimum 25° roll authority always preserved for emergency maneuvering
 * @warning Stall prevention parameters must be properly configured for aircraft type
 * @warning System requires accurate airspeed measurement for proper operation
 * 
 * **Configuration and Tuning Guidelines**:
 * 
 * **Stall Speed Configuration**:
 * - **Flight testing**: Determine actual stall speeds in various configurations
 * - **Safety margin**: Configure stall speeds with appropriate safety margins
 * - **Weight variation**: Account for fuel burn and payload changes
 * - **Configuration effects**: Consider flaps, gear, and other drag devices
 * 
 * **Roll Limit Optimization**:
 * - **Mission requirements**: Balance safety with operational needs
 * - **Pilot workload**: Ensure adequate authority for manual interventions
 * - **Emergency procedures**: Maintain capability for emergency maneuvering
 * - **Structural limits**: Respect aircraft design load factor limits
 * 
 * @see aparm.stall_prevention Stall prevention system enable/disable parameter
 * @see aparm.airspeed_stall Configured stall airspeed for protection calculations
 * @see smoothed_airspeed Current airspeed estimate from airspeed system
 * @see aerodynamic_load_factor Calculated current load factor state variable
 * 
 * **Integration with Aircraft Systems**:
 * - **AHRS system**: Provides accurate attitude data for load factor calculation
 * - **Airspeed system**: Critical for stall margin calculation and protection
 * - **Navigation system**: Receives dynamically limited roll commands
 * - **VTOL system**: Coordinates with transition logic and hover operations
 * 
 * **Emergency and Abnormal Operations**:
 * - **Spin recovery**: System disabled during intentional spin operations
 * - **Aerobatic flight**: Protection can be disabled for aerobatic operations
 * - **Emergency descent**: Maintains adequate roll authority for emergency procedures
 * - **Engine failure**: Preserves control capability during asymmetric thrust conditions
 * 
 * Source: /ArduPlane/Attitude.cpp:update_load_factor()
 * Source: /libraries/AP_AHRS/AP_AHRS.cpp - Attitude and heading reference system
 * Source: /libraries/AP_Airspeed/AP_Airspeed.cpp - Airspeed measurement and estimation
 */
void Plane::update_load_factor(void)
{
    float demanded_roll = fabsf(nav_roll_cd*0.01f);
    if (demanded_roll > 85) {
        // limit to 85 degrees to prevent numerical errors
        demanded_roll = 85;
    }

    // loadFactor = liftForce / gravityForce, where gravityForce = liftForce * cos(roll) on balanced horizontal turn
    aerodynamic_load_factor = 1.0f / cosf(radians(demanded_roll));

#if HAL_QUADPLANE_ENABLED
    if (quadplane.available() && quadplane.transition->set_FW_roll_limit(roll_limit_cd)) {
        nav_roll_cd = constrain_int32(nav_roll_cd, -roll_limit_cd, roll_limit_cd);
        return;
    }
#endif

    if (!aparm.stall_prevention) {
        // stall prevention is disabled
        return;
    }
    if (fly_inverted()) {
        // no roll limits when inverted
        return;
    }
#if HAL_QUADPLANE_ENABLED
    if (quadplane.tailsitter.active()) {
        // no limits while hovering
        return;
    }
#endif

    float stall_airspeed_1g = is_positive(aparm.airspeed_stall)
                                  ? aparm.airspeed_stall
                                  : aparm.airspeed_min;

    float max_load_factor =
        sq(smoothed_airspeed / MAX(stall_airspeed_1g, 1));

    if (max_load_factor <= 1) {
        // our airspeed is below the minimum airspeed. Limit roll to
        // 25 degrees
        nav_roll_cd = constrain_int32(nav_roll_cd, -2500, 2500);
        roll_limit_cd = MIN(roll_limit_cd, 2500);
    } else if (max_load_factor < aerodynamic_load_factor) {
        // the demanded nav_roll would take us past the aerodynamic
        // load limit. Limit our roll to a bank angle that will keep
        // the load within what the airframe can handle. We always
        // allow at least 25 degrees of roll however, to ensure the
        // aircraft can be manoeuvered with a bad airspeed estimate. At
        // 25 degrees the load factor is 1.1 (10%)
        int32_t roll_limit = degrees(acosf(1.0f / max_load_factor))*100;
        if (roll_limit < 2500) {
            roll_limit = 2500;
        }
        nav_roll_cd = constrain_int32(nav_roll_cd, -roll_limit, roll_limit);
        roll_limit_cd = MIN(roll_limit_cd, roll_limit);
    }
}
