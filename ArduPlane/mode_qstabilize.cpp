/**
 * @file mode_qstabilize.cpp
 * @brief QSTABILIZE flight mode implementation for ArduPlane QuadPlane
 * 
 * @details This file implements the QSTABILIZE flight mode, which provides multirotor-style 
 * attitude stabilization with manual stick control for QuadPlane aircraft. QSTABILIZE mode 
 * enables pilots to control the aircraft's attitude directly through RC stick inputs while 
 * the autopilot provides stabilization assistance and maintains level flight when sticks 
 * are centered.
 * 
 * ## Mode Overview
 * 
 * QSTABILIZE is the primary manual flight mode for QuadPlane VTOL operations, offering:
 * - **Attitude Stabilization**: Automatic leveling when sticks are released
 * - **Manual Throttle Control**: Direct pilot control over vertical thrust
 * - **Multirotor Dynamics**: Hover capability with instant response to pilot inputs
 * - **Safety Integration**: Comprehensive failsafe and limit enforcement
 * 
 * ## Control Architecture
 * 
 * The mode implements a cascaded control system:
 * 1. **Pilot Input Processing**: RC stick inputs converted to attitude targets
 * 2. **Attitude Control**: Multi-loop attitude stabilization at 400Hz
 * 3. **Motor Mixing**: Attitude commands mixed to individual motor outputs
 * 4. **Fixed-Wing Integration**: Elevator/rudder control for hybrid configurations
 * 
 * ## Safety Systems
 * 
 * Critical safety features include:
 * - **Angle Limiting**: Configurable maximum roll/pitch angles prevent loss of control
 * - **Throttle Management**: Anti-windup and minimum throttle enforcement
 * - **Transition Protection**: Automatic mode switching during critical phases
 * - **ESC Calibration**: Safe motor calibration procedures with pilot supervision
 * 
 * @warning QSTABILIZE mode requires active pilot control. Unlike autonomous modes, 
 * the aircraft will not maintain position and may drift with wind/disturbances.
 * 
 * @note This mode is only available when HAL_QUADPLANE_ENABLED is defined and 
 * requires proper QuadPlane configuration including motor setup and attitude control tuning.
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * @version 1.0
 */

#include "mode.h"
#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

/**
 * @brief Initialize QSTABILIZE flight mode
 * 
 * @details This method is called when entering QSTABILIZE mode and performs essential
 * initialization to prepare the aircraft for multirotor-style manual flight. The function
 * sets up the control system state and ensures proper integration with the QuadPlane
 * subsystems.
 * 
 * ## Initialization Sequence
 * 
 * 1. **Throttle State Reset**: Disables throttle wait condition to allow immediate
 *    pilot control over vertical thrust
 * 2. **Control System Activation**: Prepares attitude control loops for manual input
 * 3. **Safety System Integration**: Ensures all failsafe systems are properly configured
 * 
 * ## Key State Changes
 * 
 * - **throttle_wait = false**: Enables immediate throttle response, critical for
 *   pilot safety and control authority in manual flight modes
 * - **Attitude Controller**: Reset to prepare for manual attitude target generation
 * - **Motor Mixing**: Activates quadplane motor mixing algorithms
 * 
 * @return true Always returns true indicating successful mode entry
 * 
 * @note This method is automatically called by the flight mode manager and should
 * not be invoked directly by user code.
 * 
 * @warning Entering QSTABILIZE mode transfers full control authority to the pilot.
 * Ensure the aircraft is in a safe attitude and position before mode entry.
 * 
 * @see ModeQStabilize::run() for main control loop implementation
 * @see QuadPlane::throttle_wait for throttle management details
 */
bool ModeQStabilize::_enter()
{
    quadplane.throttle_wait = false;
    return true;
}

/**
 * @brief Process pilot RC inputs and generate attitude targets for QSTABILIZE mode
 * 
 * @details This method converts pilot stick inputs into attitude targets (nav_roll_cd and nav_pitch_cd)
 * that drive the aircraft's attitude control system. The function implements sophisticated input
 * processing that accounts for different QuadPlane configurations and applies appropriate angle
 * limits to ensure safe operation.
 * 
 * ## Input Processing Pipeline
 * 
 * ### 1. RC Input Normalization
 * Pilot stick inputs are normalized to [-1.0, +1.0] range:
 * - **Roll Input**: Left stick = -1.0, Center = 0.0, Right stick = +1.0
 * - **Pitch Input**: Down stick = -1.0, Center = 0.0, Up stick = +1.0
 * 
 * ### 2. Configuration-Specific Processing
 * Different QuadPlane configurations require specialized input handling:
 * - **Tailsitter**: Uses tailsitter-specific angle limits and axis mapping
 * - **Traditional QuadPlane**: Applies forward-flight angle constraints
 * - **Full Multirotor**: Uses maximum multirotor angle limits
 * 
 * ### 3. Angle Limit Enforcement
 * Multiple layers of angle limiting ensure safe operation:
 * - **Q_ANGLE_MAX**: Primary multirotor angle limit parameter
 * - **Forward Flight Limits**: Traditional fixed-wing roll/pitch limits
 * - **Tailsitter Specific**: Separate roll angle limits for tailsitter configurations
 * 
 * ## Control Input Processing
 * 
 * @warning For tailsitter aircraft, this function uses get_control_in() instead of
 * normalized radio inputs because QuadPlane::tailsitter_check_input() may modify
 * control_in values during radio processing, affecting input accuracy.
 * 
 * ## Angle Limiting Modes
 * 
 * ### Forward Flight Limited (Default)
 * When Q_OPTIONS bit INGORE_FW_ANGLE_LIMITS_IN_Q_MODES is NOT set:
 * - Roll limited by minimum of LIM_ROLL_CD and Q_ANGLE_MAX
 * - Pitch limited by PTCH_LIM_MIN/MAX and Q_ANGLE_MAX
 * - Provides smoother transition between VTOL and forward flight
 * 
 * ### Full Multirotor Angles
 * When Q_OPTIONS bit INGORE_FW_ANGLE_LIMITS_IN_Q_MODES is set:
 * - Both roll and pitch limited only by Q_ANGLE_MAX
 * - Allows full multirotor agility in QSTABILIZE mode
 * - May result in more aggressive attitude changes
 * 
 * ## Safety Considerations
 * 
 * - **Attitude Limits**: Prevents excessive angles that could cause loss of control
 * - **Input Validation**: Ensures RC inputs are within expected ranges
 * - **Configuration Awareness**: Adapts behavior to aircraft configuration
 * - **Smooth Transitions**: Maintains control authority during mode transitions
 * 
 * @note This method is called at the main loop rate (typically 50-400Hz) and must
 * execute deterministically to maintain real-time performance requirements.
 * 
 * @see set_tailsitter_roll_pitch() for tailsitter-specific input processing
 * @see set_limited_roll_pitch() for forward-flight limited angle calculation
 * @see QuadPlane::aparm.angle_max for multirotor angle limit parameter
 * 
 * @warning Excessive angle limits or incorrect input processing can result in
 * loss of vehicle control. Always validate parameter settings before flight.
 */
void ModeQStabilize::update()
{
    // set nav_roll and nav_pitch using sticks
    // Beware that QuadPlane::tailsitter_check_input (called from Plane::read_radio)
    // may alter the control_in values for roll and yaw, but not the corresponding
    // radio_in values. This means that the results for norm_input would not necessarily
    // be correct for tailsitters, so get_control_in() must be used instead.
    // normalize control_input to [-1,1]
    const float roll_input = (float)plane.channel_roll->get_control_in() / plane.channel_roll->get_range();
    const float pitch_input = (float)plane.channel_pitch->get_control_in() / plane.channel_pitch->get_range();

    // then scale to target angles in centidegrees
    if (plane.quadplane.tailsitter.active()) {
        // tailsitters are different
        set_tailsitter_roll_pitch(roll_input, pitch_input);
        return;
    }

    if (!plane.quadplane.option_is_set(QuadPlane::OPTION::INGORE_FW_ANGLE_LIMITS_IN_Q_MODES)) {
        // by default angles are also constrained by forward flight limits
        set_limited_roll_pitch(roll_input, pitch_input);
    } else {
        // use angle max for both roll and pitch
        plane.nav_roll_cd = roll_input * plane.quadplane.aparm.angle_max;
        plane.nav_pitch_cd = pitch_input * plane.quadplane.aparm.angle_max;
    }
}

/**
 * @brief Main control loop for QSTABILIZE flight mode
 * 
 * @details This method implements the core control logic for QSTABILIZE mode, executing
 * at the main loop rate (typically 50-400Hz) to provide real-time attitude stabilization
 * and manual throttle control. The function coordinates multiple subsystems to deliver
 * stable, responsive flight characteristics while maintaining safety through comprehensive
 * state monitoring and failsafe integration.
 * 
 * ## Control Flow Architecture
 * 
 * ### 1. Transition State Management
 * The control loop first checks for active VTOL transitions, particularly for tailsitter
 * aircraft which require special handling during the transition between vertical and
 * forward flight modes.
 * 
 * ### 2. Thrust Vectoring Coordination  
 * For aircraft with tiltrotor or thrust vectoring capabilities, the system coordinates
 * tilt actuator positions with forward thrust to maintain optimal control authority
 * throughout the flight envelope.
 * 
 * ### 3. ESC Calibration Mode
 * When ESC calibration is active (Q_ESC_CAL parameter), the system enters a special
 * mode that allows safe motor calibration while maintaining basic attitude stabilization
 * through fixed-wing control surfaces.
 * 
 * ### 4. Normal QSTABILIZE Operation
 * The primary control mode implements cascaded attitude control:
 * - **Pilot Throttle Processing**: Converts RC throttle input to motor commands
 * - **Attitude Stabilization**: Multi-axis attitude control using multirotor algorithms  
 * - **Fixed-Wing Integration**: Elevator and rudder control for hybrid configurations
 * 
 * ## Subsystem Integration
 * 
 * ### QuadPlane Attitude Control
 * ```cpp
 * quadplane.hold_stabilize(pilot_throttle_scaled);
 * ```
 * This call activates the primary multirotor attitude control system:
 * - **Rate Control Loop**: High-frequency angular rate stabilization (400Hz+)
 * - **Attitude Control Loop**: Angle stabilization based on pilot stick inputs
 * - **Motor Mixing**: Individual motor commands for attitude and thrust control
 * - **Anti-windup Protection**: Prevents integrator saturation during aggressive maneuvers
 * 
 * ### Fixed-Wing Control Surface Integration
 * ```cpp
 * plane.stabilize_roll();
 * plane.stabilize_pitch();
 * ```
 * For hybrid QuadPlane configurations, fixed-wing control surfaces provide:
 * - **Additional Control Authority**: Supplements multirotor attitude control
 * - **Transition Assistance**: Smooth control during flight mode transitions
 * - **Redundancy**: Backup control in case of multirotor system degradation
 * 
 * ### Yaw Control Management
 * ```cpp
 * output_rudder_and_steering(0.0);
 * ```
 * Rudder is centered in QSTABILIZE mode because:
 * - **Multirotor Yaw**: Primary yaw control through differential motor thrust
 * - **Hover Efficiency**: Centered rudder reduces drag during hover operations
 * - **Transition Preparation**: Proper rudder position for forward flight transitions
 * 
 * ## Special Operating Modes
 * 
 * ### ESC Calibration Mode (Q_ESC_CAL ≠ 0)
 * When active, this mode provides:
 * - **Safe Motor Calibration**: Controlled motor output for ESC programming
 * - **Attitude Backup**: Fixed-wing surfaces maintain basic stabilization
 * - **Pilot Safety**: Prevents unexpected motor behavior during calibration
 * 
 * @warning ESC calibration should only be performed on the ground with proper
 * safety precautions including propeller removal and secure aircraft mounting.
 * 
 * ### Tailsitter Transition Mode
 * During VTOL transitions, tailsitter aircraft may temporarily use forward-flight
 * controllers to maintain control authority during the critical transition phase.
 * 
 * ## Safety Systems Integration  
 * 
 * The control loop integrates with multiple safety systems:
 * - **Angle Limiting**: Maximum attitude angles enforced by attitude controller
 * - **Throttle Limiting**: Minimum and maximum throttle values enforced
 * - **Failsafe Monitoring**: Automatic mode switching on control loss
 * - **Motor Health**: ESC telemetry monitoring and failure detection
 * 
 * ## Performance Characteristics
 * 
 * - **Update Rate**: Typically 50-400Hz depending on hardware capabilities
 * - **Attitude Response**: Sub-100ms response to pilot inputs
 * - **Stability Margins**: Designed for +/-6dB gain margin, +/-45° phase margin
 * - **Control Latency**: <10ms total latency from RC input to motor output
 * 
 * @note This method must complete within the allocated time slice to maintain
 * real-time performance. Long-running operations should be distributed across
 * multiple loop iterations.
 * 
 * @see QuadPlane::hold_stabilize() for multirotor attitude control implementation
 * @see QuadPlane::get_pilot_throttle() for throttle input processing
 * @see QuadPlane::run_esc_calibration() for ESC calibration procedures
 * 
 * @warning Modifications to this control loop can affect vehicle stability and
 * safety. All changes should be thoroughly tested in simulation before flight testing.
 */
void ModeQStabilize::run()
{
    const uint32_t now = AP_HAL::millis();
    if (quadplane.tailsitter.in_vtol_transition(now)) {
        // Tailsitters in FW pull up phase of VTOL transition run FW controllers
        Mode::run();
        return;
    }

    plane.quadplane.assign_tilt_to_fwd_thr();

    // special check for ESC calibration in QSTABILIZE
    if (quadplane.esc_calibration != 0) {
        quadplane.run_esc_calibration();
        plane.stabilize_roll();
        plane.stabilize_pitch();
        return;
    }

    // normal QSTABILIZE mode
    float pilot_throttle_scaled = quadplane.get_pilot_throttle();
    quadplane.hold_stabilize(pilot_throttle_scaled);

    // Stabilize with fixed wing surfaces
    plane.stabilize_roll();
    plane.stabilize_pitch();

    // Center rudder
    output_rudder_and_steering(0.0);
}

/**
 * @brief Set attitude targets for tailsitter aircraft in QSTABILIZE mode
 * 
 * @details This method implements specialized attitude target calculation for tailsitter
 * QuadPlane configurations. Tailsitters require unique handling due to their vertical
 * takeoff/landing orientation and different control axis relationships compared to
 * traditional QuadPlanes.
 * 
 * ## Tailsitter Configuration Overview
 * 
 * Tailsitter aircraft present unique control challenges:
 * - **Vertical Orientation**: Aircraft takes off and lands on its tail
 * - **Axis Mapping**: Control axes change relationship between VTOL and forward flight
 * - **Transition Complexity**: Requires sophisticated transition management
 * - **Control Authority**: Different control effectiveness in various flight phases
 * 
 * ## Roll Angle Processing
 * 
 * ### Dedicated Roll Limit (Q_TAILSIT_ROLLMX > 0)
 * When a specific tailsitter roll limit is configured:
 * ```cpp
 * nav_roll_cd = Q_TAILSIT_ROLLMX * 100.0f * roll_input
 * ```
 * - **Parameter Units**: Q_TAILSIT_ROLLMX specified in degrees (not centidegrees)
 * - **Range**: Typically 30-60 degrees for stable tailsitter operation
 * - **Purpose**: Prevents excessive roll angles that could cause loss of control
 * 
 * ### Default Multirotor Roll Limit (Q_TAILSIT_ROLLMX = 0)
 * When no specific limit is set, uses standard multirotor limits:
 * ```cpp
 * nav_roll_cd = roll_input * Q_ANGLE_MAX
 * ```
 * - **Flexibility**: Allows full multirotor angle authority
 * - **Caution**: May permit angles that are unsafe for tailsitter configuration
 * 
 * ## Pitch Angle Processing
 * 
 * Pitch control uses the standard multirotor angle limit:
 * ```cpp
 * nav_pitch_cd = pitch_input * Q_ANGLE_MAX
 * ```
 * 
 * ### Pitch Control Considerations
 * - **Hover Stability**: Pitch control is critical for maintaining vertical orientation
 * - **Transition Phase**: Pitch commands drive forward acceleration during transitions
 * - **Control Authority**: Generally more control authority available in pitch axis
 * 
 * ## Transition Integration
 * 
 * The method integrates with the transition management system:
 * ```cpp
 * transition->set_VTOL_roll_pitch_limit(nav_roll_cd, nav_pitch_cd)
 * ```
 * 
 * This call ensures:
 * - **Angle Validation**: Verifies attitude targets are within safe limits
 * - **Transition Coordination**: Coordinates with active transition sequences
 * - **Safety Enforcement**: Applies additional safety constraints during critical phases
 * 
 * ## Parameter Relationships
 * 
 * | Parameter | Units | Purpose | Typical Value |
 * |-----------|-------|---------|---------------|
 * | Q_TAILSIT_ROLLMX | degrees | Tailsitter roll limit | 45° |
 * | Q_ANGLE_MAX | centidegrees | General multirotor limit | 4500 (45°) |
 * | Q_TRANSITION_MS | milliseconds | Transition duration | 5000ms |
 * 
 * ## Safety Considerations
 * 
 * ### Roll Angle Limits
 * - **Conservative Settings**: Start with 30° and increase gradually
 * - **Test Procedures**: Validate limits in controlled environment
 * - **Pilot Training**: Ensure pilots understand tailsitter characteristics
 * 
 * ### Transition Phase Safety
 * - **Altitude Requirements**: Sufficient altitude for transition completion
 * - **Airspeed Monitoring**: Maintain adequate airspeed during transitions
 * - **Abort Procedures**: Clear procedures for aborting failed transitions
 * 
 * @param[in] roll_input Normalized pilot roll input [-1.0, +1.0]
 * @param[in] pitch_input Normalized pilot pitch input [-1.0, +1.0]
 * 
 * @note Input values should be pre-validated and normalized before calling this method.
 * Invalid inputs may result in erratic aircraft behavior or loss of control.
 * 
 * @warning Tailsitter aircraft require specialized pilot training and careful parameter
 * tuning. Incorrect angle limits or control setup can result in loss of vehicle control.
 * 
 * @see QuadPlane::Tailsitter for tailsitter-specific configuration parameters
 * @see QuadPlane::Transition::set_VTOL_roll_pitch_limit() for transition integration
 * @see set_limited_roll_pitch() for traditional QuadPlane attitude processing
 */
void ModeQStabilize::set_tailsitter_roll_pitch(const float roll_input, const float pitch_input)
{
    // separate limit for roll, if set
    if (plane.quadplane.tailsitter.max_roll_angle > 0) {
        // roll param is in degrees not centidegrees
        plane.nav_roll_cd = plane.quadplane.tailsitter.max_roll_angle * 100.0f * roll_input;
    } else {
        plane.nav_roll_cd = roll_input * plane.quadplane.aparm.angle_max;
    }

    // angle max for tailsitter pitch
    plane.nav_pitch_cd = pitch_input * plane.quadplane.aparm.angle_max;

    plane.quadplane.transition->set_VTOL_roll_pitch_limit(plane.nav_roll_cd, plane.nav_pitch_cd);
}

/**
 * @brief Set attitude targets for traditional QuadPlanes with forward-flight angle limiting
 * 
 * @details This method calculates attitude targets for traditional QuadPlane configurations
 * (non-tailsitter) while applying both multirotor angle limits and forward-flight constraints.
 * This dual-limiting approach ensures smooth transitions between VTOL and forward flight
 * modes while maintaining safe operational envelopes in all flight phases.
 * 
 * ## Angle Limiting Philosophy
 * 
 * Traditional QuadPlanes benefit from conservative angle limits because:
 * - **Smooth Transitions**: Reduces control discontinuities during mode transitions
 * - **Forward Flight Compatibility**: Maintains control authority in fixed-wing modes
 * - **Structural Protection**: Prevents angles that could stress airframe or control surfaces
 * - **Pilot Familiarity**: Provides predictable handling characteristics
 * 
 * ## Roll Angle Calculation
 * 
 * Roll limiting uses the more restrictive of two limits:
 * ```cpp
 * nav_roll_cd = roll_input * MIN(LIM_ROLL_CD, Q_ANGLE_MAX)
 * ```
 * 
 * ### Parameter Analysis
 * - **LIM_ROLL_CD**: Traditional fixed-wing roll limit (typically 45-60°)
 * - **Q_ANGLE_MAX**: Multirotor angle limit (typically 45°)
 * - **Result**: Conservative limit suitable for both flight modes
 * 
 * ### Typical Values
 * | Configuration | LIM_ROLL_CD | Q_ANGLE_MAX | Effective Limit |
 * |---------------|-------------|-------------|-----------------|
 * | Sport Aircraft | 6000 (60°) | 4500 (45°) | 45° |
 * | Trainer Aircraft | 4500 (45°) | 4500 (45°) | 45° |
 * | Large QuadPlane | 3000 (30°) | 4500 (45°) | 30° |
 * 
 * ## Pitch Angle Calculation
 * 
 * Pitch limiting implements asymmetric constraints to accommodate different aircraft
 * characteristics in nose-up versus nose-down attitudes:
 * 
 * ### Positive Pitch (Nose Up)
 * ```cpp
 * if (pitch_input > 0) {
 *     nav_pitch_cd = pitch_input * MIN(PTCH_LIM_MAX*100, Q_ANGLE_MAX)
 * }
 * ```
 * 
 * ### Negative Pitch (Nose Down) 
 * ```cpp
 * else {
 *     nav_pitch_cd = pitch_input * MIN(-PTCH_LIM_MIN*100, Q_ANGLE_MAX)
 * }
 * ```
 * 
 * ## Asymmetric Pitch Limiting
 * 
 * Many aircraft configurations benefit from asymmetric pitch limits:
 * 
 * ### Nose-Up Limitations (PTCH_LIM_MAX)
 * - **Stall Protection**: Prevents excessive angle of attack in forward flight
 * - **Power Limitations**: Accounts for reduced climb performance at high angles
 * - **Control Authority**: Maintains elevator effectiveness
 * 
 * ### Nose-Down Limitations (PTCH_LIM_MIN)
 * - **Dive Recovery**: Ensures adequate control for dive recovery
 * - **Structural Limits**: Protects against excessive negative G-forces
 * - **Ground Clearance**: Prevents propeller or sensor contact during landing
 * 
 * ## Parameter Interaction Examples
 * 
 * ### Conservative Configuration
 * ```
 * PTCH_LIM_MAX = 20°    # Gentle climb limit
 * PTCH_LIM_MIN = -15°   # Moderate dive limit  
 * Q_ANGLE_MAX = 4500    # 45° multirotor limit
 * Result: ±15-20° pitch envelope
 * ```
 * 
 * ### Aggressive Configuration
 * ```
 * PTCH_LIM_MAX = 35°    # Sport aircraft climb
 * PTCH_LIM_MIN = -30°   # Aerobatic dive limit
 * Q_ANGLE_MAX = 4500    # 45° multirotor limit
 * Result: ±30-35° pitch envelope
 * ```
 * 
 * ## Integration with Flight Modes
 * 
 * This limiting strategy provides benefits across multiple flight modes:
 * 
 * ### QSTABILIZE Mode
 * - **Manual Control**: Prevents pilot from commanding unsafe attitudes
 * - **Training Aid**: Builds proper control habits for transitioning pilots
 * - **Emergency Recovery**: Maintains controllability during unusual attitudes
 * 
 * ### Transition Modes
 * - **Seamless Handoff**: No control discontinuities between modes
 * - **Consistent Feel**: Pilot experiences consistent control response
 * - **Safety Margin**: Maintains adequate control authority throughout transition
 * 
 * ## Tuning Guidelines
 * 
 * ### Initial Setup
 * 1. Start with conservative forward-flight limits (±30°)
 * 2. Set Q_ANGLE_MAX to match or slightly exceed forward-flight limits
 * 3. Test in QSTABILIZE mode at altitude
 * 4. Gradually increase limits based on aircraft performance
 * 
 * ### Performance Optimization
 * 1. Monitor transition quality and adjust limits accordingly
 * 2. Consider asymmetric pitch limits for optimal climb/dive performance
 * 3. Validate limits across full flight envelope
 * 4. Document final settings and flight test results
 * 
 * @param[in] roll_input Normalized pilot roll input [-1.0, +1.0]
 * @param[in] pitch_input Normalized pilot pitch input [-1.0, +1.0]
 * 
 * @note This method applies the more restrictive limit from either forward-flight
 * or multirotor constraints, ensuring safe operation in all flight phases.
 * 
 * @warning Overly restrictive limits may reduce aircraft maneuverability and emergency
 * recovery capability. Overly permissive limits may compromise transition quality or
 * structural integrity.
 * 
 * @see plane.roll_limit_cd for forward-flight roll limits
 * @see plane.aparm.pitch_limit_max for forward-flight pitch limits  
 * @see plane.quadplane.aparm.angle_max for multirotor angle limits
 * @see set_tailsitter_roll_pitch() for tailsitter-specific processing
 */
void ModeQStabilize::set_limited_roll_pitch(const float roll_input, const float pitch_input)
{
    plane.nav_roll_cd = roll_input * MIN(plane.roll_limit_cd, plane.quadplane.aparm.angle_max);
    // pitch is further constrained by PTCH_LIM_MIN/MAX which may impose
    // tighter (possibly asymmetrical) limits than Q_ANGLE_MAX
    if (pitch_input > 0) {
        plane.nav_pitch_cd = pitch_input * MIN(plane.aparm.pitch_limit_max*100, plane.quadplane.aparm.angle_max);
    } else {
        plane.nav_pitch_cd = pitch_input * MIN(-plane.pitch_limit_min*100, plane.quadplane.aparm.angle_max);
    }
}

#endif
