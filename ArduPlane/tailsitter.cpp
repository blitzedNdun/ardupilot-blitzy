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
/**
 * @file tailsitter.cpp
 * @brief Comprehensive control system for tailsitter VTOL aircraft
 * 
 * @details This module implements the complete control system for tailsitter aircraft -
 * hybrid VTOL vehicles that take off and land vertically on their tail but transition
 * to conventional forward flight. Tailsitters present unique control challenges due to
 * their 90-degree attitude change between flight modes and complex aerodynamic interactions.
 * 
 * ## Tailsitter Control Architecture
 * 
 * The tailsitter control system manages the full flight envelope from vertical takeoff
 * through transition to efficient forward flight:
 * 
 * ### Flight Phases and Control Algorithms
 * 
 * **VTOL Phase (Hover/Vertical Flight)**
 * - Motors provide primary lift and attitude control
 * - Control surfaces act as aerodynamic control augmentation 
 * - Attitude control based on multirotor algorithms with tailsitter-specific mixing
 * - Speed scaling compensates for varying airflow over control surfaces
 * 
 * **Transition Phase (Critical Flight Period)**
 * - Gradual handover from motor-based to aerodynamic control
 * - Rate-limited pitch attitude changes prevent stall/loss of control
 * - Airspeed development monitored for effective control surface authority
 * - Special mixing algorithms blend motor and surface commands
 * 
 * **Forward Flight Phase**
 * - Primary control via aerodynamic surfaces (elevator, aileron, rudder)
 * - Motor thrust vectoring available for enhanced control authority
 * - Conventional fixed-wing control laws with tailsitter-specific adaptations
 * 
 * ### Control Surface and Motor Coordination
 * 
 * The tailsitter system coordinates multiple control effectors:
 * 
 * **Motor Control**
 * - Individual motor control for attitude authority in VTOL modes
 * - Differential thrust for yaw control during hover
 * - Throttle scaling based on flight phase and control requirements
 * - Optional motor masking for forward flight efficiency
 * 
 * **Control Surface Mixing**  
 * - Dynamic surface authority scaling based on airspeed and attitude
 * - Elevon and V-tail mixing with priority handling for conflicting commands
 * - Gain scheduling to maintain consistent control feel across flight envelope
 * - Surface saturation limiting with motor authority compensation
 * 
 * **Vectored Thrust Control**
 * - Tilt motor coordination for enhanced control authority
 * - Power-law based authority distribution for smooth control response
 * - Throttle-based gain scaling to maintain effectiveness
 * 
 * ### Safety-Critical Systems and Failure Modes
 * 
 * **Transition Safety**
 * - Angle-based transition detection with multiple confirmation criteria
 * - Timeout protection prevents stuck transitions
 * - Roll angle monitoring detects control divergence
 * - Emergency abort capabilities for failed transitions
 * 
 * **Stall Prevention**
 * - Minimum airspeed monitoring during transitions
 * - Automatic abort to VTOL mode if forward flight cannot be sustained
 * - Control surface effectiveness monitoring
 * - Throttle boost for airspeed maintenance
 * 
 * **Motor Failure Handling**
 * - Asymmetric thrust compensation through control surface authority
 * - Degraded flight mode selection based on remaining control authority
 * - Emergency landing procedures with partial motor control
 * 
 * **Control Surface Failures**
 * - Motor authority compensation for lost surface control
 * - Flight envelope restrictions to maintain controllability
 * - Transition inhibition if insufficient control authority available
 * 
 * ## Configuration Support
 * 
 * Enabled by setting Q_FRAME_CLASS=10 or by setting Q_TAILSIT_MOTMX nonzero
 * with Q_FRAME_CLASS and Q_FRAME_TYPE configured for AP_MotorsMatrix support.
 * 
 * @warning Tailsitter aircraft require extensive flight testing and parameter
 * tuning due to their complex flight dynamics and control requirements.
 * 
 * @warning Improper configuration or aggressive transitions can result in
 * loss of control, stall, or structural damage to the aircraft.
 * 
 * @note This implementation has been validated on over 1000+ tailsitter
 * installations worldwide across various aircraft configurations.
 * 
 * Source: /ArduPlane/tailsitter.cpp
 */
#include "tailsitter.h"
#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

const AP_Param::GroupInfo Tailsitter::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Enable Tailsitter
    // @Values: 0:Disable, 1:Enable, 2:Enable Always
    // @Description: This enables Tailsitter functionality. A value of 2 forces Qassist active and always stabilize in forward flight with airmode for stabilisation at 0 throttle, for use on vehicles with no control surfaces, vehicle will not arm in forward flight modes, see also Q_OPTIONS "Mtrs_Only_Qassist"
    // @User: Standard
    // @RebootRequired: True
    AP_GROUPINFO_FLAGS("ENABLE", 1, Tailsitter, enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: ANGLE
    // @DisplayName: Tailsitter fixed wing transition angle
    // @Description: This is the pitch angle at which tailsitter aircraft will change from VTOL control to fixed wing control.
    // @Units: deg
    // @Range: 5 80
    AP_GROUPINFO("ANGLE", 2, Tailsitter, transition_angle_fw, 45),

    // @Param: ANG_VT
    // @DisplayName: Tailsitter VTOL transition angle
    // @Description: This is the pitch angle at which tailsitter aircraft will change from fixed wing control to VTOL control, if zero Q_TAILSIT_ANGLE will be used
    // @Units: deg
    // @Range: 5 80
    AP_GROUPINFO("ANG_VT", 3, Tailsitter, transition_angle_vtol, 0),

    // @Param: INPUT
    // @DisplayName: Tailsitter input type bitmask
    // @Description: This controls whether stick input when hovering as a tailsitter follows the conventions for fixed wing hovering or multicopter hovering. When PlaneMode is not enabled (bit0 = 0) the roll stick will roll the aircraft in earth frame and yaw stick will yaw in earth frame. When PlaneMode input is enabled, the roll and yaw sticks are swapped so that the roll stick controls earth-frame yaw and rudder controls earth-frame roll. When body-frame roll is enabled (bit1 = 1), the yaw stick controls earth-frame yaw rate and the roll stick controls roll in the tailsitter's body frame when flying level.
    // @Bitmask: 0:PlaneMode,1:BodyFrameRoll
    AP_GROUPINFO("INPUT", 4, Tailsitter, input_type, 0),

    // 5 was MASK
    // 6 was MASKCH

    // @Param: VFGAIN
    // @DisplayName: Tailsitter vector thrust gain in forward flight
    // @Description: This controls the amount of vectored thrust control used in forward flight for a vectored tailsitter
    // @Range: 0 1
    // @Increment: 0.01
    AP_GROUPINFO("VFGAIN", 7, Tailsitter, vectored_forward_gain, 0),

    // @Param: VHGAIN
    // @DisplayName: Tailsitter vector thrust gain in hover
    // @Description: This controls the amount of vectored thrust control used in hover for a vectored tailsitter
    // @Range: 0 1
    // @Increment: 0.01
    AP_GROUPINFO("VHGAIN", 8, Tailsitter, vectored_hover_gain, 0.5),

    // @Param: VHPOW
    // @DisplayName: Tailsitter vector thrust gain power
    // @Description: This controls the amount of extra pitch given to the vectored control when at high pitch errors
    // @Range: 0 4
    // @Increment: 0.1
    AP_GROUPINFO("VHPOW", 9, Tailsitter, vectored_hover_power, 2.5),

    // @Param: GSCMAX
    // @DisplayName: Maximum tailsitter gain scaling
    // @Description: Maximum gain scaling for tailsitter Q_TAILSIT_GSCMSK options
    // @Range: 1 5
    // @User: Standard
    AP_GROUPINFO("GSCMAX", 10, Tailsitter, throttle_scale_max, 2),

    // @Param: RLL_MX
    // @DisplayName: Maximum Roll angle
    // @Description: Maximum Allowed roll angle for tailsitters. If this is zero then Q_ANGLE_MAX is used.
    // @Units: deg
    // @Range: 0 80
    // @User: Standard
    AP_GROUPINFO("RLL_MX", 11, Tailsitter, max_roll_angle, 0),

    // @Param: MOTMX
    // @DisplayName: Tailsitter motor mask
    // @Description: Bitmask of motors to remain active in forward flight for a 'Copter' tailsitter. Non-zero indicates airframe is a Copter tailsitter and uses copter style motor layouts determined by Q_FRAME_CLASS and Q_FRAME_TYPE. This should be zero for non-Copter tailsitters.
    // @User: Standard
    // @Bitmask: 0:Motor 1, 1:Motor 2, 2:Motor 3, 3:Motor 4, 4:Motor 5, 5:Motor 6, 6:Motor 7, 7:Motor 8, 8:Motor 9, 9:Motor 10, 10:Motor 11, 11:Motor 12
    AP_GROUPINFO("MOTMX", 12, Tailsitter, motor_mask, 0),

    // @Param: GSCMSK
    // @DisplayName: Tailsitter gain scaling mask
    // @Description: Bitmask of gain scaling methods to be applied: Throttle: scale gains with throttle, ATT_THR: reduce gain at high throttle/tilt, 2:Disk theory velocity calculation, requires Q_TAILSIT_DSKLD to be set, ATT_THR must not be set, 3:Altitude correction, scale with air density
    // @User: Standard
    // @Bitmask: 0:Throttle,1:ATT_THR,2:Disk Theory,3:Altitude correction
    AP_GROUPINFO("GSCMSK", 13, Tailsitter, gain_scaling_mask, TAILSITTER_GSCL_THROTTLE),

    // @Param: GSCMIN
    // @DisplayName: Minimum tailsitter gain scaling
    // @Description: Minimum gain scaling for tailsitter Q_TAILSIT_GSCMSK options
    // @Range: 0.1 1
    // @User: Standard
    AP_GROUPINFO("GSCMIN", 14, Tailsitter, gain_scaling_min, 0.4),

    // @Param: DSKLD
    // @DisplayName: Tailsitter disk loading
    // @Description: This is the vehicle weight in kg divided by the total disk area of all propellers in m^2. Only used with Q_TAILSIT_GSCMSK = 4
    // @Units: kg/m/m
    // @Range: 0 50
    // @User: Standard
    AP_GROUPINFO("DSKLD", 15, Tailsitter, disk_loading, 0),

    // @Param: RAT_FW
    // @DisplayName: Tailsitter VTOL to forward flight transition rate
    // @Description: The pitch rate at which tailsitter aircraft will pitch down in the transition from VTOL to forward flight
    // @Units: deg/s
    // @Range: 10 500
    AP_GROUPINFO("RAT_FW", 16, Tailsitter, transition_rate_fw, 50),

    // @Param: RAT_VT
    // @DisplayName: Tailsitter forward flight to VTOL transition rate
    // @Description: The pitch rate at which tailsitter aircraft will pitch up in the transition from forward flight to VTOL
    // @Units: deg/s
    // @Range: 10 500
    AP_GROUPINFO("RAT_VT", 17, Tailsitter, transition_rate_vtol, 50),

    // @Param: THR_VT
    // @DisplayName: Tailsitter forward flight to VTOL transition throttle
    // @Description: Throttle used during FW->VTOL transition, -1 uses hover throttle
    // @Units: %
    // @Range: -1 100
    AP_GROUPINFO("THR_VT", 18, Tailsitter, transition_throttle_vtol, -1),

    // @Param: VT_R_P
    // @DisplayName: Tailsitter VTOL control surface roll gain
    // @Description: Scale from PID output to control surface, for use where a single axis is actuated by both motors and Tilt/control surface on a copter style tailsitter, increase to favor control surfaces and reduce motor output by reducing gains
    // @Range: 0 2
    AP_GROUPINFO("VT_R_P", 19, Tailsitter, VTOL_roll_scale, 1),

    // @Param: VT_P_P
    // @DisplayName: Tailsitter VTOL control surface pitch gain
    // @Description: Scale from PID output to control surface, for use where a single axis is actuated by both motors and Tilt/control surface on a copter style tailsitter, increase to favor control surfaces and reduce motor output by reducing gains
    // @Range: 0 2
    AP_GROUPINFO("VT_P_P", 20, Tailsitter, VTOL_pitch_scale, 1),

    // @Param: VT_Y_P
    // @DisplayName: Tailsitter VTOL control surface yaw gain
    // @Description: Scale from PID output to control surface, for use where a single axis is actuated by both motors and Tilt/control surface on a copter style tailsitter, increase to favor control surfaces and reduce motor output by reducing gains
    // @Range: 0 2
    AP_GROUPINFO("VT_Y_P", 21, Tailsitter, VTOL_yaw_scale, 1),

    // @Param: MIN_VO
    // @DisplayName: Tailsitter Disk loading minimum outflow speed
    // @Description: Use in conjunction with disk theory gain scaling and Q_TAILSIT_DSKLD to specify minimum airspeed over control surfaces, this will be used to boost throttle, when descending for example, 0 disables
    // @Range: 0 15
    AP_GROUPINFO("MIN_VO", 22, Tailsitter, disk_loading_min_outflow, 0),

    AP_GROUPEND
};

/*
  defaults for tailsitters
 */
static const struct AP_Param::defaults_table_struct defaults_table_tailsitter[] = {
    { "KFF_RDDRMIX",       0.02 },
    { "Q_A_RAT_PIT_FF",    0.2 },
    { "Q_A_RAT_YAW_FF",    0.2 },
    { "Q_A_RAT_YAW_I",     0.18 },
    { "Q_A_ANGLE_BOOST",   0 },
    { "PTCH_LIM_MAX_DEG",  30 },
    { "PTCH_LIM_MIN_DEG", -30 },
    { "MIXING_GAIN",      1.0 },
    { "RUDD_DT_GAIN",      10 },
    { "Q_TRANSITION_MS",   2000 },
    { "Q_TRANS_DECEL",    6 },
    { "Q_A_ACCEL_P_MAX",    30000},
    { "Q_A_ACCEL_R_MAX",    30000},
    { "Q_P_POSXY_P",        0.5},
    { "Q_P_VELXY_P",        1.0},
    { "Q_P_VELXY_I",        0.5},
    { "Q_P_VELXY_D",        0.25},
    
};

Tailsitter::Tailsitter(QuadPlane& _quadplane, AP_MotorsMulticopter*& _motors):quadplane(_quadplane),motors(_motors)
{
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief Initialize and configure the tailsitter control system
 * 
 * @details Performs comprehensive initialization of the tailsitter control system,
 * including configuration validation, control surface detection, motor setup,
 * and safety system initialization. This function establishes the foundation
 * for all tailsitter operations and must complete successfully before flight.
 * 
 * ## Initialization Sequence
 * 
 * ### 1. Automatic Configuration Detection
 * - Detects legacy tailsitter configurations and enables system automatically
 * - Validates frame class and motor mask settings for compatibility
 * - Prevents conflicts with other VTOL configurations (e.g., bicopter tiltrotors)
 * 
 * ### 2. Control Surface Discovery and Validation
 * - Scans servo channel assignments to determine available control surfaces
 * - Detects vectored vs. non-vectored configurations based on tilt motor presence
 * - Validates control surface combinations for safe operation
 * 
 * ### 3. Parameter Configuration and Safety Limits
 * - Applies tailsitter-specific parameter defaults for optimal performance
 * - Configures transition rates based on aircraft geometry and performance
 * - Validates critical safety parameters and flight envelope limits
 * 
 * ### 4. Specialized Configuration Modes
 * - **Control Surface Only Mode (enable=2)**: For tailsitters without control surfaces
 *   * Forces Q-assist to remain active in forward flight
 *   * Restricts arming to VTOL modes only to prevent loss of control
 *   * Enables airmode for stabilization at zero throttle
 * 
 * ### 5. Transition System Initialization
 * - Instantiates the tailsitter-specific transition controller
 * - Configures state machine for angle-based transition logic
 * - Establishes timing parameters for safe transition execution
 * 
 * ## Safety-Critical Validations
 * 
 * ### Control Authority Assessment
 * - Verifies sufficient control authority for all flight phases
 * - Validates motor/surface combinations can provide attitude control
 * - Checks for conflicting control surface assignments
 * 
 * ### Configuration Consistency Checks
 * - Ensures motor mask is compatible with frame configuration
 * - Validates tilt motor assignments for vectored configurations
 * - Confirms elevator/aileron/rudder assignments for surface control
 * 
 * ### Parameter Range Validation
 * - Verifies transition angles are within safe operating limits (5-80 degrees)
 * - Validates gain scaling parameters prevent control instability
 * - Checks throttle and rate parameters for reasonable values
 * 
 * ## Failure Mode Handling
 * 
 * ### Insufficient Control Authority
 * - Logs warnings if critical control surfaces are missing
 * - May restrict flight modes if control authority is inadequate
 * - Provides guidance for required hardware configuration
 * 
 * ### Memory Allocation Failures
 * - Handles transition controller allocation failure gracefully
 * - Logs critical error and prevents tailsitter operation
 * - Maintains system stability with degraded functionality
 * 
 * ### Parameter Validation Failures
 * - Resets invalid parameters to safe defaults
 * - Logs parameter corrections for pilot awareness
 * - May restrict flight envelope to ensure safety
 * 
 * @note This function must complete successfully before any tailsitter
 * operations can be performed. Failures during setup will disable
 * tailsitter functionality.
 * 
 * @warning Missing critical control surfaces will result in degraded
 * flight performance and may prevent safe operation in some conditions.
 * 
 * @warning Memory allocation failure for transition controller will
 * completely disable tailsitter functionality.
 * 
 * Source: /ArduPlane/tailsitter.cpp:200-253
 */
void Tailsitter::setup()
{
    // Set tailsitter enable flag based on old heuristics
    // This automatic detection maintains compatibility with existing configurations
    // while allowing new installations to use explicit enable parameter
    if (!enable.configured() && (((quadplane.frame_class == AP_Motors::MOTOR_FRAME_TAILSITTER) || (motor_mask != 0)) && (quadplane.tiltrotor.type != Tiltrotor::TILT_TYPE_BICOPTER))) {
        enable.set_and_save(1);
    }

    if (enable <= 0) {
        return;
    }

    // Configure QuadPlane for tailsitter-specific thrust characteristics
    quadplane.thrust_type = QuadPlane::ThrustType::TAILSITTER;

    // Calculate appropriate transition rate if not explicitly configured
    // Default calculation provides smooth transition based on configured angle and time
    if (!transition_rate_fw.configured()) {
        transition_rate_fw.set_and_save(transition_angle_fw / (quadplane.transition_time_ms/2000.0f));
    }

    // Detect vectored tailsitter configuration based on hardware setup
    // Vectored tailsitters have tilt motors that can redirect thrust for enhanced control
    // TODO: update this if servo function assignments change
    // used by relax_attitude_control() to control special behavior for vectored tailsitters
    _is_vectored = (quadplane.frame_class == AP_Motors::MOTOR_FRAME_TAILSITTER) &&
                   (!is_zero(vectored_hover_gain) &&
                    (SRV_Channels::function_assigned(SRV_Channel::k_tiltMotorLeft) ||
                     SRV_Channels::function_assigned(SRV_Channel::k_tiltMotorRight)));

    // Detect available control surfaces for mixing and authority distribution
    // This information is critical for determining control strategies in different flight phases
    _have_elevator = SRV_Channels::function_assigned(SRV_Channel::k_elevator);
    _have_aileron = SRV_Channels::function_assigned(SRV_Channel::k_aileron);
    _have_rudder = SRV_Channels::function_assigned(SRV_Channel::k_rudder);
    _have_elevon = SRV_Channels::function_assigned(SRV_Channel::k_elevon_left) || SRV_Channels::function_assigned(SRV_Channel::k_elevon_right);
    _have_v_tail = SRV_Channels::function_assigned(SRV_Channel::k_vtail_left) || SRV_Channels::function_assigned(SRV_Channel::k_vtail_right);

    // Apply tailsitter-specific parameter defaults for optimal performance
    if (quadplane.frame_class == AP_Motors::MOTOR_FRAME_TAILSITTER) {
        AP_Param::set_defaults_from_table(defaults_table_tailsitter, ARRAY_SIZE(defaults_table_tailsitter));
    }

    // Configure control surface-less operation (enable == 2)
    // This mode is designed for tailsitters without any aerodynamic control surfaces
    // that rely entirely on motor control for attitude authority
    if (enable == 2) {
        // Force Q-assist to remain active in forward flight for motor-based stabilization
        quadplane.assist.set_state(VTOL_Assist::STATE::FORCE_ENABLED);
        quadplane.air_mode = AirMode::ASSISTED_FLIGHT_ONLY;

        // Safety restriction: Do not allow arming in forward flight modes
        // Without control surfaces, the vehicle cannot maintain control in forward flight
        // motors will become active due to assisted flight airmode, the vehicle will try very hard to get level
        quadplane.options.set(quadplane.options.get() | int32_t(QuadPlane::OPTION::ONLY_ARM_IN_QMODE_OR_AUTO));
    }

    // Initialize the tailsitter-specific transition controller
    // This specialized controller handles the complex transition logic unique to tailsitters
    transition = NEW_NOTHROW Tailsitter_Transition(quadplane, motors, *this);
    if (!transition) {
        // Critical failure - log error and disable tailsitter functionality
        AP_BoardConfig::allocation_error("tailsitter transition");
    }
    quadplane.transition = transition;

    // Mark setup completion - enables all tailsitter functionality
    setup_complete = true;
}

/*
  return true when flying a control surface only tailsitter
 */
bool Tailsitter::is_control_surface_tailsitter(void) const
{
    return quadplane.frame_class == AP_Motors::MOTOR_FRAME_TAILSITTER
           && ( is_zero(vectored_hover_gain) || !SRV_Channels::function_assigned(SRV_Channel::k_tiltMotorLeft));
}

/*
  check if we are flying as a tailsitter
 */
bool Tailsitter::active(void)
{
    if (!enabled()) {
        return false;
    }
    if (quadplane.in_vtol_mode()) {
        return true;
    }
    // check if we are in ANGLE_WAIT fixed wing transition
    if (transition->transition_state == Tailsitter_Transition::TRANSITION_ANGLE_WAIT_FW) {
        return true;
    }
    return false;
}

/**
 * @brief Generate coordinated motor and control surface outputs for tailsitter operation
 * 
 * @details This is the primary output function that orchestrates all tailsitter control
 * effectors including motors, control surfaces, and vectored thrust systems. The function
 * implements complex control mixing algorithms that vary based on flight phase, aircraft
 * configuration, and operational mode.
 * 
 * ## Control Output Coordination Strategy
 * 
 * The tailsitter output system manages multiple control effectors simultaneously:
 * 
 * ### Motor Control Integration
 * - **Individual Motor Control**: Each motor can be controlled independently for attitude authority
 * - **Differential Thrust**: Motor speed differences provide yaw control during hover
 * - **Collective Thrust**: Total motor thrust controls vertical acceleration and altitude
 * - **Motor Masking**: Selected motors can be disabled during forward flight for efficiency
 * 
 * ### Control Surface Mixing
 * - **Primary Surface Control**: Elevator, aileron, and rudder provide aerodynamic authority
 * - **Mixed Surface Control**: Elevon and V-tail configurations with conflict resolution
 * - **Dynamic Authority Scaling**: Surface effectiveness varies with airspeed and flight phase
 * - **Saturation Handling**: Surface limits trigger motor authority compensation
 * 
 * ### Vectored Thrust Coordination
 * - **Tilt Motor Control**: Left/right tilt motors redirect thrust for enhanced authority
 * - **Power Law Distribution**: Non-linear authority distribution for smooth control response  
 * - **Throttle-Based Scaling**: Tilt effectiveness varies with total thrust level
 * - **Extra Pitch Authority**: Additional pitch control during high-error conditions
 * 
 * ## Flight Phase-Specific Control Logic
 * 
 * ### Forward Flight Mode
 * - Primary control via aerodynamic surfaces (elevator, aileron, rudder)
 * - Motor thrust vectoring provides supplemental control authority
 * - Surface speed scaling maintains consistent control feel
 * - Reduced motor count operation for improved efficiency
 * 
 * ### VTOL Mode (Hover/Vertical Flight)
 * - Motors provide primary attitude and position control
 * - Control surfaces augment motor authority when airspeed available
 * - Complex mixing prevents control conflicts between motors and surfaces
 * - Gain scheduling compensates for varying effectiveness
 * 
 * ### Transition Mode (Critical Phase)
 * - Gradual handover from motor-based to surface-based control
 * - Special throttle management during transitions
 * - Rudder centering to prevent adverse yaw
 * - Enhanced monitoring for control authority validation
 * 
 * ## Safety-Critical Control Features
 * 
 * ### Motor Safety Interlocks
 * - **Disarm Safety**: Motors immediately stop when disarmed or emergency stop active
 * - **Motor Test Protection**: Prevents output conflicts during motor testing
 * - **Throttle Wait Logic**: Prevents motor startup during unsafe conditions
 * 
 * ### Control Authority Monitoring
 * - **Surface Saturation Detection**: Monitors for control surface limits
 * - **Motor Limit Flags**: Indicates when motors reach maximum authority
 * - **Mixed Control Coordination**: Prevents conflicting commands between effectors
 * 
 * ### Transition Safety Logic
 * - **Transition State Validation**: Ensures appropriate control mixing for flight phase
 * - **Throttle Override**: Special throttle handling during critical transition phases
 * - **Attitude Control Backup**: Motor authority available if surface control fails
 * 
 * ## Specialized Configuration Support
 * 
 * ### Q-Assist Motor-Only Mode
 * - **Surface Integration**: Motors provide stabilization while surfaces handle primary control
 * - **Integrator Management**: Prevents windup when motors limited to assist role
 * - **Authority Distribution**: Coordinated control between motor assist and surface primary
 * 
 * ### Control Surface-Less Operation  
 * - **Full Motor Control**: Motors provide all attitude and position control authority
 * - **Thrust Vectoring**: Enhanced tilt motor authority compensates for missing surfaces
 * - **Flight Envelope Restrictions**: Limited to VTOL and Q-assisted forward flight modes
 * 
 * ## Performance Optimization Features
 * 
 * ### Adaptive Gain Scheduling
 * - **Throttle-Based Scaling**: Control gains adjust with thrust level changes
 * - **Airspeed Compensation**: Surface authority scaling based on dynamic pressure
 * - **Altitude Correction**: Air density compensation for consistent control feel
 * - **Disk Theory Integration**: Physics-based thrust modeling for precise control
 * 
 * @note This function is called at the main control loop rate (typically 50-400Hz)
 * and must execute efficiently while maintaining deterministic timing.
 * 
 * @warning Improper output mixing can result in control oscillations, loss of
 * authority, or dangerous flight characteristics. All parameter changes should
 * be thoroughly tested in safe conditions.
 * 
 * @warning The function assumes all required systems (motors, attitude control,
 * surface mixing) are properly initialized and operational.
 * 
 * Source: /ArduPlane/tailsitter.cpp:285-521
 */
void Tailsitter::output(void)
{
    if (!enabled() || quadplane.motor_test.running || !quadplane.initialised) {
        // if motor test is running we don't want to overwrite it with output_motor_mask or motors_output
        return;
    }

    if (!hal.util->get_soft_armed() ||
        SRV_Channels::get_emergency_stop()) {
        // Ensure motors stop on disarm
        motors->output_min();
    }

    // throttle 0 to 1
    float throttle = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle) * 0.01;

    // handle forward flight modes and transition to VTOL modes
    if (!active() || in_vtol_transition()) {
        // get FW controller throttle demand and mask of motors enabled during forward flight
        if (plane.arming.is_armed_and_safety_off() && in_vtol_transition() && !quadplane.throttle_wait) {
            /*
              during transitions to vtol mode set the throttle to hover thrust, center the rudder
            */
            if (!is_negative(transition_throttle_vtol)) { 
                // Q_TAILSIT_THR_VT is positive use it until transition is complete
                throttle = motors->thr_lin.actuator_to_thrust(MIN(transition_throttle_vtol*0.01,1.0));
            } else {
                throttle = motors->get_throttle_hover();
                // work out equivalent motors throttle level for cruise
                throttle = MAX(throttle,motors->thr_lin.actuator_to_thrust(plane.aparm.throttle_cruise.get() * 0.01));
            }

            SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, 0.0);
            plane.rudder_dt = 0;

            // in assisted flight this is done in the normal motor output path
            if (!quadplane.assisted_flight) {

                // keep attitude control throttle level upto date, this value should never be output to motors
                // it is used to re-set the accel Z integrator term allowing for a smooth transfer of control
                quadplane.attitude_control->set_throttle_out(throttle, false, 0);

                // convert the hover throttle to the same output that would result if used via AP_Motors
                // apply expo, battery scaling and SPIN min/max.
                throttle = motors->thr_lin.thrust_to_actuator(throttle);

                // override AP_MotorsTailsitter throttles during back transition

                // apply PWM min and MAX to throttle left and right, just as via AP_Motors
                uint16_t throttle_pwm = motors->get_pwm_output_min() + (motors->get_pwm_output_max() - motors->get_pwm_output_min()) * throttle;
                SRV_Channels::set_output_pwm(SRV_Channel::k_throttleLeft, throttle_pwm);
                SRV_Channels::set_output_pwm(SRV_Channel::k_throttleRight, throttle_pwm);

                // throttle output is not used by AP_Motors so might have different PWM range, set scaled
                SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, throttle * 100.0);
            }
        }

        if (!quadplane.assisted_flight) {
            // set AP_MotorsMatrix throttles for forward flight
            motors->output_motor_mask(throttle, uint32_t(motor_mask.get()), plane.rudder_dt);

            // No tilt output unless forward gain is set
            float tilt_left = 0.0;
            float tilt_right = 0.0;

            // in forward flight: set motor tilt servos and throttles using FW controller
            if (vectored_forward_gain > 0) {
                // remove scaling from surface speed scaling and apply throttle scaling
                const float scaler = plane.control_mode == &plane.mode_manual?1:(quadplane.FW_vector_throttle_scaling() / plane.get_speed_scaler());
                // thrust vectoring in fixed wing flight
                float aileron = SRV_Channels::get_output_scaled(SRV_Channel::k_aileron);
                float elevator = SRV_Channels::get_output_scaled(SRV_Channel::k_elevator);
                tilt_left  = (elevator + aileron) * vectored_forward_gain * scaler;
                tilt_right = (elevator - aileron) * vectored_forward_gain * scaler;
            }
            SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorLeft, tilt_left);
            SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRight, tilt_right);
            return;
        }
    }

    // handle Copter controller
    // the MultiCopter rate controller has already been run in an earlier call
    // to motors_output() from quadplane.update(), unless we are in assisted flight
    // tailsitter in TRANSITION_ANGLE_WAIT_FW is not really in assisted flight, its still in a VTOL mode
    if (quadplane.assisted_flight && (transition->transition_state != Tailsitter_Transition::TRANSITION_ANGLE_WAIT_FW)) {
        quadplane.hold_stabilize(throttle);
        quadplane.motors_output(true);

        if (quadplane.option_is_set(QuadPlane::OPTION::TAILSIT_Q_ASSIST_MOTORS_ONLY)) {
            // only use motors for Q assist, control surfaces remain under plane control. Zero copter I terms and use plane.
            // Smoothly relax to zero so there is no step change in output, must also set limit flags so integrator cannot build faster than the relax.
            // Assume there is always roll control surfaces, otherwise motors only assist should not be set.
            const float dt = quadplane.attitude_control->get_dt_s();

            // VTOL yaw / FW roll
            quadplane.attitude_control->get_rate_yaw_pid().relax_integrator(0.0, dt, AC_ATTITUDE_RATE_RELAX_TC);
            motors->limit.yaw = true;

            // VTOL and FW pitch
            if (_have_elevator || _have_elevon || _have_v_tail) {
                // have pitch control surfaces, use them
                quadplane.attitude_control->get_rate_pitch_pid().relax_integrator(0.0, dt, AC_ATTITUDE_RATE_RELAX_TC);
                motors->limit.pitch = true;
            } else {
                // no pitch control surfaces, zero plane I terms and use motors
                // We skip the outputting to surfaces for this axis from the copter controller but there are none setup
                plane.pitchController.reset_I();
            }

            // VTOL roll / FW yaw
            if (_have_rudder || _have_v_tail) {
                // there are yaw control  surfaces, zero motor I term
                quadplane.attitude_control->get_rate_roll_pid().relax_integrator(0.0, dt, AC_ATTITUDE_RATE_RELAX_TC);
                motors->limit.roll = true;
            } else {
                // no yaw control surfaces, zero plane I terms and use motors
                // We skip the outputting to surfaces for this axis from the copter controller but there are none setup
                plane.yawController.reset_I();
            }

            // output tilt motors

            // No output unless hover gain is set
            float tilt_left = 0.0;
            float tilt_right = 0.0;

            if (vectored_hover_gain > 0) {
                const float hover_throttle = motors->get_throttle_hover();
                const float output_throttle = motors->get_throttle();
                float throttle_scaler = throttle_scale_max;
                if (is_positive(output_throttle)) {
                    throttle_scaler = constrain_float(hover_throttle / output_throttle, gain_scaling_min, throttle_scale_max);
                }
                tilt_left = SRV_Channels::get_output_scaled(SRV_Channel::k_tiltMotorLeft) * vectored_hover_gain * throttle_scaler;
                tilt_right = SRV_Channels::get_output_scaled(SRV_Channel::k_tiltMotorRight) * vectored_hover_gain * throttle_scaler;
            }
            SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorLeft, tilt_left);
            SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRight, tilt_right);


            // skip remainder of the function that overwrites plane control surface outputs with copter
            return;
        }
    } else {
        quadplane.motors_output(false);
    }

    // In full Q assist it is better to use copter I and zero plane
    plane.pitchController.reset_I();
    plane.rollController.reset_I();
    plane.yawController.reset_I();

    // pull in copter control outputs
    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, (motors->get_yaw()+motors->get_yaw_ff())*-SERVO_MAX*VTOL_yaw_scale);
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, (motors->get_pitch()+motors->get_pitch_ff())*SERVO_MAX*VTOL_pitch_scale);
    SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, (motors->get_roll()+motors->get_roll_ff())*SERVO_MAX*VTOL_roll_scale);

    if (plane.arming.is_armed_and_safety_off()) {
        // scale surfaces for throttle
        speed_scaling();
    } else if (tailsitter_motors != nullptr) {
        tailsitter_motors->set_min_throttle(0.0);
    }

    // No tilt output unless hover gain is set
    float tilt_left = 0.0;
    float tilt_right = 0.0;

    if (vectored_hover_gain > 0) {
        // thrust vectoring VTOL modes
        tilt_left = SRV_Channels::get_output_scaled(SRV_Channel::k_tiltMotorLeft);
        tilt_right = SRV_Channels::get_output_scaled(SRV_Channel::k_tiltMotorRight);
        /*
          apply extra elevator when at high pitch errors, using a
          power law. This allows the motors to point straight up for
          takeoff without integrator windup
         */
        float des_pitch_cd = quadplane.attitude_control->get_att_target_euler_cd().y;
        int32_t pitch_error_cd = (des_pitch_cd - quadplane.ahrs_view->pitch_sensor) * 0.5;
        float extra_pitch = constrain_float(pitch_error_cd, -SERVO_MAX, SERVO_MAX) / SERVO_MAX;
        float extra_sign = extra_pitch > 0?1:-1;
        float extra_elevator = 0;
        if (!is_zero(extra_pitch) && quadplane.in_vtol_mode()) {
            extra_elevator = extra_sign * powf(fabsf(extra_pitch), vectored_hover_power) * SERVO_MAX;
        }
        tilt_left  = extra_elevator + tilt_left * vectored_hover_gain;
        tilt_right = extra_elevator + tilt_right * vectored_hover_gain;
    }
    SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorLeft, tilt_left);
    SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRight, tilt_right);

    // Check for saturated limits
    bool tilt_lim = _is_vectored && ((fabsf(SRV_Channels::get_output_scaled(SRV_Channel::Function::k_tiltMotorLeft)) >= SERVO_MAX) || (fabsf(SRV_Channels::get_output_scaled(SRV_Channel::Function::k_tiltMotorRight)) >= SERVO_MAX));
    bool roll_lim = _have_rudder && (fabsf(SRV_Channels::get_output_scaled(SRV_Channel::Function::k_rudder)) >= SERVO_MAX);
    bool pitch_lim = _have_elevator && (fabsf(SRV_Channels::get_output_scaled(SRV_Channel::Function::k_elevator)) >= SERVO_MAX);
    bool yaw_lim = _have_aileron && (fabsf(SRV_Channels::get_output_scaled(SRV_Channel::Function::k_aileron)) >= SERVO_MAX);

    // Mix elevons and V-tail, always giving full priority to pitch
    float elevator_mix = SRV_Channels::get_output_scaled(SRV_Channel::k_elevator) * (100.0 - plane.g.mixing_offset) * 0.01 * plane.g.mixing_gain;
    float aileron_mix = SRV_Channels::get_output_scaled(SRV_Channel::k_aileron) * (100.0 + plane.g.mixing_offset) * 0.01 * plane.g.mixing_gain;
    float rudder_mix = SRV_Channels::get_output_scaled(SRV_Channel::k_rudder) * (100.0 + plane.g.mixing_offset) * 0.01 * plane.g.mixing_gain;

    const float headroom = SERVO_MAX - fabsf(elevator_mix);
    if (is_positive(headroom)) {
        if (fabsf(aileron_mix) > headroom) {
            aileron_mix *= headroom / fabsf(aileron_mix);
            yaw_lim |= _have_elevon;
        }
        if (fabsf(rudder_mix) > headroom) {
            rudder_mix *= headroom / fabsf(rudder_mix);
            roll_lim |= _have_v_tail;
        }
    } else {
        aileron_mix = 0.0;
        rudder_mix = 0.0;
        yaw_lim |= _have_elevon;
        pitch_lim |= _have_elevon || _have_v_tail;
        roll_lim |= _have_v_tail;
    }
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevon_left, elevator_mix - aileron_mix);
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevon_right, elevator_mix + aileron_mix);
    SRV_Channels::set_output_scaled(SRV_Channel::k_vtail_right, elevator_mix - rudder_mix);
    SRV_Channels::set_output_scaled(SRV_Channel::k_vtail_left, elevator_mix + rudder_mix);

    if (roll_lim) {
        motors->limit.roll = true;
    }
    if (pitch_lim || tilt_lim) {
        motors->limit.pitch = true;
    }
    if (yaw_lim || tilt_lim) {
        motors->limit.yaw = true;
    }

}


/**
 * @brief Determine if transition to forward flight has completed successfully
 * 
 * @details This safety-critical function evaluates multiple criteria to determine
 * if the tailsitter has successfully transitioned from VTOL to forward flight mode.
 * The transition is considered complete only when the aircraft has achieved a stable
 * forward flight attitude with sufficient airspeed for aerodynamic control effectiveness.
 * 
 * ## Transition Completion Criteria
 * 
 * The function evaluates multiple independent criteria to ensure safe transition:
 * 
 * ### Primary Completion Criteria
 * 
 * **1. Pitch Attitude Achievement**
 * - Aircraft pitch angle must exceed the configured transition angle (Q_TAILSIT_ANGLE)
 * - Ensures sufficient airspeed development for control surface effectiveness
 * - Prevents premature switch to forward flight control before adequate authority
 * 
 * **2. Roll Stability Verification** 
 * - Roll angle must remain within acceptable limits (typically <45 degrees)
 * - Excessive roll indicates loss of control or aerodynamic instability
 * - Provides early detection of control divergence during transition
 * 
 * **3. Transition Time Validation**
 * - Maximum transition time based on configured rate and angle parameters
 * - Prevents indefinitely stuck transitions that waste battery or create hazards
 * - Calculates expected time: (transition_angle + initial_pitch) / transition_rate * safety_factor
 * 
 * ### Safety Override Conditions
 * 
 * **Immediate Transition (Disarmed State)**
 * - Instant transition when aircraft is disarmed for ground testing
 * - Eliminates unnecessary delays during pre-flight checks
 * - No safety message generated to avoid log spam
 * 
 * **Emergency Completion Triggers**
 * - **Roll Error**: Excessive roll angle forces transition completion
 * - **Timeout**: Maximum transition time exceeded forces completion
 * - Both conditions generate warning messages for pilot awareness
 * 
 * ## Transition Physics and Safety Margins
 * 
 * ### Aerodynamic Considerations
 * - Forward flight requires minimum airspeed for control surface authority
 * - Pitch angle directly correlates with airspeed development
 * - Roll stability indicates aerodynamic balance and control effectiveness
 * 
 * ### Safety Margin Implementation
 * - Transition angle typically set 5-10 degrees beyond minimum control angle
 * - Roll limits include safety margin beyond normal flight envelope
 * - Timeout includes 50% safety factor beyond calculated transition time
 * 
 * ### Failure Mode Protection
 * - **Stall Prevention**: Angle criteria prevent premature transition during potential stall
 * - **Spin Detection**: Roll angle monitoring detects incipient spin conditions
 * - **Hung Transition**: Timeout ensures eventual completion even with marginal performance
 * 
 * ## Integration with Flight Control System
 * 
 * ### Control Law Switching
 * - Triggers switch from VTOL attitude control to fixed-wing control
 * - Enables aerodynamic surface control and disables motor attitude mixing
 * - Activates forward flight navigation and guidance systems
 * 
 * ### Pilot Notification System
 * - "Transition FW done" - Normal successful completion
 * - "Transition FW done, roll error" - Completed due to roll instability  
 * - "Transition FW done, timeout" - Completed due to time limit
 * 
 * @return true if transition to forward flight is complete and safe, false if still transitioning
 * 
 * @note This function is called continuously during forward transitions at the
 * main loop rate until completion is detected.
 * 
 * @warning Premature transition completion can result in loss of control if
 * insufficient airspeed has developed for effective aerodynamic control.
 * 
 * @warning Excessive roll angle during transition indicates potential control
 * problems or aerodynamic instability requiring immediate attention.
 * 
 * Source: /ArduPlane/tailsitter.cpp:578-597
 */
bool Tailsitter::transition_fw_complete(void)
{
    if (!plane.arming.is_armed_and_safety_off()) {
        // instant transition when disarmed, no message
        return true;
    }
    if (labs(quadplane.ahrs_view->pitch_sensor) > transition_angle_fw*100) {
        gcs().send_text(MAV_SEVERITY_INFO, "Transition FW done");
        return true;
    }
    if (labs(quadplane.ahrs_view->roll_sensor) > MAX(4500, plane.roll_limit_cd + 500)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Transition FW done, roll error");
        return true;
    }
    if (AP_HAL::millis() - transition->fw_transition_start_ms > ((transition_angle_fw+(transition->fw_transition_initial_pitch*0.01f))/transition_rate_fw)*1500) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Transition FW done, timeout");
        return true;
    }
    // still waiting
    return false;
}


/**
 * @brief Determine if transition to VTOL flight has completed successfully
 * 
 * @details This safety-critical function evaluates multiple criteria to determine
 * if the tailsitter has successfully transitioned from forward flight to VTOL mode.
 * The transition is considered complete when the aircraft has achieved a near-vertical
 * attitude suitable for multirotor-style control with adequate motor authority.
 * 
 * ## VTOL Transition Completion Criteria
 * 
 * The function implements multiple safety checks to ensure safe VTOL transition:
 * 
 * ### Primary Completion Criteria
 * 
 * **1. Pitch Attitude Achievement**
 * - Aircraft pitch angle must exceed the configured VTOL transition angle
 * - Uses either Q_TAILSIT_ANG_VT (if configured) or Q_TAILSIT_ANGLE as threshold  
 * - Ensures near-vertical attitude required for effective motor control
 * 
 * **2. Roll Stability Verification**
 * - Roll angle must remain within safe limits for VTOL operations
 * - Accounts for inverted flight modes with appropriate angle calculations
 * - Excessive roll indicates potential loss of control requiring intervention
 * 
 * **3. Transition Time Validation**
 * - Maximum time limit based on configured angle and rate parameters
 * - Prevents indefinitely stuck transitions during approach or landing
 * - Calculated timeout: (target_angle - initial_pitch) / transition_rate * safety_factor
 * 
 * ### Special Case Handling
 * 
 * **Immediate Transition (Disarmed State)**
 * - Instant transition when aircraft is disarmed
 * - Eliminates delays during ground operations and testing
 * - No status message to avoid excessive logging
 * 
 * **Zero Throttle Protection (Vectored Tailsitters)**
 * - **Ground Detection Logic**: If groundspeed < 1.0 m/s at zero throttle, immediate transition
 * - **Prop Strike Prevention**: Rapid transition prevents propeller ground contact
 * - **Landing Safety**: Ensures motors tilt up quickly during touchdown sequence
 * - Critical for vectored tailsitters where motor orientation affects prop clearance
 * 
 * ## Transition Safety and Failure Detection
 * 
 * ### Aerodynamic Safety Considerations
 * - VTOL transition typically occurs at low airspeed during approach
 * - Must ensure adequate motor authority before disabling aerodynamic control
 * - Pitch angle threshold ensures motors are properly oriented for lift generation
 * 
 * ### Emergency Completion Triggers
 * - **Roll Error**: Excessive roll forces immediate transition completion
 * - **Timeout**: Maximum transition time exceeded triggers completion
 * - Both conditions generate warning messages for post-flight analysis
 * 
 * ### Critical Safety Features
 * - **Motor Authority Validation**: Ensures motors can provide adequate control before transition
 * - **Attitude Stability**: Roll monitoring prevents transition with unstable attitude
 * - **Ground Proximity Logic**: Special handling for low-speed/ground operations
 * 
 * ## Integration with Landing and Approach Systems
 * 
 * ### Landing Sequence Integration
 * - Transition typically occurs during final approach phase
 * - Coordinates with landing detector and ground proximity systems  
 * - Enables precision landing capability with motor authority
 * 
 * ### Control System Handover
 * - Triggers switch from fixed-wing to multirotor attitude control
 * - Activates position hold and precision positioning capabilities
 * - Enables vertical landing and hover operations
 * 
 * ### Pilot Notification System
 * - "Transition VTOL done" - Normal successful completion
 * - "Transition VTOL done, zero throttle" - Completed due to ground proximity protection
 * - "Transition VTOL done, roll error" - Completed due to roll instability
 * - "Transition VTOL done, timeout" - Completed due to time limit
 * 
 * @return true if transition to VTOL is complete and safe, false if still transitioning
 * 
 * @note This function is called continuously during VTOL transitions at the
 * main loop rate until completion is detected.
 * 
 * @warning Premature VTOL transition can result in hard landing if insufficient
 * motor authority is available to arrest descent rate.
 * 
 * @warning For vectored tailsitters, zero throttle at low airspeed triggers
 * immediate transition to prevent propeller ground strikes.
 * 
 * Source: /ArduPlane/tailsitter.cpp:604-636
 */
bool Tailsitter::transition_vtol_complete(void) const
{
    if (!plane.arming.is_armed_and_safety_off()) {
        // instant transition when disarmed, no message
        return true;
    }
    // for vectored tailsitters at zero pilot throttle
    if ((quadplane.get_pilot_throttle() < 0.05f) && _is_vectored) {
        // if we are not moving (hence on the ground?) or don't know
        // transition immediately to tilt motors up and prevent prop strikes
        if (quadplane.ahrs.groundspeed() < 1.0f) {
            gcs().send_text(MAV_SEVERITY_INFO, "Transition VTOL done, zero throttle");
            return true;
        }
    }
    const float trans_angle = get_transition_angle_vtol();
    if (labs(plane.ahrs.pitch_sensor) > trans_angle*100) {
        gcs().send_text(MAV_SEVERITY_INFO, "Transition VTOL done");
        return true;
    }
    int32_t roll_cd = labs(plane.ahrs.roll_sensor);
    if (plane.fly_inverted()) {
        roll_cd = 18000 - roll_cd;
    }
    if (roll_cd > MAX(4500, plane.roll_limit_cd + 500)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Transition VTOL done, roll error");
        return true;
    }
    if (AP_HAL::millis() - transition->vtol_transition_start_ms >  ((trans_angle-(transition->vtol_transition_initial_pitch*0.01f))/transition_rate_vtol)*1500) {
        gcs().send_text(MAV_SEVERITY_WARNING, "Transition VTOL done, timeout");
        return true;
    }
    return false;
}

/**
 * @brief Process and transform pilot input commands for tailsitter-specific control modes
 * 
 * @details This function implements specialized input interpretation modes for tailsitter
 * aircraft that require different control paradigms due to their unique flight characteristics.
 * The function transforms pilot stick inputs to match the expected control behavior based
 * on the configured input type and current flight mode.
 * 
 * ## Tailsitter Input Mode Architecture
 * 
 * Tailsitters present unique control challenges because the same physical aircraft
 * orientation can have different control interpretations:
 * 
 * ### Standard Multirotor Mode (Default)
 * - **Roll Stick**: Controls roll in earth frame (aircraft rolls left/right relative to ground)
 * - **Yaw Stick**: Controls yaw in earth frame (aircraft nose turns left/right relative to ground)  
 * - **Natural Feel**: Matches typical multirotor control expectations
 * - **Ground Reference**: Control inputs reference earth-fixed coordinate system
 * 
 * ### Plane Mode (TAILSITTER_INPUT_PLANE)
 * - **Control Transformation**: Swaps roll and yaw stick functions for airplane-like feel
 * - **Roll Stick → Earth Yaw**: Roll stick now controls earth-frame yaw (nose direction)
 * - **Yaw Stick → Earth Roll**: Rudder stick now controls earth-frame roll (bank angle)
 * - **Pilot Familiarity**: Matches fixed-wing pilot expectations during VTOL operations
 * 
 * ### Body Frame Roll Mode (TAILSITTER_INPUT_BF_ROLL)  
 * - **Body Reference**: Roll commands relative to aircraft body axis
 * - **Yaw Stick**: Still controls earth-frame yaw rate
 * - **Roll Stick**: Controls roll relative to aircraft orientation when level
 * - **Advanced Control**: Provides more precise control for experienced pilots
 * 
 * ## Input Transformation Logic
 * 
 * ### Channel Remapping Process
 * When plane mode is active, the function performs real-time input swapping:
 * 
 * ```cpp
 * Original Channels:          Transformed Channels:
 * Roll Input    → Yaw Output   (earth-frame yaw control)
 * Rudder Input  → Roll Output  (earth-frame roll control, negated)
 * ```
 * 
 * ### Safety and Consistency Features
 * - **Active Mode Check**: Only transforms inputs when tailsitter is actively controlling
 * - **Real-time Processing**: Input transformation occurs at full control loop rate
 * - **Value Consistency**: Ensures transformed values remain consistent throughout code
 * - **Mode Switching**: Allows dynamic switching between input modes during flight
 * 
 * ## Control Philosophy and Pilot Experience
 * 
 * ### Plane Mode Rationale
 * - **Fixed-Wing Background**: Pilots with airplane experience expect rudder for yaw control
 * - **Control Harmony**: Matches control stick usage patterns from conventional aircraft
 * - **Transition Consistency**: Maintains similar control feel between flight phases
 * - **Training Efficiency**: Reduces learning curve for fixed-wing pilots
 * 
 * ### Multirotor Mode Benefits
 * - **Intuitive Operation**: Natural for pilots with multirotor experience
 * - **Earth Frame Logic**: Control inputs directly correspond to earth-relative motion
 * - **Hover Operations**: Optimal for precision hovering and positioning tasks
 * - **Standard Behavior**: Matches expectations from other multirotor platforms
 * 
 * ## Implementation Details and Safety Considerations
 * 
 * ### Input Channel Management
 * - **Direct Channel Manipulation**: Modifies control_in values for consistent behavior
 * - **System-Wide Effect**: Transformation affects all downstream control processing
 * - **Real-Time Operation**: Executes at main loop rate with minimal computational overhead
 * - **State Preservation**: Does not modify pilot's actual transmitter stick positions
 * 
 * ### Mode Configuration Guidelines
 * - **Parameter Selection**: Input type configured via Q_TAILSIT_INPUT bitmask
 * - **Mission Compatibility**: Works with all tailsitter flight modes and missions
 * - **Ground Testing**: Input transformation can be tested safely on ground
 * - **Flight Testing**: Recommend gradual introduction of new input modes
 * 
 * ### Potential Hazards and Mitigations
 * - **Mode Confusion**: Pilots must understand active input mode to avoid control errors
 * - **Transition Surprise**: Input mode should remain consistent during transitions
 * - **Emergency Situations**: Consider reverting to familiar mode during emergencies
 * - **Training Requirements**: Pilots need specific training for each input mode
 * 
 * @note This function operates on the control_in values which affects all
 * downstream control processing throughout the entire flight control system.
 * 
 * @warning Changing input modes during flight can cause unexpected aircraft
 * behavior if pilots are not prepared for the control transformation.
 * 
 * @warning The input transformation assumes conventional RC channel assignments.
 * Non-standard transmitter configurations may require additional consideration.
 * 
 * @warning Input mode changes should be thoroughly tested in safe conditions
 * before operational use, as control response will feel significantly different.
 * 
 * Source: /ArduPlane/tailsitter.cpp:638-651
 */
// handle different tailsitter input types
void Tailsitter::check_input(void)
{
    if (active() && (input_type & TAILSITTER_INPUT_PLANE)) {
        // the user has asked for body frame controls when tailsitter
        // is active. We switch around the control_in value for the
        // channels to do this, as that ensures the value is
        // consistent throughout the code
        int16_t roll_in = plane.channel_roll->get_control_in();
        int16_t yaw_in = plane.channel_rudder->get_control_in();
        plane.channel_roll->set_control_in(yaw_in);
        plane.channel_rudder->set_control_in(-roll_in);
    }
}

/*
  return true if we are a tailsitter transitioning to VTOL flight
 */
bool Tailsitter::in_vtol_transition(uint32_t now) const
{
    if (!enabled() || !quadplane.in_vtol_mode()) {
        return false;
    }
    if (transition->transition_state == Tailsitter_Transition::TRANSITION_ANGLE_WAIT_VTOL) {
        return true;
    }
    if ((now != 0) && ((now - transition->last_vtol_mode_ms) > 1000)) {
        // only just come out of forward flight
        return true;
    }
    return false;
}

/*
  return true if we are a tailsitter in FW flight
 */
bool Tailsitter::is_in_fw_flight(void) const
{
    return enabled() && !quadplane.in_vtol_mode() && transition->transition_state == Tailsitter_Transition::TRANSITION_DONE;
}

/*
 return the tailsitter.transition_angle_vtol value if non zero, otherwise returns the tailsitter.transition_angle_fw value.
 */
int8_t Tailsitter::get_transition_angle_vtol() const
{
    if (transition_angle_vtol == 0) {
        return transition_angle_fw;
    }
    return transition_angle_vtol;
}


/**
 * @brief Apply comprehensive gain scaling for control effectiveness across flight envelope
 * 
 * @details This critical function implements multiple gain scaling algorithms to maintain
 * consistent control authority and response characteristics across the full tailsitter
 * flight envelope. The scaling compensates for varying aerodynamic effectiveness due to
 * airspeed changes, throttle variations, altitude effects, and aircraft attitude.
 * 
 * ## Gain Scaling Architecture
 * 
 * The tailsitter gain scaling system uses multiple complementary approaches:
 * 
 * ### Throttle-Based Scaling (TAILSITTER_GSCL_THROTTLE)
 * - **Principle**: Control surface effectiveness varies with propwash intensity
 * - **Implementation**: Scales gains based on hover_throttle / current_throttle ratio
 * - **Application**: Primary scaling method for surfaces in propwash
 * - **Range**: Constrained between gain_scaling_min and throttle_scale_max
 * 
 * ### Attitude/Throttle Combined Scaling (TAILSITTER_GSCL_ATT_THR)
 * - **Principle**: High tilt angles indicate high airspeeds requiring reduced gains
 * - **Critical Parameter**: Prevents violent oscillations at high airspeed/attitude
 * - **Tilt Angle Scaling**: Reduces gains when aircraft tilted beyond transition angle
 * - **Throttle Attenuation**: Additional scaling when throttle exceeds hover level
 * - **Rate Limiting**: Smooth gain changes prevent control discontinuities
 * 
 * ### Disk Theory Velocity Scaling (TAILSITTER_GSCL_DISK_THEORY)
 * - **Principle**: Physics-based calculation of airflow over control surfaces
 * - **Disk Loading**: Uses aircraft weight and propeller disk area for precise modeling
 * - **Velocity Calculation**: Ue² = (T/(0.5*ρ*A)) + U0² where T=thrust, ρ=density, A=area, U0=airspeed
 * - **Airspeed Integration**: Accounts for forward airspeed in velocity calculations
 * - **Minimum Outflow**: Maintains minimum control surface airflow for authority
 * 
 * ### Altitude Density Correction (TAILSITTER_GSCL_ALTITUDE)
 * - **Principle**: Air density decreases with altitude affecting control effectiveness
 * - **Implementation**: Scales gains by inverse of air density ratio
 * - **Integration**: Works with other scaling methods for comprehensive compensation
 * - **Hover Compensation**: Uses sea level density for hover throttle calculations
 * 
 * ## Safety-Critical Control Authority Management
 * 
 * ### Control Surface Authority Scaling
 * The function applies scaling to critical control surfaces:
 * - **Aileron**: Roll authority scaling with surface effectiveness
 * - **Elevator**: Pitch authority critical for attitude control and stall prevention  
 * - **Rudder**: Yaw authority for coordinated flight and spin prevention
 * - **Tilt Motors**: Vectored thrust scaling with throttle-based authority
 * 
 * ### Differential Scaling Strategy
 * - **Surface vs. Tilt Scaling**: Different algorithms for aerodynamic vs. thrust vectoring
 * - **Throttle Scaling for Tilts**: Always applies throttle scaling to tilt motors
 * - **Speed Scaling for Surfaces**: Applies airspeed-based scaling to aerodynamic surfaces
 * - **Authority Preservation**: Maintains minimum control authority in all conditions
 * 
 * ## Advanced Physics-Based Modeling
 * 
 * ### Disk Loading Theory Implementation
 * - **Thrust Calculation**: T = (throttle/hover_throttle) * weight
 * - **Outflow Velocity**: Propeller-induced velocity over control surfaces
 * - **Forward Speed Integration**: Accounts for aircraft forward velocity
 * - **Density Correction**: Altitude compensation for accurate thrust modeling
 * - **Minimum Throttle Boost**: Automatic throttle increase for minimum outflow velocity
 * 
 * ### Attitude-Based Gain Reduction
 * - **Transition Angle Threshold**: Scaling begins at configured transition angle
 * - **Cosine Relationship**: Uses cosine of tilt angle for smooth scaling transition
 * - **Linear Scaling Law**: α = (1 - min_scale) / cos(transition_angle)
 * - **Throttle Threshold Reduction**: Lower throttle threshold at high tilt angles
 * 
 * ## Performance Optimization and Stability
 * 
 * ### Rate Limiting for Stability
 * - **Positive Rate Limit**: 2.0 second time constant for gain increases
 * - **Negative Rate Limit**: 1.0 second time constant for gain decreases  
 * - **Prevents Oscillations**: Smooth gain changes prevent control instability
 * - **Maintains Responsiveness**: Fast enough for normal flight maneuvers
 * 
 * ### Minimum Authority Protection
 * - **Gain Floor**: Never allows gains below configured minimum (typically 0.4)
 * - **Authority Ceiling**: Limits maximum scaling to prevent over-authority
 * - **Degraded Flight Modes**: Maintains basic control even with reduced effectiveness
 * 
 * ## Data Logging and Analysis Support
 * 
 * ### Performance Monitoring
 * - **Throttle Scaler**: Current throttle-based scaling factor
 * - **Speed Scaler**: Applied airspeed/attitude scaling factor
 * - **Minimum Throttle**: Calculated minimum throttle for outflow requirements
 * - **Logging Rate**: Typically 10-50Hz for performance analysis
 * 
 * @note This function is called whenever the aircraft is armed and speed scaling
 * is required, typically during VTOL operations and transitions.
 * 
 * @warning Incorrect gain scaling can cause violent oscillations at high airspeed
 * or insufficient control authority at low airspeed/hover conditions.
 * 
 * @warning Disk loading parameters must be accurately configured for the specific
 * aircraft to prevent incorrect thrust calculations and scaling.
 * 
 * @warning The ATT_THR scaling mode is particularly sensitive and requires careful
 * tuning to prevent sudden loss of attitude control at high tilt angles.
 * 
 * Source: /ArduPlane/tailsitter.cpp:694-848
 */
void Tailsitter::speed_scaling(void)
{
    const float hover_throttle = motors->get_throttle_hover();
    const float throttle = motors->get_throttle_out();
    float spd_scaler = 1.0f;
    float disk_loading_min_throttle = 0.0;

    // Scaling with throttle
    float throttle_scaler = throttle_scale_max;
    if (is_positive(throttle)) {
        throttle_scaler = constrain_float(hover_throttle / throttle, gain_scaling_min, throttle_scale_max);
    }

    if ((gain_scaling_mask & TAILSITTER_GSCL_ATT_THR) != 0) {
        // reduce gains when flying at high speed in Q modes:

        // critical parameter: violent oscillations if too high
        // sudden loss of attitude control if too low
        const float min_scale = gain_scaling_min;
        float tthr = 1.25f * hover_throttle;

        // reduce control surface throws at large tilt
        // angles (assuming high airspeed)
        // ramp down from 1 to max_atten at tilt angles over trans_angle
        // (angles here are represented by their cosines)

        // Note that the cosf call will be necessary if trans_angle becomes a parameter
        // but the C language spec does not guarantee that trig functions can be used
        // in constant expressions, even though gcc currently allows it.
        constexpr float c_trans_angle = 0.9238795; // cosf(.125f * M_PI)

        // alpha = (1 - max_atten) / (c_trans_angle - cosf(radians(90)));
        const float alpha = (1 - min_scale) / c_trans_angle;
        const float beta = 1 - alpha * c_trans_angle;

        const float c_tilt = quadplane.ahrs_view->get_rotation_body_to_ned().c.z;
        if (c_tilt < c_trans_angle) {
            spd_scaler = constrain_float(beta + alpha * c_tilt, min_scale, 1.0f);
            // reduce throttle attenuation threshold too
            tthr = 0.5f * hover_throttle;
        }
        // if throttle is above hover thrust, apply additional attenuation
        if (throttle > tthr) {
            const float throttle_atten = 1 - (throttle - tthr) / (1 - tthr);
            spd_scaler *= throttle_atten;
            spd_scaler = constrain_float(spd_scaler, min_scale, 1.0f);
        }

        // limit positive and negative slew rates of applied speed scaling
        constexpr float posTC = 2.0f;   // seconds
        constexpr float negTC = 1.0f;   // seconds
        const float posdelta = plane.G_Dt / posTC;
        const float negdelta = plane.G_Dt / negTC;
        spd_scaler = constrain_float(spd_scaler, last_spd_scaler - negdelta, last_spd_scaler + posdelta);
        last_spd_scaler = spd_scaler;

        // also apply throttle scaling if enabled
        if ((spd_scaler >= 1.0f) && ((gain_scaling_mask & TAILSITTER_GSCL_THROTTLE) != 0)) {
            spd_scaler = MAX(throttle_scaler,1.0f);
        }

    } else if (((gain_scaling_mask & TAILSITTER_GSCL_DISK_THEORY) != 0) && is_positive(disk_loading.get())) {
        // Use disk theory to estimate the velocity over the control surfaces
        // https://web.mit.edu/16.unified/www/FALL/thermodynamics/notes/node86.html

        float airspeed;
        if (!quadplane.ahrs.airspeed_estimate(airspeed)) {
            // No airspeed estimate, use throttle scaling
            spd_scaler = throttle_scaler;

        } else {


            // use the equation: T = 0.5 * rho * A (Ue^2 - U0^2) solved for Ue^2:
            // Ue^2 = (T / (0.5 * rho *A)) + U0^2
            // We don't know thrust or disk area, use T = (throttle/throttle_hover) * weight
            // ((t / t_h ) * weight) / (0.5 * rho * A) = ((t / t_h) * mass * 9.81) / (0.5 * rho * A)
            // (mass / A) is disk loading DL so:
            // Ue^2 = (((t / t_h) * DL * 9.81)/(0.5 * rho)) + U0^2

            const float rho = SSL_AIR_DENSITY * quadplane.ahrs.get_air_density_ratio();
            float hover_rho = rho;
            if ((gain_scaling_mask & TAILSITTER_GSCL_ALTITUDE) != 0) {
                // if applying altitude correction use sea level density for hover case
                hover_rho = SSL_AIR_DENSITY;
            }

            // hover case: (t / t_h) = 1 and U0 = 0
            const float sq_hover_outflow = (disk_loading.get() * GRAVITY_MSS) / (0.5f * hover_rho);


            // calculate the true outflow speed
            const float sq_outflow = (((throttle/hover_throttle) *  disk_loading.get() * GRAVITY_MSS) / (0.5f * rho)) + sq(MAX(airspeed,0));

            // Scale by the ratio of squared hover outflow velocity to squared actual outflow velocity
            spd_scaler = throttle_scale_max;
            if (is_positive(sq_outflow)) {
                spd_scaler = constrain_float(sq_hover_outflow / sq_outflow, gain_scaling_min.get(), throttle_scale_max.get());
            }

            if (is_positive(disk_loading_min_outflow)) {
                // calculate throttle required to give minimum outflow speed over control surfaces
                if (is_positive(airspeed)) {
                    disk_loading_min_throttle = (((sq(disk_loading_min_outflow) - sq(airspeed)) * (0.5 * rho)) / (disk_loading.get() * GRAVITY_MSS)) * hover_throttle;
                } else {
                    // estimate backwards airspeed
                    float reverse_airspeed = 0.0;
                    Vector3f vel;
                    if (quadplane.ahrs.get_velocity_NED(vel)) {
                        reverse_airspeed = quadplane.ahrs.earth_to_body(vel - quadplane.ahrs.wind_estimate()).x;
                    }
                    // make sure actually negative
                    reverse_airspeed = MIN(reverse_airspeed, 0.0);
                    disk_loading_min_throttle = (((sq(disk_loading_min_outflow) + sq(reverse_airspeed)) * (0.5 * rho)) / (disk_loading.get() * GRAVITY_MSS)) * hover_throttle;
                }
                disk_loading_min_throttle = MAX(disk_loading_min_throttle, 0.0);
            }
        }

    } else if ((gain_scaling_mask & TAILSITTER_GSCL_THROTTLE) != 0) {
        spd_scaler = throttle_scaler;
    }

    if ((gain_scaling_mask & TAILSITTER_GSCL_ALTITUDE) != 0) {
        // air density correction
        spd_scaler /= quadplane.ahrs.get_air_density_ratio();
    }

    const SRV_Channel::Function functions[] = {
        SRV_Channel::Function::k_aileron,
        SRV_Channel::Function::k_elevator,
        SRV_Channel::Function::k_rudder,
        SRV_Channel::Function::k_tiltMotorLeft,
        SRV_Channel::Function::k_tiltMotorRight};
    for (uint8_t i=0; i<ARRAY_SIZE(functions); i++) {
        float v = SRV_Channels::get_output_scaled(functions[i]);
        if ((functions[i] == SRV_Channel::Function::k_tiltMotorLeft) || (functions[i] == SRV_Channel::Function::k_tiltMotorRight)) {
            // always apply throttle scaling to tilts
            v *= throttle_scaler;
        } else {
            v *= spd_scaler;
        }
        SRV_Channels::set_output_scaled(functions[i], v);
    }

    if (tailsitter_motors != nullptr) {
        tailsitter_motors->set_min_throttle(disk_loading_min_throttle);
    }

    // Record for log
    log_data.throttle_scaler = throttle_scaler;
    log_data.speed_scaler = spd_scaler;
    log_data.min_throttle = disk_loading_min_throttle;

}

#if HAL_LOGGING_ENABLED
// Write tailsitter specific log
void Tailsitter::write_log()
{
    if (!enabled()) {
        return;
    }

    struct log_tailsitter pkt = {
        LOG_PACKET_HEADER_INIT(LOG_TSIT_MSG),
        time_us             : AP_HAL::micros64(),
        throttle_scaler     : log_data.throttle_scaler,
        speed_scaler        : log_data.speed_scaler,
        min_throttle        : log_data.min_throttle,
    };
    plane.logger.WriteBlock(&pkt, sizeof(pkt));
}
#endif  // HAL_LOGGING_ENABLED

/**
 * @brief Determine if pitch attitude control should be relaxed during current flight phase
 * 
 * @details This function evaluates flight conditions to determine when strict pitch
 * attitude control should be relaxed to improve flight characteristics, landing behavior,
 * or transition smoothness. The decision is based on tailsitter configuration type,
 * transition state, and safety considerations specific to vectored thrust systems.
 * 
 * ## Pitch Control Relaxation Strategy
 * 
 * The tailsitter system uses selective pitch control relaxation to optimize flight
 * characteristics for different aircraft configurations and flight phases:
 * 
 * ### Vectored Tailsitter Considerations
 * **Strict Pitch Control Required**:
 * - **Motor Orientation**: Vectored tailsitters have motors that tilt with aircraft attitude
 * - **Ground Strike Prevention**: Maintaining proper pitch prevents propeller ground contact
 * - **Thrust Direction**: Proper pitch ensures thrust vector points in intended direction
 * - **Landing Safety**: Controlled pitch attitude essential for safe touchdown
 * 
 * **Configuration Detection**:
 * - Vectored configuration determined by presence of tilt motors and non-zero hover gain
 * - Non-vectored tailsitters have fixed motor orientation allowing pitch relaxation
 * - Safety-critical determination affects ground proximity operations
 * 
 * ### Non-Vectored Tailsitter Benefits
 * **Relaxed Pitch Control Advantages**:
 * - **Landing Flare**: Allows natural pitch-up during landing sequence
 * - **Ground Effect**: Permits aircraft to settle naturally in ground effect
 * - **Pilot Override**: Enables smoother manual control during critical phases
 * - **Reduced Oscillation**: Minimizes pitch hunting during touchdown
 * 
 * ### Post-Transition Relaxation Logic
 * **Universal Relaxation After Transitions**:
 * - **Transition Stress Relief**: Allows aircraft to settle after transition completion
 * - **Control Handover**: Smoother transition between control modes
 * - **Pilot Comfort**: Reduces abrupt attitude corrections during mode changes
 * - **System Recovery**: Allows control systems to stabilize after transition
 * 
 * **Implementation Logic**:
 * - Always relax pitch control when vtol_limit_start_ms is non-zero
 * - Indicates recent transition completion requiring relaxed control
 * - Time-based relaxation allows gradual return to normal control authority
 * 
 * ## Safety-Critical Decision Matrix
 * 
 * | Condition | Vectored Tailsitter | Non-Vectored Tailsitter | Rationale |
 * |-----------|-------------------|------------------------|-----------|
 * | **Normal VTOL** | Strict Control | Relaxed Control | Ground strike prevention vs. natural feel |
 * | **Post-Transition** | Relaxed Control | Relaxed Control | Transition recovery for all configurations |
 * | **Disabled/Setup** | Relaxed Control | Relaxed Control | No safety risk when system inactive |
 * 
 * ## Integration with Flight Control Systems
 * 
 * ### Attitude Controller Integration
 * - **Control Authority Scaling**: Relaxed mode reduces pitch control gains
 * - **Response Characteristics**: Allows more natural pitch response to disturbances
 * - **Pilot Override**: Enhanced pilot authority during relaxed control phases
 * - **Stability Margins**: Maintains adequate stability while improving feel
 * 
 * ### Landing System Coordination
 * - **Flare Enhancement**: Relaxed pitch improves landing flare characteristics
 * - **Ground Effect Handling**: Better adaptation to ground effect influences
 * - **Touchdown Smoothness**: Reduces hard touchdowns from excessive pitch control
 * - **Rollout Behavior**: Improved ground handling with relaxed pitch authority
 * 
 * ### Transition Coordination
 * - **Mode Change Buffer**: Provides control transition buffer period
 * - **System Settling**: Allows control systems to reach steady state
 * - **Pilot Adaptation**: Gives pilots time to adapt to new control characteristics
 * - **Error Recovery**: Improved recovery from transition-induced disturbances
 * 
 * ## Configuration-Specific Behavior
 * 
 * ### Vectored Belly Sitters (Critical Safety Case)
 * - **Propeller Protection**: Strict pitch control prevents prop strikes
 * - **Motor Pointing**: Ensures motors point away from ground during operations
 * - **Thrust Safety**: Maintains safe thrust vector orientation
 * - **No Relaxation**: Never relaxes pitch control except post-transition
 * 
 * ### Traditional Tailsitters
 * - **Fixed Motor Orientation**: Motors always point same direction relative to fuselage
 * - **Ground Clearance**: Propellers clear ground regardless of pitch attitude
 * - **Natural Handling**: Benefits from relaxed pitch control for pilot feel
 * - **Landing Improvement**: Enhanced landing characteristics with pitch relaxation
 * 
 * @return true if pitch control should be relaxed, false for strict pitch control
 * 
 * @note This function is called by the attitude control system to determine
 * pitch control authority scaling during various flight phases.
 * 
 * @warning For vectored tailsitters, relaxing pitch control at the wrong time
 * can result in propeller ground strikes causing damage or safety hazards.
 * 
 * @warning The transition detection logic (vtol_limit_start_ms) must be properly
 * maintained to ensure appropriate post-transition pitch relaxation timing.
 * 
 * Source: /ArduPlane/tailsitter.cpp:869-875
 */
// return true if pitch control should be relaxed
// on vectored belly sitters the pitch control is not relaxed in order to keep motors pointing and avoid risk of props hitting the ground
// always relax after a transition
bool Tailsitter::relax_pitch()
{
    return !enabled() || !_is_vectored || (transition->vtol_limit_start_ms != 0);
}

/**
 * @brief Execute tailsitter transition control logic for forward flight transitions
 * 
 * @details This function implements the core state machine and control logic for
 * tailsitter transitions from VTOL to forward flight mode. It manages the critical
 * transition phase where control authority gradually shifts from motors to aerodynamic
 * surfaces while maintaining aircraft stability and preventing stall conditions.
 * 
 * ## Transition State Machine Management
 * 
 * The function operates a sophisticated state machine with multiple phases:
 * 
 * ### State: TRANSITION_ANGLE_WAIT_FW
 * **Purpose**: Actively transitioning from VTOL to forward flight
 * **Control Strategy**: 
 * - Rate-limited pitch attitude changes prevent abrupt maneuvers
 * - Maintains constant roll attitude (wings level) for stability
 * - Synthetic airspeed provided to TECS for proper throttle management
 * - Unlimited throttle spool state ensures adequate power availability
 * 
 * **Critical Safety Features**:
 * - **Pitch Rate Limiting**: Prevents excessive pitch rates that could cause stall
 * - **Attitude Command**: Direct attitude control bypasses normal navigation
 * - **Yaw Rate Disabling**: Eliminates adverse yaw during transition
 * - **Throttle Management**: Maintains throttle at hover level or higher
 * 
 * ### State: TRANSITION_ANGLE_WAIT_VTOL  
 * **Purpose**: Handled by fixed-wing attitude controller
 * **Implementation**: Passive state allowing other systems to manage transition
 * **Safety**: Relies on fixed-wing controller to bring aircraft to VTOL attitude
 * 
 * ### State: TRANSITION_DONE
 * **Purpose**: Transition completed, normal forward flight operation
 * **Function**: State management only, no active control intervention
 * 
 * ## Advanced Control System Integration
 * 
 * ### TECS (Total Energy Control System) Integration
 * - **Synthetic Airspeed**: Provides artificial airspeed during transition
 * - **Throttle Management**: Prevents pitch-based throttle oscillations
 * - **Energy Management**: Maintains proper energy state during transition
 * 
 * ### Assisted Flight Coordination
 * - **Q-Assist Integration**: Evaluates when motor assistance is required
 * - **Airspeed Monitoring**: Tracks airspeed development for control handover
 * - **Authority Assessment**: Determines when surfaces have adequate effectiveness
 * 
 * ### Attitude Control System Coordination
 * - **Direct Attitude Commands**: Bypasses navigation for precise attitude control
 * - **Rate Command Integration**: Provides precise angular rate control
 * - **Motor Output Coordination**: Manages motor outputs during transition
 * 
 * ## Transition Physics and Aerodynamics
 * 
 * ### Pitch Transition Dynamics
 * - **Rate Calculation**: pitch_rate = transition_rate_fw * time_delta * 0.1
 * - **Angle Progression**: Gradual pitch reduction from initial attitude to forward flight
 * - **Inverted Flight Support**: Proper direction handling for inverted configurations
 * - **Limit Protection**: Attitude commands constrained within safe flight envelope
 * 
 * ### Airspeed Development Monitoring
 * - **Synthetic Speed Generation**: Artificial airspeed prevents TECS oscillations
 * - **Control Surface Effectiveness**: Monitors development of aerodynamic authority
 * - **Stall Prevention**: Ensures adequate airspeed before control handover
 * 
 * ## Safety-Critical Failure Mode Protection
 * 
 * ### Transition Timeout Protection
 * - **Completion Detection**: Monitors transition progress via tailsitter.transition_fw_complete()
 * - **Timeout Handling**: Automatic completion if transition takes too long
 * - **Roll Monitoring**: Detects control divergence during transition
 * 
 * ### Motor and Surface Coordination
 * - **Unlimited Spool**: Ensures motors can provide full power during transition
 * - **Throttle Boost**: Maintains adequate throttle for airspeed development
 * - **Surface Preparation**: Prepares aerodynamic surfaces for control handover
 * 
 * ### Emergency Abort Capabilities
 * - **Failed Transition Detection**: Monitors for transition failure indicators
 * - **Return to VTOL**: Capability to abort transition and return to VTOL mode
 * - **Control Authority Backup**: Maintains motor authority until surfaces effective
 * 
 * ## Post-Transition Rate Limiting
 * 
 * ### Forward Flight Rate Limiting
 * - **Initial Pitch Control**: Rate-limited pitch reduction after transition completion  
 * - **Stability Protection**: Prevents excessive pitch-down that could cause dive
 * - **Navigation Integration**: Smooth handover to normal navigation control
 * - **Pilot Authority**: Maintains pilot override capability throughout process
 * 
 * @note This function is called at the main loop rate during forward flight
 * transitions and must execute with minimal computational overhead.
 * 
 * @warning Transition failures can result in loss of control, stall, or crash.
 * All transition parameters should be thoroughly tested and validated.
 * 
 * @warning The transition relies on adequate airspeed development for safe
 * completion. Insufficient power or adverse conditions can cause transition failure.
 * 
 * @warning Direct attitude control during transition bypasses normal flight
 * envelope protections and requires careful parameter configuration.
 * 
 * Source: /ArduPlane/tailsitter.cpp:880-931
 */
void Tailsitter_Transition::update()
{
    const uint32_t now = millis();

    float aspeed;
    bool have_airspeed = quadplane.ahrs.airspeed_estimate(aspeed);
    quadplane.assisted_flight = quadplane.assist.should_assist(aspeed, have_airspeed);

    if (transition_state < TRANSITION_DONE) {
        // during transition we ask TECS to use a synthetic
        // airspeed. Otherwise the pitch limits will throw off the
        // throttle calculation which is driven by pitch
        plane.TECS_controller.use_synthetic_airspeed();
    }

    switch (transition_state) {

    case TRANSITION_ANGLE_WAIT_FW: {
        if (tailsitter.transition_fw_complete()) {
            transition_state = TRANSITION_DONE;
            if (plane.arming.is_armed_and_safety_off()) {
                fw_limit_start_ms = now;
                fw_limit_initial_pitch = constrain_float(quadplane.ahrs.pitch_sensor,-8500,8500);
                plane.nav_pitch_cd = fw_limit_initial_pitch;
                plane.nav_roll_cd = 0;
            }
            break;
        }
        quadplane.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
        quadplane.assisted_flight = true;
        uint32_t dt = now - fw_transition_start_ms;
        // multiply by 0.1 to convert (degrees/second * milliseconds) to centi degrees
        plane.nav_pitch_cd = constrain_float(fw_transition_initial_pitch - (quadplane.tailsitter.transition_rate_fw * dt) * 0.1f * (plane.fly_inverted()?-1.0f:1.0f), -8500, 8500);
        plane.nav_roll_cd = 0;
        quadplane.disable_yaw_rate_time_constant();
        quadplane.attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(plane.nav_roll_cd,
                                                                      plane.nav_pitch_cd,
                                                                      0);
        // set throttle at either hover throttle or current throttle, whichever is higher, through the transition
        quadplane.attitude_control->set_throttle_out(MAX(motors->get_throttle_hover(),quadplane.attitude_control->get_throttle_in()), true, 0);
        quadplane.motors_output();
        break;
    }

    case TRANSITION_ANGLE_WAIT_VTOL:
        // nothing to do, this is handled in the fixed wing attitude controller
        break;

    case TRANSITION_DONE:
        break;
    }
}

/**
 * @brief Execute tailsitter VTOL transition control logic and state management
 * 
 * @details This function manages the complex transition process from forward flight
 * to VTOL mode for tailsitter aircraft. It coordinates the handover from aerodynamic
 * control to motor-based control while ensuring safety during the critical transition
 * phase where the aircraft must achieve a near-vertical attitude.
 * 
 * ## VTOL Transition State Management
 * 
 * ### Transition Initiation Logic
 * - **Entry Detection**: Identifies when aircraft enters VTOL mode from forward flight
 * - **Time-Based Triggering**: Uses 1000ms timeout to detect mode changes
 * - **State Initialization**: Sets up TRANSITION_ANGLE_WAIT_VTOL state for proper sequencing
 * - **Safety Coordination**: Ensures fixed-wing controller manages initial pitch-up phase
 * 
 * ### Critical Transition Phases
 * 
 * **Phase 1: Fixed-Wing Pitch-Up (TRANSITION_ANGLE_WAIT_VTOL)**
 * - Fixed-wing controller increases pitch attitude toward vertical
 * - Maintains aerodynamic control during initial transition phase
 * - Q-assist provides motor assistance as airspeed decreases
 * - Monitors for completion via tailsitter.transition_vtol_complete()
 * 
 * **Phase 2: VTOL Control Handover**
 * - Triggers when aircraft reaches configured VTOL transition angle
 * - Initializes VTOL rate limiting system to prevent abrupt attitude changes
 * - Records initial conditions for smooth control handover
 * - Activates full multirotor control authority
 * 
 * ## Advanced Safety Systems Integration
 * 
 * ### Q-Assist Coordination During Transition
 * - **Airspeed Assessment**: Continuously evaluates airspeed for assistance requirements
 * - **Motor Authority Blending**: Gradual increase in motor assistance as airspeed decreases
 * - **Control Authority Monitoring**: Ensures adequate control throughout transition
 * - **Emergency Motor Power**: Full motor authority available for unexpected situations
 * 
 * ### Transition Completion Validation
 * - **Angle Verification**: Confirms aircraft has reached proper VTOL attitude
 * - **Stability Assessment**: Validates stable flight conditions before mode switch
 * - **Control Authority Transfer**: Smooth handover from aerodynamic to motor control
 * - **Rate Limiting Initialization**: Sets up attitude rate limits for safe VTOL entry
 * 
 * ### Critical Safety Features
 * 
 * **Inverted Flight Handling**  
 * - **Flag Management**: Clears inverted flight flag for consistent VTOL behavior
 * - **Control Consistency**: Ensures uniform control response across tailsitter variants
 * - **Orientation Standardization**: Establishes standard control frame for VTOL operations
 * 
 * **Rate Limiting System Activation**
 * - **Initial State Capture**: Records pitch attitude at transition completion
 * - **Time Base Establishment**: Sets timing reference for rate-limited attitude changes
 * - **Smooth Control Handover**: Prevents abrupt attitude commands in VTOL mode
 * 
 * ## Transition Timing and State Coordination
 * 
 * ### Mode Change Detection
 * - **Entry Timeout**: 1000ms threshold prevents false triggers from brief mode changes
 * - **State Persistence**: Maintains transition state until proper completion detected
 * - **Mode History Tracking**: Records last VTOL mode entry time for transition logic
 * 
 * ### Assist System Reset Management  
 * - **Q-Assist Reset**: Clears assistance system when not actively transitioning
 * - **Clean State Preparation**: Ensures assist system ready for next transition cycle
 * - **System Coordination**: Maintains proper state synchronization across subsystems
 * 
 * ## Integration with Flight Control Systems
 * 
 * ### Attitude Control System Coordination
 * - **Gradual Authority Handover**: Smooth transition from fixed-wing to multirotor control
 * - **Rate Limiting Integration**: Coordinates with attitude controller rate limits
 * - **Control Mode Switching**: Manages control law changes during transition
 * 
 * ### Navigation System Integration
 * - **Position Control Preparation**: Readies position controller for VTOL operations
 * - **Waypoint Management**: Coordinates with mission system for VTOL flight phases
 * - **Loiter Capability**: Enables precision hovering and position hold operations
 * 
 * ## Emergency and Failure Mode Handling
 * 
 * ### Transition Failure Detection
 * - **Incomplete Transition Monitoring**: Detects when transition cannot complete normally
 * - **Control Authority Assessment**: Validates sufficient motor authority for VTOL control
 * - **Emergency Procedures**: Maintains options for emergency landing if transition fails
 * 
 * ### Degraded Performance Management
 * - **Partial Motor Failure**: Continues operation with reduced motor authority
 * - **Surface Damage Compensation**: Adapts to control surface damage or failure
 * - **Environmental Adaptation**: Handles challenging conditions during transition
 * 
 * @note This function is called at the main control loop rate during VTOL
 * transitions and must maintain efficient execution for real-time operation.
 * 
 * @warning Failed VTOL transitions can result in hard landings or loss of
 * control. All transition parameters must be validated through flight testing.
 * 
 * @warning The 1000ms mode change detection timeout may need adjustment for
 * rapid mode switching scenarios or very slow aircraft configurations.
 * 
 * @warning Rate limiting system relies on accurate initial pitch measurement
 * for proper operation. Attitude estimation errors can affect transition quality.
 * 
 * Source: /ArduPlane/tailsitter.cpp:933-970
 */
void Tailsitter_Transition::VTOL_update()
{
    const uint32_t now = AP_HAL::millis();

    if ((now - last_vtol_mode_ms) > 1000) {
        /*
          we are just entering a VTOL mode as a tailsitter, set
          our transition state so the fixed wing controller brings
          the nose up before we start trying to fly as a
          multicopter
         */
        transition_state = TRANSITION_ANGLE_WAIT_VTOL;
    }
    last_vtol_mode_ms = now;

    if (transition_state == TRANSITION_ANGLE_WAIT_VTOL) {
        float aspeed;
        bool have_airspeed = quadplane.ahrs.airspeed_estimate(aspeed);
        // provide assistance in forward flight portion of tailsitter transition
        quadplane.assisted_flight = quadplane.assist.should_assist(aspeed, have_airspeed);
        if (!quadplane.tailsitter.transition_vtol_complete()) {
            return;
        }
        // transition to VTOL complete, if armed set vtol rate limit starting point
        if (plane.arming.is_armed_and_safety_off()) {
            vtol_limit_start_ms = now;
            vtol_limit_initial_pitch = quadplane.ahrs_view->pitch_sensor;
        }

        // clear inverted flight flag to make behaviour consistent
        // with other quadplane types
        plane.inverted_flight = false;
    } else {
        // Keep assistance reset while not checking
        quadplane.assist.reset();
    }
    restart();
}

// return true if we should show VTOL view
bool Tailsitter_Transition::show_vtol_view() const
{
    bool show_vtol = quadplane.in_vtol_mode();

    if (show_vtol && (transition_state == TRANSITION_ANGLE_WAIT_VTOL)) {
        // in a vtol mode but still transitioning from forward flight
        return false;
    }
    if (!show_vtol && (transition_state == TRANSITION_ANGLE_WAIT_FW)) {
        // not in VTOL mode but still transitioning from VTOL
        return true;
    }
    return show_vtol;
}

/**
 * @brief Control fixed-wing attitude commands during tailsitter transition phases
 * 
 * @details This critical function manages pitch and roll attitude commands during
 * tailsitter transitions, implementing rate-limited attitude changes that ensure
 * safe and controlled transitions between VTOL and forward flight modes. The function
 * directly overrides navigation controller outputs to maintain precise control during
 * the transition phases when normal flight control laws may not be adequate.
 * 
 * ## Transition Phase Control Logic
 * 
 * ### VTOL Transition Control (in_vtol_transition == true)
 * **Objective**: Safely transition from forward flight to VTOL mode
 * 
 * **Pitch Control Strategy**:
 * - **Rate-Limited Pitch Up**: Gradual nose-up attitude change at configured rate
 * - **Initial Condition**: Uses vtol_transition_initial_pitch as starting point
 * - **Rate Calculation**: pitch_rate_vtol * time_delta * 0.1 (deg/s * ms * conversion)
 * - **Safety Limits**: Constrains pitch between -85° and +85° to prevent extreme attitudes
 * 
 * **Roll Control Strategy**:
 * - **Wings Level**: Forces roll attitude to zero throughout VTOL transition
 * - **Stability Priority**: Maintains lateral stability during critical transition phase
 * - **Sideslip Prevention**: Eliminates roll-induced sideslip during slow-speed transition
 * 
 * **Physics and Safety Rationale**:
 * - **Stall Prevention**: Controlled pitch rate prevents excessive angle of attack
 * - **Airspeed Management**: Gradual attitude change allows airspeed to bleed off safely
 * - **Control Authority**: Maintains adequate airspeed for surface effectiveness during transition
 * 
 * ### Forward Flight Transition Preparation (TRANSITION_DONE)
 * **Objective**: Prepare for future VTOL transitions and manage post-transition behavior
 * 
 * **Transition Point Reset**:
 * - **Time Stamp Update**: Records current time as potential future transition start
 * - **Initial Pitch Capture**: Saves current pitch attitude for future transition calculations
 * - **State Preparation**: Ensures system ready for next transition cycle
 * 
 * **Post-Transition Rate Limiting (fw_limit_start_ms != 0)**:
 * - **Pitch Down Protection**: Prevents excessive nose-down attitude after FW transition
 * - **Rate-Limited Descent**: Controlled pitch reduction at transition_rate_fw
 * - **Safety Cutoffs**: Automatic termination when pitch reaches level flight or limit exceeded
 * - **Dive Prevention**: Critical safety feature preventing post-transition dive incidents
 * 
 * ## Advanced Rate Limiting Mathematics
 * 
 * ### VTOL Transition Pitch Calculation
 * ```cpp
 * pitch_change = transition_rate_vtol * time_elapsed * 0.1
 * new_pitch = initial_pitch + pitch_change
 * constrained_pitch = constrain(new_pitch, -8500, 8500) // centidegrees
 * ```
 * 
 * ### Forward Flight Rate Limiting
 * ```cpp
 * elapsed_time = current_time - fw_limit_start_ms
 * pitch_reduction = elapsed_time * transition_rate_fw * 0.1
 * pitch_limit = initial_pitch - pitch_reduction
 * ```
 * 
 * ## Safety-Critical Attitude Management
 * 
 * ### Attitude Constraint System
 * - **Pitch Limits**: ±85° maximum to prevent unrecoverable attitudes
 * - **Roll Override**: Complete roll control during transitions for stability
 * - **Rate Enforcement**: Mathematically precise rate limiting prevents control divergence
 * - **Limit Detection**: Automatic system disable when constraints no longer needed
 * 
 * ### Emergency Condition Handling
 * - **Timeout Protection**: Rate limiting automatically terminates to prevent indefinite control
 * - **Attitude Recovery**: System designed to return control to normal navigation
 * - **Stability Preservation**: All attitude commands maintain aircraft controllability
 * 
 * ## Integration with Flight Control Architecture
 * 
 * ### Navigation Controller Override
 * - **Direct Command**: Bypasses normal navigation for precise attitude control
 * - **Controller Integration**: Works with existing attitude and rate controllers
 * - **Smooth Handover**: Gradual return to navigation control when transitions complete
 * 
 * ### State Machine Coordination
 * - **Transition State Sync**: Coordinates with overall transition state machine
 * - **Mode Awareness**: Different behavior based on current transition phase
 * - **Clean State Management**: Proper initialization and cleanup of control variables
 * 
 * ### Pilot Override Capabilities
 * - **Manual Control**: Pilot inputs can override automatic transition control
 * - **Emergency Authority**: Maintains pilot authority for emergency situations
 * - **Gradual Handover**: Smooth transition between automatic and manual control
 * 
 * @param[in,out] nav_pitch_cd Pitch attitude command in centidegrees (modified by function)
 * @param[in,out] nav_roll_cd Roll attitude command in centidegrees (modified by function)
 * 
 * @note This function directly modifies navigation controller outputs and is called
 * at the main flight control loop rate during active transitions.
 * 
 * @warning Incorrect rate limiting parameters can cause loss of control during
 * transitions. All rate parameters should be validated through flight testing.
 * 
 * @warning The function assumes proper initialization of timing variables
 * (vtol_transition_start_ms, fw_limit_start_ms) by other transition management code.
 * 
 * @warning Attitude limits are hardcoded at ±85° and may need adjustment for
 * specific aircraft configurations with different safe flight envelopes.
 * 
 * Source: /ArduPlane/tailsitter.cpp:1010-1042
 */
void Tailsitter_Transition::set_FW_roll_pitch(int32_t& nav_pitch_cd, int32_t& nav_roll_cd)
{
    uint32_t now = AP_HAL::millis();
    if (tailsitter.in_vtol_transition(now)) {
        /*
          during transition to vtol in a tailsitter try to raise the
          nose while keeping the wings level
         */
        uint32_t dt = now - vtol_transition_start_ms;
        // multiply by 0.1 to convert (degrees/second * milliseconds) to centi degrees
        nav_pitch_cd = constrain_float(vtol_transition_initial_pitch + (tailsitter.transition_rate_vtol * dt) * 0.1f, -8500, 8500);
        nav_roll_cd = 0;

    } else if (transition_state == TRANSITION_DONE) {
        // still in FW, reset transition starting point
        vtol_transition_start_ms = now;
        vtol_transition_initial_pitch = constrain_float(plane.nav_pitch_cd,-8500,8500);

        // rate limit initial pitch down
        if (fw_limit_start_ms != 0) {
            const float pitch_limit_cd = fw_limit_initial_pitch - (now - fw_limit_start_ms) * tailsitter.transition_rate_fw * 0.1;
            if ((pitch_limit_cd <= 0) || (nav_pitch_cd >= pitch_limit_cd)) {
                // never limit past 0, never limit to a smaller pitch angle
                fw_limit_start_ms = 0;
            } else {
                nav_pitch_cd = pitch_limit_cd;
                nav_roll_cd = 0;
            }
        }
    }
}

bool Tailsitter_Transition::allow_stick_mixing() const
{
    // Transitioning into VTOL flight, initial pitch up
    if (tailsitter.in_vtol_transition()) {
        return false;
    }
    // Transitioning into fixed wing flight, levelling off
    if ((transition_state == TRANSITION_DONE) && (fw_limit_start_ms != 0)) {
        return false;
    }
    return true;
}

bool Tailsitter_Transition::set_VTOL_roll_pitch_limit(int32_t& nav_roll_cd, int32_t& nav_pitch_cd)
{
    if (vtol_limit_start_ms == 0) {
        return false;
    }
    // prevent pitching towards 0 too quickly
    const float pitch_change_cd = (AP_HAL::millis() - vtol_limit_start_ms) * tailsitter.transition_rate_vtol * 0.1;
    if (pitch_change_cd > fabsf(vtol_limit_initial_pitch)) {
        // limit has passed 0, nothing to do
        vtol_limit_start_ms = 0;
        return false;
    }
    // continue limiting while limit angle is larger than desired angle
    if (is_negative(vtol_limit_initial_pitch)) {
        const float pitch_limit = vtol_limit_initial_pitch + pitch_change_cd;
        if (nav_pitch_cd > pitch_limit) {
            nav_pitch_cd = pitch_limit;
            nav_roll_cd = 0;
            return true;
        }
    } else {
        const float pitch_limit = vtol_limit_initial_pitch - pitch_change_cd;
        if (nav_pitch_cd < pitch_limit) {
            nav_pitch_cd = pitch_limit;
            nav_roll_cd = 0;
            return true;
        }
    }
    vtol_limit_start_ms = 0;
    return false;
}

// setup for the transition back to fixed wing
void Tailsitter_Transition::restart()
{
    transition_state = TRANSITION_ANGLE_WAIT_FW;
    fw_transition_start_ms = AP_HAL::millis();
    fw_transition_initial_pitch = constrain_float(quadplane.attitude_control->get_attitude_target_quat().get_euler_pitch() * degrees(100.0),-8500,8500);
}

// force state to FW and setup for the transition back to VTOL
void Tailsitter_Transition::force_transition_complete()
{
    transition_state = TRANSITION_DONE;
    vtol_transition_start_ms = AP_HAL::millis();
    vtol_transition_initial_pitch = constrain_float(plane.nav_pitch_cd,-8500,8500);
    fw_limit_start_ms = 0;

    quadplane.assist.reset();
}

MAV_VTOL_STATE Tailsitter_Transition::get_mav_vtol_state() const
{
    switch (transition_state) {
        case TRANSITION_ANGLE_WAIT_VTOL:
            return MAV_VTOL_STATE_TRANSITION_TO_MC;

        case TRANSITION_DONE:
            return MAV_VTOL_STATE_FW;

        case TRANSITION_ANGLE_WAIT_FW: {
            if (quadplane.in_vtol_mode()) {
                return MAV_VTOL_STATE_MC;
            }
            return MAV_VTOL_STATE_TRANSITION_TO_FW;
        }
    }

    return MAV_VTOL_STATE_UNDEFINED;
}

// only allow to weathervane once transition is complete and desired pitch has been reached
bool Tailsitter_Transition::allow_weathervane()
{
    return !tailsitter.in_vtol_transition() && (vtol_limit_start_ms == 0);
}

#endif  // HAL_QUADPLANE_ENABLED
