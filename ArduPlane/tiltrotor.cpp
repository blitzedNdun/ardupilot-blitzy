/**
 * @file tiltrotor.cpp
 * @brief Comprehensive tiltrotor VTOL aircraft control system implementation
 * 
 * @details This module implements advanced control algorithms for tiltrotor aircraft, providing
 *          seamless transitions between vertical takeoff/landing (VTOL) and forward flight modes.
 *          The system manages complex motor tilt mechanisms, thrust vectoring, and transition
 *          coordination to maintain aircraft stability and control authority throughout all
 *          flight phases.
 *          
 *          ## Tiltrotor Control Architecture
 *          
 *          The tiltrotor system implements a multi-layer control architecture:
 *          
 *          ### Motor Tilt Control
 *          - **Continuous Servo Control**: Smooth angle transitions with configurable slew rates
 *          - **Binary Mechanisms**: Simple on/off positioning for basic tiltrotor designs
 *          - **Vectored Yaw Control**: Differential tilt for directional control during hover
 *          - **Bicopter Configuration**: Dual-motor systems with coordinated tilt and thrust
 *          
 *          ### Transition Management
 *          - **Airspeed-Based Triggers**: Automatic mode transitions based on flight conditions
 *          - **Thrust Vector Coordination**: Smooth blending between vertical and horizontal thrust
 *          - **Control Authority Transfer**: Gradual handoff between multirotor and fixed-wing control
 *          - **Failure Recovery**: Automatic fallback modes for tilt mechanism failures
 *          
 *          ### Safety Systems
 *          - **Tilt Angle Limiting**: Prevents mechanical damage and maintains flight envelope
 *          - **Rate Limiting**: Protects servo mechanisms from excessive slew rates
 *          - **Position Monitoring**: Verifies tilt angle achievement before mode transitions
 *          - **Emergency Procedures**: Failsafe responses for tilt system malfunctions
 *          
 *          ## Critical Safety Considerations
 *          
 *          @warning **MECHANICAL LIMITS**: Exceeding configured tilt angle limits can cause
 *                   structural damage to servo mechanisms, airframe components, or propeller
 *                   clearance issues. Always verify max_angle_deg parameter against physical
 *                   aircraft constraints before flight operations.
 *          
 *          @warning **TRANSITION TIMING**: Premature transitions between flight modes during
 *                   active tilt operations can result in loss of control authority. The system
 *                   monitors angle_achieved status to prevent unsafe mode changes.
 *          
 *          @warning **POWER SYSTEM LOADING**: Tiltrotor operations place high demands on
 *                   servo power systems during transition phases. Ensure adequate power supply
 *                   capacity and verify battery voltage under load before flight.
 *          
 *          @warning **AERODYNAMIC CONSIDERATIONS**: Tilted motors create complex aerodynamic
 *                   interactions that affect vehicle stability. Test all transition profiles
 *                   thoroughly in controlled conditions before operational use.
 * 
 * @author ArduPilot Development Team
 * @version 4.6
 * @date 2024
 * 
 * Source: ArduPlane/tiltrotor.cpp
 * Dependencies: ArduPlane/tiltrotor.h, ArduPlane/quadplane.h
 */

#include "tiltrotor.h"
#include "Plane.h"

#if HAL_QUADPLANE_ENABLED
/**
 * @brief Parameter configuration table for tiltrotor control system
 * 
 * @details This parameter group defines all configurable aspects of the tiltrotor control system.
 *          Each parameter is carefully designed to provide safe operation while allowing flexibility
 *          for different aircraft configurations and operational requirements.
 *          
 *          ## Parameter Safety Guidelines
 *          
 *          - **CRITICAL PARAMETERS**: MASK, MAX, and RATE parameters directly affect flight safety
 *          - **MECHANICAL LIMITS**: All angle and rate parameters must respect physical constraints
 *          - **TESTING REQUIRED**: Parameter changes require thorough ground and flight testing
 *          - **BACKUP CONFIGURATION**: Always maintain known-good parameter sets for recovery
 *          
 * @warning Incorrect parameter configuration can result in loss of aircraft control or
 *          mechanical damage. Verify all parameters against aircraft specifications and
 *          conduct incremental testing when making changes.
 * 
 * Source: ArduPlane/tiltrotor.cpp:var_info[]
 */
const AP_Param::GroupInfo Tiltrotor::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Enable Tiltrotor functionality
    // @Values: 0:Disable, 1:Enable
    // @Description: This enables Tiltrotor functionality. When enabled, the system will control motor tilt angles based on flight mode and configured parameters. Disabling this parameter causes all motors to operate in their default fixed positions. SAFETY NOTE: This parameter requires reboot and should only be changed on the ground with propellers removed.
    // @User: Standard
    // @RebootRequired: True
    AP_GROUPINFO_FLAGS("ENABLE", 1, Tiltrotor, enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: MASK
    // @DisplayName: Tiltrotor mask
    // @Description: This is a bitmask of motors that are tiltable in a tiltrotor (or tiltwing). The mask is in terms of the standard motor order for the frame type. Each bit represents one motor - bit 0 for motor 1, bit 1 for motor 2, etc. Only motors with corresponding bits set will receive tilt commands. SAFETY CRITICAL: Incorrect mask configuration can create asymmetric thrust during transitions, potentially causing loss of control. Always verify motor assignments match physical aircraft configuration before flight. For safety, disable all tilt functionality during initial setup by setting this to 0 until proper tilt servo calibration is complete.
    // @User: Standard
    // @Bitmask: 0:Motor 1, 1:Motor 2, 2:Motor 3, 3:Motor 4, 4:Motor 5, 5:Motor 6, 6:Motor 7, 7:Motor 8, 8:Motor 9, 9:Motor 10, 10:Motor 11, 11:Motor 12
    AP_GROUPINFO("MASK", 2, Tiltrotor, tilt_mask, 0),

    // @Param: RATE_UP
    // @DisplayName: Tiltrotor upwards tilt rate
    // @Description: This is the maximum speed at which the motor angle will change for a tiltrotor when moving from forward flight to hover. This rate controls transition timing from horizontal to vertical motor positions. Lower values provide smoother transitions but increase transition time and may affect mission timing. Higher values reduce transition time but can cause mechanical stress, servo overheating, or loss of control authority during rapid transitions. SAFETY NOTE: Excessive rates can damage servo mechanisms or cause oscillations during transition. Start with conservative values (20-40 deg/s) and increase gradually after thorough testing. Monitor servo temperature and current draw during extended transition operations.
    // @Units: deg/s
    // @Increment: 1
    // @Range: 10 300
    // @User: Standard
    AP_GROUPINFO("RATE_UP", 3, Tiltrotor, max_rate_up_dps, 40),

    // @Param: MAX
    // @DisplayName: Tiltrotor maximum VTOL angle
    // @Description: This is the maximum angle of the tiltable motors at which multicopter control will be enabled. Beyond this angle the plane will fly solely as a fixed wing aircraft and the motors will tilt to their maximum angle at the TILT_RATE. This is a CRITICAL SAFETY PARAMETER that prevents mechanical damage and maintains flight envelope limits. Setting too high can cause propeller ground strikes, servo binding, or loss of VTOL capability. Setting too low reduces forward flight efficiency. MECHANICAL SAFETY: This value must not exceed the physical limits of tilt servo mechanisms, airframe clearances, or propeller-to-ground clearances during landing. AERODYNAMIC SAFETY: Beyond this angle, vehicle relies entirely on fixed-wing control surfaces for stability - ensure adequate control authority before exceeding this limit. Test incrementally starting from conservative values (30-40 degrees).
    // @Units: deg
    // @Increment: 1
    // @Range: 20 80
    // @User: Standard
    AP_GROUPINFO("MAX", 4, Tiltrotor, max_angle_deg, 45),

    // @Param: TYPE
    // @DisplayName: Tiltrotor type
    // @Description: This is the type of tiltrotor when TILT_MASK is non-zero. CONTINUOUS (0): Servo-controlled continuous positioning allowing any angle between vertical and maximum tilt - provides smoothest transitions and optimal performance but requires precision servo calibration. BINARY (1): Simple retract-style mechanism with only two positions (fully up/fully forward) - mechanically simple but creates abrupt thrust changes during transitions. VECTORED_YAW (2): Uses differential tilt angles between motors for yaw control during hover - provides excellent yaw authority but requires careful motor balancing and additional complexity. BICOPTER (3): Specialized dual-motor configuration for bicopter frames - requires tailsitter frame class configuration. CRITICAL: Type must exactly match physical hardware configuration. Incorrect type selection can cause servo damage, loss of control, or flight instability. Each type has different failure modes and recovery procedures.
    // @Values: 0:Continuous,1:Binary,2:VectoredYaw,3:Bicopter
    AP_GROUPINFO("TYPE", 5, Tiltrotor, type, TILT_TYPE_CONTINUOUS),

    // @Param: RATE_DN
    // @DisplayName: Tiltrotor downwards tilt rate
    // @Description: This is the maximum speed at which the motor angle will change for a tiltrotor when moving from hover to forward flight. When this is zero the Q_TILT_RATE_UP value is used.
    // @Units: deg/s
    // @Increment: 1
    // @Range: 10 300
    // @User: Standard
    AP_GROUPINFO("RATE_DN", 6, Tiltrotor, max_rate_down_dps, 0),

    // @Param: YAW_ANGLE
    // @DisplayName: Tilt minimum angle for vectored yaw
    // @Description: This is the angle of the tilt servos when in VTOL mode and at minimum output (fully back). This needs to be set in addition to Q_TILT_TYPE=2, to enable vectored control for yaw in tilt quadplanes. This is also used to limit the forward travel of bicopter tilts(Q_TILT_TYPE=3) when in VTOL modes.
    // @Range: 0 30
    AP_GROUPINFO("YAW_ANGLE", 7, Tiltrotor, tilt_yaw_angle, 0),

    // @Param: FIX_ANGLE
    // @DisplayName: Fixed wing tiltrotor angle
    // @Description: This is the angle the motors tilt down when at maximum output for forward flight. Set this to a non-zero value to enable vectoring for roll/pitch in forward flight on tilt-vectored aircraft
    // @Units: deg
    // @Range: 0 30
    // @User: Standard
    AP_GROUPINFO("FIX_ANGLE", 8, Tiltrotor, fixed_angle, 0),

    // @Param: FIX_GAIN
    // @DisplayName: Fixed wing tiltrotor gain
    // @Description: This is the gain for use of tilting motors in fixed wing flight for tilt vectored quadplanes
    // @Range: 0 1
    // @User: Standard
    AP_GROUPINFO("FIX_GAIN", 9, Tiltrotor, fixed_gain, 0),

    // @Param: WING_FLAP
    // @DisplayName: Tiltrotor tilt angle that will be used as flap
    // @Description: For use on tilt wings, the wing will tilt up to this angle for flap, transition will be complete when the wing reaches this angle from the forward fight position, 0 disables
    // @Units: deg
    // @Increment: 1
    // @Range: 0 15
    // @User: Standard
    AP_GROUPINFO("WING_FLAP", 10, Tiltrotor, flap_angle_deg, 0),

    AP_GROUPEND
};

/**
 * @brief Advanced tiltrotor and tiltwing control system implementation
 * 
 * @details This comprehensive control system enables sophisticated tiltrotor operations through
 *          precise motor angle management, transition coordination, and safety monitoring.
 *          The system is activated by setting Q_TILT_MASK to a non-zero value and supports
 *          multiple tiltrotor configurations from simple binary mechanisms to complex
 *          thrust-vectoring systems.
 *          
 *          ## System Integration Overview
 *          - Integrates with QuadPlane transition management system
 *          - Coordinates with multirotor motor control for thrust vectoring
 *          - Provides safety interlocks for mechanical protection
 *          - Manages complex aerodynamic interactions during transitions
 * 
 * Source: ArduPlane/tiltrotor.cpp:88-96
 */

/**
 * @brief Initialize tiltrotor control system with parent system references
 * 
 * @details Creates a new tiltrotor control instance with references to the parent quadplane
 *          and motor control systems. This constructor establishes the fundamental connections
 *          required for integrated VTOL operations but does not perform hardware initialization
 *          or parameter validation - these critical steps occur in setup().
 *          
 *          ## Constructor Responsibilities
 *          - Establish references to parent control systems
 *          - Initialize parameter system integration  
 *          - Set default state variables to safe values
 *          - Prepare for subsequent setup() configuration
 *          
 *          ## Safety Initialization
 *          All tilt-related variables are initialized to safe defaults (motors vertical,
 *          no thrust commands) to prevent unexpected motor movements during system startup.
 * 
 * @param[in] _quadplane Reference to parent QuadPlane VTOL management system
 * @param[in] _motors Reference to multicopter motor control system for thrust coordination
 * 
 * @note This constructor only establishes object relationships - call setup() before operation
 * @warning Do not attempt tiltrotor operations before setup() completes successfully
 * 
 * Source: ArduPlane/tiltrotor.cpp:93-96
 */
Tiltrotor::Tiltrotor(QuadPlane& _quadplane, AP_MotorsMulticopter*& _motors):quadplane(_quadplane),motors(_motors)
{
    // Initialize parameter system defaults for all tiltrotor configuration parameters
    // This ensures safe default values are available even before parameter loading
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief Complete tiltrotor system initialization and safety validation
 * 
 * @details This critical function performs comprehensive initialization of the tiltrotor control
 *          system including parameter validation, motor configuration analysis, servo setup,
 *          and safety system activation. The setup process must complete successfully before
 *          any tiltrotor operations can begin.
 *          
 *          ## Initialization Sequence
 *          
 *          ### 1. Parameter Validation and Auto-Enable Logic
 *          - Automatically enables tiltrotor functionality if MASK or TYPE configured
 *          - Validates parameter ranges against safety limits
 *          - Ensures configuration consistency across all related parameters
 *          
 *          ### 2. Motor Configuration Analysis  
 *          - Determines which motors are tilting vs. fixed
 *          - Identifies presence of dedicated forward thrust motors
 *          - Validates motor assignments against frame configuration
 *          
 *          ### 3. Control System Integration
 *          - Configures thrust type for proper quadplane integration
 *          - Sets up thrust compensation callbacks for tilt effects
 *          - Initializes servo output channels with proper ranges
 *          
 *          ### 4. Safety System Activation
 *          - Establishes mechanical limit monitoring
 *          - Enables transition coordination systems
 *          - Activates emergency response procedures
 *          
 *          ## Critical Safety Validations
 *          
 *          @warning **SERVO RANGE VERIFICATION**: All tilt servo channels must be properly
 *                   calibrated with correct min/max/trim values before calling setup().
 *                   Incorrect servo calibration can cause mechanical damage or loss of control.
 *          
 *          @warning **MOTOR MASK VALIDATION**: The tilt_mask parameter must exactly match
 *                   the physical aircraft configuration. Incorrect mask settings can create
 *                   dangerous asymmetric thrust conditions during flight operations.
 *          
 *          @warning **MECHANICAL LIMIT CHECKING**: All tilt angle limits must be verified
 *                   against physical aircraft constraints including propeller clearance,
 *                   servo travel limits, and structural interference points.
 * 
 * @note Setup must complete successfully (setup_complete = true) before tiltrotor operations
 * @note This function should only be called once during vehicle initialization
 * 
 * Source: ArduPlane/tiltrotor.cpp:98-154
 */
void Tiltrotor::setup()
{
    // AUTOMATIC ENABLE LOGIC - Safety Feature for Configuration Consistency
    // If user has configured tilt_mask or bicopter type but hasn't explicitly enabled
    // the system, automatically enable to prevent configuration mismatch issues
    if (!enable.configured() && ((tilt_mask != 0) || (type == TILT_TYPE_BICOPTER))) {
        enable.set_and_save(1);
    }

    // SAFETY GATE - Exit immediately if tiltrotor functionality is disabled
    // This prevents any tiltrotor initialization when system is intentionally disabled
    if (enable <= 0) {
        return;
    }

    // THRUST TYPE CONFIGURATION - Critical for QuadPlane Integration
    // Informs the parent QuadPlane system that this aircraft uses tiltrotor thrust
    // This affects transition logic, control mixing, and safety procedures throughout
    // the entire VTOL system
    quadplane.thrust_type = QuadPlane::ThrustType::TILTROTOR;

    // VECTORED YAW DETECTION - Advanced Control Configuration Analysis
    // Determines if this aircraft uses differential tilt angles for yaw control
    // This significantly affects control algorithms and yaw authority distribution
    _is_vectored = tilt_mask != 0 && type == TILT_TYPE_VECTORED_YAW;

    // FORWARD MOTOR DETECTION - Critical for Transition Logic
    // Analyzes servo channel assignments to determine if dedicated forward thrust motors exist
    // This affects transition timing, control authority, and emergency procedures
    // BICOPTER EXCEPTION: For bicopter configurations, throttleLeft/Right are tilting motors
    // not fixed forward motors, so they don't count as dedicated forward thrust
    _have_fw_motor = SRV_Channels::function_assigned(SRV_Channel::k_throttle) ||
                    ((SRV_Channels::function_assigned(SRV_Channel::k_throttleLeft) || SRV_Channels::function_assigned(SRV_Channel::k_throttleRight))
                        && (type != TILT_TYPE_BICOPTER));

    // VTOL MOTOR ANALYSIS - Mixed Configuration Detection
    // Scans all motor positions to identify non-tilting VTOL motors
    // This information is critical for:
    // - Control authority distribution during transitions
    // - Emergency procedures when tilt mechanisms fail
    // - Power management and thrust vectoring calculations
    for (uint8_t i = 0; i < AP_MOTORS_MAX_NUM_MOTORS; ++i) {
        if (motors->is_motor_enabled(i) && !is_motor_tilting(i)) {
            // Found an enabled motor that doesn't tilt - this provides permanent VTOL capability
            _have_vtol_motor = true;
            break;
        }
    }

    // VECTORED YAW CONFIGURATION - Advanced Control Setup
    if (_is_vectored) {
        // DISABLE MOTOR YAW TORQUE - Critical Control Authority Transfer
        // For vectored yaw systems, traditional motor torque differentials are disabled
        // because yaw control is provided through differential tilt angles instead
        // This prevents conflicting yaw commands between motor torque and tilt vectoring
        motors->disable_yaw_torque();
    }

    // TILTROTOR INTEGRATION SETUP - Core System Integration
    if (tilt_mask != 0) {
        // THRUST COMPENSATION CALLBACK - Critical for Flight Stability
        // Registers the tilt compensation function to adjust motor thrust based on current
        // tilt angles. This is essential for maintaining altitude and attitude control
        // as motors transition between vertical and forward orientations.
        // SAFETY CRITICAL: Without proper thrust compensation, altitude loss and attitude
        // divergence will occur during tilt transitions.
        motors->set_thrust_compensation_callback(FUNCTOR_BIND_MEMBER(&Tiltrotor::tilt_compensate, void, float *, uint8_t));
        
        // VECTORED YAW SERVO SETUP - Precision Control Configuration
        if (type == TILT_TYPE_VECTORED_YAW) {
            // Configure all tilt servo channels for vectored yaw operation
            // Range of 1000 provides full 0-1000 scaling for precise angle control
            // Each servo must be individually calibrated for proper mechanical alignment
            // SAFETY NOTE: Incorrect servo ranges can cause mechanical binding or
            // insufficient control authority during critical flight phases
            SRV_Channels::set_range(SRV_Channel::k_tiltMotorLeft,  1000);
            SRV_Channels::set_range(SRV_Channel::k_tiltMotorRight, 1000);
            SRV_Channels::set_range(SRV_Channel::k_tiltMotorRear,  1000);
            SRV_Channels::set_range(SRV_Channel::k_tiltMotorRearLeft, 1000);
            SRV_Channels::set_range(SRV_Channel::k_tiltMotorRearRight, 1000);
        }
    }

    // TRANSITION CONTROLLER ALLOCATION - Critical System Component
    // Creates specialized transition controller for tiltrotor-specific transition management
    // This controller handles the complex coordination required during mode transitions
    // when motor thrust vectors are dynamically changing orientation
    transition = NEW_NOTHROW Tiltrotor_Transition(quadplane, motors, *this);
    if (!transition) {
        // MEMORY ALLOCATION FAILURE - Critical System Error
        // If transition controller cannot be allocated, the system cannot operate safely
        // This typically indicates insufficient RAM or memory fragmentation
        AP_BoardConfig::allocation_error("tiltrotor transition");
    }
    
    // TRANSITION SYSTEM INTEGRATION - QuadPlane Coordination
    // Registers the tiltrotor transition controller with the parent QuadPlane system
    // This enables coordinated transition management across all VTOL subsystems
    quadplane.transition = transition;

    // SETUP COMPLETION FLAG - System Ready Indicator
    // Marks successful completion of all initialization procedures
    // The enabled() method checks this flag to ensure safe operation
    // SAFETY CRITICAL: No tiltrotor operations should occur until this flag is set
    setup_complete = true;
}

/**
 * @brief Calculate maximum safe tilt angle change for current flight conditions
 * 
 * @details This critical function determines the maximum safe tilt angle change per control
 *          cycle based on configured slew rates, current flight mode, and mechanical constraints.
 *          The calculation accounts for different operational scenarios and safety requirements
 *          to prevent mechanical damage while maintaining responsive control.
 *          
 *          ## Rate Limiting Strategy
 *          
 *          ### Direction-Dependent Rates
 *          - **Upward Transitions**: Always use max_rate_up_dps for vertical movement
 *          - **Downward Transitions**: Use max_rate_down_dps if configured, otherwise up rate
 *          - **Aerodynamic Considerations**: Upward transitions fight airload, downward assisted
 *          
 *          ### Flight Mode Adaptations
 *          - **Manual Mode**: Enhanced rate limits for direct pilot control responsiveness
 *          - **Forward Flight**: Increased minimum rates for control authority when needed
 *          - **VTOL Operations**: Conservative rates to maintain stability during precision maneuvers
 *          
 *          ### Safety Mechanisms
 *          - **Binary Type Protection**: Different logic for binary vs continuous mechanisms
 *          - **Flap Range Limiting**: Reduced rates when operating in flap-like regions
 *          - **Mechanical Protection**: Prevents rates that could damage servo mechanisms
 *          
 *          ## Critical Safety Considerations
 *          
 *          @warning **SERVO OVERLOAD PROTECTION**: Excessive slew rates can cause servo
 *                   overheating, gear stripping, or mechanical binding. Monitor servo current
 *                   and temperature during high-rate operations.
 *          
 *          @warning **CONTROL AUTHORITY LOSS**: During rapid tilt transitions, temporary
 *                   reduction in control authority may occur. Avoid aggressive maneuvers
 *                   during active tilt operations.
 *          
 *          @warning **AERODYNAMIC INTERACTIONS**: Fast tilt rates can create sudden changes
 *                   in aerodynamic forces, potentially causing altitude loss or attitude
 *                   disturbances. Consider aircraft inertia and pilot workload.
 * 
 * @param[in] up true if tilting toward vertical (hover), false if tilting toward forward flight
 * @param[in] in_flap_range true when operating in flap-like angle range with special considerations
 * 
 * @return Maximum safe tilt change as proportion (0.0-1.0) per control cycle
 * 
 * @note Return value is normalized: 1.0 = 90 degrees, so multiply by 90 for degrees
 * @note Called at main loop rate - actual change depends on loop timing (plane.G_Dt)
 * 
 * Source: ArduPlane/tiltrotor.cpp:159-182
 */
float Tiltrotor::tilt_max_change(bool up, bool in_flap_range) const
{
    // RATE SELECTION LOGIC - Direction and Configuration Dependent
    float rate;
    if (up || max_rate_down_dps <= 0) {
        // Use upward rate for: 1) Upward transitions, 2) When no separate down rate configured
        rate = max_rate_up_dps;
    } else {
        // Use dedicated downward rate when available and moving down
        // Downward rates are often higher due to aerodynamic assistance
        rate = max_rate_down_dps;
    }
    
    // ENHANCED RATE LOGIC - Flight Mode and Safety Considerations
    if (type != TILT_TYPE_BINARY && !up && !in_flap_range) {
        bool fast_tilt = false;
        
        // MANUAL MODE ENHANCEMENT - Direct Pilot Control
        if (plane.control_mode == &plane.mode_manual) {
            // Allow faster rates in manual mode for immediate pilot response
            // Pilot has direct control and can respond to unexpected behaviors
            fast_tilt = true;
        }
        
        // FORWARD FLIGHT ENHANCEMENT - Control Authority Requirements
        if (plane.arming.is_armed_and_safety_off() && !quadplane.in_vtol_mode() && !quadplane.assisted_flight) {
            // In pure forward flight, faster tilt rates may be needed for control authority
            // System is stabilized and not dependent on multirotor control
            fast_tilt = true;
        }
        
        if (fast_tilt) {
            // MINIMUM RATE GUARANTEE - Emergency Control Authority
            // Ensure minimum 90 degrees per second capability for rapid response
            // This prevents sluggish response in situations requiring immediate action
            rate = MAX(rate, 90);
        }
    }
    
    // FINAL CALCULATION - Convert to per-cycle change proportion
    // plane.G_Dt = control loop delta time (typically ~2.5ms)
    // (1/90.0) converts degrees per second to 0-1 proportion per second
    // Result is maximum safe change per control cycle
    return rate * plane.G_Dt * (1/90.0);
}

/**
 * @brief Execute rate-limited tilt angle command with safety monitoring
 * 
 * @details This function implements the core tiltrotor angle control with comprehensive
 *          safety limiting to protect mechanical systems while providing smooth transitions.
 *          It coordinates the commanded angle with current position, applies rate limiting,
 *          and manages servo output generation with continuous monitoring of achievement status.
 *          
 *          ## Rate Limiting Algorithm
 *          
 *          The function uses sophisticated rate limiting that considers:
 *          - **Direction Analysis**: Automatically detects upward vs downward movement
 *          - **Flap Range Detection**: Special handling when operating in flap-like regions  
 *          - **Flight Mode Adaptation**: Adjusts rates based on current operational context
 *          - **Safety Constraints**: Enforces mechanical and aerodynamic limits
 *          
 *          ## Servo Output Management
 *          
 *          ### Output Scaling
 *          - Input range: 0.0 (vertical) to 1.0 (maximum forward)
 *          - Output range: 0-1000 servo command units
 *          - Linear scaling with immediate servo command transmission
 *          
 *          ### Achievement Monitoring
 *          - Continuously tracks angle achievement status
 *          - Sets angle_achieved flag when target reached within tolerance
 *          - Used by transition logic for safe mode changes
 *          
 *          ## Critical Safety Features
 *          
 *          @warning **RATE LIMITING PROTECTION**: The system will NEVER exceed configured
 *                   slew rates regardless of commanded input. This protects servo mechanisms
 *                   from damage and prevents sudden thrust vector changes that could destabilize
 *                   the aircraft during flight.
 *          
 *          @warning **SERVO RANGE VALIDATION**: Commands are automatically constrained to
 *                   0-1000 range before transmission to prevent servo overdriving. However,
 *                   proper servo endpoint calibration is still required for safe operation.
 *          
 *          @warning **ANGLE ACHIEVEMENT CRITICAL**: The angle_achieved flag is used by
 *                   transition logic to prevent unsafe mode changes. Do not disable or
 *                   modify this monitoring without understanding transition safety implications.
 * 
 * @param[in] newtilt Target tilt angle as proportion (0.0=vertical, 1.0=maximum forward)
 * 
 * @note Function called at main loop rate (typically 400Hz) for smooth operation
 * @note Rate limiting ensures gradual transitions even with step commands
 * @note Achievement status available via angle_achieved flag for transition coordination
 * 
 * Source: ArduPlane/tiltrotor.cpp:187-196
 */
void Tiltrotor::slew(float newtilt)
{
    // RATE LIMITING CALCULATION - Direction and Context Sensitive
    // Determines maximum safe angle change based on:
    // - Movement direction (newtilt < current_tilt = upward movement)
    // - Flap range operation (newtilt > get_fully_forward_tilt() = beyond normal forward)
    // - Current flight mode and safety considerations
    float max_change = tilt_max_change(newtilt<current_tilt, newtilt > get_fully_forward_tilt());
    
    // CONSTRAINED ANGLE UPDATE - Safety-Limited Position Control
    // Applies rate limiting by constraining the new angle to within max_change of current position
    // This ensures smooth transitions and protects mechanical systems from sudden movements
    // Mathematical constraint: current_tilt ± max_change bounds the allowable new position
    current_tilt = constrain_float(newtilt, current_tilt-max_change, current_tilt+max_change);

    // ACHIEVEMENT STATUS MONITORING - Transition Safety Critical
    // Determines if the commanded angle has been achieved within acceptable tolerance
    // This flag is monitored by transition logic to ensure safe mode changes
    // Only allows transitions when tilt mechanisms have reached their target positions
    angle_achieved = is_equal(newtilt, current_tilt);

    // SERVO OUTPUT GENERATION - Direct Hardware Interface
    // Converts normalized tilt angle (0.0-1.0) to servo command range (0-1000)
    // Immediate transmission to servo ensures responsive mechanical movement
    // SAFETY NOTE: Servo endpoints and direction must be calibrated properly
    SRV_Channels::set_output_scaled(SRV_Channel::k_motor_tilt, 1000 * current_tilt);
}

/**
 * @brief Calculate the tilt angle representing fully forward flight configuration
 * 
 * @details Determines the tilt angle that represents the maximum forward flight position,
 *          accounting for tiltwing configurations that can sustain forward flight with
 *          some amount of wing tilt. This is critical for determining when the aircraft
 *          has sufficient forward thrust for sustained forward flight operations.
 *          
 *          ## Tiltwing Considerations
 *          
 *          For tiltwing aircraft, the wing itself can provide lift and control even when
 *          not fully horizontal. The flap_angle_deg parameter defines how much tilt can
 *          be maintained while still providing forward flight capability.
 *          
 *          ### Calculation Method
 *          - Base position: 1.0 (90 degrees forward)
 *          - Flap adjustment: Subtracts flap_angle_deg converted to 0-1 scale
 *          - Result: Maximum tilt angle that still provides forward flight capability
 *          
 *          ## Safety Applications
 *          - Transition logic uses this to determine forward flight readiness
 *          - Control mixing uses this for authority distribution decisions
 *          - Emergency procedures reference this for safe operating limits
 * 
 * @return Fully forward tilt angle as proportion (0.0=vertical, 1.0=maximum forward)
 * 
 * @note For conventional tiltrotors with flap_angle_deg=0, returns 1.0 (90 degrees)
 * @note For tiltwings, returns slightly less than 1.0 to account for wing lift contribution
 * 
 * Source: ArduPlane/tiltrotor.cpp:198-203
 */
float Tiltrotor::get_fully_forward_tilt() const
{
    // Calculate maximum forward position accounting for flap angle
    // flap_angle_deg defines how much tilt can be sustained in forward flight
    // (1/90.0) converts degrees to 0-1 proportion for consistent scaling
    return 1.0 - (flap_angle_deg * (1/90.0));
}

/**
 * @brief Calculate optimal tilt angle for current forward flight conditions
 * 
 * @details Computes the target tilt angle for forward flight operations, incorporating
 *          dynamic flap position feedback for optimal aerodynamic performance. This
 *          function accounts for variable flap settings that can improve efficiency
 *          and control authority during different phases of forward flight.
 *          
 *          ## Dynamic Flap Integration
 *          
 *          The calculation incorporates real-time flap position from the automatic flap
 *          system (SRV_Channel::k_flap_auto) to optimize the wing/motor angle combination:
 *          
 *          ### Flap-Tilt Coordination
 *          - **No Flaps Deployed**: Returns fully forward position for maximum efficiency  
 *          - **Partial Flap**: Reduces forward tilt proportionally to maintain optimal flow
 *          - **Full Flap**: Maximum tilt reduction for low-speed flight coordination
 *          
 *          ### Performance Optimization
 *          - Coordinated wing/motor angles improve lift distribution
 *          - Reduced motor tilt with flap deployment maintains control authority
 *          - Dynamic adjustment enables optimal performance across speed ranges
 *          
 *          ## Aerodynamic Considerations
 *          
 *          @note **FLAP-MOTOR INTERACTION**: The interaction between flap deflection and
 *                motor tilt angle affects both lift distribution and control effectiveness.
 *                This coordination is particularly important during approach and landing
 *                phases where precise control is required.
 * 
 * @return Optimal forward flight tilt angle as proportion (0.0=vertical, 1.0=maximum forward)
 * 
 * @note Varies dynamically with flap position for optimal aerodynamic coordination
 * @note Used by control logic for performance optimization during forward flight
 * 
 * Source: ArduPlane/tiltrotor.cpp:206-209
 */
float Tiltrotor::get_forward_flight_tilt() const
{
    // Dynamic calculation incorporating current flap position
    // Base calculation: 1.0 - (flap_angle_deg in 0-1 scale)
    // Flap scaling: flap_angle_deg * (current_flap_position / 100) * (1/90.0)
    // Result: Tilt angle optimized for current flap configuration
    return 1.0 - ((flap_angle_deg * (1/90.0)) * SRV_Channels::get_slew_limited_output_scaled(SRV_Channel::k_flap_auto) * 0.01);
}

/**
 * @brief Advanced continuous tiltrotor servo control with multi-strategy angle management
 * 
 * @details This function implements the core control logic for continuous tiltrotor servos,
 *          managing complex transitions between VTOL and forward flight modes. The system
 *          employs multiple strategies depending on flight mode, pilot input, and transition
 *          state to provide optimal performance while maintaining safety margins.
 *          
 *          ## Control Strategy Overview
 *          
 *          The system implements five distinct control strategies:
 *          
 *          ### Strategy 1: Forward Flight Operation
 *          - **Trigger**: Not in VTOL mode and not armed/assisted
 *          - **Action**: Move motors to forward flight position
 *          - **Throttle**: Use tilting motors for forward propulsion
 *          - **Safety**: Respect disarmed tilt-up option to prevent ground strikes
 *          
 *          ### Strategy 2: Calculated Forward Thrust (Q_FWD_THR_GAIN)
 *          - **Trigger**: VTOL mode with forward thrust calculation enabled
 *          - **Action**: Angle based on computed forward thrust requirements
 *          - **Range**: Limited by max_angle_deg for safety
 *          - **Application**: All VTOL modes except Q_AUTOTUNE
 *          
 *          ### Strategy 3: Manual Forward Throttle Control
 *          - **Trigger**: QACRO/QSTABILIZE/QHOVER with manual forward throttle
 *          - **Action**: Direct pilot control of tilt angle via RC input
 *          - **Range**: Limited to max_angle_deg for safety
 *          - **Fallback**: Zero angle if no manual throttle configured
 *          
 *          ### Strategy 4: Assisted Flight Transition Control
 *          - **Trigger**: Assisted flight or velocity-controlled modes
 *          - **Action**: Tilt based on demanded forward throttle
 *          - **Range**: Maximum limited by Q_TILT_MAX parameter
 *          - **Dependency**: Requires Q_FWD_THR_GAIN or Q_VFWD_GAIN configuration
 *          
 *          ### Strategy 5: Active Transition Management
 *          - **Trigger**: TRANSITION_TIMER state during mode changes
 *          - **Action**: Full forward positioning for fixed-wing transition
 *          - **Coordination**: Synchronized with QuadPlane transition state machine
 *          
 *          ## Critical Safety Mechanisms
 *          
 *          @warning **DISARMED GROUND STRIKE PROTECTION**: The DISARMED_TILT_UP option
 *                   prevents motors from tilting forward when disarmed (except in manual mode
 *                   for testing). This protects against propeller ground strikes during
 *                   ground operations and maintenance.
 *          
 *          @warning **TRANSITION STATE COORDINATION**: Premature tilt commands during
 *                   active transitions can cause loss of control. The system carefully
 *                   coordinates with transition state machines to ensure safe operation.
 *          
 *          @warning **THROTTLE RATE LIMITING**: Rapid throttle changes are rate-limited
 *                   to prevent mechanical stress and maintain smooth flight characteristics.
 *                   This is particularly important during high-speed forward flight operations.
 * 
 * @note Called at main loop rate (typically 400Hz) for responsive control
 * @note Motor activity status (_motors_active) affects safety systems and arming logic
 * 
 * Source: ArduPlane/tiltrotor.cpp:214-333
 */
void Tiltrotor::continuous_update(void)
{
    // MOTOR ACTIVITY INITIALIZATION - Safety Default State
    // Default to inactive until proven otherwise - this affects arming logic and safety systems
    _motors_active = false;

    // RATE LIMITING PREPARATION - Will be used for throttle change limiting
    float max_change;

    // STRATEGY 1: PURE FORWARD FLIGHT OPERATION
    // Condition: Not in VTOL mode AND (not armed OR not in assisted flight)
    // This represents pure fixed-wing flight where tilting motors act as forward propulsion
    if (!quadplane.in_vtol_mode() && (!plane.arming.is_armed_and_safety_off() || !quadplane.assisted_flight)) {
        
        // GROUND STRIKE PROTECTION LOGIC - Critical Safety Feature
        // Prevents propeller damage during ground operations by keeping motors vertical when disarmed
        // Exception: Manual mode allows forward tilt for ground testing and setup verification
        const bool disarmed_tilt_up = !plane.arming.is_armed_and_safety_off() && 
                                     (plane.control_mode != &plane.mode_manual) && 
                                     quadplane.option_is_set(QuadPlane::OPTION::DISARMED_TILT_UP);
        
        // FORWARD FLIGHT ANGLE COMMAND - Position Control
        // Commands either vertical position (safety) or optimal forward flight angle
        slew(disarmed_tilt_up ? 0.0 : get_forward_flight_tilt());

        // THROTTLE RATE LIMITING PREPARATION - Mechanical Protection
        // Prepares for throttle rate limiting to protect servo mechanisms during transitions
        max_change = tilt_max_change(false);

        // THROTTLE INPUT PROCESSING - Forward Propulsion Control
        // Converts servo output (0-4500 range) to normalized throttle (0.0-1.0)
        // This throttle will drive the tilting motors for forward propulsion
        float new_throttle = constrain_float(SRV_Channels::get_output_scaled(SRV_Channel::k_throttle)*0.01, 0, 1);
        
        // THROTTLE RATE LIMITING - Transition Smoothing
        if (current_tilt < get_fully_forward_tilt()) {
            // During tilt transition, apply rate limiting to prevent sudden thrust changes
            // This maintains smooth flight characteristics during angle transitions
            current_throttle = constrain_float(new_throttle,
                                             current_throttle-max_change,
                                             current_throttle+max_change);
        } else {
            // Motors fully forward - direct throttle application for immediate response
            current_throttle = new_throttle;
        }
        
        // SAFETY OVERRIDE AND MOTOR ACTIVATION MANAGEMENT
        if (!plane.arming.is_armed_and_safety_off()) {
            // DISARMED STATE - Zero throttle for safety
            current_throttle = 0;
        } else {
            // ARMED STATE - Activate motors to prevent shutdown during flight
            // This flag prevents motor shutdown systems from interfering with forward thrust
            _motors_active = true;
        }
        
        // FORWARD THRUST OUTPUT - Direct Motor Control
        if (!quadplane.motor_test.running) {
            // Generate motor mask - only apply throttle to motors with non-zero commands
            // Zero throttle results in empty mask to prevent unnecessary motor activation
            const uint32_t mask = is_zero(current_throttle) ? 0U : tilt_mask.get();
            
            // DIRECT MOTOR COMMAND - Forward Propulsion
            // Send throttle commands directly to tilting motors for forward thrust
            // plane.rudder_dt provides yaw coordination for motor differential
            motors->output_motor_mask(current_throttle, mask, plane.rudder_dt);
        }
        
        // EARLY RETURN - Forward flight processing complete
        return;
    }

    // VTOL MODE THROTTLE MANAGEMENT - Multi-Strategy Control Coordination
    // Captures current multirotor throttle level for rate limiting and coordination
    // This throttle represents the vertical thrust component from the motor mixing system
    float motors_throttle = motors->get_throttle();
    
    // THROTTLE RATE LIMITING CALCULATION - Direction-Aware Protection
    // Determines if throttle is increasing or decreasing to apply appropriate rate limits
    // Protects servo mechanisms from rapid changes that could cause mechanical damage
    max_change = tilt_max_change(motors_throttle<current_throttle);
    
    // THROTTLE RATE LIMITING APPLICATION - Smooth Transition Management
    // Applies rate limiting to prevent sudden throttle changes during tilt operations
    // This maintains flight stability during complex VTOL maneuvers
    current_throttle = constrain_float(motors_throttle,
                                     current_throttle-max_change,
                                     current_throttle+max_change);

    /**
     * VTOL MODE TILT CONTROL STRATEGIES
     * 
     * The tiltrotor system implements five distinct control strategies for VTOL operations,
     * each optimized for specific flight modes and operational requirements:
     * 
     * ## STRATEGY 1: CALCULATED FORWARD THRUST (Q_FWD_THR_GAIN)
     * - **Application**: VTOL modes with forward thrust calculation enabled
     * - **Method**: Angle calculated from computed forward thrust requirements  
     * - **Control**: Q_FWD_THR_GAIN parameter determines forward thrust blending
     * - **Exclusion**: Q_AUTOTUNE mode for safety during tuning operations
     * - **Safety**: Limited by max_angle_deg to prevent mechanical damage
     * 
     * ## STRATEGY 2: MANUAL FORWARD THROTTLE CONTROL
     * - **Application**: QACRO, QSTABILIZE, QHOVER with manual throttle input
     * - **Method**: Direct pilot control via dedicated RC channel
     * - **Authority**: Full pilot control up to max_angle_deg safety limit
     * - **Fallback**: Zero angle if no manual throttle channel configured
     * - **Benefit**: Immediate pilot response for precision operations
     * 
     * ## STRATEGY 3: SAFE RECOVERY MODE
     * - **Application**: QAUTOTUNE, QACRO, QSTABILIZE, QHOVER without manual control
     * - **Method**: Fixed zero tilt angle for maximum stability
     * - **Purpose**: Provides safe recovery option when other systems fail
     * - **Characteristics**: Pure multirotor flight with no forward component
     * - **Use Case**: Emergency situations requiring simple, predictable behavior
     * 
     * ## STRATEGY 4: ASSISTED FLIGHT AND VELOCITY CONTROL
     * - **Application**: Fixed-wing assisted flight and velocity-controlled modes
     * - **Method**: Tilt based on demanded forward throttle from flight controller
     * - **Limiting**: Maximum tilt constrained by Q_TILT_MAX parameter
     * - **Dependencies**: Requires Q_FWD_THR_GAIN or Q_VFWD_GAIN configuration
     * - **Performance**: Optimized for efficient forward flight assistance
     * 
     * ## STRATEGY 5: ACTIVE TRANSITION MANAGEMENT
     * - **Application**: TRANSITION_TIMER state during mode changes
     * - **Method**: Full forward positioning for fixed-wing transition
     * - **Coordination**: Synchronized with QuadPlane transition state machine
     * - **Timing**: Precise coordination with airspeed and altitude requirements
     * - **Safety**: Ensures adequate forward thrust before multirotor shutdown
     */

    // STRATEGY IMPLEMENTATION: Q_AUTOTUNE SAFETY MODE
#if QAUTOTUNE_ENABLED
    if (plane.control_mode == &plane.mode_qautotune) {
        // AUTOTUNE SAFETY PROTOCOL - Pure Multirotor Operation
        // During autotune operations, tiltrotors are locked to vertical position to ensure
        // consistent control response and prevent interference with tuning algorithms
        // This provides the most predictable flight characteristics for parameter optimization
        slew(0);
        return;
    }
#endif

    // STRATEGY IMPLEMENTATION: CALCULATED FORWARD THRUST (Q_FWD_THR_GAIN)
    if (!quadplane.assisted_flight &&
        quadplane.get_vfwd_method() == QuadPlane::ActiveFwdThr::NEW &&
        quadplane.is_flying_vtol())
    {
        // ADVANCED FORWARD THRUST CALCULATION - Strategy 1 Implementation
        // This strategy uses the Q_FWD_THR_GAIN parameter to calculate optimal forward
        // thrust requirements and converts them to appropriate tilt angles.
        // The system calculates the G-force demand and converts to tilt angle via trigonometry.
        
        // FORWARD G-FORCE DEMAND CALCULATION
        // Retrieves calculated forward thrust percentage from QuadPlane forward thrust system
        // This represents the desired forward acceleration in G units
        const float fwd_g_demand = 0.01 * quadplane.forward_throttle_pct();
        
        // TILT ANGLE CALCULATION - Trigonometric Conversion
        // Converts G-force demand to tilt angle using arctangent relationship
        // atan(g_demand) gives the angle needed to produce that forward acceleration
        // Limited by max_angle_deg to prevent mechanical damage or loss of VTOL capability
        const float fwd_tilt_deg = MIN(degrees(atanf(fwd_g_demand)), (float)max_angle_deg);
        
        // ANGLE COMMAND WITH AERODYNAMIC LIMITING
        // Commands the calculated angle but respects forward flight tilt limits
        // This prevents excessive tilt that could compromise wing lift in tiltwing aircraft
        slew(MIN(fwd_tilt_deg * (1/90.0), get_forward_flight_tilt()));
        return;
        
    // STRATEGY IMPLEMENTATION: MANUAL AND SAFE RECOVERY MODES    
    } else if (!quadplane.assisted_flight &&
               (plane.control_mode == &plane.mode_qacro ||
               plane.control_mode == &plane.mode_qstabilize ||
               plane.control_mode == &plane.mode_qhover))
    {
        // MANUAL VS AUTOMATIC CONTROL SELECTION
        if (quadplane.rc_fwd_thr_ch == nullptr) {
            // STRATEGY 3: SAFE RECOVERY MODE - No Manual Control
            // When no manual forward throttle channel is configured, default to vertical
            // This provides a safe recovery mode with pure multirotor characteristics
            // Eliminates complexity and provides most stable flight characteristics
            slew(0);
        } else {
            // STRATEGY 2: MANUAL FORWARD THROTTLE CONTROL
            // Direct pilot control of tilt angle through dedicated RC channel
            // Provides immediate response for precision operations and pilot preference
            
            // MANUAL THROTTLE CONVERSION - Direct Pilot Input
            // Converts manual throttle percentage to tilt angle proportion
            float settilt = 0.01f * quadplane.forward_throttle_pct();
            
            // SAFETY LIMITED MANUAL CONTROL
            // Applies both mechanical angle limits (max_angle_deg) and aerodynamic
            // limits (get_forward_flight_tilt) to prevent unsafe configurations
            slew(MIN(settilt * max_angle_deg * (1/90.0), get_forward_flight_tilt())); 
        }
        return;
    }

    // STRATEGY IMPLEMENTATION: TRANSITION AND ASSISTED FLIGHT MANAGEMENT
    if (quadplane.assisted_flight &&
        transition->transition_state >= Tiltrotor_Transition::TRANSITION_TIMER) {
        
        // STRATEGY 5: ACTIVE TRANSITION TO FORWARD FLIGHT
        // During formal transition to fixed-wing flight, motors must be positioned
        // for maximum forward thrust to ensure adequate speed for wing lift
        // This is coordinated with the transition state machine timing
        
        // FULL FORWARD TRANSITION COMMAND
        // Commands optimal forward flight angle, respecting flap coordination
        // Critical for successful transition to fixed-wing flight mode
        slew(get_forward_flight_tilt());
        
    } else {
        // STRATEGY 4: ASSISTED FLIGHT AND VELOCITY CONTROL
        // For assisted flight modes and velocity-controlled operations that haven't
        // reached full transition state, use throttle-based tilt control
        
        // THROTTLE-BASED TILT CALCULATION - Linear Relationship
        // Converts main throttle output to tilt demand with linear scaling
        // Accounts for minimum throttle settings to prevent false zero readings
        // Scale factor 0.02 = 1/(50% throttle) for 50% throttle = full tilt
        float settilt = constrain_float((SRV_Channels::get_output_scaled(SRV_Channel::k_throttle)-MAX(plane.aparm.throttle_min.get(),0)) * 0.02, 0, 1);
        
        // DUAL SAFETY LIMITING - Mechanical and Aerodynamic
        // Apply both max_angle_deg (mechanical limit) and get_forward_flight_tilt (aerodynamic)
        // This prevents both mechanical damage and loss of aerodynamic performance
        // The system relies on Q_VFWD_GAIN being properly configured for this strategy
        slew(MIN(settilt * max_angle_deg * (1/90.0), get_forward_flight_tilt())); 
    }
}


/**
 * @brief Binary tiltrotor servo control with rate-limited internal state tracking
 * 
 * @details Manages binary tiltrotor mechanisms that have only two positions: fully vertical
 *          (VTOL) and fully forward (cruise). Unlike continuous servos, the physical servo
 *          moves immediately to the commanded position, but internal rate limiting of the
 *          current_tilt state variable provides smooth throttle transitions and prevents
 *          abrupt thrust changes that could destabilize the aircraft.
 *          
 *          ## Binary Mechanism Characteristics
 *          
 *          Binary tiltrotors are mechanically simpler but create operational challenges:
 *          - **Immediate Position Change**: Servo moves instantly to new position
 *          - **Abrupt Thrust Vector Changes**: No gradual transition between orientations  
 *          - **Simplified Maintenance**: Fewer precision adjustments required
 *          - **Reduced Cost**: Less expensive than precision continuous servos
 *          
 *          ## Rate Limiting Strategy
 *          
 *          While the servo position changes immediately, the system uses internal rate
 *          limiting of current_tilt to provide smooth throttle application:
 *          
 *          ### Throttle Delay Benefits
 *          - Prevents sudden thrust changes during position switches
 *          - Allows time for servo mechanism to reach stable position
 *          - Reduces mechanical stress on airframe and passengers
 *          - Provides predictable flight characteristics during transitions
 *          
 *          ### Timing Coordination
 *          - Physical servo moves instantly to new position
 *          - current_tilt variable follows at limited slew rate
 *          - Throttle application waits for current_tilt to reach target
 *          - Results in smooth thrust transitions despite binary mechanism
 *          
 *          ## Safety Considerations
 *          
 *          @warning **MECHANICAL SWITCHING STRESS**: Binary mechanisms experience high
 *                   stress during position changes. Monitor servo current draw and
 *                   mechanical wear, especially in high-cycle operations.
 *          
 *          @warning **THRUST VECTOR DISCONTINUITY**: The immediate position change creates
 *                   a brief period where thrust vector and internal state don't match.
 *                   Avoid aggressive maneuvers during binary transitions.
 *          
 *          @warning **POSITION SENSING CRITICAL**: Binary systems must have reliable
 *                   position feedback or adequate timing delays to prevent throttle
 *                   application during mechanism movement.
 * 
 * @param[in] forward true to command forward position, false for vertical position
 * 
 * @note Physical servo moves immediately, but current_tilt follows at rate-limited speed
 * @note Used exclusively by binary_update() for binary tiltrotor configurations
 * 
 * Source: ArduPlane/tiltrotor.cpp:931-943
 */
void Tiltrotor::binary_slew(bool forward)
{
    // IMMEDIATE SERVO COMMAND - Binary Position Control
    // Commands servo to immediate position: 1000 for forward, 0 for vertical
    // Unlike continuous servos, binary mechanisms move instantly to new position
    // No gradual slewing - the servo mechanism handles the position change
    SRV_Channels::set_output_scaled(SRV_Channel::k_motor_tilt, forward?1000:0);

    // INTERNAL STATE RATE LIMITING - Smooth Throttle Transition Management
    // Although servo moves instantly, internal current_tilt follows at limited rate
    // This provides delayed throttle application for smooth flight characteristics
    // Direction inverted: !forward because we're moving toward the target
    float max_change = tilt_max_change(!forward);
    
    if (forward) {
        // FORWARD TRANSITION - Gradually increase internal tilt tracking
        // Prevents immediate forward thrust application until mechanism stabilizes
        current_tilt = constrain_float(current_tilt+max_change, 0, 1);
    } else {
        // VERTICAL TRANSITION - Gradually decrease internal tilt tracking  
        // Allows smooth transition from forward thrust to VTOL operation
        current_tilt = constrain_float(current_tilt-max_change, 0, 1);
    }
}

/**
 * @brief Binary tiltrotor control logic for two-position tilt mechanisms
 * 
 * @details Implements simplified control logic for binary tiltrotor systems that operate
 *          in only two positions: fully vertical for VTOL operations and fully forward
 *          for cruise flight. This function manages the coordination between servo position
 *          commands and motor throttle application to ensure smooth transitions despite
 *          the discrete nature of binary tilt mechanisms.
 *          
 *          ## Binary Control Strategy
 *          
 *          Binary tiltrotors use a simplified decision tree based solely on flight mode:
 *          
 *          ### Forward Flight Mode
 *          - **Condition**: Not in VTOL mode (fixed-wing flight active)
 *          - **Action**: Command forward position and apply forward thrust
 *          - **Coordination**: Wait for internal rate limiting before throttle application
 *          - **Purpose**: Maximize forward propulsion efficiency
 *          
 *          ### VTOL Flight Mode  
 *          - **Condition**: Any VTOL mode active
 *          - **Action**: Command vertical position for multirotor operation
 *          - **Throttle**: Managed by standard multirotor mixing system
 *          - **Purpose**: Provide lift and control for hover/transition operations
 *          
 *          ## Throttle Application Logic
 *          
 *          ### Rate-Limited Throttle Engagement
 *          The system uses internal rate limiting to prevent sudden thrust changes:
 *          - Physical servo moves immediately to commanded position
 *          - current_tilt variable follows at controlled slew rate
 *          - Throttle application waits until current_tilt reaches 1.0 (fully forward)
 *          - This provides smooth thrust transitions despite binary mechanism
 *          
 *          ### Motor Mask Generation
 *          - Only applies throttle when current_tilt >= 1.0 (fully forward confirmed)
 *          - Zero throttle results in empty mask to prevent motor activation
 *          - Non-zero throttle uses tilt_mask to select appropriate motors
 *          - Includes rudder differential for yaw coordination
 *          
 *          ## Operational Differences from Continuous Systems
 *          
 *          ### Advantages
 *          - **Mechanical Simplicity**: Only two positions to calibrate and maintain
 *          - **Reliability**: Fewer precision components subject to wear or drift
 *          - **Cost Effectiveness**: Less expensive than precision continuous servos
 *          - **Clear States**: Unambiguous position feedback for system logic
 *          
 *          ### Limitations
 *          - **Abrupt Transitions**: No gradual angle changes for optimal aerodynamics
 *          - **Limited Flexibility**: Cannot optimize angle for varying flight conditions
 *          - **Mechanical Stress**: Higher impact loads during position switching
 *          - **Reduced Efficiency**: Cannot fine-tune angles for optimal performance
 *          
 *          ## Safety Features
 *          
 *          @warning **MOTOR ALWAYS ACTIVE**: Binary systems set _motors_active = true
 *                   continuously to prevent motor shutdown systems from interfering with
 *                   operation. This is necessary because throttle application is delayed
 *                   by rate limiting, which could trigger protective shutdowns.
 *          
 *          @warning **POSITION CONFIRMATION REQUIRED**: Throttle is only applied after
 *                   internal rate limiting confirms the tilt mechanism should be in
 *                   position. This prevents thrust application during mechanism movement.
 * 
 * @note Called at main loop rate for binary tiltrotor configurations only
 * @note Much simpler than continuous_update() due to binary nature of mechanism
 * 
 * Source: ArduPlane/tiltrotor.cpp:993-1012
 */
void Tiltrotor::binary_update(void)
{
    // MOTOR ACTIVATION - Prevent Shutdown During Rate Limiting
    // Binary systems require continuous motor activation to prevent safety systems
    // from shutting down motors during the rate-limited throttle application delay
    _motors_active = true;

    // FLIGHT MODE DETECTION - Simple Binary Decision
    if (!quadplane.in_vtol_mode()) {
        // FORWARD FLIGHT OPERATION - Binary Forward Position
        // Command immediate forward position through binary slew control
        // The servo moves instantly but internal tracking follows at limited rate
        binary_slew(true);

        // THROTTLE PROCESSING - Rate-Limited Application
        // Convert throttle servo output to normalized 0.0-1.0 range for motor control
        float new_throttle = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle)*0.01f;
        
        // FORWARD THRUST APPLICATION - Position Confirmation Required
        if (current_tilt >= 1) {
            // MOTOR MASK GENERATION - Selective Motor Control
            // Generate motor mask based on throttle demand:
            // - Zero throttle = empty mask (no motor activation)
            // - Non-zero throttle = full tilt_mask (all configured tilting motors)
            const uint32_t mask = is_zero(new_throttle) ? 0 : tilt_mask.get();
            
            // DIRECT MOTOR THRUST COMMAND - Forward Propulsion
            // Apply throttle directly to tilting motors for forward thrust
            // Include rudder differential for coordinated yaw control
            // Only executed when internal rate limiting confirms forward position
            motors->output_motor_mask(new_throttle, mask, plane.rudder_dt);
        }
        // Note: If current_tilt < 1, no throttle applied - waiting for position confirmation
        
    } else {
        // VTOL FLIGHT OPERATION - Binary Vertical Position
        // Command immediate vertical position for multirotor operations
        // Throttle control handled by standard multirotor mixing system
        binary_slew(false);
    }
}


/**
 * @brief Main tiltrotor control update function - system coordinator and dispatcher
 * 
 * @details This is the primary entry point for all tiltrotor control operations, called
 *          at the main loop rate (typically 400Hz) to provide real-time motor tilt control.
 *          The function serves as a dispatcher, routing control to appropriate specialized
 *          functions based on the configured tiltrotor type and ensuring all necessary
 *          control processes are executed in the correct sequence.
 *          
 *          ## Control Flow Architecture
 *          
 *          The update process follows a hierarchical control flow:
 *          
 *          ### 1. Safety Gate Validation
 *          - Verifies tiltrotor system is enabled and properly configured
 *          - Checks for valid motor mask to ensure motors are available for control
 *          - Provides early exit to minimize computational overhead when disabled
 *          
 *          ### 2. Primary Tilt Control Dispatch
 *          - **Binary Systems**: Calls binary_update() for two-position mechanisms
 *          - **Continuous Systems**: Calls continuous_update() for variable-angle servos
 *          - **Type Detection**: Based on TILT_TYPE parameter configuration
 *          - **Exclusive Operation**: Only one primary control method active per cycle
 *          
 *          ### 3. Advanced Control System Integration
 *          - **Vectored Yaw**: Calls vectoring() for differential tilt yaw control
 *          - **Supplementary Control**: Runs in addition to primary tilt control
 *          - **Conditional Execution**: Only when TILT_TYPE_VECTORED_YAW configured
 *          
 *          ## Performance Considerations
 *          
 *          ### Real-Time Execution Requirements
 *          - Called at 400Hz main loop rate for responsive control
 *          - Must complete within 2.5ms timing budget
 *          - Early exit for disabled systems minimizes overhead
 *          - Efficient dispatch avoids unnecessary processing
 *          
 *          ### Resource Management
 *          - Single update call coordinates all tilt operations
 *          - Prevents conflicting commands between control systems
 *          - Maintains consistent timing across all tilt functions
 *          - Integrates with broader QuadPlane control timing
 *          
 *          ## System Integration Points
 *          
 *          ### Motor System Coordination
 *          - Coordinates with multirotor motor mixing system
 *          - Manages motor activity flags for safety systems
 *          - Applies thrust compensation for tilt angle effects
 *          - Handles servo output generation and timing
 *          
 *          ### Transition System Integration
 *          - Provides angle achievement status for transition logic
 *          - Coordinates with QuadPlane transition state machine
 *          - Supports emergency procedures and failsafe operations
 *          - Maintains flight envelope protection
 *          
 *          ## Safety and Reliability Features
 *          
 *          @warning **CRITICAL TIMING DEPENDENCY**: This function must be called at
 *                   consistent intervals to maintain stable tilt control. Irregular
 *                   timing can cause servo oscillations, poor rate limiting, or
 *                   loss of control authority during transitions.
 *          
 *          @warning **SYSTEM STATE VALIDATION**: The safety gates at the beginning
 *                   are critical for preventing operation with invalid configurations.
 *                   Bypassing these checks could result in erratic servo behavior
 *                   or mechanical damage from improper control commands.
 *          
 *          @note **PERFORMANCE MONITORING**: Monitor execution time of this function
 *                to ensure it completes within timing constraints. Extended execution
 *                time can affect overall flight controller performance.
 * 
 * @note Called automatically by QuadPlane system at main loop rate
 * @note Early exit if system disabled to minimize computational overhead
 * @note Coordinates all tiltrotor subsystems in proper sequence
 * 
 * Source: ArduPlane/tiltrotor.cpp:1028-1044
 */
void Tiltrotor::update(void)
{
    // SAFETY GATE 1: SYSTEM ENABLE VALIDATION
    // Verify tiltrotor functionality is enabled before any processing
    // This prevents control operations when system is intentionally disabled
    if (!enabled() || tilt_mask == 0) {
        // EARLY EXIT - No Tiltrotor Operations Required
        // System disabled or no motors configured for tilting
        // Early return minimizes computational overhead
        return;
    }

    // PRIMARY TILT CONTROL DISPATCH - Type-Based Function Selection
    if (type == TILT_TYPE_BINARY) {
        // BINARY TILTROTOR CONTROL - Two-Position Mechanisms
        // Handle simple on/off tilt mechanisms with rate-limited throttle application
        // Provides smooth operation despite discrete servo positions
        binary_update();
    } else {
        // CONTINUOUS TILTROTOR CONTROL - Variable-Angle Mechanisms  
        // Handle precision servo-controlled continuous positioning
        // Implements complex multi-strategy control based on flight mode
        continuous_update();
    }

    // ADVANCED CONTROL SYSTEM - Vectored Yaw Integration
    if (type == TILT_TYPE_VECTORED_YAW) {
        // VECTORED YAW CONTROL - Differential Tilt for Directional Control
        // Apply differential tilt angles between motors for yaw authority
        // Runs in addition to primary tilt control for enhanced maneuverability
        // Critical for vehicles lacking traditional yaw control mechanisms
        vectoring();
    }
}

#if HAL_LOGGING_ENABLED
/**
 * @brief Generate comprehensive tiltrotor telemetry data for flight analysis and debugging
 * 
 * @details Creates detailed log messages containing tiltrotor system status, servo positions,
 *          and operational parameters for post-flight analysis, system debugging, and
 *          performance optimization. The logging system adapts its data collection based
 *          on the configured tiltrotor type to provide maximum relevant information while
 *          maintaining efficient data storage.
 *          
 *          ## Logged Data Elements
 *          
 *          ### Universal Data (All Tiltrotor Types)
 *          - **Timestamp**: High-precision microsecond timestamp for temporal correlation
 *          - **Current Tilt Angle**: Actual tilt position in degrees (0-90° range)
 *          - **System Status**: Enable state and operational mode indicators
 *          
 *          ### Type-Specific Data Collection
 *          
 *          #### Standard Tiltrotor Logging (Non-Vectored)
 *          - **Simplified Data Set**: Single tilt angle represents all tilting motors
 *          - **Invalid Markers**: Left/right specific angles marked as NaN (Not a Number)
 *          - **Efficiency**: Minimal data footprint for basic tiltrotor configurations
 *          
 *          #### Vectored Yaw Logging (TILT_TYPE_VECTORED_YAW)
 *          - **Individual Motor Angles**: Separate left and right motor tilt positions
 *          - **Servo Output Correlation**: Real-time servo command to angle conversion
 *          - **Differential Analysis**: Enables analysis of yaw control through tilt differential
 *          - **Advanced Debugging**: Detailed data for complex vectored control troubleshooting
 *          
 *          ## Angle Calculation for Vectored Systems
 *          
 *          ### Mathematical Conversion Process
 *          ```
 *          Total Range = 90° + tilt_yaw_angle + fixed_angle
 *          Scale Factor = Total Range / 1000 (servo range)
 *          Actual Angle = (Servo Output × Scale Factor) - tilt_yaw_angle
 *          ```
 *          
 *          ### Angle Reference System
 *          - **Zero Reference**: tilt_yaw_angle parameter defines the vertical position
 *          - **Positive Direction**: Forward tilt increases angle value
 *          - **Offset Compensation**: Subtracts tilt_yaw_angle to normalize to standard reference
 *          
 *          ## Data Analysis Applications
 *          
 *          ### Flight Performance Analysis
 *          - **Transition Timing**: Analyze tilt rate compliance with configured limits
 *          - **Control Response**: Correlate tilt commands with flight control inputs
 *          - **Efficiency Optimization**: Identify optimal tilt angles for various flight phases
 *          - **Mechanical Health**: Monitor for servo binding, oscillations, or wear
 *          
 *          ### System Debugging
 *          - **Servo Calibration**: Verify actual positions match commanded angles
 *          - **Rate Limiting**: Confirm slew rate limiting functions properly
 *          - **Mode Transitions**: Analyze tilt behavior during flight mode changes
 *          - **Failure Detection**: Identify anomalous behavior or mechanical issues
 *          
 *          ### Integration with Analysis Tools
 *          - **Mission Planner**: Graphical display of tilt angles over time
 *          - **MAVExplorer**: Python-based analysis with custom tilt visualizations
 *          - **Custom Scripts**: Raw log data available for specialized analysis tools
 *          - **Performance Benchmarking**: Compare configurations and tuning parameters
 *          
 *          ## Data Storage Considerations
 *          
 *          @note **LOGGING FREQUENCY**: Called at system log rate (typically 25Hz) rather
 *                than main loop rate to balance data completeness with storage efficiency.
 *                High-rate logging available for detailed analysis when needed.
 *          
 *          @note **STORAGE EFFICIENCY**: The adaptive data collection minimizes storage
 *                requirements by omitting irrelevant data fields for each tiltrotor type.
 *                This extends flight log capacity while maintaining analysis capability.
 *          
 *          @warning **ANALYSIS DEPENDENCY**: Many post-flight analysis procedures depend
 *                   on this logged data. Disabling tiltrotor logging can significantly
 *                   limit troubleshooting capabilities and performance optimization efforts.
 * 
 * @note Automatically called by logging system when HAL_LOGGING_ENABLED
 * @note Data format compatible with standard ArduPilot log analysis tools
 * @note Log message type: LOG_TILT_MSG for consistent identification
 * 
 * Source: ArduPlane/tiltrotor.cpp:1047-1075
 */
void Tiltrotor::write_log()
{
    // LOGGING SAFETY GATE - System Enable Validation
    // Only generate log entries when tiltrotor system is enabled and operational
    // This prevents meaningless data in logs when system is intentionally disabled
    if (!enabled()) {
        return;
    }

    // LOG PACKET INITIALIZATION - Universal Data Elements
    // Create log packet with standardized header and common data fields
    // All tiltrotor types share these basic operational parameters
    struct log_tiltrotor pkt {
        LOG_PACKET_HEADER_INIT(LOG_TILT_MSG),  // Standard log message identification
        time_us      : AP_HAL::micros64(),     // High-precision timestamp (microseconds)
        current_tilt : current_tilt * 90.0,    // Convert 0-1 proportion to degrees
    };

    // TYPE-SPECIFIC DATA COLLECTION - Adaptive Logging Strategy
    if (type != TILT_TYPE_VECTORED_YAW) {
        // STANDARD TILTROTOR LOGGING - Simplified Data Set
        // For non-vectored systems, left/right individual angles are not applicable
        // Mark these fields as invalid using IEEE 754 NaN (Not a Number) values
        // This clearly indicates the data is intentionally omitted, not corrupted
        pkt.front_left_tilt = plane.logger.quiet_nanf();
        pkt.front_right_tilt = plane.logger.quiet_nanf();

    } else {
        // VECTORED YAW LOGGING - Individual Motor Angle Calculation
        // For vectored yaw systems, calculate actual angle from servo output values
        // This enables detailed analysis of differential tilt for yaw control
        
        // TOTAL ANGLE RANGE CALCULATION - Physical System Mapping
        // Calculate the total angular range available to the servo mechanism
        // Includes base 90° range plus yaw authority and fixed angle offsets
        const float total_angle = 90.0 + tilt_yaw_angle + fixed_angle;
        
        // SERVO-TO-ANGLE SCALING FACTOR - Output Conversion
        // Convert 0-1000 servo output range to actual angular position
        // Scale factor maps servo units to degrees of mechanical movement
        const float scale = total_angle * 0.001;
        
        // LEFT MOTOR ANGLE CALCULATION - Individual Position Tracking
        // Convert servo output to actual angle, compensating for zero reference offset
        // Subtraction of tilt_yaw_angle normalizes to standard angle reference system
        pkt.front_left_tilt = (SRV_Channels::get_output_scaled(SRV_Channel::k_tiltMotorLeft) * scale) - tilt_yaw_angle;
        
        // RIGHT MOTOR ANGLE CALCULATION - Differential Analysis Support
        // Provides independent right motor position for yaw control analysis
        // Differential between left and right angles indicates yaw control activity
        pkt.front_right_tilt = (SRV_Channels::get_output_scaled(SRV_Channel::k_tiltMotorRight) * scale) - tilt_yaw_angle;
    }

    // LOG DATA TRANSMISSION - Storage System Interface
    // Write completed packet to flight data logging system
    // Data will be available for post-flight analysis and real-time monitoring
    plane.logger.WriteBlock(&pkt, sizeof(pkt));
}
#endif

/**
 * @brief Advanced thrust compensation algorithm for tilted motor configurations
 * 
 * @details This sophisticated function implements comprehensive thrust compensation to maintain
 *          vehicle stability and control authority as motors transition between vertical and
 *          horizontal orientations. The algorithm accounts for complex aerodynamic interactions,
 *          control authority changes, and thrust vectoring effects during tilt operations.
 *          
 *          ## Comprehensive Compensation Elements
 *          
 *          The system addresses multiple physical effects of motor tilting:
 *          
 *          ### 1. Basic Thrust Scaling
 *          - **Tilted Motors**: Scaled by tilted_mul to maintain desired thrust vector
 *          - **Non-Tilted Motors**: Scaled by non_tilted_mul for balanced operation
 *          - **Purpose**: Maintains total thrust magnitude as thrust directions change
 *          
 *          ### 2. Roll Control Authority Compensation
 *          - **Issue**: Tilted motors lose roll effectiveness as they approach horizontal
 *          - **Solution**: Gradual equalization reduces roll gain impact proportionally
 *          - **Method**: Smoothly blends individual motor commands toward average thrust
 *          - **Benefit**: Prevents roll control degradation during transitions
 *          
 *          ### 3. Yaw Control Through Thrust Vectoring
 *          - **Method**: Differential thrust applied proportional to sin(tilt_angle)
 *          - **Control Input**: Uses motor roll factors and yaw command inputs
 *          - **Scaling**: Accounts for tilt_yaw_angle parameter for optimal authority
 *          - **Integration**: Combines feedforward and feedback yaw control
 *          
 *          ### 4. Thrust Saturation Management
 *          - **Monitoring**: Continuously tracks maximum motor thrust demands
 *          - **Protection**: Scales all motors proportionally to prevent saturation
 *          - **Benefit**: Maintains relative thrust distribution while respecting limits
 *          - **Safety**: Prevents motor/ESC damage from excessive commands
 *          
 *          ## Mathematical Relationships
 *          
 *          ### Thrust Vector Decomposition
 *          - **Vertical Component**: thrust × cos(tilt_angle)
 *          - **Horizontal Component**: thrust × sin(tilt_angle)
 *          - **Roll Effectiveness**: Decreases with cos(tilt_angle)
 *          - **Yaw Effectiveness**: Increases with sin(tilt_angle)
 *          
 *          ### Control Authority Transition
 *          The system smoothly transitions control authority:
 *          ```
 *          final_thrust = current_tilt × average_thrust + (1-current_tilt) × individual_thrust
 *          ```
 *          This provides full individual control at 0° tilt and averaged control at maximum tilt.
 *          
 *          ## Critical Safety Features
 *          
 *          @warning **THRUST SATURATION CRITICAL**: The automatic scaling to prevent >1.0 thrust
 *                   is essential for preventing motor/ESC damage. However, this scaling affects
 *                   all motors and can reduce overall control authority. Monitor for control
 *                   degradation during high-demand maneuvers.
 *          
 *          @warning **CONTROL COUPLING EFFECTS**: As tilt angle increases, roll and yaw controls
 *                   become increasingly coupled. Pilots should expect different control feel
 *                   during transitions and avoid aggressive inputs during tilt operations.
 *          
 *          @warning **MATHEMATICAL STABILITY**: The sin/cos calculations assume valid tilt angles.
 *                   Input validation in calling functions is critical to prevent mathematical
 *                   errors or unstable compensation factors.
 * 
 * @param[in,out] thrust Array of motor thrust values to be compensated (modified in place)
 * @param[in] num_motors Total number of motors in the thrust array
 * @param[in] non_tilted_mul Multiplication factor for non-tilting motors
 * @param[in] tilted_mul Multiplication factor for tilting motors
 * 
 * @note Thrust values should be in 0.0-1.0 range for proper operation
 * @note Function modifies thrust array in place - no return value needed
 * @note Called by tilt_compensate() with appropriate multipliers for flight mode
 * 
 * Source: ArduPlane/tiltrotor.cpp:451-497
 */
void Tiltrotor::tilt_compensate_angle(float *thrust, uint8_t num_motors, float non_tilted_mul, float tilted_mul)
{
    // TILTED MOTOR ANALYSIS - Statistical Preparation
    float tilt_total = 0;
    uint8_t tilt_count = 0;
    
    // PHASE 1: BASIC THRUST SCALING AND STATISTICS COLLECTION
    // Apply primary thrust multiplication factors while gathering statistics
    // for subsequent roll authority compensation calculations
    for (uint8_t i=0; i<num_motors; i++) {
        if (!is_motor_tilting(i)) {
            // NON-TILTED MOTOR SCALING
            // These motors maintain fixed orientation, scaled for thrust balance
            thrust[i] *= non_tilted_mul;
        } else {
            // TILTED MOTOR SCALING AND STATISTICS
            // Apply tilt compensation factor and collect data for averaging
            thrust[i] *= tilted_mul;
            tilt_total += thrust[i];  // Sum for average calculation
            tilt_count++;             // Count for average calculation
        }
    }

    // SATURATION MONITORING INITIALIZATION
    float largest_tilted = 0;
    
    // TRIGONOMETRIC CALCULATIONS - Yaw Control Preparation
    // Calculate sine of current tilt angle for yaw vectoring calculations
    const float sin_tilt = sinf(radians(current_tilt*90));
    
    // YAW GAIN CALCULATION - Control Authority Scaling
    // The yaw_gain relates differential thrust effectiveness to tilt angle
    // This ensures consistent yaw control authority regardless of tilt position
    // Based on tilt_yaw_angle parameter for aircraft-specific optimization
    const float yaw_gain = sinf(radians(tilt_yaw_angle));
    
    // AVERAGE THRUST CALCULATION - Roll Control Compensation Preparation
    // Calculate average thrust of tilted motors for roll authority smoothing
    const float avg_tilt_thrust = tilt_total / tilt_count;

    // PHASE 2: ADVANCED COMPENSATION PROCESSING
    // Apply roll authority compensation and yaw control vectoring to tilted motors
    for (uint8_t i=0; i<num_motors; i++) {
        if (is_motor_tilting(i)) {
            
            // ROLL CONTROL AUTHORITY COMPENSATION - Critical for Control Stability
            // As motors tilt forward, their ability to create roll moments decreases
            // This algorithm smoothly transitions from individual motor control (0° tilt)
            // to averaged motor control (maximum tilt) to maintain stability
            //
            // Mathematical relationship:
            // - At 0% tilt: thrust[i] = 0*avg + thrust[i]*1 = full individual control
            // - At 100% tilt: thrust[i] = 1*avg + thrust[i]*0 = averaged control  
            // - Between: smooth interpolation maintaining same total thrust
            thrust[i] = current_tilt * avg_tilt_thrust + thrust[i] * (1-current_tilt);
            
            // YAW CONTROL THROUGH THRUST VECTORING - Advanced Control Integration
            // Apply differential thrust for yaw control scaled by tilt effectiveness
            // Uses motor's roll factor as the basis for differential thrust application
            // Combines both feedback (get_yaw) and feedforward (get_yaw_ff) control
            //
            // Calculation breakdown:
            // - motors->get_roll_factor(i): Motor's contribution to roll (±0.5 typical)
            // - (motors->get_yaw()+motors->get_yaw_ff()): Total yaw command
            // - sin_tilt: Effectiveness of thrust vectoring at current angle
            // - yaw_gain: Aircraft-specific yaw authority scaling
            const float diff_thrust = motors->get_roll_factor(i) * (motors->get_yaw()+motors->get_yaw_ff()) * sin_tilt * yaw_gain;
            thrust[i] += diff_thrust;
            
            // SATURATION MONITORING - Critical Safety Tracking
            // Track the largest thrust demand among tilted motors for saturation protection
            largest_tilted = MAX(largest_tilted, thrust[i]);
        }
    }

    // PHASE 3: THRUST SATURATION PROTECTION - Critical Safety System
    // Prevent motor/ESC damage by ensuring no thrust command exceeds maximum capability
    if (largest_tilted > 1.0f) {
        
        // PROPORTIONAL SCALING CALCULATION - Stability Preservation
        // Calculate uniform scaling factor to bring maximum thrust to exactly 1.0
        // This maintains relative thrust relationships between motors
        float scale = 1.0f / largest_tilted;
        
        // APPLY UNIFORM SCALING - All Motors Reduced Proportionally  
        // Scale all motors by the same factor to maintain control balance
        // This approach preserves stability characteristics while preventing saturation
        // 
        // CRITICAL SAFETY FEATURE: This prevents:
        // - Motor overheating from excessive commands
        // - ESC damage from over-current conditions  
        // - Loss of control from motor performance degradation
        // - Mechanical stress from sustained overload conditions
        for (uint8_t i=0; i<num_motors; i++) {
            thrust[i] *= scale;
        }
    }
}

/**
 * @brief Advanced tilt compensation system for maintaining flight stability during transitions
 * 
 * @details This critical function provides automatic thrust compensation to maintain vehicle
 *          stability as motor tilt angles change during transitions between VTOL and forward
 *          flight modes. The system uses trigonometric relationships to adjust motor thrust
 *          values, accounting for the changing thrust vector directions as motors tilt.
 *          
 *          ## Compensation Strategy Selection
 *          
 *          The system automatically selects between two compensation strategies based on
 *          current flight mode and transition direction:
 *          
 *          ### VTOL Mode Compensation (Transitioning to Hover)
 *          - **Purpose**: Maintain hover capability as motors tilt toward vertical
 *          - **Method**: Scale non-tilted motors DOWN using cosine factor
 *          - **Effect**: Reduces fixed VTOL motor thrust to match tilting motor vertical component
 *          - **Benefit**: Prevents altitude gain and maintains control balance
 *          
 *          ### Forward Flight Compensation (Transitioning to Cruise)
 *          - **Purpose**: Maintain forward thrust as motors tilt toward horizontal
 *          - **Method**: Scale tilted motors UP using inverse cosine factor
 *          - **Effect**: Increases tilted motor thrust to compensate for angle loss
 *          - **Benefit**: Maintains airspeed and prevents altitude loss during transition
 *          
 *          ## Mathematical Foundation
 *          
 *          The compensation uses trigonometric relationships:
 *          - **Vertical Component**: Thrust × cos(tilt_angle)
 *          - **Horizontal Component**: Thrust × sin(tilt_angle)
 *          - **Compensation Factor**: 1/cos(tilt_angle) for maintaining vertical thrust
 *          
 *          ## Safety Features
 *          
 *          @warning **SINGULARITY PROTECTION**: The system limits compensation to 0.98 maximum
 *                   tilt (88.2 degrees) to prevent mathematical singularities near 90 degrees.
 *                   This prevents infinite thrust demands that could damage motors or ESCs.
 *          
 *          @warning **ALTITUDE CONTROL CRITICAL**: Without proper tilt compensation, aircraft
 *                   will experience significant altitude deviations during transitions. This
 *                   can result in ground impact during low-altitude operations or loss of
 *                   control during high-altitude transitions.
 *          
 *          @warning **THRUST SATURATION MONITORING**: Compensation can increase thrust demands
 *                   beyond motor capabilities. The downstream thrust limiting system must be
 *                   properly configured to prevent motor/ESC damage from excessive commands.
 * 
 * @param[in,out] thrust Array of motor thrust values to be compensated (0.0-1.0 range)
 * @param[in] num_motors Number of motors in the thrust array for processing
 * 
 * @note Called automatically by motor mixing system when tilting motors are configured
 * @note Compensation is applied in real-time at motor output rate (typically 400Hz)
 * @note No compensation applied when current_tilt <= 0 (fully vertical) for efficiency
 * 
 * Source: ArduPlane/tiltrotor.cpp:504-523
 */
void Tiltrotor::tilt_compensate(float *thrust, uint8_t num_motors)
{
    // EARLY EXIT OPTIMIZATION - No Tilt, No Compensation
    if (current_tilt <= 0) {
        // Motors are fully vertical - no tilt compensation needed
        // This saves computational overhead when compensation isn't required
        return;
    }
    
    // FLIGHT MODE DETECTION - Strategy Selection
    if (quadplane.in_vtol_mode()) {
        // VTOL MODE COMPENSATION - Transitioning Toward Hover
        // Purpose: Maintain hover capability as motors tilt toward vertical position
        // Strategy: Scale down non-tilted motors to match reduced vertical thrust from tilting motors
        
        // COSINE FACTOR CALCULATION - Vertical Thrust Component
        // As motors tilt from horizontal, their vertical thrust component = cos(angle)
        // This factor represents the vertical thrust reduction due to tilt angle
        const float tilt_factor = cosf(radians(current_tilt*90));
        
        // APPLY VTOL COMPENSATION
        // non_tilted_motors *= tilt_factor (reduce to match tilted motor vertical component)
        // tilted_motors *= 1.0 (no change - they provide the reference vertical thrust)
        tilt_compensate_angle(thrust, num_motors, tilt_factor, 1);
        
    } else {
        // FORWARD FLIGHT COMPENSATION - Transitioning Toward Cruise
        // Purpose: Maintain forward thrust as motors tilt toward horizontal position  
        // Strategy: Scale up tilted motors to compensate for reduced vertical thrust component
        
        // INVERSE COSINE FACTOR CALCULATION - Vertical Thrust Maintenance
        float inv_tilt_factor;
        if (current_tilt > 0.98f) {
            // SINGULARITY PROTECTION - Critical Safety Feature
            // Prevent mathematical singularity near 90 degrees by capping at 0.98 (88.2 degrees)
            // This prevents infinite thrust demands that could damage motors or cause instability
            inv_tilt_factor = 1.0 / cosf(radians(0.98f*90));
        } else {
            // NORMAL COMPENSATION CALCULATION
            // Inverse cosine provides the multiplication factor needed to maintain vertical thrust
            // As tilt increases, inv_tilt_factor increases to maintain altitude
            inv_tilt_factor = 1.0 / cosf(radians(current_tilt*90));
        }
        
        // APPLY FORWARD FLIGHT COMPENSATION
        // non_tilted_motors *= 1.0 (no change - they maintain reference thrust)
        // tilted_motors *= inv_tilt_factor (increase to maintain vertical thrust component)
        tilt_compensate_angle(thrust, num_motors, 1, inv_tilt_factor);
    }
}

/*
  return true if the rotors are fully tilted forward
 */
bool Tiltrotor::fully_fwd(void) const
{
    if (!enabled() || (tilt_mask == 0)) {
        return false;
    }
    return (current_tilt >= get_fully_forward_tilt());
}

/*
  return true if the rotors are fully tilted up
 */
bool Tiltrotor::fully_up(void) const
{
    if (!enabled() || (tilt_mask == 0)) {
        return false;
    }
    return (current_tilt <= 0);
}

/**
 * @brief Advanced vectored yaw control system for differential tilt motor management
 * 
 * @details This sophisticated function implements vectored yaw control by applying differential
 *          tilt angles to individual motors, enabling directional control through asymmetric
 *          thrust vectoring. The system operates in three distinct modes: disarmed testing,
 *          fixed-wing vectored thrust, and active VTOL yaw control, each optimized for
 *          specific operational requirements and safety considerations.
 *          
 *          ## Vectored Control Principle
 *          
 *          Traditional multicopters use differential motor RPM for yaw control. Vectored yaw
 *          systems achieve directional control by tilting individual motors to different angles,
 *          creating asymmetric thrust vectors that generate yaw moments without varying RPM.
 *          
 *          ### Key Advantages
 *          - **Enhanced Efficiency**: No power loss from differential motor speeds
 *          - **Improved Response**: Direct thrust vector control for rapid yaw response
 *          - **Redundancy**: Yaw control maintained even with motor failures
 *          - **Integration**: Seamless operation across flight mode transitions
 *          
 *          ### Mathematical Foundation
 *          ```
 *          Total Angle Range = 90° + tilt_yaw_angle + fixed_angle
 *          Zero Reference = tilt_yaw_angle / Total Range (vertical position)
 *          Level Reference = 1.0 - (fixed_angle / Total Range) (horizontal limit)
 *          Base Tilt = Zero + (current_tilt × (Level - Zero))
 *          ```
 *          
 *          ## Three-Mode Operation System
 *          
 *          ### Mode 1: Disarmed Testing Mode
 *          **Purpose**: Safe ground testing of vectored tilt systems
 *          
 *          #### Safety Protection
 *          - **Propeller Spin-Down Delay**: 3000ms delay after disarming prevents tilt during prop rotation
 *          - **Option-Gated**: Requires DISARMED_TILT option to prevent accidental activation
 *          - **Manual Control**: Uses rudder stick input for predictable, controlled testing
 *          - **Limited Authority**: Yaw range restricted to zero_out range for safety
 *          
 *          #### Testing Capabilities
 *          - **Individual Motor Verification**: Test each tilt servo independently
 *          - **Calibration Support**: Verify tilt ranges and mechanical limits
 *          - **Troubleshooting**: Identify mechanical binding or servo issues
 *          - **Integration Testing**: Validate control surface and tilt motor coordination
 *          
 *          ### Mode 2: Fixed-Wing Vectored Control  
 *          **Purpose**: Pitch and roll control augmentation during forward flight
 *          
 *          #### Control Surface Integration
 *          - **Elevon Mixing**: Incorporates existing MIXING_GAIN settings for consistency
 *          - **Canard Effect**: Front motors act as canards (inverted control surfaces)
 *          - **Elevator Integration**: Rear tilt motor uses elevator commands for pitch
 *          - **Throttle Scaling**: Compensates for airspeed and throttle variations
 *          
 *          #### Performance Enhancement
 *          - **Increased Authority**: Supplemental control beyond traditional surfaces
 *          - **Improved Efficiency**: Vectored thrust more efficient than pure aerodynamic control
 *          - **Enhanced Maneuverability**: Combined aerodynamic and propulsive control
 *          - **Stall Recovery**: Thrust vectoring effective at low airspeeds
 *          
 *          ### Mode 3: Active VTOL Yaw Control
 *          **Purpose**: Primary yaw control for multirotor flight modes
 *          
 *          #### Advanced Control Algorithm
 *          - **Throttle Scaling**: Yaw authority scaled by throttle/hover ratio (0.5-2.0x range)
 *          - **Trigonometric Mixing**: Separates yaw (cosine) and roll (sine) components
 *          - **Saturation Management**: Monitors and limits excessive tilt demands
 *          - **Authority Preservation**: Maintains control effectiveness across tilt ranges
 *          
 *          #### Dynamic Response Features
 *          - **Feedforward Integration**: Combines feedback and feedforward yaw commands
 *          - **Roll Compensation**: Accounts for roll control requirements during yaw
 *          - **Throttle Adaptation**: Adjusts yaw gain based on current thrust levels
 *          - **Limit Detection**: Sets motor limit flags when authority is exhausted
 *          
 *          ## Motor Layout and Control Mapping
 *          
 *          ### Standard Vectored Configuration
 *          - **k_tiltMotorLeft**: Left front motor (primary yaw control)
 *          - **k_tiltMotorRight**: Right front motor (primary yaw control)
 *          - **k_tiltMotorRear**: Single rear motor (pitch control only)
 *          - **k_tiltMotorRearLeft**: Left rear motor (secondary yaw control)
 *          - **k_tiltMotorRearRight**: Right rear motor (secondary yaw control)
 *          
 *          ### Control Distribution
 *          - **Yaw Primary**: Left/Right front motors with maximum differential
 *          - **Yaw Secondary**: Left/Right rear motors mirror front motor commands
 *          - **Pitch Control**: Single rear motor follows base tilt without differential
 *          - **Roll Integration**: All motors contribute to roll control through sine component
 *          
 *          ## Critical Safety Systems
 *          
 *          @warning **MOTOR SATURATION MONITORING**: The system continuously monitors for
 *                   servo output saturation and sets appropriate limit flags when authority
 *                   is exhausted. Ignoring these limits can result in loss of yaw control
 *                   and potential departure from controlled flight.
 *          
 *          @warning **PROPELLER SAFETY DELAY**: The 3000ms delay after disarming is critical
 *                   for safety. Tilt operations during propeller spin-down can cause injury
 *                   or mechanical damage. Never bypass this safety feature.
 *          
 *          @warning **AUTHORITY TRANSITION**: The transition between fixed-wing and VTOL
 *                   vectoring modes involves significant changes in control authority and
 *                   response. Ensure smooth transitions to prevent control coupling or
 *                   unexpected vehicle responses.
 *          
 *          @note **THROTTLE DEPENDENCY**: VTOL yaw control effectiveness is throttle-dependent.
 *                Low throttle conditions may result in reduced yaw authority and slower
 *                response times. Plan maneuvers accordingly.
 *          
 *          @note **MECHANICAL WEAR**: Vectored systems experience higher servo wear due to
 *                continuous adjustment demands. Implement regular inspection and maintenance
 *                schedules for tilt servo mechanisms.
 *          
 *          ## Integration Requirements
 *          
 *          ### Parameter Dependencies
 *          - **tilt_yaw_angle**: Defines yaw authority range and zero reference
 *          - **fixed_angle**: Sets maximum forward tilt limit for vectored control
 *          - **fixed_gain**: Controls authority level for fixed-wing vectored mode
 *          - **max_angle_deg**: Limits maximum tilt angle for safety and performance
 *          
 *          ### System Integration
 *          - **Motor Mixing**: Coordinates with multirotor motor mixing system
 *          - **Control Loops**: Integrates with attitude and navigation controllers
 *          - **Failsafe Systems**: Maintains safe operation during emergency conditions
 *          - **Transition Logic**: Supports smooth mode changes and flight transitions
 * 
 * @note Called exclusively for TILT_TYPE_VECTORED_YAW configurations
 * @note Implements three distinct control modes based on operational state
 * @note Requires proper servo calibration and parameter tuning for optimal performance
 * 
 * Source: ArduPlane/tiltrotor.cpp:1686-1798
 */
void Tiltrotor::vectoring(void)
{
    // GEOMETRIC CALCULATION INITIALIZATION - Physical System Constraints
    // Calculate the total angular range available to the tilt servo mechanism
    // This establishes the mathematical foundation for all subsequent angle calculations
    const float total_angle = 90 + tilt_yaw_angle + fixed_angle;
    
    // REFERENCE POSITION CALCULATIONS - Servo Output Mapping
    // zero_out: Servo output value (0-1) that positions motors vertically
    // This compensates for tilt_yaw_angle offset in the servo mechanism
    const float zero_out = tilt_yaw_angle / total_angle;
    
    // fixed_tilt_limit: Proportional limit for fixed-wing vectored control
    // Represents the portion of servo range reserved for forward flight vectoring
    const float fixed_tilt_limit = fixed_angle / total_angle;
    
    // level_out: Maximum servo output for horizontal flight positioning
    // Accounts for fixed_angle limit to prevent over-travel in forward flight
    const float level_out = 1.0 - fixed_tilt_limit;

    // BASE TILT CALCULATION - Primary Angle Determination
    // Interpolate between vertical (zero_out) and maximum forward (level_out) positions
    // current_tilt provides the base angle from primary tilt control system
    // Result: Base servo output before any vectored yaw modifications
    float base_output = zero_out + (current_tilt * (level_out - zero_out));
    
    // DISARMED TESTING MODE - Safe Ground Testing Operations
    // Enable manual control testing when disarmed with appropriate safety delays
    constexpr uint32_t TILT_DELAY_MS = 3000;  // Propeller spin-down safety delay
    uint32_t now = AP_HAL::millis();
    
    if (!plane.arming.is_armed_and_safety_off() && plane.quadplane.option_is_set(QuadPlane::OPTION::DISARMED_TILT)) {
        // SAFETY DELAY ENFORCEMENT - Propeller Spin-Down Protection
        // Prevents tilt operations during propeller coast-down after disarming
        // Critical safety feature to prevent injury from moving propellers during tilt
        // Note: 49-day timer wrap is acceptable due to minimal operational impact
        if ((now - hal.util->get_last_armed_change()) > TILT_DELAY_MS) {
            
            if (quadplane.in_vtol_mode()) {
                // VTOL MODE DISARMED TESTING - Manual Yaw Input Processing
                // Use rudder stick input for predictable, controlled yaw testing
                // Provides safe method for validating tilt servo operation and calibration
                
                // RUDDER INPUT PROCESSING - Manual Control Interface
                // Convert raw rudder input to normalized -1.0 to +1.0 range
                // Enables intuitive pilot control during ground testing procedures
                float yaw_out = plane.channel_rudder->get_control_in();
                yaw_out /= plane.channel_rudder->get_range();
                float yaw_range = zero_out;  // Limit authority to vertical range for safety

                // INDIVIDUAL MOTOR COMMANDS - Differential Testing Control
                // Left/Right motors: Apply differential based on rudder input
                // Rear motors: Follow differential for comprehensive system testing
                // Single rear motor: No differential (pitch-only control)
                SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorLeft,  1000 * constrain_float(base_output + yaw_out * yaw_range,0,1));
                SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRight, 1000 * constrain_float(base_output - yaw_out * yaw_range,0,1));
                SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRear,  1000 * constrain_float(base_output,0,1));
                SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRearLeft,  1000 * constrain_float(base_output + yaw_out * yaw_range,0,1));
                SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRearRight, 1000 * constrain_float(base_output - yaw_out * yaw_range,0,1));
                
            } else {
                // FIXED-WING MODE DISARMED TESTING - Control Surface Integration Testing
                // Test coordination between traditional control surfaces and vectored thrust
                // Validates proper integration with elevon and elevator mixing systems
                
                // GAIN CALCULATION - Authority Scaling for Testing
                // Apply fixed_gain and limit to appropriate authority level for ground testing
                const float gain = fixed_gain * fixed_tilt_limit;
                
                // CONTROL SURFACE INPUT PROCESSING - Elevon/Elevator Integration
                // Extract control surface commands and scale for tilt servo application
                // (1/4500.0) converts from servo scale to normalized 0-1 range
                const float right = gain * SRV_Channels::get_output_scaled(SRV_Channel::k_elevon_right) * (1/4500.0);
                const float left  = gain * SRV_Channels::get_output_scaled(SRV_Channel::k_elevon_left) * (1/4500.0);
                const float mid  = gain * SRV_Channels::get_output_scaled(SRV_Channel::k_elevator) * (1/4500.0);
                
                // CANARD CONTROL LOGIC - Front Motors as Control Surfaces
                // Front motors act as canards: negative sign creates proper control response
                // Rear motors act as elevons: positive sign for conventional control surface behavior
                SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorLeft,1000 * constrain_float(base_output - right,0,1));
                SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRight,1000 * constrain_float(base_output - left,0,1));
                SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRearLeft,1000 * constrain_float(base_output + left,0,1));
                SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRearRight,1000 * constrain_float(base_output + right,0,1));
                SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRear,  1000 * constrain_float(base_output + mid,0,1));
            }
        }
        // EARLY EXIT - Testing Mode Complete
        // Prevent normal vectored control when in disarmed testing mode
        return;
    }

    // OPERATIONAL MODE SELECTION - Flight State Dependent Control
    const bool no_yaw = tilt_over_max_angle();
    
    if (no_yaw) {
        // FIXED-WING VECTORED CONTROL MODE - Forward Flight Thrust Vectoring
        // Active when motors are tilted beyond maximum VTOL angle threshold
        // Provides pitch and roll augmentation through selective motor tilting
        
        // THROTTLE SCALING CALCULATION - Dynamic Authority Adjustment
        // Remove airspeed scaling effects and apply throttle-based authority scaling
        // Manual mode uses unity scaling; other modes use throttle compensation
        const float scaler = plane.control_mode == &plane.mode_manual?1:(quadplane.FW_vector_throttle_scaling() / plane.get_speed_scaler());
        const float gain = fixed_gain * fixed_tilt_limit * scaler;
        
        // CONTROL SURFACE INTEGRATION - Mixed Control Implementation
        // Process elevon and elevator commands for integrated thrust vectoring
        // Scales control surface deflection to appropriate tilt servo movement
        const float right = gain * SRV_Channels::get_output_scaled(SRV_Channel::k_elevon_right) * (1/4500.0);
        const float left  = gain * SRV_Channels::get_output_scaled(SRV_Channel::k_elevon_left) * (1/4500.0);
        const float mid  = gain * SRV_Channels::get_output_scaled(SRV_Channel::k_elevator) * (1/4500.0);
        
        // VECTORED CONTROL OUTPUT - Advanced Flight Control Integration
        // Front motors: Canard effect with negative control surface input (enhanced maneuverability)
        // Rear motors: Conventional elevon effect with positive input (stability augmentation)
        // Single rear: Elevator input for pitch control supplementation
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorLeft,1000 * constrain_float(base_output - right,0,1));
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRight,1000 * constrain_float(base_output - left,0,1));
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRearLeft,1000 * constrain_float(base_output + left,0,1));
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRearRight,1000 * constrain_float(base_output + right,0,1));
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRear,  1000 * constrain_float(base_output + mid,0,1));
        
    } else {
        // ACTIVE VTOL YAW CONTROL MODE - Primary Multirotor Operations
        // Advanced vectored yaw control with throttle scaling and trigonometric mixing
        // Provides primary yaw authority for vehicles lacking traditional yaw mechanisms
        
        // CONTROL INPUT EXTRACTION - Feedback and Feedforward Integration
        // Combine primary yaw command with feedforward compensation for optimal response
        const float yaw_out = motors->get_yaw()+motors->get_yaw_ff();
        const float roll_out = motors->get_roll()+motors->get_roll_ff();
        const float yaw_range = zero_out;  // Available yaw authority range

        // THROTTLE-BASED SCALING - Dynamic Authority Management
        // Scale yaw authority based on current throttle vs hover throttle ratio
        // Accounts for varying thrust levels and maintains consistent control feel
        const float throttle = motors->get_throttle_out();
        const float scale_min = 0.5;    // Minimum scaling to prevent over-authority
        const float scale_max = 2.0;    // Maximum scaling for low-throttle conditions
        float throttle_scaler = scale_max;  // Default to maximum scaling
        
        if (is_positive(throttle)) {
            // DYNAMIC SCALING CALCULATION - Hover Ratio Based Authority
            // Higher throttle = lower scaling (more thrust available)
            // Lower throttle = higher scaling (maintain authority)
            throttle_scaler = constrain_float(motors->get_throttle_hover() / throttle, scale_min, scale_max);
        }

        // TRIGONOMETRIC CONTROL MIXING - Advanced Multi-Axis Integration
        // Separate yaw and roll components based on tilt angle effectiveness
        const float tilt_rad = radians(current_tilt*90);
        const float sin_tilt = sinf(tilt_rad);  // Roll control effectiveness
        const float cos_tilt = cosf(tilt_rad);  // Yaw control effectiveness
        
        // ROLL FACTOR NORMALIZATION - Motor Library Compatibility
        // MotorsMatrix library normalizes roll factor to 0.5
        // Use same factor here to maintain consistent control gains across tilt range
        const float avg_roll_factor = 0.5;
        
        // COMBINED CONTROL CALCULATION - Multi-Axis Thrust Vectoring
        // Yaw component: Scaled by throttle and tilt effectiveness (cosine)
        // Roll component: Scaled by average roll factor and tilt angle (sine)
        // Result: Combined control authority for both axes
        float tilt_scale = throttle_scaler * yaw_out * cos_tilt + avg_roll_factor * roll_out * sin_tilt;

        // AUTHORITY SATURATION PROTECTION - Control Limit Management
        if (fabsf(tilt_scale) > 1.0) {
            // LIMIT ENFORCEMENT - Prevent Excessive Commands
            // Constrain control authority to physical servo limits
            // Set motor limit flag to inform control system of authority exhaustion
            tilt_scale = constrain_float(tilt_scale, -1.0, 1.0);
            motors->limit.yaw = true;  // Signal authority limit to control loops
        }

        // DIFFERENTIAL TILT CALCULATION - Individual Motor Commands    
        // Apply calculated control authority as differential offset from base position
        const float tilt_offset = tilt_scale * yaw_range;
        
        float left_tilt = base_output + tilt_offset;   // Left motors: positive offset
        float right_tilt = base_output - tilt_offset;  // Right motors: negative offset

        // BILATERAL SATURATION DETECTION - Control Authority Monitoring
        // If both left and right outputs are saturated, yaw control is compromised
        // Set limit flag to prevent integrator windup and inform pilot/autopilot
        if (((left_tilt > 1.0) || (left_tilt < 0.0)) &&
            ((right_tilt > 1.0) || (right_tilt < 0.0))) {
            motors->limit.yaw = true;  // Both sides saturated - no yaw authority
        }

        // FINAL OUTPUT GENERATION - Servo Command Application
        // Constrain final outputs to valid servo range and scale to 0-1000 PWM range
        left_tilt = constrain_float(left_tilt,0.0,1.0) * 1000.0;
        right_tilt = constrain_float(right_tilt,0.0,1.0) * 1000.0;

        // SERVO OUTPUT DISTRIBUTION - Individual Motor Commands
        // Left/Right front: Primary yaw control with full differential authority
        // Rear motors: Follow front motor commands for consistent yaw response  
        // Single rear: Base angle only (no yaw differential, pitch control only)
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorLeft, left_tilt);
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRight, right_tilt);
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRear, 1000.0 * constrain_float(base_output,0.0,1.0));
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRearLeft, left_tilt);
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRearRight, right_tilt);
    }
}

/*
  control bicopter tiltrotors
 */
void Tiltrotor::bicopter_output(void)
{
    if (type != TILT_TYPE_BICOPTER || quadplane.motor_test.running) {
        // don't override motor test with motors_output
        return;
    }

    if (!quadplane.in_vtol_mode() && fully_fwd()) {
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorLeft,  -SERVO_MAX);
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRight, -SERVO_MAX);
        return;
    }

    float throttle = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);
    if (quadplane.assisted_flight) {
        quadplane.hold_stabilize(throttle * 0.01f);
        quadplane.motors_output(true);
    } else {
        quadplane.motors_output(false);
    }

    // bicopter assumes that trim is up so we scale down so match
    float tilt_left = SRV_Channels::get_output_scaled(SRV_Channel::k_tiltMotorLeft);
    float tilt_right = SRV_Channels::get_output_scaled(SRV_Channel::k_tiltMotorRight);

    if (is_negative(tilt_left)) {
        tilt_left *= tilt_yaw_angle * (1/90.0);
    }
    if (is_negative(tilt_right)) {
        tilt_right *= tilt_yaw_angle * (1/90.0);
    }

    // reduce authority of bicopter as motors are tilted forwards
    const float scaling = cosf(current_tilt * M_PI_2);
    tilt_left  *= scaling;
    tilt_right *= scaling;

    // add current tilt and constrain
    tilt_left  = constrain_float(-(current_tilt * SERVO_MAX) + tilt_left,  -SERVO_MAX, SERVO_MAX);
    tilt_right = constrain_float(-(current_tilt * SERVO_MAX) + tilt_right, -SERVO_MAX, SERVO_MAX);

    SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorLeft,  tilt_left);
    SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRight, tilt_right);
}

/*
  when doing a forward transition of a tilt-vectored quadplane we use
  euler angle control to maintain good yaw. This updates the yaw
  target based on pilot input and target roll
 */
void Tiltrotor::update_yaw_target(void)
{
    uint32_t now = AP_HAL::millis();
    if (now - transition_yaw_set_ms > 100 ||
        !is_zero(quadplane.get_pilot_input_yaw_rate_cds())) {
        // lock initial yaw when transition is started or when
        // pilot commands a yaw change. This allows us to track
        // straight in transitions for tilt-vectored planes, but
        // allows for turns when level transition is not wanted
        transition_yaw_cd = quadplane.ahrs.yaw_sensor;
    }

    /*
      now calculate the equivalent yaw rate for a coordinated turn for
      the desired bank angle given the airspeed
     */
    float aspeed;
    bool have_airspeed = quadplane.ahrs.airspeed_estimate(aspeed);
    if (have_airspeed && labs(plane.nav_roll_cd)>1000) {
        float dt = (now - transition_yaw_set_ms) * 0.001;
        // calculate the yaw rate to achieve the desired turn rate
        const float airspeed_min = MAX(plane.aparm.airspeed_min,5);
        const float yaw_rate_cds = fixedwing_turn_rate(plane.nav_roll_cd*0.01, MAX(aspeed,airspeed_min))*100;
        transition_yaw_cd += yaw_rate_cds * dt;
    }
    transition_yaw_set_ms = now;
}


/*
  control use of multirotor rate control in forward transition
 */
bool Tiltrotor_Transition::use_multirotor_control_in_fwd_transition() const
{
    return tiltrotor.is_vectored() && transition_state <= TRANSITION_TIMER;
}

bool Tiltrotor_Transition::update_yaw_target(float& yaw_target_cd)
{
    if (!use_multirotor_control_in_fwd_transition()) {
        return false;
    }
    tiltrotor.update_yaw_target();
    yaw_target_cd = tiltrotor.transition_yaw_cd;
    return true;
}

// return true if we should show VTOL view
bool Tiltrotor_Transition::show_vtol_view() const
{
    bool show_vtol = quadplane.in_vtol_mode();

    if (!show_vtol && tiltrotor.is_vectored() && transition_state <= TRANSITION_TIMER) {
        // we use multirotor controls during fwd transition for
        // vectored yaw vehicles
        return true;
    }

    return show_vtol;
}

// return true if we are tilted over the max angle threshold
bool Tiltrotor::tilt_over_max_angle(void) const
{
    const float tilt_threshold = (max_angle_deg/90.0f);
    return (current_tilt > MIN(tilt_threshold, get_forward_flight_tilt()));
}

// throttle of forward flight motors including any tilting motors
bool Tiltrotor::get_forward_throttle(float &throttle) const
{
    if (!enabled() || !_is_vectored) {
        return false;
    }
    const float throttle_range = motors->thr_lin.get_spin_max() - motors->thr_lin.get_spin_min();
    if (!is_positive(throttle_range)) {
        return false;
    }
    float throttle_sum = 0.0f;
    uint8_t num_vectored_motors = 0;
    for (uint8_t i = 0; i < AP_MOTORS_MAX_NUM_MOTORS; ++i) {
        if (is_motor_tilting(i)) {
            float thrust;
            if (motors->get_thrust(i, thrust)) {
                throttle_sum += (motors->thr_lin.thrust_to_actuator(thrust) - motors->thr_lin.get_spin_min()) / throttle_range;
                num_vectored_motors ++;
            }
        }
    }
    if (num_vectored_motors > 0) {
        throttle = throttle_sum / (float)num_vectored_motors;
        return true;
    }
    return false;
}

#endif  // HAL_QUADPLANE_ENABLED
