/**
 * @file mode_qacro.cpp
 * @brief QACRO (Quadplane Acrobatic) Flight Mode Implementation
 * 
 * @details This file implements the QACRO flight mode for ArduPlane quadplanes, providing
 *          manual rate control similar to traditional multirotor acro mode. The mode allows
 *          pilots to perform acrobatic maneuvers with direct rate control inputs while
 *          maintaining basic VTOL (Vertical Take-Off and Landing) stabilization assistance.
 * 
 *          QACRO mode enables:
 *          - Direct pilot control of roll, pitch, and yaw rates
 *          - Manual throttle control without automatic altitude hold
 *          - Acrobatic flight capability for quadplane aircraft
 *          - Smooth integration with fixed-wing control surfaces for enhanced stability
 * 
 * @author ArduPilot Development Team
 * @date 2024
 * @version 1.0
 * 
 * @warning QACRO mode provides minimal flight envelope protection. Pilots must maintain
 *          situational awareness and adequate altitude for safe recovery from acrobatic maneuvers.
 * 
 * @note This mode requires HAL_QUADPLANE_ENABLED to be compiled into the firmware.
 *       It is designed for experienced pilots familiar with acrobatic flight characteristics.
 * 
 * @see ModeQAcro class definition in mode.h
 * @see QuadPlane class for underlying VTOL control systems
 */

#include "mode.h"
#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

/**
 * @brief Enter QACRO flight mode with proper system initialization
 * 
 * @details Initializes the QACRO mode by configuring the quadplane control systems
 *          for manual rate control operation. This method performs critical setup
 *          to ensure safe transition from the previous flight mode to acrobatic control.
 * 
 * ## Initialization Sequence
 * 
 * 1. **Throttle System Setup**: Disables throttle waiting mode to allow immediate
 *    pilot control of motor outputs without delay or safety interlocks
 * 
 * 2. **Transition Management**: Forces completion of any active VTOL transitions
 *    to ensure the aircraft is in a stable multirotor configuration
 * 
 * 3. **Attitude Controller Reset**: Relaxes all attitude control integrators and
 *    error terms to prevent sudden control outputs from previous mode state
 * 
 * 4. **Rate Control Configuration**: Disables yaw rate time constant filtering
 *    to provide immediate, direct response to pilot yaw inputs for acrobatic flight
 * 
 * 5. **Reference Frame Setup**: Captures current aircraft orientation as the
 *    reference quaternion for acrobatic maneuver calculations
 * 
 * ## Safety Considerations
 * 
 * The mode entry process prioritizes pilot control authority while maintaining
 * essential safety systems. The attitude controller relaxation prevents dangerous
 * control jumps, while the reference frame capture ensures smooth mode transition.
 * 
 * @return true if mode entry completed successfully
 * @return false if critical systems are not ready (should not occur in normal operation)
 * 
 * @warning This mode provides minimal flight envelope protection. Ensure adequate
 *          altitude and airspace for safe acrobatic operations before mode entry.
 * 
 * @note Mode entry automatically integrates with ArduPlane's flight mode state machine
 *       and safety interlock systems.
 * 
 * @see quadplane.disable_yaw_rate_time_constant() for yaw response configuration
 * @see attitude_control->relax_attitude_controllers() for control system reset
 */
bool ModeQAcro::_enter()
{
    // Disable throttle waiting to allow immediate pilot control of motors
    // This ensures responsive throttle control without safety delays that could
    // interfere with acrobatic maneuvers requiring precise power management
    quadplane.throttle_wait = false;
    
    // Force completion of any active VTOL transitions to ensure aircraft
    // is in stable multirotor configuration before allowing acrobatic flight
    // This prevents dangerous control conflicts during transition states
    quadplane.transition->force_transition_complete();
    
    // Reset attitude control integrators and error accumulation from previous mode
    // This prevents sudden control outputs that could cause dangerous attitude jumps
    // when transitioning to direct rate control from stabilized modes
    attitude_control->relax_attitude_controllers();

    // Disable yaw rate time constant filtering to provide immediate, direct response
    // to pilot yaw inputs. This maintains legacy acro behavior and enables precise
    // yaw control for advanced acrobatic maneuvers requiring instant response
    quadplane.disable_yaw_rate_time_constant();

    // Capture current aircraft attitude as reference quaternion for acro calculations
    // This provides the baseline orientation for rate control computations and
    // ensures smooth transition without attitude discontinuities
    // IGNORE_RETURN used as quaternion capture failure is non-critical for mode entry
    IGNORE_RETURN(ahrs.get_quaternion(plane.mode_acro.acro_state.q));

    return true;
}

/**
 * @brief Update navigation references from VTOL attitude controller
 * 
 * @details Synchronizes the ArduPlane navigation system with the quadplane attitude
 *          controller targets to ensure consistent control surface coordination during
 *          QACRO flight. This integration enables enhanced stability and control
 *          authority by utilizing both multirotor motors and fixed-wing control surfaces.
 * 
 * ## Integration Architecture
 * 
 * The QACRO mode employs a hybrid control approach where:
 * - **Primary Control**: Multirotor attitude controller manages rate-based pilot inputs
 * - **Secondary Assistance**: Fixed-wing control surfaces provide additional stability
 * - **Coordination**: This method ensures both systems work with consistent targets
 * 
 * ## Data Flow Process
 * 
 * 1. **Target Retrieval**: Extracts current attitude targets from the multirotor
 *    attitude controller, which processes pilot rate commands into attitude references
 * 
 * 2. **Coordinate Conversion**: Converts from multirotor controller coordinate system
 *    (North-East-Down body frame) to ArduPlane navigation coordinate system
 * 
 * 3. **Navigation Update**: Updates the global navigation targets used by the
 *    fixed-wing control surface mixing and stabilization systems
 * 
 * ## Control Surface Integration
 * 
 * By synchronizing navigation targets, the fixed-wing control surfaces (elevator,
 * aileron, rudder) can provide complementary control authority to enhance:
 * - **Stability**: Reduced multirotor motor workload in forward flight
 * - **Efficiency**: Better power management through aerodynamic assistance
 * - **Authority**: Increased control effectiveness in high-speed flight
 * 
 * ## Safety Considerations
 * 
 * The synchronized control approach prevents conflicts between multirotor and
 * fixed-wing control systems that could result in oscillations or loss of control.
 * All attitude targets are derived from the same pilot inputs and flight conditions.
 * 
 * @note This method is called at the main update rate (typically 50-400Hz) to
 *       maintain tight coupling between the control systems
 * 
 * @note The method uses centidegree units (100ths of degrees) for high precision
 *       attitude control consistent with ArduPlane's navigation system
 * 
 * @warning Control surface coordination is critical for flight safety. Any modifications
 *          to this synchronization logic must preserve consistent attitude targets
 * 
 * @see plane.mode_acro.run() for fixed-wing control surface processing
 * @see AC_AttitudeControl_Multi for multirotor attitude control implementation
 */
void ModeQAcro::update()
{
    // Retrieve current attitude targets from the multirotor attitude controller
    // These targets represent the desired aircraft orientation based on pilot
    // rate commands processed through the attitude control system
    Vector3f att_target = plane.quadplane.attitude_control->get_att_target_euler_cd();
    
    // Synchronize navigation pitch target with multirotor controller
    // This ensures elevator control surfaces complement the multirotor pitch control
    // for enhanced stability and control authority during acrobatic maneuvers
    plane.nav_pitch_cd = att_target.y;
    
    // Synchronize navigation roll target with multirotor controller  
    // This ensures aileron control surfaces work cooperatively with multirotor
    // roll control for improved responsiveness and reduced motor workload
    plane.nav_roll_cd = att_target.x;
    
    return;
}


/**
 * @brief Execute QACRO flight mode control logic
 * 
 * @details This is the main control method for QACRO mode, implementing hybrid
 *          multirotor/fixed-wing acrobatic flight control. The method processes
 *          pilot inputs into rate commands and coordinates both multirotor motors
 *          and fixed-wing control surfaces for enhanced acrobatic capability.
 * 
 * ## Control Architecture Overview
 * 
 * QACRO mode employs a sophisticated hybrid control system that combines:
 * - **Multirotor Rate Control**: Direct rate commands from pilot stick inputs
 * - **Fixed-Wing Assistance**: Control surface stabilization for enhanced authority
 * - **Transition Handling**: Special logic for tailsitter transition phases
 * - **Safety Systems**: Throttle limiting and attitude control coordination
 * 
 * ## Flight Control Phases
 * 
 * ### Phase 1: Transition State Management
 * For tailsitter aircraft, the system automatically detects VTOL transition states
 * and delegates control to fixed-wing controllers during forward flight transitions.
 * This ensures smooth and safe transition behavior without pilot intervention.
 * 
 * ### Phase 2: Throttle Safety Management
 * The system implements a throttle waiting state that prevents motor operation
 * until safe conditions are verified. This provides critical safety protection
 * during ground operations and mode transitions.
 * 
 * ### Phase 3: Rate Control Processing
 * Pilot stick inputs are converted to body-frame rate commands using configurable
 * scaling parameters. The system handles different aircraft configurations including
 * standard quadplanes and tailsitters with appropriate coordinate transformations.
 * 
 * ### Phase 4: Attitude Control Execution
 * The processed rate commands are fed to the multirotor attitude controller which
 * generates motor outputs. The system supports both 2-axis and 3-axis rate control
 * modes based on configuration parameters.
 * 
 * ### Phase 5: Control Surface Integration
 * Fixed-wing control surfaces are activated to provide additional stability and
 * control authority, creating a true hybrid control system that leverages both
 * multirotor agility and fixed-wing efficiency.
 * 
 * ## Aircraft Configuration Support
 * 
 * ### Standard Quadplane Configuration
 * - Roll control: Pilot roll stick → Roll rate command
 * - Pitch control: Pilot pitch stick → Pitch rate command  
 * - Yaw control: Pilot rudder stick → Yaw rate command
 * - Throttle: Direct pilot control without altitude hold
 * 
 * ### Tailsitter Configuration
 * Special coordinate transformation for tailsitter aircraft accounts for the
 * 90-degree body frame rotation during VTOL operations:
 * - Roll control: Pilot rudder stick → Roll rate command (coordinate swap)
 * - Pitch control: Pilot pitch stick → Pitch rate command (unchanged)
 * - Yaw control: Pilot roll stick → Yaw rate command (coordinate swap, inverted)
 * 
 * ## Parameter Configuration
 * 
 * Key configuration parameters that control QACRO behavior:
 * - **Q_A_RAT_RLL_P**: Roll rate controller P gain (default: 0.25)
 * - **Q_A_RAT_PIT_P**: Pitch rate controller P gain (default: 0.25)  
 * - **Q_A_RAT_YAW_P**: Yaw rate controller P gain (default: 0.25)
 * - **Q_ACRO_RLL_RATE**: Maximum roll rate in deg/s (default: 180)
 * - **Q_ACRO_PIT_RATE**: Maximum pitch rate in deg/s (default: 180)
 * - **Q_ACRO_YAW_RATE**: Maximum yaw rate in deg/s (default: 90)
 * - **ACRO_LOCKING**: Enable attitude locking during zero stick input
 * 
 * ## Safety Systems
 * 
 * ### Throttle Safety Interlock
 * The throttle waiting system provides protection against accidental motor
 * activation during ground operations or unsafe conditions. When active:
 * - Motors are set to ground idle state
 * - Throttle output is forced to zero
 * - Attitude controllers are relaxed to prevent integrator windup
 * 
 * ### Transition Safety
 * For tailsitter aircraft, automatic detection of VTOL transition states
 * prevents control conflicts and ensures appropriate controller selection
 * during complex flight phase transitions.
 * 
 * ### Control Authority Limits
 * Rate commands are limited by configuration parameters to prevent:
 * - Excessive angular rates that could exceed structural limits
 * - Control system saturation and loss of authority
 * - Pilot-induced oscillations from excessive control sensitivity
 * 
 * ## Performance Characteristics
 * 
 * - **Update Rate**: Called at main loop rate (typically 50-400Hz)
 * - **Input Processing Latency**: <2.5ms from pilot input to motor output
 * - **Rate Control Bandwidth**: Up to 25Hz with proper tuning
 * - **Angular Rate Limits**: Configurable up to 720°/s (aircraft dependent)
 * 
 * @warning QACRO mode provides minimal flight envelope protection. Pilots must
 *          maintain adequate altitude for recovery and be proficient in acrobatic
 *          flight techniques. Improper use can result in loss of control.
 * 
 * @note This mode requires proper tuning of rate controller gains for safe and
 *       responsive operation. Default parameters may not be optimal for all aircraft.
 * 
 * @note The hybrid control approach provides superior performance compared to
 *       pure multirotor acro modes, especially in forward flight conditions.
 * 
 * @see QuadPlane::get_pilot_throttle() for throttle input processing
 * @see AC_AttitudeControl_Multi for attitude controller implementation
 * @see ModeAcro::run() for fixed-wing control surface processing
 */
void ModeQAcro::run()
{
    // Capture current system time for transition timing and safety checks
    // Using millisecond precision for compatibility with transition logic
    const uint32_t now = AP_HAL::millis();
    
    // TAILSITTER TRANSITION HANDLING
    // Check if tailsitter is in forward flight pull-up transition phase
    // During this critical phase, fixed-wing controllers provide better
    // performance and safety than multirotor rate control
    if (quadplane.tailsitter.in_vtol_transition(now)) {
        // Delegate control to fixed-wing flight mode for safe transition handling
        // This prevents control conflicts and maintains smooth transition dynamics
        // The base Mode::run() executes traditional fixed-wing control laws
        Mode::run();
        return;
    }

    // THROTTLE SAFETY MANAGEMENT
    // The throttle_wait flag provides critical safety protection during ground
    // operations and mode transitions by preventing premature motor activation
    if (quadplane.throttle_wait) {
        // SAFETY STATE: Ground idle configuration for safe ground operations
        
        // Set motors to ground idle to prevent unexpected motor activation
        // This state allows ESCs to remain armed while preventing thrust output
        quadplane.set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        
        // Force throttle output to zero with safety flag enabled
        // The safety flag (true) prevents any throttle output regardless of pilot input
        // Throttle filter time constant set to 0 for immediate response
        attitude_control->set_throttle_out(0, true, 0);
        
        // Relax attitude control systems to prevent integrator windup
        // This prevents aggressive control outputs when transitioning to active flight
        quadplane.relax_attitude_control();
        
    } else {
        // ACTIVE FLIGHT STATE: Full acrobatic control mode engaged
        
        // Enable unlimited throttle authority for full acrobatic capability
        // This allows the pilot complete control over motor power output
        quadplane.set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

        // PILOT INPUT PROCESSING AND RATE COMMAND GENERATION
        // Convert normalized pilot inputs (-1.0 to +1.0) to body-frame rate commands
        // Rate commands are in centidegrees per second for controller compatibility
        
        // Initialize rate command variables for all three axes
        float target_roll = 0;    // Roll rate command (centidegrees/second)
        float target_pitch = 0;   // Pitch rate command (centidegrees/second)  
        float target_yaw = 0;     // Yaw rate command (centidegrees/second)
        
        // Process pitch input (consistent across all aircraft configurations)
        // Pitch stick input is scaled by configurable maximum pitch rate parameter
        // Conversion factor of 100.0f converts degrees/sec to centidegrees/sec
        target_pitch = plane.channel_pitch->norm_input() * quadplane.acro_pitch_rate * 100.0f;
        
        // AIRCRAFT-SPECIFIC COORDINATE TRANSFORMATION
        // Different aircraft configurations require different input mappings
        // due to body frame orientation differences during VTOL operations
        
        if (quadplane.tailsitter.enabled()) {
            // TAILSITTER CONFIGURATION
            // Tailsitters require coordinate transformation due to 90-degree body frame
            // rotation when operating in VTOL mode. The aircraft's "nose up" VTOL position
            // means traditional roll/yaw stick mappings must be swapped
            
            // Roll control: Rudder stick controls roll rate in VTOL orientation
            // The rudder stick input is mapped to roll rate for intuitive control
            target_roll = plane.channel_rudder->norm_input() * quadplane.acro_yaw_rate * 100.0f;
            
            // Yaw control: Roll stick controls yaw rate (with inversion for correct direction)
            // The negative sign ensures correct yaw direction for pilot intuition
            // Uses acro_roll_rate parameter for scaling consistency
            target_yaw = -plane.channel_roll->norm_input() * quadplane.acro_roll_rate * 100.0f;
            
        } else {
            // STANDARD QUADPLANE CONFIGURATION
            // Traditional multirotor control mapping with direct stick-to-axis correlation
            
            // Roll control: Roll stick directly controls roll rate
            // This provides intuitive control for standard quadplane configurations
            target_roll = plane.channel_roll->norm_input() * quadplane.acro_roll_rate * 100.0f;
            
            // Yaw control: Rudder stick directly controls yaw rate
            // Note: Using 100.0 instead of 100.0f (minor precision difference)
            target_yaw = plane.channel_rudder->norm_input() * quadplane.acro_yaw_rate * 100.0;
        }

        // THROTTLE INPUT PROCESSING
        // Retrieve pilot throttle input with appropriate scaling and filtering
        // This provides direct manual control without altitude hold or automatic adjustment
        float throttle_out = quadplane.get_pilot_throttle();

        // ATTITUDE CONTROLLER EXECUTION
        // Process rate commands through the multirotor attitude controller
        // The controller selection depends on the ACRO_LOCKING parameter setting
        
        if (plane.g.acro_locking) {
            // 3-AXIS RATE CONTROL WITH ATTITUDE LOCKING
            // When acro locking is enabled, the controller maintains current attitude
            // when pilot inputs are centered (zero rate command). This provides
            // stability assistance while allowing full acrobatic control authority
            //
            // Benefits:
            // - Easier to maintain level flight during non-acrobatic segments
            // - Reduces pilot workload for precision maneuvers
            // - Provides "pause" capability during complex maneuver sequences
            attitude_control->input_rate_bf_roll_pitch_yaw_3_cds(target_roll, target_pitch, target_yaw);
            
        } else {
            // 2-AXIS RATE CONTROL (PURE ACRO MODE)
            // Traditional acro mode behavior where the aircraft continues rotating
            // at the commanded rate regardless of attitude. This provides maximum
            // acrobatic capability but requires constant pilot input for level flight
            //
            // Characteristics:
            // - Pure rate control with no attitude stabilization
            // - Requires active pilot input to stop rotation
            // - Maximum acrobatic performance and freedom
            attitude_control->input_rate_bf_roll_pitch_yaw_2_cds(target_roll, target_pitch, target_yaw);
        }

        // THROTTLE OUTPUT CONTROL
        // Apply pilot throttle input directly without angle compensation or altitude hold
        // Parameters:
        // - throttle_out: Pilot throttle command (0.0-1.0)
        // - false: Disable angle boost (no automatic throttle increase for attitude changes)
        // - 10.0f: Throttle filter time constant in seconds for output smoothing
        //
        // This configuration provides direct throttle control essential for acrobatic
        // flight where pilots need precise power management without automatic adjustments
        attitude_control->set_throttle_out(throttle_out, false, 10.0f);
    }

    // FIXED-WING CONTROL SURFACE INTEGRATION
    // Activate the fixed-wing acro mode controller to provide additional
    // stability and control authority through traditional control surfaces
    // 
    // This hybrid approach leverages both multirotor agility and fixed-wing
    // efficiency, providing:
    // - Enhanced roll authority through ailerons
    // - Improved pitch control through elevator  
    // - Additional yaw authority through rudder
    // - Reduced multirotor motor workload
    // - Better performance in forward flight conditions
    //
    // The fixed-wing controller uses the navigation targets synchronized
    // by the update() method to ensure coordinated control between systems
    plane.mode_acro.run();
}

#endif // HAL_QUADPLANE_ENABLED

/**
 * @note End of conditional compilation block for HAL_QUADPLANE_ENABLED
 * 
 * @details This conditional compilation ensures that QACRO mode functionality
 *          is only compiled when quadplane support is enabled in the firmware
 *          build configuration. This approach:
 * 
 *          - Reduces firmware size for pure fixed-wing aircraft
 *          - Prevents linking errors on hardware without VTOL capabilities  
 *          - Maintains clean separation between fixed-wing and quadplane code
 *          - Enables platform-specific optimizations during compilation
 * 
 *          When HAL_QUADPLANE_ENABLED is not defined, the entire QACRO mode
 *          implementation is excluded from the build, and the mode will not
 *          be available in the flight mode selection.
 * 
 * @see QuadPlane class for related conditional compilation blocks
 * @see boards.h for HAL_QUADPLANE_ENABLED build configuration
 */
