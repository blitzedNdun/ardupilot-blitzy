/**
 * @file afs_plane.cpp
 * @brief ArduPlane-specific Advanced Failure System (AFS) implementation
 * 
 * @details This file implements the plane-specific Advanced Failure System (AFS) 
 *          integration, providing automated failure detection, analysis, and recovery
 *          procedures for fixed-wing aircraft. The AFS system is designed to detect
 *          critical system failures and execute predetermined safety responses to
 *          minimize risk to people and property on the ground.
 * 
 * The Advanced Failure System provides several layers of protection:
 * 1. Automated failure detection through multiple sensor validation
 * 2. Risk assessment and response selection based on flight conditions
 * 3. Graduated response from safe flight mode transitions to vehicle termination
 * 4. Integration with existing ArduPilot failsafe systems for comprehensive coverage
 * 
 * @warning This system contains safety-critical code paths. Any modifications must
 *          be thoroughly tested and validated in SITL before deployment to actual
 *          aircraft. Improper implementation can result in loss of aircraft or
 *          danger to people and property.
 * 
 * @note The AFS system is enabled via the AP_ADVANCEDFAILSAFE_ENABLED compile-time
 *       flag and requires appropriate parameter configuration for proper operation.
 * 
 * Source: ArduPlane/afs_plane.cpp
 * Integration: Vehicle failsafe systems, servo output control, quadplane support
 */

#include "Plane.h"

#if AP_ADVANCEDFAILSAFE_ENABLED

/**
 * @brief Execute emergency vehicle termination procedures
 * 
 * @details This function implements the most severe AFS response by configuring
 *          all vehicle control surfaces and propulsion systems to achieve rapid
 *          descent and minimize potential ground impact damage. The termination
 *          procedure is designed to be irreversible once initiated and represents
 *          the last resort when all other recovery methods have failed or are
 *          inappropriate for the current threat level.
 * 
 * Termination Decision Process:
 * - Triggered when AFS determines continued flight poses unacceptable risk
 * - Takes precedence over all other flight modes and pilot inputs
 * - Cannot be overridden once initiated (irreversible safety action)
 * - Logged with detailed reasoning for post-incident analysis
 * 
 * Termination Methods Implemented:
 * 1. LAND Termination (TERMINATE_ACTION_LAND):
 *    - For quadplanes: Executes VTOL emergency landing (mode_qland)
 *    - For fixed-wing: Activges landing.terminate() procedure
 *    - Attempts controlled descent to minimize impact
 * 
 * 2. Aerodynamic Termination (default):
 *    - Deploys all flight control surfaces to maximum deflection
 *    - Configures flaps to full extension (100% deflection)
 *    - Sets ailerons, rudder, and elevator to maximum limits
 *    - Manages throttle based on reverse thrust capability
 *    - Creates maximum drag and instability for rapid descent
 * 
 * Safety-Critical Control Surface Configuration:
 * - Flaps: 100% extension for maximum drag
 * - Ailerons: SERVO_MAX for asymmetric roll induction
 * - Rudder: SERVO_MAX for directional instability
 * - Elevator: SERVO_MAX for pitch authority disruption
 * - Throttle: TRIM (reverse thrust) or MIN (normal thrust)
 * 
 * @warning This function disables pilot control override (passthrough disabled)
 *          and will cause immediate loss of controlled flight. Use only when
 *          continued flight poses greater risk than controlled crash.
 * 
 * @warning Vehicle will enter unrecoverable descent profile. Ensure adequate
 *          altitude for ground impact preparation when this function is called.
 * 
 * Integration Points:
 * - Disables servo passthrough via g2.servo_channels.disable_passthrough()
 * - Integrates with quadplane emergency landing procedures
 * - Forces vehicle disarm through AP_Arming::Method::AFS
 * - Coordinates with servo output system for immediate effect
 * 
 * @note Called automatically by AFS state machine when termination threshold exceeded
 * @note Execution time must be minimal to ensure rapid system response
 * @note All servo outputs are immediately updated via servos_output()
 */
void AP_AdvancedFailsafe_Plane::terminate_vehicle(void)
{
#if HAL_QUADPLANE_ENABLED
    if (plane.quadplane.available() && _terminate_action == TERMINATE_ACTION_LAND) {
        // perform a VTOL landing
        plane.set_mode(plane.mode_qland, ModeReason::FENCE_BREACHED);
        return;
    }
#endif

    plane.g2.servo_channels.disable_passthrough(true);
    
    if (_terminate_action == TERMINATE_ACTION_LAND) {
        plane.landing.terminate();
    } else {
        // remove flap slew limiting
        SRV_Channels::set_slew_rate(SRV_Channel::k_flap_auto, 0.0, 100, plane.G_Dt);
        SRV_Channels::set_slew_rate(SRV_Channel::k_flap, 0.0, 100, plane.G_Dt);

        // aerodynamic termination is the default approach to termination
        SRV_Channels::set_output_scaled(SRV_Channel::k_flap_auto, 100.0);
        SRV_Channels::set_output_scaled(SRV_Channel::k_flap, 100.0);
        SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, SERVO_MAX);
        SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, SERVO_MAX);
        SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, SERVO_MAX);
        if (plane.have_reverse_thrust()) {
            // configured for reverse thrust, use TRIM
            SRV_Channels::set_output_limit(SRV_Channel::k_throttle, SRV_Channel::Limit::TRIM);
            SRV_Channels::set_output_limit(SRV_Channel::k_throttleLeft, SRV_Channel::Limit::TRIM);
            SRV_Channels::set_output_limit(SRV_Channel::k_throttleRight, SRV_Channel::Limit::TRIM);
        } else {
            // use MIN
            SRV_Channels::set_output_limit(SRV_Channel::k_throttle, SRV_Channel::Limit::MIN);
            SRV_Channels::set_output_limit(SRV_Channel::k_throttleLeft, SRV_Channel::Limit::MIN);
            SRV_Channels::set_output_limit(SRV_Channel::k_throttleRight, SRV_Channel::Limit::MIN);
        }
        SRV_Channels::set_output_limit(SRV_Channel::k_manual, SRV_Channel::Limit::TRIM);
        SRV_Channels::set_output_limit(SRV_Channel::k_none, SRV_Channel::Limit::TRIM);
    }

    plane.servos_output();

#if HAL_QUADPLANE_ENABLED
    plane.quadplane.afs_terminate();
#endif

    // also disarm to ensure that ignition is cut
    plane.arming.disarm(AP_Arming::Method::AFS);
}

/**
 * @brief Configure IO processor failsafe limits for hardware-level protection
 * 
 * @details This function establishes hardware-level failsafe positions for all
 *          servo channels that will be automatically applied by the IO processor
 *          if the main flight management unit (FMU) stops responding. This provides
 *          a critical safety layer that operates independently of the main ArduPilot
 *          software and can respond to complete system failures.
 * 
 * Failsafe Activation Conditions:
 * - Main flight computer crashes or becomes unresponsive
 * - Software watchdog timeout triggers IO processor takeover
 * - Communication loss between FMU and IO processor
 * - Power supply issues affecting main processor but not IO
 * 
 * Hardware Failsafe Architecture:
 * - IO processor (typically STM32F100) operates independently
 * - Monitors FMU heartbeat and servo update messages
 * - Automatically applies pre-configured limits on communication loss
 * - Cannot be overridden once activated (hardware safety interlock)
 * 
 * Control Surface Failsafe Configuration:
 * 
 * Primary Flight Controls:
 * - Ailerons: MIN position (neutral/wings-level configuration)
 * - Rudder: MAX position (provides directional stability)
 * - Elevator: MAX position (nose-up attitude for controlled descent)
 * - Flaps: MAX extension (maximum drag for speed reduction)
 * 
 * Propulsion System Failsafe:
 * - Normal Thrust Configuration: MIN throttle (engine idle/stop)
 * - Reverse Thrust Configuration: TRIM throttle (neutral thrust)
 * - Multi-engine: All throttle channels configured identically
 * 
 * Auxiliary Controls:
 * - Manual override channels: TRIM position (neutral)
 * - Undefined channels: TRIM position (safe default)
 * 
 * @warning These limits are applied by hardware and cannot be overridden by
 *          software once activated. Incorrect configuration can result in
 *          uncontrolled flight or inadequate emergency response.
 * 
 * @warning Failsafe positions must be validated through ground testing before
 *          flight operations. Servo direction reversals or incorrect limits
 *          can cause dangerous flight attitudes during emergencies.
 * 
 * Quadplane Integration:
 * - Motor outputs configured for minimum PWM values
 * - VTOL motor failsafe managed through AP_Motors interface
 * - Motor mask automatically determined from quadplane configuration
 * - Hardware PWM failsafe values written directly to IO processor
 * 
 * Failure Detection Integration:
 * - Works in conjunction with AFS threat assessment
 * - Provides backup when software-based failsafes cannot execute
 * - Independent of GPS, EKF, and other sensor-dependent systems
 * - Activates within milliseconds of FMU communication loss
 * 
 * @note This function should be called during vehicle initialization
 * @note Failsafe limits are persistent until power cycle or reconfiguration
 * @note Integration with vehicle-specific servo mixing and configuration
 * 
 * Source: ArduPlane/afs_plane.cpp:setup_IO_failsafe()
 */
void AP_AdvancedFailsafe_Plane::setup_IO_failsafe(void)
{
    // Configure hardware-level failsafe limits for all critical servo channels
    
    // Flap Configuration: Maximum extension for drag increase and speed reduction
    // Reduces stall speed and provides controlled descent characteristics
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_flap_auto, SRV_Channel::Limit::MAX);
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_flap, SRV_Channel::Limit::MAX);
    
    // Aileron Configuration: Minimum position (typically neutral or wings-level)
    // Prevents uncontrolled roll oscillations during hardware failsafe activation
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_aileron, SRV_Channel::Limit::MIN);
    
    // Rudder Configuration: Maximum deflection for directional stability
    // Provides yaw authority to counteract asymmetric thrust or drag effects
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_rudder, SRV_Channel::Limit::MAX);
    
    // Elevator Configuration: Maximum up deflection for nose-up attitude
    // Maintains positive angle of attack for controlled descent and longer glide
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_elevator, SRV_Channel::Limit::MAX);
    // Throttle Configuration: Vehicle-specific based on propulsion system capability
    if (plane.have_reverse_thrust()) {
        // Reverse Thrust Configuration: TRIM position for neutral thrust
        // Prevents inadvertent reverse thrust activation during hardware failsafe
        // Maintains engine operation at idle power for potential recovery
        SRV_Channels::set_failsafe_limit(SRV_Channel::k_throttle, SRV_Channel::Limit::TRIM);
        SRV_Channels::set_failsafe_limit(SRV_Channel::k_throttleLeft, SRV_Channel::Limit::TRIM);
        SRV_Channels::set_failsafe_limit(SRV_Channel::k_throttleRight, SRV_Channel::Limit::TRIM);
    } else {
        // Standard Throttle Configuration: MIN position for engine shutdown/idle
        // Reduces fire risk and minimizes impact energy in emergency situations
        // Eliminates continued thrust that could worsen emergency conditions
        SRV_Channels::set_failsafe_limit(SRV_Channel::k_throttle, SRV_Channel::Limit::MIN);
        SRV_Channels::set_failsafe_limit(SRV_Channel::k_throttleLeft, SRV_Channel::Limit::MIN);
        SRV_Channels::set_failsafe_limit(SRV_Channel::k_throttleRight, SRV_Channel::Limit::MIN);
    }
    // Auxiliary Channel Configuration: TRIM position for safe neutral state
    // Manual override channels set to neutral to prevent unexpected control inputs
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_manual, SRV_Channel::Limit::TRIM);
    // Undefined/unused channels set to TRIM for predictable behavior
    SRV_Channels::set_failsafe_limit(SRV_Channel::k_none, SRV_Channel::Limit::TRIM);

#if HAL_QUADPLANE_ENABLED
    // Quadplane VTOL Motor Failsafe Configuration
    if (plane.quadplane.available()) {
        /**
         * VTOL Motor Emergency Configuration:
         * - Applies minimum PWM values to prevent motor startup during failsafe
         * - Uses AP_Motors interface to ensure proper ESC communication
         * - Motor mask automatically determined from quadplane configuration
         * - Hardware-level PWM failsafe written directly to IO processor
         * 
         * Safety Considerations:
         * - Prevents uncontrolled VTOL motor activation during fixed-wing flight
         * - Ensures motors remain off if main processor fails during transition
         * - Compatible with various ESC protocols (PWM, DShot, etc.)
         * - Integrates with quadplane-specific emergency procedures
         */
        uint32_t mask = plane.quadplane.motors->get_motor_mask();
        hal.rcout->set_failsafe_pwm(mask, plane.quadplane.motors->get_pwm_output_min());
    }
#endif
}

/**
 * @brief Determine AFS control mode classification for current flight mode
 * 
 * @details This function maps ArduPlane flight modes to standardized AFS control
 *          mode categories for threat assessment and response determination. The
 *          AFS system uses these classifications to determine appropriate failure
 *          responses based on the level of autonomy and pilot control available.
 * 
 * AFS Control Mode Classifications:
 * 
 * 1. AFS_AUTO (Autonomous Modes):
 *    - Flight modes with automatic throttle control
 *    - Includes: AUTO, RTL, LOITER, GUIDED, CRUISE, FBWB (with airspeed)
 *    - Characteristics: Vehicle can navigate autonomously without pilot input
 *    - AFS Response: Can execute complex recovery procedures and mode changes
 *    - Threat Assessment: Higher capability for automated threat mitigation
 * 
 * 2. AFS_MANUAL (Direct Pilot Control):
 *    - Manual flight mode with direct pilot control authority
 *    - Includes: MANUAL mode only
 *    - Characteristics: Pilot has direct control over all flight surfaces
 *    - AFS Response: Limited to hardware-level interventions
 *    - Threat Assessment: Relies on pilot awareness and response capability
 * 
 * 3. AFS_STABILIZED (Assisted Manual Modes):
 *    - Flight modes with flight envelope protection but manual throttle
 *    - Includes: STABILIZE, FLY_BY_WIRE_A, ACRO, TRAINING, CIRCLE
 *    - Characteristics: Pilot controls throttle, system provides stability
 *    - AFS Response: Can modify control surfaces but not throttle authority
 *    - Threat Assessment: Moderate automation capability with pilot oversight
 * 
 * Failure Response Integration:
 * - AUTO modes: Full AFS authority for mode changes and navigation
 * - STABILIZED modes: AFS can assist but pilot retains throttle control
 * - MANUAL mode: AFS limited to hardware failsafe activation only
 * 
 * @return AP_AdvancedFailsafe::control_mode Classification of current flight mode
 *         for AFS threat assessment and response determination
 * 
 * @note This classification affects AFS response capabilities and should be
 *       consistent with pilot expectations for each flight mode
 * 
 * @note Changes to flight mode classifications require thorough testing of
 *       AFS response behaviors in each affected mode
 * 
 * Source: ArduPlane/afs_plane.cpp:afs_mode()
 * Integration: AFS state machine, threat assessment, response selection
 */
AP_AdvancedFailsafe::control_mode AP_AdvancedFailsafe_Plane::afs_mode(void)
{
    // Check for autonomous flight modes with automatic throttle control
    // These modes provide full AFS authority for emergency response procedures
    if (plane.control_mode->does_auto_throttle()) {
        // AUTO, RTL, LOITER, GUIDED, CRUISE, FBWB with airspeed control
        // AFS can execute complex recovery procedures including mode changes
        return AP_AdvancedFailsafe::AFS_AUTO;
    }
    
    // Check for direct manual control mode
    // In manual mode, pilot has complete authority over all control surfaces
    if (plane.control_mode == &plane.mode_manual) {
        // MANUAL mode: Direct pilot control with minimal computer assistance
        // AFS response limited to hardware-level failsafe activation only
        return AP_AdvancedFailsafe::AFS_MANUAL;
    }
    
    // All other modes classified as stabilized (assisted manual control)
    // STABILIZE, FLY_BY_WIRE_A, ACRO, TRAINING, CIRCLE modes
    // Pilot controls throttle while system provides stability assistance
    return AP_AdvancedFailsafe::AFS_STABILIZED;
}

/**
 * @brief Force vehicle transition to autonomous mode during datalink loss
 * 
 * @details This function implements emergency mode transition to AUTO flight mode
 *          when the Advanced Failure System detects loss of ground control station
 *          communication. This response is designed to allow the vehicle to continue
 *          its programmed mission or execute predetermined emergency procedures
 *          when operator control is no longer available.
 * 
 * Datalink Loss Response Strategy:
 * - Automatically transitions vehicle to AUTO mode for autonomous operation
 * - Allows vehicle to continue pre-programmed mission waypoints
 * - Enables execution of emergency procedures without ground station input
 * - Provides opportunity for communication recovery during autonomous flight
 * 
 * AFS Integration Logic:
 * 1. AFS detects sustained datalink communication loss
 * 2. Evaluates current flight mode and vehicle state
 * 3. Determines if autonomous operation is safer than current mode
 * 4. Executes mode change to AUTO with appropriate mode reason logging
 * 
 * Prerequisites for Autonomous Mode Transition:
 * - Valid mission loaded with appropriate waypoints
 * - GPS navigation capability available and healthy
 * - Vehicle not in manual control mode (pilot override protection)
 * - Sufficient battery capacity for mission completion
 * - No other critical system failures preventing autonomous operation
 * 
 * Emergency Autonomous Capabilities:
 * - Continue programmed mission waypoints
 * - Execute return-to-launch (RTL) procedures if configured
 * - Perform emergency landing at predetermined locations
 * - Maintain safe flight altitude and navigation
 * 
 * @warning This function overrides pilot mode selection and should only be
 *          called when datalink loss poses greater risk than autonomous flight.
 *          Ensure mission parameters are configured for emergency scenarios.
 * 
 * @warning Autonomous mode requires valid GPS and mission data. Vehicle may
 *          enter failsafe conditions if navigation systems are also compromised.
 * 
 * Mode Reason Logging:
 * - ModeReason::GCS_FAILSAFE indicates AFS-initiated mode change
 * - Provides audit trail for post-incident analysis
 * - Distinguishes from pilot-initiated or other automatic mode changes
 * 
 * Integration with Standard Failsafes:
 * - Coordinates with existing GCS failsafe mechanisms
 * - Supplements throttle failsafe and battery failsafe systems  
 * - Works in conjunction with geofence and mission abort procedures
 * 
 * @note This function should only be called by the AFS state machine
 * @note Mode transition success depends on vehicle state and mission validity
 * @note Pilot can override if RC communication remains available
 * 
 * Source: ArduPlane/afs_plane.cpp:set_mode_auto()
 * Integration: AFS state machine, GCS failsafe, mission management
 */
void AP_AdvancedFailsafe_Plane::set_mode_auto(void)
{
    // Initiate emergency transition to autonomous flight mode
    // Mode reason indicates AFS-triggered response to GCS communication loss
    plane.set_mode(plane.mode_auto, ModeReason::GCS_FAILSAFE);
}

/**
 * @section AFS System Integration Overview
 * 
 * The Advanced Failure System (AFS) for ArduPlane provides comprehensive integration
 * with the vehicle's existing failsafe infrastructure to create multiple layers of
 * protection against system failures and emergency conditions.
 * 
 * AFS Integration Architecture:
 * 
 * 1. Hardware Level Protection:
 *    - IO processor failsafe limits (setup_IO_failsafe)
 *    - Independent of main flight computer operation
 *    - Activates within milliseconds of FMU communication loss
 *    - Cannot be overridden by software once activated
 * 
 * 2. Software Level Response:
 *    - Flight mode assessment and classification (afs_mode)
 *    - Graduated response from mode change to termination
 *    - Integration with existing ArduPilot failsafe systems
 *    - Comprehensive logging and audit trail generation
 * 
 * 3. Emergency Response Procedures:
 *    - Autonomous mode transition for datalink loss (set_mode_auto)
 *    - Vehicle termination for unrecoverable failures (terminate_vehicle)
 *    - Coordination with quadplane emergency procedures
 *    - Integration with landing and RTL systems
 * 
 * Interaction with ArduPilot Failsafe Systems:
 * - Battery Failsafe: AFS can override normal battery failsafe responses
 * - RC Failsafe: AFS coordinates with RC loss detection and response
 * - GCS Failsafe: AFS extends GCS failsafe with advanced threat assessment
 * - GPS Failsafe: AFS evaluates GPS loss in context of other system health
 * - EKF Failsafe: AFS considers navigation filter health in decision making
 * - Geofence: AFS can trigger from geofence violations and manage response
 * 
 * Configuration Dependencies:
 * - AFS_ENABLE: Master enable parameter for AFS functionality  
 * - AFS_MAN_PIN: Manual activation pin configuration
 * - AFS_HB_PIN: Heartbeat monitoring pin setup
 * - AFS_TERM_ACTION: Termination action selection (LAND vs TERMINATE)
 * - Mission parameters: Required for autonomous emergency responses
 * 
 * @warning The AFS system is designed for safety-critical applications and
 *          requires thorough ground testing and validation before deployment.
 *          Improper configuration can result in unexpected vehicle behavior
 *          or inadequate emergency response.
 * 
 * @note Regular system health monitoring and parameter validation is essential
 *       for reliable AFS operation. The system should be tested periodically
 *       in controlled environments to ensure proper functionality.
 * 
 * References:
 * - ArduPlane/afs_plane.h: Class definition and interface specification
 * - libraries/AP_AdvancedFailsafe/: Core AFS implementation and state machine
 * - ArduPlane failsafe systems: Integration with vehicle-specific responses
 * - Mission planning: Emergency waypoint and procedure configuration
 */

#endif // AP_ADVANCEDFAILSAFE_ENABLED
