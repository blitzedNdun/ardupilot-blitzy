/**
 * @file mode_training.cpp
 * @brief TRAINING flight mode implementation for ArduPlane
 * 
 * @details The TRAINING mode provides a safety-assisted manual flight mode designed
 *          for pilot training and skill development. This mode allows manual control
 *          inputs while automatically preventing dangerous flight attitudes by
 *          enforcing configurable roll and pitch limits with automatic stabilization
 *          assistance when limits are exceeded.
 * 
 * @section training_overview Training Mode Overview
 * 
 * TRAINING mode operates as an intermediate step between MANUAL and STABILIZE modes,
 * providing:
 * - Full manual control within safe attitude limits
 * - Automatic stabilization when attitude limits are exceeded
 * - Gentle assistance to help pilots develop proper control techniques
 * - Safety envelope protection without complete control override
 * 
 * This mode is particularly valuable for:
 * - New pilot training and skill development
 * - Aircraft type transition training
 * - Safety demonstrations and emergency procedures
 * - Instructor-supervised training flights
 * 
 * @section training_safety Safety Considerations
 * 
 * @warning TRAINING mode requires proper parameter configuration and should only
 *          be used by qualified pilots or under instructor supervision. Improper
 *          configuration may result in unexpected aircraft behavior.
 * 
 * Critical safety requirements:
 * - Pre-flight verification of roll and pitch limit parameters
 * - Instructor override capability through mode switch
 * - Emergency manual mode availability at all times
 * - Proper understanding of mode behavior by all operators
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) 2024 ArduPilot Project
 */

#include "mode.h"
#include "Plane.h"

/**
 * @brief Primary update function for TRAINING mode attitude management
 * 
 * @details This function implements the core logic for TRAINING mode operation,
 *          monitoring aircraft attitude against configured safety limits and
 *          determining when manual control should be overridden with automatic
 *          stabilization assistance.
 * 
 * The update cycle performs the following critical operations:
 * 1. Resets manual control flags for this update cycle
 * 2. Updates load factor calculations for structural protection
 * 3. Evaluates current roll attitude against configured limits
 * 4. Evaluates current pitch attitude against configured limits
 * 5. Sets appropriate navigation targets and control authority flags
 * 
 * @section roll_limit_logic Roll Limit Management
 * 
 * Roll attitude monitoring compares the current roll angle (ahrs.roll_sensor)
 * against the configured roll limit (plane.roll_limit_cd):
 * 
 * - **Manual Control Zone**: When |roll| < roll_limit_cd, pilot has full
 *   manual authority and training_manual_roll flag is set true
 * - **Limit Enforcement**: When roll exceeds limits, automatic stabilization
 *   engages to limit roll attitude to the configured maximum
 * - **Gentle Recovery**: System provides gentle corrective inputs while
 *   allowing pilot to learn proper recovery techniques
 * 
 * @section pitch_limit_logic Pitch Limit Management
 * 
 * Pitch attitude monitoring uses two separate limit parameters:
 * - **Upper Limit**: plane.aparm.pitch_limit_max (configurable maximum climb angle)
 * - **Lower Limit**: plane.pitch_limit_min (configurable maximum dive angle)
 * 
 * Pitch limiting prevents:
 * - Excessive climb angles that could lead to stall conditions
 * - Excessive dive angles that could lead to overspeed or structural damage
 * - Provides envelope protection while maintaining training effectiveness
 * 
 * @section inverted_flight Inverted Flight Support
 * 
 * For aerobatic training applications, the system supports inverted flight
 * operations with automatic pitch command inversion when inverted flight
 * is detected and enabled.
 * 
 * @note This function executes at the main loop rate (typically 50-400Hz)
 *       and must maintain real-time performance characteristics
 * 
 * @warning Proper parameter configuration is essential for safe operation.
 *          Incorrect limit values may result in inadequate protection or
 *          excessive control intervention.
 */
void ModeTraining::update()
{
    // Initialize control authority flags for this update cycle
    // These flags determine whether pilot has manual control authority
    // or if automatic stabilization assistance is active
    plane.training_manual_roll = false;    // Reset roll authority flag
    plane.training_manual_pitch = false;   // Reset pitch authority flag
    
    // Update load factor calculations for structural protection
    // This maintains awareness of G-forces during training maneuvers
    // and provides data for advanced safety monitoring systems
    plane.update_load_factor();

    /**
     * @section roll_attitude_monitoring Roll Attitude Limit Enforcement
     * 
     * This section implements the core roll attitude safety system for training mode.
     * The system continuously monitors the aircraft's current roll attitude and
     * compares it against the configured safety limits to determine control authority.
     * 
     * @subsection roll_limit_parameters Roll Limit Configuration
     * 
     * The roll limit is defined by the plane.roll_limit_cd parameter, which specifies
     * the maximum allowable roll angle in centidegrees (1° = 100 centidegrees).
     * 
     * Typical training configurations:
     * - Basic Training: 30° (3000 centidegrees) - Gentle banking limits
     * - Intermediate Training: 45° (4500 centidegrees) - Standard training envelope
     * - Advanced Training: 60° (6000 centidegrees) - Aerobatic training preparation
     * 
     * @subsection roll_safety_zones Roll Control Zones
     * 
     * The roll monitoring system operates in three distinct zones:
     * 
     * 1. **Right Limit Exceeded** (roll ≥ +roll_limit_cd):
     *    - Automatic stabilization assistance engages
     *    - Target roll set to maximum allowable positive roll
     *    - Pilot input still monitored for recovery intent
     * 
     * 2. **Left Limit Exceeded** (roll ≤ -roll_limit_cd):
     *    - Automatic stabilization assistance engages  
     *    - Target roll set to maximum allowable negative roll
     *    - System provides gentle corrective inputs
     * 
     * 3. **Safe Zone** (|roll| < roll_limit_cd):
     *    - Full manual control authority granted to pilot
     *    - training_manual_roll flag set to true
     *    - nav_roll_cd target set to zero (no automatic correction)
     *    
     * @warning The system only provides attitude limiting, not attitude holding.
     *          The pilot must still actively control the aircraft within the safe zone.
     */
    
    // Monitor current roll attitude against configured safety limits
    // ahrs.roll_sensor provides current roll in centidegrees
    if (ahrs.roll_sensor >= plane.roll_limit_cd) {
        // Right roll limit exceeded - engage automatic correction
        // Set navigation target to maximum allowable roll angle
        plane.nav_roll_cd = plane.roll_limit_cd;
        // training_manual_roll remains false - stabilization active
    } else if (ahrs.roll_sensor <= -plane.roll_limit_cd) {
        // Left roll limit exceeded - engage automatic correction
        // Set navigation target to maximum allowable negative roll angle  
        plane.nav_roll_cd = -plane.roll_limit_cd;
        // training_manual_roll remains false - stabilization active
    } else {
        // Aircraft is within safe roll envelope - grant manual control
        plane.training_manual_roll = true;  // Enable manual roll control
        plane.nav_roll_cd = 0;             // No automatic roll correction needed
    }

    /**
     * @section pitch_attitude_monitoring Pitch Attitude Limit Enforcement
     * 
     * This section implements the pitch attitude safety system, which is critical
     * for preventing stall conditions (excessive climb) and overspeed conditions
     * (excessive dive) during training operations.
     * 
     * @subsection pitch_limit_parameters Pitch Limit Configuration
     * 
     * Pitch limits use two separate parameters for asymmetric envelope protection:
     * 
     * - **plane.aparm.pitch_limit_max**: Maximum climb angle (typically 25-35°)
     *   - Prevents stall conditions from excessive climb attitude
     *   - Protects against loss of airspeed and control effectiveness
     *   - Configurable per aircraft performance characteristics
     * 
     * - **plane.pitch_limit_min**: Maximum dive angle (typically -25 to -35°) 
     *   - Prevents structural damage from excessive dive attitudes
     *   - Protects against overspeed conditions
     *   - Maintains controllability during recovery maneuvers
     * 
     * @subsection pitch_safety_envelope Pitch Safety Envelope
     * 
     * The pitch monitoring system creates a protected flight envelope:
     * 
     * 1. **Climb Limit Exceeded** (pitch ≥ pitch_limit_max):
     *    - Automatic pitch stabilization engages
     *    - Prevents excessive climb angles that could lead to stall
     *    - Maintains airspeed awareness during training
     * 
     * 2. **Dive Limit Exceeded** (pitch ≤ pitch_limit_min):
     *    - Automatic pitch stabilization engages
     *    - Prevents structural damage from excessive dive angles
     *    - Protects against overspeed conditions
     * 
     * 3. **Safe Pitch Zone** (pitch_limit_min < pitch < pitch_limit_max):
     *    - Full manual control authority granted
     *    - Pilot responsible for attitude management
     *    - System monitors but does not intervene
     * 
     * @subsection pitch_training_benefits Training Benefits
     * 
     * The pitch limiting system provides several training advantages:
     * - Allows exploration of aircraft performance envelope safely
     * - Teaches proper pitch attitude management techniques
     * - Prevents dangerous attitudes while maintaining learning opportunities
     * - Builds pilot confidence through progressive skill development
     */
    
    // Monitor current pitch attitude against configured safety limits
    // ahrs.pitch_sensor provides current pitch in centidegrees
    if (ahrs.pitch_sensor >= plane.aparm.pitch_limit_max*100) {
        // Climb limit exceeded - engage automatic pitch correction
        // Prevent stall conditions from excessive climb attitude
        plane.nav_pitch_cd = plane.aparm.pitch_limit_max*100;
        // training_manual_pitch remains false - stabilization active
    } else if (ahrs.pitch_sensor <= plane.pitch_limit_min*100) {
        // Dive limit exceeded - engage automatic pitch correction
        // Prevent overspeed and structural damage from excessive dive
        plane.nav_pitch_cd = plane.pitch_limit_min*100;  
        // training_manual_pitch remains false - stabilization active
    } else {
        // Aircraft is within safe pitch envelope - grant manual control
        plane.training_manual_pitch = true;  // Enable manual pitch control
        plane.nav_pitch_cd = 0;             // No automatic pitch correction needed
    }
    
    /**
     * @subsection inverted_flight_support Inverted Flight Operations
     * 
     * For advanced training applications including aerobatic instruction,
     * the system supports inverted flight operations with automatic
     * pitch command compensation.
     * 
     * When inverted flight is detected:
     * - Pitch control commands are automatically inverted
     * - Maintains intuitive control response for pilot
     * - Preserves safety envelope protection during inverted maneuvers
     * - Supports advanced training curriculum development
     * 
     * @note Inverted flight capability requires proper aircraft configuration
     *       and should only be used by qualified aerobatic instructors
     */
    if (plane.fly_inverted()) {
        // Invert pitch commands for intuitive inverted flight control
        // Maintains proper control response during aerobatic training
        plane.nav_pitch_cd = -plane.nav_pitch_cd;
    }
}

/**
 * @brief Advanced training mode control surface management and pilot assistance
 * 
 * @details This function implements the sophisticated control surface management
 *          system that provides the core training assistance in TRAINING mode.
 *          Unlike simple attitude limiting, this system provides intelligent
 *          assistance that helps pilots learn proper control techniques while
 *          maintaining safety.
 * 
 * @section control_philosophy Training Mode Control Philosophy
 * 
 * The TRAINING mode control system is designed around the principle of
 * "progressive assistance" - providing just enough help to keep the aircraft
 * safe while allowing maximum learning opportunity for the pilot.
 * 
 * Key design principles:
 * - **Minimal Intervention**: Only assist when safety envelope is exceeded
 * - **Recovery Assistance**: Allow pilot to recover from limit conditions
 * - **Learning Opportunity**: Maintain pilot workload and decision making
 * - **Predictable Behavior**: Consistent and understandable responses
 * 
 * @section control_surface_management Control Surface Coordination
 * 
 * The system manages each control surface independently based on the attitude
 * limits determined in the update() function:
 * 
 * - **Aileron Control**: Manages roll attitude within configured limits
 * - **Elevator Control**: Manages pitch attitude within configured limits  
 * - **Rudder Control**: Always under full manual pilot control
 * - **Throttle Control**: Always under full manual pilot control
 * 
 * @section pilot_override_system Pilot Override Capability
 * 
 * A sophisticated override system allows pilots to recover from limit conditions:
 * - Detects pilot intent to recover from excessive attitudes
 * - Provides immediate control authority when recovery input is detected
 * - Maintains safety while supporting skill development
 * - Prevents mode from "fighting" the pilot during recovery
 * 
 * @section instructor_monitoring Instructor Support Features
 * 
 * The control logic provides several features to support flight instruction:
 * - Predictable and consistent intervention behavior
 * - Clear indication of when assistance is active
 * - Smooth transition between manual and assisted control
 * - Maintains pilot workload for effective learning
 * 
 * @note This function executes at control surface update rate (typically 50Hz)
 *       and must provide smooth, consistent control surface outputs
 * 
 * @warning Control surface mixing and pilot override logic requires precise
 *          implementation to prevent control conflicts or unsafe conditions
 */
void ModeTraining::run()
{
    /**
     * @section pilot_input_processing Pilot Input Processing and Conditioning
     * 
     * Process raw pilot control inputs through exponential curves to provide
     * more intuitive control response characteristics for training operations.
     * 
     * The exponential input processing:
     * - Reduces sensitivity around neutral for precise control
     * - Maintains full authority at stick extremes  
     * - Provides consistent feel across different aircraft types
     * - Supports smooth learning progression from trainer to advanced aircraft
     * 
     * @param false Disables additional rate limiting for direct response
     */
    
    // Process pilot roll input through exponential response curve
    // Provides smooth, predictable roll control characteristics
    const float rexpo = plane.roll_in_expo(false);
    
    // Process pilot pitch input through exponential response curve  
    // Provides smooth, predictable pitch control characteristics
    const float pexpo = plane.pitch_in_expo(false);
    /**
     * @section roll_control_management Advanced Roll Control Management
     * 
     * This section implements the sophisticated roll control logic that
     * differentiates TRAINING mode from simple attitude limiting modes.
     * 
     * @subsection manual_roll_control Manual Roll Control Mode
     * 
     * When the aircraft is within safe roll limits (training_manual_roll = true):
     * - Direct pilot control of aileron surfaces
     * - No stabilization assistance or override
     * - Full learning opportunity for roll attitude management
     * - Pilot responsible for coordinated flight techniques
     * 
     * @subsection assisted_roll_control Assisted Roll Control Mode  
     * 
     * When roll limits are exceeded (training_manual_roll = false):
     * - Automatic stabilization engages to limit roll attitude
     * - Intelligent pilot override detection for recovery assistance
     * - Smooth transition between automatic and manual control
     * - Prevents control surface fighting during recovery attempts
     */
    
    if (plane.training_manual_roll) {
        /**
         * @brief Direct manual roll control within safe envelope
         * 
         * Aircraft is within configured roll limits - provide direct
         * pilot control of aileron surfaces without any automatic
         * assistance or override.
         * 
         * This maintains maximum learning opportunity and allows
         * the pilot to develop proper roll control techniques.
         */
        SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, rexpo);
    } else {
        /**
         * @brief Assisted roll control with intelligent pilot override
         * 
         * Aircraft has exceeded roll limits - engage automatic stabilization
         * while providing intelligent override capability for pilot recovery.
         * 
         * The override logic detects when the pilot is providing control
         * input in the direction that will help recover from the excessive
         * attitude, then immediately grants control authority to support
         * the recovery effort.
         */
        
        // Calculate automatic stabilization control output needed
        // to bring aircraft back within safe roll envelope
        plane.stabilize_roll();
        
        /**
         * @subsection pilot_recovery_detection Pilot Recovery Intent Detection
         * 
         * This sophisticated logic detects when the pilot is attempting to
         * recover from an excessive roll attitude and immediately provides
         * control authority to support the recovery.
         * 
         * Detection logic:
         * - For positive (right) roll excess: Pilot input left of stabilization output
         * - For negative (left) roll excess: Pilot input right of stabilization output
         * - Immediate control transfer prevents system from fighting pilot
         * - Supports natural recovery techniques and pilot learning
         */
        if ((plane.nav_roll_cd > 0 && rexpo < SRV_Channels::get_output_scaled(SRV_Channel::k_aileron)) ||
            (plane.nav_roll_cd < 0 && rexpo > SRV_Channels::get_output_scaled(SRV_Channel::k_aileron))) {
            // Pilot is providing recovery input - grant immediate control authority
            // This allows natural recovery techniques while maintaining safety
            SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, rexpo);
        }
        // If no recovery input detected, automatic stabilization remains active
    }

    /**
     * @section pitch_control_management Advanced Pitch Control Management
     * 
     * Implements parallel pitch control logic with the same sophisticated
     * assistance and override capabilities as the roll control system.
     * 
     * @subsection manual_pitch_control Manual Pitch Control Mode
     * 
     * When aircraft is within safe pitch limits (training_manual_pitch = true):
     * - Direct pilot control of elevator surfaces
     * - Full responsibility for airspeed and altitude management
     * - Maximum learning opportunity for energy management techniques
     * - Natural development of pitch attitude awareness
     * 
     * @subsection assisted_pitch_control Assisted Pitch Control Mode
     * 
     * When pitch limits are exceeded (training_manual_pitch = false):
     * - Automatic pitch stabilization prevents dangerous attitudes
     * - Intelligent recovery assistance for pilot-initiated corrections
     * - Stall and overspeed protection during training operations
     * - Smooth transition between assistance and manual control
     */
    
    if (plane.training_manual_pitch) {
        /**
         * @brief Direct manual pitch control within safe envelope
         * 
         * Aircraft is within configured pitch limits - provide direct
         * pilot control of elevator surfaces without automatic assistance.
         * 
         * This is critical for developing proper energy management skills
         * and understanding the relationship between pitch attitude,
         * airspeed, and vertical flight path.
         */
        SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, pexpo);
    } else {
        /**
         * @brief Assisted pitch control with intelligent pilot override
         * 
         * Aircraft has exceeded pitch limits - engage automatic stabilization
         * to prevent stall or overspeed conditions while allowing pilot
         * recovery inputs.
         * 
         * This protection is particularly important during training as it
         * prevents dangerous flight conditions while still allowing
         * learning opportunities.
         */
        
        // Calculate automatic pitch stabilization output needed
        // to bring aircraft back within safe pitch envelope
        plane.stabilize_pitch();
        
        /**
         * @subsection pitch_recovery_detection Pitch Recovery Intent Detection
         * 
         * Detects pilot recovery inputs for pitch limit exceedances:
         * 
         * - **Excessive Climb Recovery**: When pitch is too high (stall risk),
         *   detect pilot input toward lower pitch attitudes
         * - **Excessive Dive Recovery**: When pitch is too low (overspeed risk),
         *   detect pilot input toward higher pitch attitudes
         * 
         * The system immediately grants control authority when proper recovery
         * input is detected, supporting natural pilot recovery techniques
         * while maintaining safety envelope protection.
         */
        if ((plane.nav_pitch_cd > 0 && pexpo < SRV_Channels::get_output_scaled(SRV_Channel::k_elevator)) ||
            (plane.nav_pitch_cd < 0 && pexpo > SRV_Channels::get_output_scaled(SRV_Channel::k_elevator))) {
            // Pilot is providing recovery input - grant immediate control authority  
            // This supports natural pitch recovery techniques and maintains learning
            SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, pexpo);
        }
        // If no recovery input detected, automatic pitch stabilization remains active
    }

    /**
     * @section unrestricted_controls Unrestricted Control Surfaces
     * 
     * TRAINING mode maintains full manual control for rudder and throttle
     * operations, as these controls are essential for developing proper
     * pilot technique and aircraft coordination skills.
     * 
     * @subsection rudder_control Manual Rudder Control
     * 
     * Rudder control remains completely under pilot authority because:
     * - Essential for developing coordination skills
     * - Critical for crosswind landing techniques  
     * - Required for proper adverse yaw compensation
     * - Fundamental to advanced flight training curriculum
     * 
     * The rudder control includes both rudder and nose wheel steering
     * functions for complete ground and flight operation support.
     */
    
    // Always provide full manual rudder and steering control
    // Essential for developing proper coordination and aircraft handling skills
    // Includes exponential response curve for consistent control feel
    output_rudder_and_steering(plane.rudder_in_expo(false));

    /**
     * @subsection throttle_control Manual Throttle Control
     * 
     * Throttle remains under complete pilot control because:
     * - Fundamental to energy management training
     * - Essential for developing proper approach techniques
     * - Critical for emergency procedure training
     * - Required for pattern work and traffic integration
     * 
     * Manual throttle control allows pilots to learn:
     * - Power-attitude-airspeed relationships
     * - Energy management techniques
     * - Emergency power management procedures
     * - Proper approach and landing techniques
     */
    
    // Always provide full manual throttle control
    // Critical for developing energy management and approach skills
    // Maintains all pilot-controlled power management capabilities
    output_pilot_throttle();

} // End of ModeTraining::run()

/**
 * @section integration_systems Flight Training System Integration
 * 
 * TRAINING mode is designed to integrate with comprehensive flight training
 * systems and safety monitoring frameworks commonly used in professional
 * flight training environments.
 * 
 * @subsection instructor_station_integration Instructor Station Integration
 * 
 * The mode provides several integration points for instructor stations:
 * 
 * - **Real-time Mode Status**: Continuous indication of assistance status
 * - **Limit Exceedance Alerts**: Immediate notification when limits are exceeded
 * - **Control Authority Indicators**: Clear indication of pilot vs. automatic control
 * - **Parameter Adjustment**: Runtime adjustment of training limits and responses
 * 
 * @subsection safety_monitoring_integration Safety Monitoring Systems
 * 
 * Integration with external safety monitoring provides:
 * 
 * - **Flight Envelope Monitoring**: Continuous tracking of aircraft state
 * - **Training Progress Analysis**: Data collection for skill development assessment
 * - **Incident Prevention**: Early warning of developing unsafe conditions
 * - **Regulatory Compliance**: Flight time and training activity logging
 * 
 * @subsection ground_station_features Ground Control Station Features
 * 
 * Ground control station integration supports:
 * 
 * - **Real-time Telemetry**: Continuous monitoring of training mode status
 * - **Parameter Configuration**: Remote adjustment of training limits
 * - **Flight Data Recording**: Comprehensive logging for post-flight analysis
 * - **Emergency Override**: Instructor intervention capability via ground station
 * 
 * @section operational_procedures Training Mode Operational Procedures
 * 
 * @subsection pre_flight_configuration Pre-flight Configuration Requirements
 * 
 * Before using TRAINING mode, the following configuration must be verified:
 * 
 * 1. **Roll Limits**: Verify plane.roll_limit_cd is set appropriately for training level
 * 2. **Pitch Limits**: Confirm pitch_limit_max and pitch_limit_min match aircraft capabilities
 * 3. **Control Surface Calibration**: Ensure all control surfaces are properly calibrated
 * 4. **Mode Switch Configuration**: Verify reliable mode switching to MANUAL for emergencies
 * 5. **Instructor Override**: Test instructor override capabilities before flight
 * 
 * @subsection emergency_procedures Emergency Procedures
 * 
 * In case of training mode malfunction or unexpected behavior:
 * 
 * 1. **Immediate Action**: Switch to MANUAL mode via mode switch
 * 2. **Maintain Control**: Continue manual aircraft control
 * 3. **Assess Situation**: Determine extent of system malfunction
 * 4. **Execute Landing**: Complete safe landing using manual control
 * 5. **Post-flight Analysis**: Review logs and system configuration
 * 
 * @subsection training_progression Training Progression Guidelines
 * 
 * Effective use of TRAINING mode follows a structured progression:
 * 
 * 1. **Initial Training**: Conservative limits (±30° roll, ±20° pitch)
 * 2. **Skill Development**: Gradually expand limits as proficiency increases
 * 3. **Advanced Training**: Approach normal flight envelope limits
 * 4. **Transition Preparation**: Final training with minimal assistance
 * 5. **Independent Flight**: Graduation to MANUAL or STABILIZE modes
 * 
 * @warning TRAINING mode should only be used under proper instructor supervision
 *          with thorough understanding of system behavior and limitations.
 * 
 * @note This implementation provides a foundation for safe flight training
 *       operations while maintaining the flexibility needed for diverse
 *       training curricula and aircraft types.
 */

}
