/**
 * @file mode_manual.cpp
 * @brief ArduPlane MANUAL flight mode implementation
 * 
 * @details MANUAL mode provides direct pilot control with minimal autopilot assistance.
 *          This mode passes pilot inputs directly to control surfaces with exponential
 *          scaling applied, requiring significant pilot skill for safe operation.
 * 
 *          In MANUAL mode, the autopilot acts purely as a passthrough system,
 *          applying only exponential scaling to RC inputs before sending them
 *          to servos. No stabilization, attitude control, or automatic recovery
 *          systems are active.
 * 
 * ## Control Surface Mapping:
 * - **Aileron**: Direct RC roll input with exponential scaling
 * - **Elevator**: Direct RC pitch input with exponential scaling  
 * - **Rudder**: Direct RC yaw input with exponential scaling
 * - **Throttle**: Direct RC throttle input (limits only for quadplane idle governor)
 * 
 * ## Autopilot Systems Disabled:
 * - Attitude stabilization and rate damping
 * - Automatic trim and control surface mixing
 * - Stall prevention and envelope protection
 * - Automatic navigation and waypoint following
 * - Speed and altitude hold systems
 * - Automatic failsafe recovery (except RC failsafe)
 * 
 * ## Required Pilot Qualifications:
 * - Demonstrated proficiency in manual fixed-wing aircraft control
 * - Understanding of aircraft aerodynamics and flight envelope
 * - Experience with stall recognition and recovery procedures
 * - Familiarity with emergency landing procedures
 * - Current practice in similar aircraft configurations
 * 
 * ## Operational Safety Requirements:
 * - Visual line of sight (VLOS) operation recommended
 * - Suitable weather conditions within pilot skill level
 * - Adequate altitude for recovery from unusual attitudes
 * - Emergency landing areas identified and briefed
 * - Ground observers for safety monitoring when possible
 * 
 * ## Pre-Flight Safety Checklist:
 * - [ ] Pilot proficiency verified on similar aircraft
 * - [ ] RC transmitter range test completed successfully
 * - [ ] Control surface movement and direction verified
 * - [ ] Throttle response and cut-off tested
 * - [ ] Weather conditions assessed as suitable
 * - [ ] Emergency procedures briefed and practiced
 * 
 * @warning MANUAL mode requires experienced pilot skills. Vehicle stability and safety
 *          depend entirely on pilot control inputs. Use only after thorough training.
 * 
 * @warning No automatic stall prevention or recovery assistance is provided.
 *          Pilot must maintain safe airspeed and prevent dangerous attitudes.
 * 
 * @warning Control surface failures or linkage problems may not be detected
 *          automatically. Pilot must monitor aircraft response continuously.
 * 
 * @note MANUAL mode is intended for experienced pilots familiar with traditional
 *       radio-controlled aircraft operation. New pilots should use stabilized
 *       modes (STABILIZE, FBWA) until proficient in manual control.
 * 
 * Source: ArduPlane/mode_manual.cpp
 */

#include "mode.h"
#include "Plane.h"

/**
 * @brief Main control update function for MANUAL flight mode
 * 
 * @details This function implements the core MANUAL mode control logic, providing
 *          direct pilot control with minimal autopilot intervention. It processes
 *          RC inputs and applies them directly to control surfaces with exponential
 *          scaling for improved stick feel around center positions.
 * 
 * Control Authority Distribution:
 * - Roll: Direct pilot control via aileron surfaces with exponential scaling
 * - Pitch: Direct pilot control via elevator with exponential scaling  
 * - Yaw: Direct pilot control via rudder with exponential scaling
 * - Throttle: Direct pilot control with optional throttle limiting (quadplane)
 * 
 * @note This is called at main loop rate (typically 50-400Hz) for responsive control
 * @warning No attitude stabilization is provided - pilot must maintain aircraft control
 * @warning No automatic recovery from unusual attitudes or flight conditions
 * 
 * Safety Considerations:
 * - Pilot must be proficient in manual control of fixed-wing aircraft
 * - Vehicle can enter dangerous attitudes (stalls, spins, inverted flight)
 * - No automatic failsafe recovery - relies entirely on pilot skill
 * - Weather conditions must be within pilot's skill level
 * 
 * Source: ArduPlane/mode_manual.cpp:ModeManual::update()
 */
void ModeManual::update()
{
    // Apply exponential scaling to roll input for improved stick feel around center
    // Direct pilot control - no attitude stabilization or limit enforcement
    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, plane.roll_in_expo(false));
    
    // Apply exponential scaling to pitch input for smoother control response
    // Pilot responsible for preventing stalls and maintaining safe flight envelope
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, plane.pitch_in_expo(false));
    
    // Direct rudder control with exponential scaling for coordination
    // No automatic yaw damping or turn coordination assistance provided
    output_rudder_and_steering(plane.rudder_in_expo(false));

    // Direct throttle control - pilot manages engine power and airspeed
    // No automatic throttle limiting except for quadplane idle governor if enabled
    const float throttle = plane.get_throttle_input(true);
    SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, throttle);

    // Update navigation variables with current aircraft attitude for telemetry
    // These values reflect actual aircraft state, not commanded attitudes
    plane.nav_roll_cd = ahrs.roll_sensor;   // Current roll angle in centi-degrees
    plane.nav_pitch_cd = ahrs.pitch_sensor; // Current pitch angle in centi-degrees
}

/**
 * @brief Initialize MANUAL mode controllers and systems
 * 
 * @details This function is called when entering MANUAL mode and performs
 *          initialization tasks to ensure clean controller states. It resets
 *          all autopilot controllers since they are not used in MANUAL mode.
 * 
 * Controller Reset Actions:
 * - Attitude controllers: Reset to prevent integrator windup
 * - Navigation controllers: Reset waypoint and path following state
 * - Speed/height controllers: Reset TECS (Total Energy Control System)
 * - Steering controller: Reset ground steering integrators
 * 
 * @note This ensures no residual autopilot state affects manual control
 * @warning After entering MANUAL mode, all automatic flight assistance is disabled
 * 
 * Pilot Responsibility in MANUAL Mode:
 * - Complete aircraft control and navigation
 * - Airspeed management and stall prevention  
 * - Altitude control and terrain avoidance
 * - Weather condition assessment and response
 * - Emergency procedures and recovery techniques
 * 
 * Required Pilot Skills:
 * - Proficiency in manual fixed-wing aircraft control
 * - Understanding of aircraft flight envelope and limitations
 * - Ability to recognize and recover from unusual attitudes
 * - Knowledge of weather effects on aircraft performance
 * - Emergency landing procedures and techniques
 * 
 * Source: ArduPlane/mode_manual.cpp:ModeManual::run()
 */
void ModeManual::run()
{
    // Reset all autopilot controllers to clean state since they are not used
    // in MANUAL mode - this prevents integrator windup and state contamination
    reset_controllers();
}

/**
 * @brief Determine if throttle limiting should be applied in MANUAL mode
 * 
 * @details In standard MANUAL mode operation, throttle limits are NOT applied
 *          to provide complete pilot authority over engine power. However, for
 *          quadplane aircraft with idle governor enabled, throttle limits may
 *          be enforced to prevent motor damage during forward flight.
 * 
 * @return true if throttle min/max limits should be applied, false otherwise
 * 
 * Throttle Control Philosophy in MANUAL Mode:
 * - Standard Aircraft: No throttle limits - complete pilot control
 * - Quadplane with Idle Governor: Limits applied to protect VTOL motors
 * 
 * @note For most aircraft configurations, this returns false to maintain
 *       direct pilot control without autopilot intervention
 * 
 * @warning Disabling throttle limits means pilot is responsible for:
 *          - Preventing engine over-speed conditions
 *          - Managing throttle cut-off and idle settings
 *          - Engine protection during aerobatic maneuvers
 *          - Fuel management and consumption monitoring
 * 
 * Safety Considerations:
 * - Pilot must understand engine operating limits and procedures
 * - No automatic protection from engine damage due to pilot error
 * - Emergency throttle cut-off procedures must be practiced
 * - Throttle calibration and failsafe settings are critical
 * 
 * @see QuadPlane::OPTION::IDLE_GOV_MANUAL for quadplane configuration
 * 
 * Source: ArduPlane/mode_manual.cpp:ModeManual::use_throttle_limits()
 */
bool ModeManual::use_throttle_limits() const
{
#if HAL_QUADPLANE_ENABLED
    // For quadplane aircraft with idle governor option enabled,
    // apply throttle limits to protect VTOL motors during forward flight
    if (quadplane.available() && quadplane.option_is_set(QuadPlane::OPTION::IDLE_GOV_MANUAL)) {
        return true;
    }
#endif
    // Standard MANUAL mode: No throttle limits for complete pilot authority
    return false;
}
