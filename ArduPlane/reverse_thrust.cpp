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
 * @file reverse_thrust.cpp
 * @brief Reverse thrust support functions for fixed-wing aircraft
 * 
 * @details This module provides comprehensive reverse thrust functionality for ArduPilot
 *          fixed-wing aircraft, enabling controlled thrust reversal for enhanced landing
 *          performance, ground operations, and emergency situations. The implementation
 *          includes safety interlocks, flight mode restrictions, and integration with
 *          the landing system.
 * 
 * Key Features:
 * - Configurable reverse thrust availability per flight mode
 * - Safety interlocks preventing reverse thrust during critical phases
 * - Integration with landing assistance and ground operations
 * - Emergency reverse thrust capability for collision avoidance
 * - Throttle input processing with reverse thrust support
 * 
 * Safety-Critical Considerations:
 * - Reverse thrust is NEVER allowed during takeoff operations
 * - Requires proper ESC/motor configuration with negative throttle support
 * - Automatic disabling when reverse thrust hardware is not configured
 * - Flight mode specific restrictions ensure safe operation
 * 
 * @warning Reverse thrust implementation requires compatible hardware (ESCs supporting
 *          reverse rotation) and proper parameter configuration. Improper setup can
 *          result in loss of control or aircraft damage.
 * 
 * @note This implementation supports both traditional fixed-wing and VTOL aircraft
 *       configurations with appropriate mode-specific behavior.
 * 
 * Source: ArduPlane/reverse_thrust.cpp
 * Integration: Works with landing.cpp, mode_*.cpp, and servo output systems
 * Dependencies: Requires aparm.throttle_min < 0 for reverse thrust capability
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @since ArduPlane 4.0
 */

#include "Plane.h"

/**
 * @brief Check if a specific reverse thrust option is enabled via USE_REV_THRUST parameter
 * 
 * @details This function validates whether a particular reverse thrust mode is permitted
 *          based on the USE_REV_THRUST parameter bitmask configuration. The parameter
 *          allows fine-grained control over which flight modes and situations permit
 *          reverse thrust operation.
 * 
 * @param[in] use_reverse_thrust_option Specific reverse thrust option to check from
 *                                      UseReverseThrust enum (defines.h:128-145)
 * 
 * Available Options:
 * - AUTO_ALWAYS: Always allow in AUTO mode regardless of mission command
 * - AUTO_LAND_APPROACH: Allow during landing approach (MAV_CMD_NAV_LAND)
 * - AUTO_LOITER_TO_ALT: Allow during LOITER_TO_ALT mission items
 * - AUTO_LOITER_ALL: Allow during all loiter-type mission items
 * - AUTO_WAYPOINT: Allow during waypoint navigation
 * - AUTO_LANDING_PATTERN: Allow during complete landing sequence
 * - LOITER/RTL/CIRCLE/CRUISE/FBWA/FBWB: Mode-specific permissions
 * - GUIDED/ACRO/STABILIZE/THERMAL: Additional mode permissions
 * 
 * @return true if the specified reverse thrust option is enabled in parameters
 * @return false if the option is disabled or parameter not configured
 * 
 * @note This function performs a bitwise AND operation between the parameter value
 *       and the requested option flag to determine enablement status.
 * 
 * @warning Parameter changes take effect immediately and do not require reboot,
 *          but should be configured carefully to prevent unsafe flight conditions.
 * 
 * Source: ArduPlane/reverse_thrust.cpp:21-24
 * Used by: allow_reverse_thrust() for flight mode permission validation
 * Parameter: USE_REV_THRUST (g.use_reverse_thrust)
 */
bool Plane::reverse_thrust_enabled(UseReverseThrust use_reverse_thrust_option) const
{
    return (g.use_reverse_thrust.get() & int32_t(use_reverse_thrust_option)) != 0;
}

/**
 * @brief Determine if reverse thrust should be allowed in the current flight state
 * 
 * @details This function implements the core safety logic for reverse thrust authorization
 *          based on current flight mode, mission status, and aircraft configuration.
 *          It serves as the primary safety interlock preventing reverse thrust during
 *          inappropriate flight phases such as takeoff or when hardware is not configured.
 * 
 * Safety Decision Matrix:
 * 1. Hardware Check: Must have reverse thrust capability (aparm.throttle_min < 0)
 * 2. Flight Mode Validation: Each mode has specific reverse thrust permissions
 * 3. Mission Phase Checking: In AUTO mode, validates current mission command
 * 4. Takeoff Protection: NEVER allows reverse thrust during takeoff operations
 * 
 * Flight Mode Behavior:
 * - AUTO: Complex logic based on current mission command and configured options
 *   - TAKEOFF: Always FORBIDDEN for safety
 *   - LAND: Permitted if AUTO_LAND_APPROACH option enabled
 *   - LOITER variants: Based on AUTO_LOITER_* configuration
 *   - WAYPOINT: Controlled by AUTO_WAYPOINT option
 *   - Landing pattern: Uses AUTO_LANDING_PATTERN setting
 * - TAKEOFF mode: Explicitly forbidden (safety critical)
 * - Manual modes: Permitted based on individual mode enablement
 * - Default: MANUAL mode allows reverse thrust (pilot responsibility)
 * 
 * @return true if reverse thrust is permitted in current flight state
 * @return false if reverse thrust should be blocked for safety reasons
 * 
 * Critical Safety Features:
 * @warning NEVER permits reverse thrust during takeoff operations (lines 97-98, 44-47)
 * @warning Automatically disabled if reverse thrust hardware not configured
 * @warning Mission-specific restrictions prevent inappropriate use during navigation
 * 
 * @note This function is called by the throttle output system before applying
 *       any reverse thrust commands to ensure flight safety.
 * 
 * Integration Points:
 * - Called by: Throttle output processing and manual control systems
 * - Uses: have_reverse_thrust() for hardware capability check
 * - Uses: reverse_thrust_enabled() for parameter validation
 * - Accesses: Current flight mode via control_mode->mode_number()
 * - Accesses: Mission status via mission.get_current_nav_cmd() and mission.get_in_landing_sequence_flag()
 * 
 * Source: ArduPlane/reverse_thrust.cpp:29-119
 * Dependencies: Flight mode system, mission library, parameter system
 */
bool Plane::allow_reverse_thrust(void) const
{
    // SAFETY CHECK: Reverse thrust is not configured, so it should never be allowed
    // This prevents any reverse thrust operation when hardware doesn't support it
    // Checked via aparm.throttle_min < 0 requirement
    if (!have_reverse_thrust()) {
        return false;
    }

    // Initialize permission flag - defaults to false for safety-first approach
    // Each flight mode must explicitly enable reverse thrust based on configuration
    bool allow = false;

    switch (control_mode->mode_number()) {
    case Mode::Number::AUTO:
        {
        // Get current mission command for specific permission checking
        uint16_t nav_cmd = mission.get_current_nav_cmd().id;

        // CRITICAL SAFETY: Never allow reverse thrust during takeoff
        // This is an absolute prohibition regardless of parameter settings
        // Reverse thrust during takeoff could cause loss of control or ground strike
        if (nav_cmd == MAV_CMD_NAV_TAKEOFF) {
            return false;  // Immediate return for safety
        }

        // AUTO_ALWAYS: Unconditional permission in AUTO mode
        // Allows reverse thrust regardless of current mission command
        // Use with extreme caution - pilot must understand all implications
        allow |= reverse_thrust_enabled(UseReverseThrust::AUTO_ALWAYS);

        // LANDING APPROACH: Permit reverse thrust during landing sequence
        // Enhances landing performance through reverse thrust braking
        // Only active during MAV_CMD_NAV_LAND mission items
        // Particularly useful for short runway operations
        allow |= reverse_thrust_enabled(UseReverseThrust::AUTO_LAND_APPROACH) &&
                (nav_cmd == MAV_CMD_NAV_LAND);

        // LOITER_TO_ALT: Specific permission for altitude-based loitering
        // Allows reverse thrust when descending/climbing to target altitude
        // Useful for precise altitude control during loiter operations
        allow |= reverse_thrust_enabled(UseReverseThrust::AUTO_LOITER_TO_ALT) &&
                (nav_cmd == MAV_CMD_NAV_LOITER_TO_ALT);

        // ALL LOITER TYPES: Comprehensive loiter command support
        // Includes time-based, turn-based, altitude-based, and unlimited loiter
        // Enables reverse thrust for energy management during holding patterns
        allow |= reverse_thrust_enabled(UseReverseThrust::AUTO_LOITER_ALL) &&
                    (nav_cmd == MAV_CMD_NAV_LOITER_TIME ||      // Timed loiter
                     nav_cmd == MAV_CMD_NAV_LOITER_TO_ALT ||    // Altitude loiter
                     nav_cmd == MAV_CMD_NAV_LOITER_TURNS ||     // Turn-based loiter
                     nav_cmd == MAV_CMD_NAV_LOITER_UNLIM);      // Unlimited loiter

        // WAYPOINT NAVIGATION: Standard and spline waypoint support
        // Allows reverse thrust during point-to-point navigation
        // Can be used for speed control or emergency deceleration
        allow |= reverse_thrust_enabled(UseReverseThrust::AUTO_WAYPOINT) &&
                    (nav_cmd == MAV_CMD_NAV_WAYPOINT ||         // Standard waypoint
                     nav_cmd == MAV_CMD_NAV_SPLINE_WAYPOINT);   // Smooth spline waypoint

        // LANDING PATTERN: Complete landing sequence support
        // Permits reverse thrust throughout the entire landing approach
        // More comprehensive than AUTO_LAND_APPROACH - covers entire sequence
        // Includes approach patterns, go-around procedures, and final approach
        allow |= reverse_thrust_enabled(UseReverseThrust::AUTO_LANDING_PATTERN) &&
                mission.get_in_landing_sequence_flag();
        }
        break;

    // LOITER MODE: Manual loiter operations
    // Allows reverse thrust for energy management during manual loiter
    // Useful for maintaining position in strong winds or thermal activity
    case Mode::Number::LOITER:
        allow |= reverse_thrust_enabled(UseReverseThrust::LOITER);
        break;

    // RETURN TO LAUNCH: Autonomous return home
    // Permits reverse thrust during RTL sequence for landing assistance
    // Particularly valuable for emergency return scenarios
    case Mode::Number::RTL:
        allow |= reverse_thrust_enabled(UseReverseThrust::RTL);
        break;

    // CIRCLE MODE: Circular flight patterns
    // Enables reverse thrust for precise radius control
    // Useful for aerial photography or surveillance operations
    case Mode::Number::CIRCLE:
        allow |= reverse_thrust_enabled(UseReverseThrust::CIRCLE);
        break;

    // CRUISE MODE: Assisted manual flight
    // Allows reverse thrust while maintaining altitude and course
    // Provides speed control with navigation assistance
    case Mode::Number::CRUISE:
        allow |= reverse_thrust_enabled(UseReverseThrust::CRUISE);
        break;

    // FLY-BY-WIRE B: Altitude hold mode
    // Permits reverse thrust with altitude and speed stabilization
    // Good for training and gentle flight operations
    case Mode::Number::FLY_BY_WIRE_B:
        allow |= reverse_thrust_enabled(UseReverseThrust::FBWB);
        break;

    // COLLISION AVOIDANCE MODES: ADS-B avoidance and guided operations
    // Critical for emergency deceleration during avoidance maneuvers
    // Reverse thrust can be essential for collision prevention
    case Mode::Number::AVOID_ADSB:
    case Mode::Number::GUIDED:
        allow |= reverse_thrust_enabled(UseReverseThrust::GUIDED);
        break;

    // TAKEOFF MODE: CRITICAL SAFETY - ALWAYS FORBIDDEN
    // Reverse thrust during takeoff is extremely dangerous
    // Could cause loss of control, prop strike, or inadequate climb performance
    // This is a hard-coded safety prohibition regardless of parameters
    case Mode::Number::TAKEOFF:
        allow = false;  // Absolute prohibition for safety
        break;

    // FLY-BY-WIRE A: Basic stabilization
    // Allows reverse thrust with basic attitude stabilization
    // Pilot maintains direct throttle control with reverse capability
    case Mode::Number::FLY_BY_WIRE_A:
        allow |= reverse_thrust_enabled(UseReverseThrust::FBWA);
        break;

    // ACRO MODE: Aerobatic flight mode
    // Permits reverse thrust for advanced maneuvers
    // Requires experienced pilot - can be used for unique aerobatic sequences
    case Mode::Number::ACRO:
        allow |= reverse_thrust_enabled(UseReverseThrust::ACRO);
        break;

    // STABILIZE MODE: Basic attitude stabilization
    // Standard reverse thrust operation with stability assistance
    // Good balance of control authority and safety
    case Mode::Number::STABILIZE:
        allow |= reverse_thrust_enabled(UseReverseThrust::STABILIZE);
        break;

    // THERMAL MODE: Soaring and thermal climbing
    // Enables reverse thrust for energy management during soaring
    // Useful for speed control in variable lift conditions
    case Mode::Number::THERMAL:
        allow |= reverse_thrust_enabled(UseReverseThrust::THERMAL);
        break;

    // DEFAULT: MANUAL mode and other unspecified modes
    // Allows reverse thrust independent of parameter mask
    // Pilot has full responsibility for safe operation
    // Includes MANUAL mode where pilot has direct control authority
    default:
        allow = true;  // Full pilot authority in manual modes
        break;
    }

    return allow;
}

/**
 * @brief Check if aircraft is configured to support reverse thrust capability
 * 
 * @details This function determines whether the aircraft hardware and configuration
 *          supports reverse thrust operation by checking the minimum throttle parameter.
 *          It serves as the fundamental capability check for all reverse thrust
 *          functionality throughout the system.
 * 
 * Hardware Requirements:
 * - ESCs must support reverse rotation (bidirectional operation)
 * - Motors must be capable of reverse operation without damage
 * - Propellers should be suitable for reverse thrust (efficiency considerations)
 * - Power system must handle reverse current flow safely
 * 
 * Configuration Validation:
 * - Checks aparm.throttle_min parameter value
 * - Requires throttle_min < 0 for reverse thrust capability
 * - Typical values: -100 to 0 range (negative enables reverse)
 * - Zero or positive values disable reverse thrust entirely
 * 
 * @return true if reverse thrust is supported (aparm.throttle_min < 0)
 * @return false if reverse thrust is not configured or supported
 * 
 * Safety Implications:
 * @warning Setting throttle_min < 0 without proper hardware can cause:
 *          - ESC damage or malfunction
 *          - Motor overheating or failure
 *          - Propeller stress or breakage
 *          - Unpredictable aircraft behavior
 * 
 * @note This check is performed by allow_reverse_thrust() before any reverse
 *       thrust operation is permitted, providing hardware-level protection.
 * 
 * Integration:
 * - Called by: allow_reverse_thrust() as primary safety check
 * - Parameter: ARSPD_THROTTLE_MIN or THR_MIN (depending on configuration)
 * - Used throughout: All reverse thrust logic depends on this check
 * 
 * Typical Configuration:
 * - Standard aircraft: throttle_min = 0 (no reverse thrust)
 * - Reverse thrust enabled: throttle_min = -100 (full reverse capability)
 * - Limited reverse: throttle_min = -50 (50% reverse authority)
 * 
 * Source: ArduPlane/reverse_thrust.cpp:124-127
 * Dependencies: Parameter system (aparm.throttle_min)
 */
bool Plane::have_reverse_thrust(void) const
{
    return aparm.throttle_min < 0;
}

/**
 * @brief Get processed throttle input from radio channel with reverse thrust support
 * 
 * @details This function retrieves and processes throttle input from the RC transmitter,
 *          handling reverse thrust capability, deadzone processing, and RC failsafe
 *          conditions. It serves as the primary interface between pilot throttle
 *          commands and the flight control system.
 * 
 * Processing Pipeline:
 * 1. RC Input Validation: Checks for valid radio signal
 * 2. Deadzone Processing: Applies or removes deadzone based on parameter
 * 3. Reverse Throttle Option: Inverts signal if RC option enabled
 * 4. Output Scaling: Returns processed throttle value
 * 
 * @param[in] no_deadzone If true, bypasses throttle deadzone processing
 *                        If false, applies configured deadzone (default behavior)
 * 
 * Deadzone Behavior:
 * - Standard mode: Small region around stick center returns zero output
 * - No deadzone mode: Direct stick-to-output mapping for precision control
 * - Deadzone prevents unwanted throttle activation from stick centering errors
 * 
 * @return Processed throttle input value (typically -100 to +100 range)
 * @return 0.0 if RC input is invalid or lost (failsafe behavior)
 * 
 * Reverse Throttle Support:
 * - Checks reversed_throttle flag (set via RC options)
 * - When enabled, inverts the throttle input: forward becomes backward
 * - Allows for different transmitter configurations and pilot preferences
 * - Critical for proper reverse thrust operation with some TX setups
 * 
 * Failsafe Protection:
 * @warning Returns 0.0 when RC input is invalid or lost
 * @warning This provides safe failsafe behavior during communication loss
 * @warning Prevents runaway throttle conditions during RC failures
 * 
 * @note This function is called by flight modes requiring direct pilot throttle
 *       control, including manual modes and throttle passthrough situations.
 * 
 * Integration Points:
 * - Called by: Manual flight modes, throttle output processing
 * - Uses: channel_throttle RC channel object for input
 * - Uses: rc().has_valid_input() for signal validation  
 * - Uses: reversed_throttle flag for directional control
 * 
 * Typical Usage:
 * - Manual modes: Direct pilot throttle control
 * - FBW modes: Base input for assisted flight control
 * - Emergency situations: Raw pilot intention capture
 * 
 * Source: ArduPlane/reverse_thrust.cpp:132-149
 * Dependencies: RC channel system, RC failsafe detection
 */
float Plane::get_throttle_input(bool no_deadzone) const
{
    // FAILSAFE CHECK: Validate RC signal integrity
    // Critical safety measure - prevents uncontrolled throttle during signal loss
    // Returns zero throttle for safe failsafe behavior
    if (!rc().has_valid_input()) {
        return 0.0;  // Safe failsafe value
    }

    // Get raw throttle input based on deadzone preference
    float ret;
    if (no_deadzone) {
        // Precision mode: Direct stick-to-output mapping
        // Used when exact stick position is needed (e.g., manual mode, calibration)
        ret = channel_throttle->get_control_in_zero_dz();
    } else {
        // Standard mode: Apply configured deadzone
        // Prevents small stick movements from causing throttle changes
        // Improves controllability and reduces pilot workload
        ret = channel_throttle->get_control_in();
    }

    // REVERSE THROTTLE PROCESSING: Handle inverted throttle operation
    // RC option RC5_OPTION can be set to reverse throttle direction
    // Essential for compatibility with different transmitter configurations
    // Also critical for proper reverse thrust operation
    if (reversed_throttle) {
        ret = -ret;  // Invert throttle direction
    }

    return ret;  // Return processed throttle value
}

/**
 * @brief Get throttle input with mid-stick adjustment for cruise throttle trim
 * 
 * @details This function provides an enhanced throttle input processing method that
 *          adjusts the throttle curve so that mid-stick position corresponds to the
 *          configured cruise throttle setting. This improves pilot control feel
 *          and provides more intuitive throttle response around the normal cruise
 *          power setting.
 * 
 * Advanced Throttle Processing:
 * - Standard behavior: Mid-stick = 50% throttle
 * - Adjusted behavior: Mid-stick = TRIM_THROTTLE value
 * - Curve mapping: Non-linear stick-to-throttle relationship
 * - Better control authority around cruise settings
 * 
 * Activation Conditions:
 * 1. RC channel must be configured as RANGE type (not just PWM)
 * 2. CENTER_THROTTLE_TRIM flight option must be enabled
 * 3. If either condition false, falls back to standard get_throttle_input()
 * 
 * @param[in] no_deadzone If true, bypasses throttle deadzone processing
 *                        If false, applies configured deadzone
 * 
 * Throttle Curve Mathematics:
 * - Uses throttle_curve() function for smooth interpolation
 * - Input: Normalized stick position (-1.0 to +1.0)
 * - Output: Scaled throttle value with cruise trim adjustment
 * - Center detent maps to aparm.throttle_cruise value
 * 
 * @return Adjusted throttle input with cruise trim applied
 * @return Standard throttle input if adjustment conditions not met
 * @return 0.0 if RC input is invalid (failsafe protection)
 * 
 * Benefits for Reverse Thrust:
 * - Improved control feel when transitioning through zero throttle
 * - Better precision for small reverse thrust inputs
 * - More intuitive stick response around normal operating range
 * - Enhanced pilot confidence during landing with reverse thrust
 * 
 * Configuration Requirements:
 * @warning Requires RC channel type = RANGE in RC setup
 * @warning Requires FLIGHT_OPTIONS bit 10 (CENTER_THROTTLE_TRIM) enabled
 * @warning Incorrect setup may result in unexpected throttle behavior
 * 
 * @note This function maintains full reverse throttle capability while
 *       improving control feel around the normal operating range.
 * 
 * Integration:
 * - Used by: Advanced flight modes requiring precise throttle control
 * - Fallback: Automatically uses get_throttle_input() if not configured
 * - Parameters: Uses aparm.throttle_cruise for trim point
 * 
 * Flight Option Integration:
 * - FLIGHT_OPTIONS bit 10: CENTER_THROTTLE_TRIM
 * - Can be enabled/disabled via parameter without firmware changes
 * - Allows real-time switching between standard and adjusted curves
 * 
 * Source: ArduPlane/reverse_thrust.cpp:154-170
 * Dependencies: RC channel system, flight options, throttle curve function
 */
float Plane::get_adjusted_throttle_input(bool no_deadzone) const
{
    // FAILSAFE CHECK: Validate RC signal integrity (critical safety)
    // Same failsafe protection as standard throttle input
    if (!rc().has_valid_input()) {
        return 0.0;  // Safe failsafe behavior
    }

    // CONFIGURATION VALIDATION: Check if advanced throttle curve is enabled
    // Two conditions must be met for adjusted throttle processing:
    // 1. RC channel configured as RANGE type (not basic PWM)
    // 2. CENTER_THROTTLE_TRIM flight option enabled
    if ((plane.channel_throttle->get_type() != RC_Channel::ControlType::RANGE) ||
        (flight_option_enabled(FlightOptions::CENTER_THROTTLE_TRIM)) == 0) {
        // Fallback to standard throttle processing
        // Ensures backward compatibility with existing configurations
        return get_throttle_input(no_deadzone);
    }

    // ADVANCED THROTTLE CURVE PROCESSING:
    // Apply sophisticated throttle mapping with cruise trim adjustment
    // 
    // Parameters:
    // - aparm.throttle_cruise * 0.01: Target cruise throttle (0.0-1.0 range)
    // - 0: Minimum output value
    // - 0.5 + 0.5*norm_input(): Normalized stick position mapping
    //   - norm_input() returns -1.0 to +1.0 for full stick range
    //   - Conversion to 0.0 to 1.0 range for curve function
    //   - Mid-stick (0.0) becomes 0.5, mapping to cruise throttle
    float ret = channel_throttle->get_range() * 
                throttle_curve(aparm.throttle_cruise * 0.01, 0, 0.5 + 0.5*channel_throttle->norm_input());

    // REVERSE THROTTLE PROCESSING: Apply directional inversion if configured
    // Critical for proper reverse thrust operation with adjusted curves
    // Maintains full reverse capability while improving control feel
    if (reversed_throttle) {
        return -ret;  // Invert entire processed output
    }

    return ret;  // Return curve-adjusted throttle value
}
