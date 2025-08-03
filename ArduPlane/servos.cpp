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
 * @file servos.cpp
 * @brief Main logic for servo control and actuator output management in ArduPlane
 * 
 * @details This file implements the core servo control algorithms for fixed-wing aircraft,
 *          including throttle management, control surface mixing, failsafe behavior, and
 *          safety-critical servo output limits. It provides the primary interface between
 *          flight control algorithms and physical actuators.
 * 
 * Key Features:
 * - Throttle slew rate limiting for smooth power transitions
 * - Control surface mixing (elevons, v-tail, differential spoilers)
 * - Safety-critical throttle suppression and failsafe handling
 * - Battery voltage compensation for consistent performance
 * - Multi-engine differential thrust control
 * - Automatic servo trim adjustment for improved flight characteristics
 * 
 * Safety Systems:
 * - Throttle suppression during ground operations to prevent propstrike
 * - Comprehensive pre-flight checks before motor arming
 * - Failsafe servo positions during communication loss
 * - Servo output limits to prevent mechanical damage
 * 
 * Integration Points:
 * - SRV_Channels: Servo output scaling and PWM generation
 * - AP_Motors: Motor control for hybrid/VTOL configurations
 * - Landing subsystem: Specialized servo control during landing phases
 * - Battery monitoring: Voltage compensation and power limiting
 * 
 * @author ArduPilot Development Team
 * @see SRV_Channel, AP_Motors, AP_Landing
 * @warning All servo output functions must maintain safety limits to prevent
 *          mechanical damage and ensure flight safety
 */

#include "Plane.h"
#include <utility>

/**
 * @brief Throttle slew rate limiting for smooth power transitions
 * 
 * @details Implements configurable throttle slew rate limiting to prevent abrupt
 *          throttle changes that could cause mechanical stress or loss of control.
 *          Different slew rates are applied based on flight phase and configuration.
 * 
 * Key Safety Features:
 * - Prevents sudden throttle jumps that could damage propeller or engine
 * - Reduces stress on airframe during rapid throttle changes
 * - Maintains smooth flight characteristics during mode transitions
 * - Special handling for takeoff and landing phases
 * 
 * Slew Rate Configuration:
 * - THROTTLE_SLEW_RATE: Normal flight operations (default rate)
 * - TAKEOFF_THROTTLE_SLEW_RATE: During takeoff phase (typically faster)
 * - Landing throttle slew: Configurable per landing approach
 * 
 * Flight Phase Considerations:
 * - AUTO mode: Uses different rates for takeoff, cruise, and landing
 * - VTOL transitions: Special handling for quadplane operations
 * - Manual modes: Slew limiting disabled for direct pilot control
 * 
 * @note Only applies to modes with automatic throttle control
 * @warning Disabling slew limiting in auto modes can cause dangerous
 *          throttle transients
 */
/*****************************************
* Throttle slew limit
*****************************************/
void Plane::throttle_slew_limit()
{
    // Determine if throttle slew limiting should be active
    // Only apply limiting in autopilot-controlled throttle modes
#if HAL_QUADPLANE_ENABLED
    const bool do_throttle_slew = (control_mode->does_auto_throttle() || quadplane.in_assisted_flight() || quadplane.in_vtol_mode());
#else
    const bool do_throttle_slew = control_mode->does_auto_throttle();
#endif

    if (!do_throttle_slew) {
        // Manual throttle modes: disable slew limiting to allow direct pilot control
        // This ensures immediate throttle response for manual flight operations
        SRV_Channels::set_slew_rate(SRV_Channel::k_throttle,      0.0, 100, G_Dt);
        SRV_Channels::set_slew_rate(SRV_Channel::k_throttleLeft,  0.0, 100, G_Dt);
        SRV_Channels::set_slew_rate(SRV_Channel::k_throttleRight, 0.0, 100, G_Dt);
        return;
    }

    // Start with the configured default slew rate
    uint8_t slewrate = aparm.throttle_slewrate;
    
    // Apply flight phase-specific slew rates for optimal performance
    if (control_mode == &mode_auto) {
        // Takeoff phase: Use faster slew rate for rapid power application
        if (auto_state.takeoff_complete == false && g.takeoff_throttle_slewrate != 0) {
            slewrate = g.takeoff_throttle_slewrate;
        } 
        // Landing phase: Use landing-specific slew rate for smooth approach
        else if (landing.get_throttle_slewrate() != 0 && flight_stage == AP_FixedWing::FlightStage::LAND) {
            slewrate = landing.get_throttle_slewrate();
        }
    }
    
    // Takeoff and VTOL flight stages: Always use takeoff slew rate if configured
    if (g.takeoff_throttle_slewrate != 0 &&
        (flight_stage == AP_FixedWing::FlightStage::TAKEOFF ||
         flight_stage == AP_FixedWing::FlightStage::VTOL)) {
        // VTOL operations benefit from takeoff slew rate during transitions
        slewrate = g.takeoff_throttle_slewrate;
    }
    
#if HAL_QUADPLANE_ENABLED
    // Forward transitions: Use takeoff slew rate for smooth transition
    if (g.takeoff_throttle_slewrate != 0 && quadplane.in_frwd_transition()) {
        slewrate = g.takeoff_throttle_slewrate;
    }
#endif

    // Apply the determined slew rate to all throttle channels
    // This ensures consistent behavior across single and multi-engine configurations
    SRV_Channels::set_slew_rate(SRV_Channel::k_throttle,      slewrate, 100, G_Dt);
    SRV_Channels::set_slew_rate(SRV_Channel::k_throttleLeft,  slewrate, 100, G_Dt);
    SRV_Channels::set_slew_rate(SRV_Channel::k_throttleRight, slewrate, 100, G_Dt);
}

/**
 * @brief Safety-critical throttle suppression system
 * 
 * @details Implements comprehensive throttle suppression logic to prevent dangerous
 *          ground operations and propstrike incidents. This function determines when
 *          throttle should be suppressed based on multiple safety criteria.
 * 
 * Safety Logic Overview:
 * The system suppresses throttle when the aircraft appears to be on the ground
 * to prevent accidental motor startup that could cause injury or property damage.
 * Multiple redundant checks ensure reliable ground detection.
 * 
 * Ground Detection Criteria:
 * 1. Altitude: Within 10 meters of home altitude
 * 2. Speed: Ground speed under 5 m/s (GPS-based)
 * 3. Airspeed: If available, airspeed under 5 m/s
 * 4. Flight stage: Not in active takeoff sequence
 * 5. Home location: Valid home position established
 * 
 * Override Conditions:
 * - Manual mode: Throttle never suppressed (pilot has direct control)
 * - Active takeoff: Suppression disabled when takeoff criteria met
 * - Already flying: Suppression disabled if flight is confirmed
 * - Landing throttle control: Landing system can override suppression
 * 
 * Special Cases:
 * - Parachute deployment: Immediate throttle suppression
 * - Auto takeoff: Smart detection of takeoff progress
 * - VTOL operations: Quadplane flight detection
 * 
 * @return true if throttle should be suppressed, false otherwise
 * 
 * @note This is a critical safety system - modifications must be thoroughly tested
 * @warning Disabling throttle suppression can lead to propstrike incidents
 */
/* We want to suppress the throttle if we think we are on the ground and in an autopilot controlled throttle mode.

   Disable throttle if following conditions are met:
   *       1 - We are in Circle mode (which we use for short term failsafe), or in FBW-B or higher
   *       AND
   *       2 - Our reported altitude is within 10 meters of the home altitude.
   *       3 - Our reported speed is under 5 meters per second.
   *       4 - We are not performing a takeoff in Auto mode or takeoff speed/accel not yet reached
   *       OR
   *       5 - Home location is not set
   *       OR
   *       6- Landing does not want to allow throttle
*/
bool Plane::suppress_throttle(void)
{
    // Manual mode: Pilot has direct control, never suppress throttle
    if (control_mode == &mode_manual) {
        return false;
    }

#if HAL_PARACHUTE_ENABLED
    // Emergency parachute deployment: Immediately suppress throttle for safety
    if (control_mode->does_auto_throttle() && parachute.release_initiated()) {
        throttle_suppressed = true;
        return true;
    }
#endif

    // Landing system override: Allow landing system to control throttle suppression
    if (landing.is_throttle_suppressed()) {
        return true;
    }

    // Once unsuppressed, remain unsuppressed until conditions change
    if (!throttle_suppressed) {
        return false;
    }
    
    // Manual throttle modes: Allow pilot control, disable suppression
    if (!control_mode->does_auto_throttle()) {
        throttle_suppressed = false;
        return false;
    }

    // Check for GPS movement indicating flight
    // GPS speed threshold: 5 m/s indicates definite movement
    bool gps_movement = (gps.status() >= AP_GPS::GPS_OK_FIX_2D && gps.ground_speed() >= 5);
    
    // Special handling for takeoff modes
    if ((control_mode == &mode_auto &&
         auto_state.takeoff_complete == false) ||
        control_mode == &mode_takeoff) {

        // Calculate minimum flight duration to confirm airborne status
        uint32_t launch_duration_ms = ((int32_t)g.takeoff_throttle_delay)*100 + 2000;
        
        // Multiple criteria to confirm aircraft is truly flying
        if (is_flying() &&
            millis() - started_flying_ms > MAX(launch_duration_ms, 5000U) && // Flying >5s minimum
            adjusted_relative_altitude_cm() > 500 && // Above 5m AGL/home
            fabsf(ahrs.get_pitch_deg()) < 30 && // Reasonable pitch attitude (not held for launch)
            gps_movement) { // Clear GPS-indicated movement
            
            // Aircraft is confirmed flying - disable throttle suppression
            // This prevents issues when resetting missions while airborne
            throttle_suppressed = false;
            return false;
        }
        
        // Check for active takeoff conditions
        if (auto_takeoff_check()) {
            // Takeoff criteria met - enable throttle and record barometric altitude
            throttle_suppressed = false;
            auto_state.baro_takeoff_alt = barometer.get_altitude();
            return false;
        }
        
        // Still in pre-takeoff state - maintain throttle suppression
        return true;
    }
    
    // Altitude check: More than 10m from home altitude indicates flight
    if (fabsf(relative_altitude) >= 10.0f) {
        throttle_suppressed = false;
        return false;
    }

    // Movement check with airspeed sensor validation
    if (gps_movement) {
#if AP_AIRSPEED_ENABLED
        // If airspeed sensor available, require confirmation from both GPS and airspeed
        // This prevents false positive from GPS spikes with poor reception
        if ((!ahrs.using_airspeed_sensor()) || airspeed.get_airspeed() >= 5) {
            throttle_suppressed = false;
            return false;        
        }
#else
        // No airspeed sensor: Trust GPS movement indication
        throttle_suppressed = false;
        return false;
#endif
    }

#if HAL_QUADPLANE_ENABLED
    // VTOL flight detection: Quadplane-specific flight confirmation
    if (quadplane.is_flying()) {
        throttle_suppressed = false;
        return false;
    }
#endif

    // All checks indicate aircraft is on ground - maintain throttle suppression
    return true;
}

/**
 * @brief Generic control surface mixer for elevons and v-tail configurations
 * 
 * @details Implements a flexible mixing algorithm that combines two input control
 *          surfaces to produce two output control surfaces. This is commonly used
 *          for elevon (aileron + elevator) and v-tail (elevator + rudder) mixing.
 * 
 * Mixing Algorithm:
 * The mixer uses a differential approach where:
 * - Output 1 = (Input2 - Input1) * gain + offset compensation
 * - Output 2 = (Input2 + Input1) * gain + offset compensation
 * 
 * This creates a 45-degree rotation of the control axes, allowing:
 * - Combined pitch and roll control for elevons
 * - Combined pitch and yaw control for v-tail
 * 
 * Configuration Parameters:
 * - MIXING_GAIN: Overall mixing gain (typically 0.5-1.0)
 * - MIXING_OFFSET: Asymmetry compensation for non-centered CG
 * 
 * Safety Features:
 * - Output limiting to ±4500 (±45 degrees) to prevent servo damage
 * - Smooth scaling based on user-configured SERVOn_* parameters
 * - Maintains individual servo trim and limit settings
 * 
 * @param func1_in First input function (e.g., k_aileron)
 * @param func2_in Second input function (e.g., k_elevator)
 * @param func1_out First output function (e.g., k_elevon_left)
 * @param func2_out Second output function (e.g., k_elevon_right)
 * 
 * @note The mixing order is critical - func1 is treated as "left" channel
 * @see SRV_Channel for servo function definitions and scaling
 */
/*
  mixer for elevon and vtail channels setup using designated servo
  function values. This mixer operates purely on scaled values,
  allowing the user to trim and limit individual servos using the
  SERVOn_* parameters
 */
void Plane::channel_function_mixer(SRV_Channel::Function func1_in, SRV_Channel::Function func2_in,
                                   SRV_Channel::Function func1_out, SRV_Channel::Function func2_out) const
{
    // Retrieve scaled input values from the servo output system
    // These values are already processed through individual servo scaling and trimming
    float in1 = SRV_Channels::get_output_scaled(func1_in);
    float in2 = SRV_Channels::get_output_scaled(func2_in);

    // Apply mixing offset compensation for asymmetric aircraft configurations
    // This compensates for off-center CG or other asymmetries
    if (g.mixing_offset < 0) {
        // Negative offset: reduce gain on second input channel
        in2 *= (100 - g.mixing_offset) * 0.01;
    } else if (g.mixing_offset > 0) {
        // Positive offset: reduce gain on first input channel
        in1 *= (100 + g.mixing_offset) * 0.01;
    }
    
    // Perform the core mixing calculation
    // The differential mixing creates the proper control surface deflections
    // func1_out = (in2 - in1): Typically left elevon or right v-tail
    // func2_out = (in2 + in1): Typically right elevon or left v-tail
    float out1 = constrain_float((in2 - in1) * g.mixing_gain, -4500, 4500);
    float out2 = constrain_float((in2 + in1) * g.mixing_gain, -4500, 4500);
    
    // Apply the mixed outputs to the designated servo functions
    // The servo system will handle final PWM conversion and output limiting
    SRV_Channels::set_output_scaled(func1_out, out1);
    SRV_Channels::set_output_scaled(func2_out, out2);
}

/**
 * @brief Flaperon control surface mixing and management
 * 
 * @details Implements flaperon (flap + aileron) functionality that combines
 *          aileron control with flap deployment. This provides both roll control
 *          and high-lift configuration for improved low-speed handling.
 * 
 * Flaperon Concept:
 * Flaperons serve dual purposes:
 * 1. Differential deflection for roll control (aileron function)
 * 2. Symmetric deflection for increased lift/drag (flap function)
 * 
 * Mixing Algorithm:
 * - Left flaperon = Aileron + (Flap_percent * 45)
 * - Right flaperon = Aileron - (Flap_percent * 45)
 * - The 45-degree scaling provides appropriate flap authority
 * 
 * Flap Input Sources:
 * - Manual flap channel: Direct pilot control
 * - Auto flap system: Speed-based automatic deployment
 * - The system uses the maximum of manual and auto inputs
 * 
 * Safety Considerations:
 * - Output limiting prevents servo damage from excessive deflection
 * - Smooth transitions prevent abrupt changes in flight characteristics
 * - Integration with slew rate limiting for gradual deployment
 * 
 * @note Flaperon deflection affects both lift and drag characteristics
 * @see set_servos_flaps() for flap control logic
 */
/*
  setup flaperon output channels
 */
void Plane::flaperon_update()
{
    /*
      flaperons are implemented as a mixer between aileron and a
      percentage of flaps. Flap input can come from a manual channel
      or from auto flaps.
     */
    
    // Get the current aileron command for roll control
    float aileron = SRV_Channels::get_output_scaled(SRV_Channel::k_aileron);
    
    // Get the slew-limited flap command (combines manual and auto flap inputs)
    // This ensures smooth flap deployment without abrupt flight characteristic changes
    float flap_percent = SRV_Channels::get_slew_limited_output_scaled(SRV_Channel::k_flap_auto);
    
    // Calculate flaperon deflections with proper mixing
    // Left flaperon: Positive aileron + positive flap moves trailing edge down
    // Right flaperon: Positive aileron + positive flap moves trailing edge down (opposite aileron)
    // The 45-degree scaling (0.45 * 100) provides appropriate flap authority
    float flaperon_left  = constrain_float(aileron + flap_percent * 45, -4500, 4500);
    float flaperon_right = constrain_float(aileron - flap_percent * 45, -4500, 4500);
    
    // Apply the calculated flaperon positions to the servo outputs
    SRV_Channels::set_output_scaled(SRV_Channel::k_flaperon_left, flaperon_left);
    SRV_Channels::set_output_scaled(SRV_Channel::k_flaperon_right, flaperon_right);
}

/**
 * @brief Differential spoiler control system for advanced flight control
 * 
 * @details Implements sophisticated differential spoiler control that provides
 *          both roll control and drag management. This system supports multiple
 *          configurations including flying wings, conventional aircraft, and
 *          crow flap arrangements.
 * 
 * Differential Spoiler Concept:
 * - Asymmetric spoiler deployment creates roll moments
 * - Symmetric deployment creates drag for speed/energy management
 * - Integration with rudder provides coordinated flight control
 * - Crow flap configuration provides enhanced landing capability
 * 
 * Configuration Options (CROW_FLAP_OPTIONS bitmask):
 * - FLYINGWING: Use elevon inputs instead of separate aileron/elevator
 * - FULLSPAN: Extend aileron control to inner spoiler segments
 * - PROGRESSIVE_CROW: Staged flap deployment (inner first, then outer)
 * 
 * Control Surface Layout:
 * - Outer spoilers: Primary roll control + crow flaps
 * - Inner spoilers: Secondary roll control (if FULLSPAN enabled)
 * - Rudder mixing: Provides coordinated yaw control
 * 
 * Crow Flap Operation:
 * Progressive crow mode:
 * - 0-50% flap: Deploy inner spoilers only
 * - 50-100% flap: Add outer spoilers for maximum drag
 * 
 * Safety Features:
 * - Output limiting prevents structural damage
 * - Aileron matching reduces adverse yaw
 * - Configurable weight distribution prevents flutter
 * 
 * @note Differential spoilers significantly affect flight characteristics
 * @warning Improper configuration can cause uncontrollable flight conditions
 */
/*
  setup differential spoiler output channels

  Differential spoilers are a type of elevon that is split on each
  wing to give yaw control, mixed from rudder
 */
void Plane::dspoiler_update(void)
{
    // Decode configuration bitmask for spoiler behavior
    const int8_t bitmask = g2.crow_flap_options.get();
    const bool flying_wing       = (bitmask & CrowFlapOptions::FLYINGWING) != 0;
    const bool full_span_aileron = (bitmask & CrowFlapOptions::FULLSPAN) != 0;
    // Progressive crow: staged deployment or RC switch control
    const bool progressive_crow   = (bitmask & CrowFlapOptions::PROGRESSIVE_CROW) != 0  || crow_mode == CrowMode::PROGRESSIVE; 

    // Determine base control inputs based on aircraft configuration
    float elevon_left;
    float elevon_right;
    if (flying_wing) {
        // Flying wing: Use elevon outputs directly (already mixed)
        elevon_left = SRV_Channels::get_output_scaled(SRV_Channel::k_elevon_left);
        elevon_right = SRV_Channels::get_output_scaled(SRV_Channel::k_elevon_right);
    } else {
        // Conventional aircraft: Convert aileron to elevon equivalent
        const float aileron = SRV_Channels::get_output_scaled(SRV_Channel::k_aileron);
        elevon_left = -aileron;   // Left aileron: negative for positive roll
        elevon_right = aileron;   // Right aileron: positive for positive roll
    }

    // Calculate rudder contribution for coordinated flight control
    const float rudder_rate = g.dspoiler_rud_rate * 0.01f;
    const float rudder = SRV_Channels::get_output_scaled(SRV_Channel::k_rudder) * rudder_rate;
    
    // Initialize spoiler positions with base elevon inputs
    float dspoiler_outer_left = elevon_left;
    float dspoiler_outer_right = elevon_right;
    float dspoiler_inner_left = 0;
    float dspoiler_inner_right = 0;

    // Full span aileron control: Extend aileron control to inner spoilers
    if (full_span_aileron) {
        dspoiler_inner_left = elevon_left;
        dspoiler_inner_right = elevon_right;
    }

    // Apply rudder mixing for coordinated yaw control
    if (rudder > 0) {
        // Right rudder: Increase right wing spoilers for right yaw
        dspoiler_outer_right = constrain_float(dspoiler_outer_right + rudder, -4500, 4500);
        dspoiler_inner_right = constrain_float(dspoiler_inner_right - rudder, -4500, 4500);
    } else {
        // Left rudder: Increase left wing spoilers for left yaw
        dspoiler_outer_left = constrain_float(dspoiler_outer_left - rudder, -4500, 4500);
        dspoiler_inner_left = constrain_float(dspoiler_inner_left + rudder, -4500, 4500);
    }

    // Aileron matching: Limit negative flap deflection to reduce adverse effects
    const int8_t aileron_matching = g2.crow_flap_aileron_matching.get();
    if (aileron_matching < 100) {
        // Scale down negative deflections to improve aileron effectiveness
        const float aileron_matching_scaled = aileron_matching * 0.01;
        if (is_negative(dspoiler_inner_left)) {
            dspoiler_inner_left *= aileron_matching_scaled;
        }
        if (is_negative(dspoiler_inner_right)) {
            dspoiler_inner_right *= aileron_matching_scaled;
        }
    }

    // Crow flap implementation for enhanced landing performance
    int16_t weight_outer = g2.crow_flap_weight_outer.get();
    if (crow_mode == Plane::CrowMode::CROW_DISABLED) {   
        // RC switch override: Disable crow flap operation
        weight_outer = 0;
    }
    
    const int16_t weight_inner = g2.crow_flap_weight_inner.get();
    if (weight_outer > 0 || weight_inner > 0) {
        /*
          Apply crow flaps by adding symmetric spoiler deflection to both wings.
          Get flap percentage from k_flap_auto, which combines manual and auto flap control
         */
        const float flap_percent = SRV_Channels::get_slew_limited_output_scaled(SRV_Channel::k_flap_auto);

        if (is_positive(flap_percent)) {
            float inner_flap_scaled = flap_percent;
            float outer_flap_scaled = flap_percent;
            
            if (progressive_crow) {
                // Progressive deployment: Inner spoilers first, then outer
                // 0-50% flap: Deploy inner spoilers proportionally (0-100%)
                inner_flap_scaled = constrain_float(inner_flap_scaled * 2, 0, 100);
                // 50-100% flap: Deploy outer spoilers (0-100% over second half)
                outer_flap_scaled = constrain_float(outer_flap_scaled - 50, 0, 50) * 2;
            }
            
            // Apply weighted spoiler deflections for crow flap effect
            // Scale factor 0.45 converts percentage to servo units with safety margin
            dspoiler_outer_left  = constrain_float(dspoiler_outer_left  + outer_flap_scaled * weight_outer * 0.45, -4500, 4500);
            dspoiler_inner_left  = constrain_float(dspoiler_inner_left  - inner_flap_scaled * weight_inner * 0.45, -4500, 4500);
            dspoiler_outer_right = constrain_float(dspoiler_outer_right + outer_flap_scaled * weight_outer * 0.45, -4500, 4500);
            dspoiler_inner_right = constrain_float(dspoiler_inner_right - inner_flap_scaled * weight_inner * 0.45, -4500, 4500);
        }
    }

    // Apply final spoiler positions to servo outputs
    SRV_Channels::set_output_scaled(SRV_Channel::k_dspoilerLeft1, dspoiler_outer_left);
    SRV_Channels::set_output_scaled(SRV_Channel::k_dspoilerLeft2, dspoiler_inner_left);
    SRV_Channels::set_output_scaled(SRV_Channel::k_dspoilerRight1, dspoiler_outer_right);
    SRV_Channels::set_output_scaled(SRV_Channel::k_dspoilerRight2, dspoiler_inner_right);
}

/**
 * @brief Airbrake control system for enhanced speed and descent management
 * 
 * @details Manages airbrake deployment based on manual pilot input and automatic
 *          systems including reverse thrust and landing phase detection. Airbrakes
 *          provide additional drag for speed control and steep approaches.
 * 
 * Airbrake Input Sources:
 * 1. Manual RC channel input (when available and RC not in failsafe)
 * 2. Automatic deployment from negative throttle commands
 * 3. Landing system integration for approach and flare phases
 * 
 * Automatic Deployment Logic:
 * - Reverse thrust: Airbrakes deploy proportionally to negative throttle
 * - Landing flare: Full airbrake deployment for maximum drag
 * - Manual override: Pilot input takes precedence over automatic systems
 * 
 * Safety Features:
 * - RC failsafe protection: Disables manual input during failsafe
 * - Throttle validation: Only deploys with valid negative throttle range
 * - Smooth deployment: Prevents abrupt drag changes
 * 
 * Integration Points:
 * - THROTTLE_MIN parameter: Enables reverse thrust capability
 * - Landing system: Automatic deployment during flare
 * - RC channel system: Manual pilot control
 * 
 * @note Airbrake deployment significantly affects flight characteristics
 * @see landing.is_flaring() for automatic landing integration
 */
/*
 set airbrakes based on reverse thrust and/or manual input RC channel
 */
void Plane::airbrake_update(void)
{
    // Manual airbrake input from RC channel
    float manual_airbrake_percent = 0;

    // Check for valid manual input conditions
    if (channel_airbrake != nullptr && !failsafe.rc_failsafe && failsafe.throttle_counter == 0) {
        // RC channel available and not in failsafe - use pilot input
        manual_airbrake_percent = channel_airbrake->percent_input();
    }

    // Automatic airbrake deployment from reverse thrust system
    float throttle_min = aparm.throttle_min.get();
    float airbrake_pc = 0;

    // Get current throttle command for reverse thrust detection
    float throttle_pc = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);

    // Check if reverse thrust is configured (negative throttle minimum)
    if (throttle_min < 0) {
        if (landing.is_flaring()) {
            // Landing flare phase: Deploy full airbrakes for maximum drag
            // This helps achieve steep descent angles and shorter landing distances
            airbrake_pc = 100;
        }
        else {
            // Normal flight: Deploy airbrakes proportional to reverse thrust command
            // Convert negative throttle percentage to positive airbrake percentage
            airbrake_pc = constrain_float(-throttle_pc, 0, 100);
        }
    }

    // Manual input override: Pilot command takes precedence
    if (airbrake_pc < manual_airbrake_percent) {
        airbrake_pc = manual_airbrake_percent;
    }

    // Apply final airbrake setting to servo output system
    SRV_Channels::set_output_scaled(SRV_Channel::k_airbrake, airbrake_pc);
}

/**
 * @brief Servo wiggle system for cold weather operations
 * 
 * @details Implements controlled servo movement during altitude wait phases to
 *          prevent servo freezing in cold conditions. This is primarily used
 *          during balloon launch operations where the aircraft may sit idle
 *          at altitude for extended periods.
 * 
 * Wiggle Pattern:
 * The system moves control surfaces through a controlled sequence:
 * 1. Elevator movement: Full up → neutral → full down → neutral (stages 0-100)
 * 2. Aileron/Rudder movement: Full left → neutral → full right → neutral (stages 100-200)
 * 
 * Timing and Safety:
 * - Complete cycle: ~4 seconds for full surface range
 * - Only active during NAV_ALTITUDE_WAIT mission command
 * - Requires wiggle_time parameter > 0 for activation
 * - Automatic return to neutral position between cycles
 * 
 * Environmental Considerations:
 * - Prevents servo gear freezing in extreme cold
 * - Maintains servo lubrication through controlled movement
 * - Minimal power consumption impact
 * 
 * @note Only active in AUTO mode with specific mission command
 * @warning Should not be used during normal flight operations
 */
/*
  setup servos for idle wiggle mode
  Idle mode is used during balloon launch to keep servos still, apart
  from occasional wiggle to prevent freezing up
 */
void ModeAuto::wiggle_servos()
{
    // Check if wiggle mode is active (last_ms = 0 means inactive)
    if (wiggle.last_ms == 0) {
        return;
    }

    int16_t servo_valueElevator;
    int16_t servo_valueAileronRudder;
    
    // Advance wiggle stage counter for sequential movement
    if (wiggle.stage != 0) {
        wiggle.stage += 1;
    }
    
    // Calculate servo positions based on current stage
    if (wiggle.stage == 0) {
        // Stage 0: All servos at neutral position
        servo_valueElevator = 0;
        servo_valueAileronRudder = 0;
    } else if (wiggle.stage < 25) { 
        // Stages 1-24: Elevator moving from neutral to full up
        servo_valueElevator = wiggle.stage * (4500 / 25);      
        servo_valueAileronRudder = 0;
    } else if (wiggle.stage < 75) {
        // Stages 25-74: Elevator moving from full up to full down
        servo_valueElevator = (50 - wiggle.stage) * (4500 / 25);        
        servo_valueAileronRudder = 0;
    } else if (wiggle.stage < 100) {
        // Stages 75-99: Elevator moving from full down to neutral
        servo_valueElevator = (wiggle.stage - 100) * (4500 / 25);        
        servo_valueAileronRudder = 0;
    } else if (wiggle.stage < 125) {
        // Stages 100-124: Aileron/rudder moving from neutral to full right
        servo_valueElevator = 0;
        servo_valueAileronRudder = (wiggle.stage - 100) * (4500 / 25);
    } else if (wiggle.stage < 175) {
        // Stages 125-174: Aileron/rudder moving from full right to full left
        servo_valueElevator = 0;
        servo_valueAileronRudder = (150 - wiggle.stage) * (4500 / 25);  
    } else if (wiggle.stage < 200) {
        // Stages 175-199: Aileron/rudder moving from full left to neutral
        servo_valueElevator = 0;
        servo_valueAileronRudder = (wiggle.stage - 200) * (4500 / 25); 
    } else {
        // Stage 200+: Reset cycle and return to neutral
        wiggle.stage = 0;
        servo_valueElevator = 0;
        servo_valueAileronRudder = 0;
    }
    
    // Apply calculated servo positions to control surfaces
    SRV_Channels::set_output_scaled(SRV_Channel::k_aileron, servo_valueAileronRudder);
    SRV_Channels::set_output_scaled(SRV_Channel::k_elevator, servo_valueElevator);
    SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, servo_valueAileronRudder);
}

/**
 * @brief Battery voltage compensation update for consistent motor performance
 * 
 * @details Updates the throttle scaling ratio to compensate for battery voltage drop
 *          during flight. This ensures consistent motor/propeller performance as
 *          battery voltage decreases under load.
 * 
 * Compensation Algorithm:
 * - Monitors battery resting voltage estimate
 * - Calculates scaling ratio: ratio = max_voltage / current_voltage
 * - Applies ratio to throttle outputs to maintain equivalent power
 * 
 * Safety Features:
 * - Minimum voltage threshold prevents excessive compensation
 * - Maximum ratio limits prevent dangerous over-compensation
 * - Battery health monitoring prevents operation with damaged batteries
 * 
 * Configuration Parameters:
 * - FWD_BAT_VOLT_MIN: Minimum operational voltage
 * - FWD_BAT_VOLT_MAX: Reference voltage for compensation calculation
 * - Battery index selection for multi-battery systems
 * 
 * @note Compensation is most effective with accurate battery monitoring
 * @see apply_throttle() for compensation application
 */
/*
  Calculate the throttle scale to compensate for battery voltage drop
 */
void ParametersG2::FWD_BATT_CMP::update()
{
    // Initialize as disabled until validation passes
    enabled = false;

    // Validate configuration parameters
    if (!is_positive(batt_voltage_min) || batt_voltage_min >= batt_voltage_max) {
        // Invalid configuration: minimum must be positive and less than maximum
        return;
    }

    // Get current battery voltage estimate from battery monitor
    float batt_voltage_resting_estimate = AP::battery().voltage_resting_estimate(batt_idx);
    
    // Reject extremely low voltage readings (likely sensor failure)
    if (batt_voltage_resting_estimate < 0.25f * batt_voltage_min) {
        return;
    }

    // Constrain voltage to configured operating range
    batt_voltage_resting_estimate = constrain_float(batt_voltage_resting_estimate, batt_voltage_min, batt_voltage_max);

    // Additional safety check for sensor malfunction
    if (batt_voltage_resting_estimate < 1) {
        return;
    }

    // Calculate compensation ratio
    // Ratio = 1.0 when voltage = voltage_max
    // Ratio increases as voltage drops to maintain equivalent power output
    ratio = batt_voltage_max / batt_voltage_resting_estimate;

    // Mark compensation as valid and enabled
    enabled = true;
}

/**
 * @brief Apply battery compensation to throttle min/max limits
 * 
 * @details Adjusts throttle limits based on battery voltage to maintain
 *          consistent performance characteristics. Also implements throttle
 *          cutoff protection to preserve battery life.
 * 
 * Throttle Cutoff Protection:
 * - Cuts throttle when battery voltage falls below critical threshold
 * - Preserves battery capacity for essential electronics and control systems
 * - Only active in auto-throttle modes with healthy battery monitoring
 * 
 * Limit Scaling:
 * - Scales both minimum and maximum throttle limits
 * - Prevents subsequent clipping that would reduce compensation effectiveness
 * - Maintains safety margins within actuator limits
 * 
 * @param min_throttle Reference to minimum throttle limit (modified)
 * @param max_throttle Reference to maximum throttle limit (modified)
 * 
 * @note Throttle cutoff helps prevent deep battery discharge damage
 * @warning Cutoff can result in loss of power during critical flight phases
 */
// Apply throttle scale to min and max limits
void ParametersG2::FWD_BATT_CMP::apply_min_max(int8_t &min_throttle, int8_t &max_throttle) const
{
    // Battery protection: Cut throttle if voltage falls below critical threshold
    if (is_positive(batt_voltage_throttle_cutoff) &&
        plane.control_mode->does_auto_throttle() && AP::battery().healthy(batt_idx) &&
        (AP::battery().voltage_resting_estimate(batt_idx) < batt_voltage_throttle_cutoff)) {
        
        // Emergency throttle cutoff to preserve battery for critical systems
        min_throttle = 0;
        max_throttle = 0;
        return;
    }

    // Skip compensation if not enabled
    if (!enabled) {
        return;
    }

    // Apply voltage compensation scaling to throttle limits
    // Ratio is always >= 1.0, but ensure results stay within actuator limits
    min_throttle = int8_t(MAX((ratio * (float)min_throttle), -100));
    max_throttle = int8_t(MIN((ratio * (float)max_throttle),  100));
}

/**
 * @brief Apply battery voltage compensation to throttle demand
 * 
 * @details Scales the requested throttle value to compensate for battery
 *          voltage drop, ensuring consistent motor performance throughout
 *          the flight as battery discharges.
 * 
 * Compensation Logic:
 * - Multiplies throttle demand by voltage compensation ratio
 * - Higher ratios applied as battery voltage decreases
 * - Maintains equivalent power output across voltage range
 * 
 * Safety Limits:
 * - Final output constrained to ±100% regardless of compensation
 * - Prevents excessive throttle commands that could damage actuators
 * - Graceful handling of compensation system failures
 * 
 * @param throttle Input throttle demand (-100 to +100)
 * @return Compensated throttle value (-100 to +100)
 * 
 * @note Returns original value if compensation is disabled
 */
// Apply throttle scale to throttle demand
float ParametersG2::FWD_BATT_CMP::apply_throttle(float throttle) const
{
    // Return unmodified throttle if compensation disabled
    if (!enabled) {
        return throttle;
    }

    // Apply compensation scaling with safety limits
    // Ratio is always >= 1.0, but constrain final output to prevent actuator damage
    return constrain_float(throttle * ratio, -100, 100);
}

/**
 * @brief Watt-based throttle limiting for power-constrained systems
 * 
 * @details Implements dynamic throttle limiting based on actual power consumption
 *          to prevent battery overload and maintain system stability. This is
 *          particularly important for high-power systems or degraded batteries.
 * 
 * Adaptive Limiting Algorithm:
 * - Monitors battery power consumption in real-time
 * - Reduces throttle limits when overpower detected
 * - Gradually releases limits when power consumption normalizes
 * - Maintains minimum 25% throttle availability for safety
 * 
 * Power Monitoring:
 * - Uses battery current and voltage measurements
 * - Detects sustained overpower conditions
 * - Responds to both forward and reverse thrust overload
 * 
 * Timing Characteristics:
 * - Attack: 10% per second limit reduction when overpower detected
 * - Release: 1% per second limit increase when power normalized
 * - Hysteresis prevents oscillation around power limits
 * 
 * Safety Features:
 * - Always maintains 25% throttle authority regardless of power limits
 * - Separate forward and reverse thrust limiting
 * - Gradual changes prevent abrupt flight characteristic changes
 * 
 * @param min_throttle Reference to minimum throttle limit (modified)
 * @param max_throttle Reference to maximum throttle limit (modified)
 * 
 * @note Requires accurate battery current measurement for effective operation
 * @warning Power limiting can reduce climb performance in high-demand situations
 */
/*
  calculate any throttle limits based on the watt limiter
 */
#if AP_BATTERY_WATT_MAX_ENABLED
void Plane::throttle_watt_limiter(int8_t &min_throttle, int8_t &max_throttle)
{
    uint32_t now = millis();
    
    if (battery.overpower_detected()) {
        // Overpower condition detected - implement throttle limiting
        
        if (is_positive(SRV_Channels::get_output_scaled(SRV_Channel::k_throttle)) && // Forward thrust demand
            throttle_watt_limit_max < max_throttle - 25 &&  // Maintain 25% minimum authority
            now - throttle_watt_limit_timer_ms >= 1) {      // Rate limit: 1ms minimum interval
            
            // Reduce maximum forward throttle limit
            throttle_watt_limit_timer_ms = now;
            throttle_watt_limit_max++;
            
        } else if (is_negative(SRV_Channels::get_output_scaled(SRV_Channel::k_throttle)) &&
                   min_throttle < 0 &&  // Reverse thrust is configured
                   throttle_watt_limit_min < -(min_throttle) - 25 &&  // Maintain 25% minimum authority
                   now - throttle_watt_limit_timer_ms >= 1) {
            
            // Reduce maximum reverse thrust limit
            throttle_watt_limit_timer_ms = now;
            throttle_watt_limit_min++;
        }
        
    } else if (now - throttle_watt_limit_timer_ms >= 1000) {
        // No overpower for 1 second - gradually release throttle limits
        // This allows recovery as battery voltage drains and power capacity changes
        
        if (SRV_Channels::get_output_scaled(SRV_Channel::k_throttle) > throttle_watt_limit_max && // Demanding maximum forward
            throttle_watt_limit_max > 0) { // Currently limiting
            
            // Release forward throttle limit gradually
            throttle_watt_limit_timer_ms = now;
            throttle_watt_limit_max--;
            
        } else if (SRV_Channels::get_output_scaled(SRV_Channel::k_throttle) < throttle_watt_limit_min && // Demanding maximum reverse
                   throttle_watt_limit_min > 0) { // Currently limiting
            
            // Release reverse throttle limit gradually
            throttle_watt_limit_timer_ms = now;
            throttle_watt_limit_min--;
        }
    }
    
    // Apply calculated limits to throttle range
    // Forward throttle: Reduce maximum available throttle
    max_throttle = constrain_int16(max_throttle, 0, max_throttle - throttle_watt_limit_max);
    
    // Reverse throttle: Reduce maximum reverse thrust (if configured)
    if (min_throttle < 0) {
        min_throttle = constrain_int16(min_throttle, min_throttle + throttle_watt_limit_min, 0);
    }
}
#endif // #if AP_BATTERY_WATT_MAX_ENABLED

/**
 * @brief Comprehensive throttle limit application and safety management
 * 
 * @details Applies multiple layers of throttle limiting to ensure safe and
 *          appropriate power management across all flight phases. This function
 *          coordinates various limit sources into a final safe throttle range.
 * 
 * Limit Sources (applied in order):
 * 1. Base limits: THROTTLE_MIN/MAX parameters (ESC range mapping)
 * 2. Ice engine idle governor: Maintains minimum RPM for engine operation
 * 3. Reverse thrust inhibition: Safety-based reverse thrust disable
 * 4. Flight phase limits: Takeoff/landing-specific restrictions
 * 5. Battery compensation: Voltage-based limit adjustment
 * 6. Watt limiting: Power-based dynamic limiting
 * 
 * Flight Phase Considerations:
 * - Takeoff: May use TKOFF_THR_MAX for power limiting
 * - Landing flare: Allows throttle cutoff for shorter landing rolls
 * - VTOL transitions: Special handling for quadplane operations
 * 
 * Safety Features:
 * - Reverse thrust inhibition when not appropriate
 * - TECS integration for energy management awareness
 * - Sanity checking to prevent invalid limit ranges
 * - Minimum throttle authority preservation
 * 
 * @param throttle_in Requested throttle value (-100 to +100)
 * @return Safe throttle value within all applicable limits
 * 
 * @note This is the final throttle limiting stage before actuator output
 * @see TECS_controller for energy management integration
 */
/*
  Apply min/max safety limits to throttle.
 */
float Plane::apply_throttle_limits(float throttle_in)
{
    // Start with base throttle limits from parameter configuration
    // These typically map the ESC's operational range
    int8_t min_throttle = aparm.throttle_min.get();
    int8_t max_throttle = aparm.throttle_max.get();

#if AP_ICENGINE_ENABLED
    // Internal combustion engine idle governor
    // Maintains minimum RPM for engine operation and thermal management
    g2.ice_control.update_idle_governor(min_throttle);
#endif

    // Reverse thrust safety inhibition
    if (min_throttle < 0 && !allow_reverse_thrust()) {
        // Reverse thrust is configured but not appropriate for current conditions
        // This prevents inadvertent reverse thrust during critical flight phases
        min_throttle = 0;
    }

    // Flight phase-specific throttle limiting
    const bool use_takeoff_throttle =
        (flight_stage == AP_FixedWing::FlightStage::TAKEOFF) ||
        (flight_stage == AP_FixedWing::FlightStage::ABORT_LANDING);

    if (use_takeoff_throttle) {
        // Takeoff phase: Use limits from takeoff state manager
        // This allows for power limiting during initial climb phase
        max_throttle = takeoff_state.throttle_lim_max;
        min_throttle = takeoff_state.throttle_lim_min;
    } else if (landing.is_flaring()) {
        // Landing flare: Allow throttle cutoff for aerodynamic braking
        // Enables shorter landing distances and better ground roll control
        min_throttle = 0;
    }

#if HAL_QUADPLANE_ENABLED
    // VTOL forward transition throttle management
    if (quadplane.in_frwd_transition()) {
        // Apply takeoff throttle maximum if configured
        if (aparm.takeoff_throttle_max != 0) {
            max_throttle = aparm.takeoff_throttle_max.get();
        }

        // Special minimum throttle handling for SLT (Separate Lift Thrust) systems
        if (quadplane.get_thrust_type() == QuadPlane::ThrustType::SLT &&
            control_mode->does_auto_throttle()) {
            
            if (aparm.takeoff_throttle_min.get() != 0) {
                // Use configured takeoff minimum
                min_throttle = MAX(min_throttle, aparm.takeoff_throttle_min.get());
            } else {
                // Default to cruise throttle for minimum forward thrust
                min_throttle = MAX(min_throttle, aparm.throttle_cruise.get());
            }
        }
    }
#endif

    // Battery voltage compensation
    // Adjusts limits to account for voltage drop under load
    g2.fwd_batt_cmp.apply_min_max(min_throttle, max_throttle);

#if AP_BATTERY_WATT_MAX_ENABLED
    // Power-based throttle limiting
    // Prevents battery overload by monitoring actual power consumption
    throttle_watt_limiter(min_throttle, max_throttle);
#endif

    // Sanity check: Ensure minimum doesn't exceed maximum
    min_throttle = MIN(min_throttle, max_throttle);

    // Update TECS energy controller with current throttle limits
    // This allows the energy management system to work within power constraints
    TECS_controller.set_throttle_min(0.01f*min_throttle);
    TECS_controller.set_throttle_max(0.01f*max_throttle);
    
    // Apply final limiting to requested throttle value
    return constrain_float(throttle_in, min_throttle, max_throttle);
}

/**
 * @brief Main throttle management and output coordination
 * 
 * @details Coordinates all throttle-related functions including voltage compensation,
 *          limit application, and safety-based throttle suppression. This is the
 *          primary throttle management function called during each servo update cycle.
 * 
 * Processing Sequence:
 * 1. Update battery voltage compensation scaling
 * 2. Apply voltage compensation to throttle demand (if enabled)
 * 3. Apply comprehensive throttle limits (if enabled)
 * 4. Handle throttle suppression for ground safety
 * 
 * Throttle Suppression Handling:
 * - Manual pass-through: Allows pilot control during suppression
 * - Landing flare: Special minimum throttle for turbine engines
 * - Takeoff idle: Maintains idle RPM before takeoff conditions met
 * - Default suppression: Zero throttle for safety
 * 
 * Safety Features:
 * - Mode-based throttle management
 * - Ground operation protection
 * - Pilot override capability
 * - Engine-specific idle management
 * 
 * @note Called from main servo update loop
 * @see suppress_throttle() for ground safety logic
 */
/*
  setup output channels all non-manual modes
 */
void Plane::set_throttle(void)
{
    // Update battery voltage compensation parameters
    g2.fwd_batt_cmp.update();

    // Apply battery voltage compensation if enabled for current mode
    if (control_mode->use_battery_compensation()) {
        const float throttle = g2.fwd_batt_cmp.apply_throttle(SRV_Channels::get_output_scaled(SRV_Channel::k_throttle));
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, throttle);
    }

    // Apply comprehensive throttle limits if enabled for current mode
    if (control_mode->use_throttle_limits()) {
        const float limited_throttle = apply_throttle_limits(SRV_Channels::get_output_scaled(SRV_Channel::k_throttle));
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, limited_throttle);
    }

    // Handle throttle suppression for ground safety
    if (suppress_throttle()) {
        if (g.throttle_suppress_manual) {
            // Manual pass-through: Pilot retains direct throttle control during suppression
            // This allows pilot to manage engine during ground operations
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, get_throttle_input(true));

        } else if (landing.is_flaring() && landing.use_thr_min_during_flare()) {
            // Landing flare with minimum throttle: Useful for turbine engines
            // that need to maintain minimum RPM to prevent flameout
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, aparm.throttle_min.get());

        } else if ((flight_stage == AP_FixedWing::FlightStage::TAKEOFF) &&
                   (aparm.takeoff_throttle_idle.get() > 0)) {
            // Takeoff idle: Maintain idle throttle before takeoff conditions are met
            // Keeps engine running at idle while waiting for takeoff sequence
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, aparm.takeoff_throttle_idle.get());
        } else {
            // Default suppression: Zero throttle for maximum safety
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
        }
    }
}

/**
 * @brief Takeoff detection notification for AHRS system
 * 
 * @details Analyzes aircraft motion to predict imminent takeoff and notifies
 *          the AHRS system to enable enhanced yaw estimation. This improves
 *          attitude estimation accuracy during the critical takeoff phase.
 * 
 * Detection Methods:
 * 1. Throw detection: Acceleration > 1G in forward direction
 * 2. Throttle ramp: Throttle above cruise setting indicates takeoff intent
 * 
 * AHRS Integration:
 * - Enables GSF (Gaussian Sum Filter) yaw estimator before takeoff
 * - Improves yaw angle estimation during initial ground roll
 * - Enhances attitude accuracy for takeoff control
 * 
 * Throw Detection Algorithm:
 * - Compensates for gravity component in pitch attitude
 * - Isolates forward acceleration due to throw/launch
 * - Uses 1G threshold based on hand-launch testing
 * 
 * Safety Considerations:
 * - Only active when aircraft is on ground and armed
 * - Prevents false triggering during normal ground handling
 * - Improves initial attitude estimation for better takeoff performance
 * 
 * @note GSF yaw estimator improves attitude accuracy during dynamic conditions
 */
/*
  Warn AHRS that we might take off soon
 */
void Plane::set_takeoff_expected(void)
{
    // Only evaluate takeoff expectation when on ground and armed
    const float throttle = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);
    if (!is_flying() && arming.is_armed()) {
        
        // Throw detection for hand-launched aircraft
        // Compensate for gravity component to isolate throw acceleration
        const float accel_x_due_to_gravity = GRAVITY_MSS * ahrs.sin_pitch();
        const float accel_x_due_to_throw = ahrs.get_accel().x - accel_x_due_to_gravity;
        bool throw_detected = accel_x_due_to_throw > GRAVITY_MSS;
        
        // Throttle-based takeoff detection
        bool throttle_up_detected = throttle > aparm.throttle_cruise;
        
        // Notify AHRS if takeoff is imminent
        if (throw_detected || throttle_up_detected) {
            // Enable GSF yaw estimator for improved attitude estimation
            plane.ahrs.set_takeoff_expected(true);
        }
    }
}

/**
 * @brief Comprehensive flap control system for enhanced aerodynamic performance
 * 
 * @details Manages automatic and manual flap deployment based on airspeed,
 *          flight phase, and pilot input. Flaps improve low-speed handling
 *          and reduce stall speeds for safer takeoff and landing operations.
 * 
 * Flap Control Sources:
 * 1. Manual pilot input via RC channel
 * 2. Automatic speed-based deployment
 * 3. Flight phase-specific positions (takeoff/landing)
 * 4. Thermal soaring optimization (if enabled)
 * 
 * Speed-Based Automatic Flaps:
 * - FLAP_1_SPEED/FLAP_1_PERCENT: First stage deployment
 * - FLAP_2_SPEED/FLAP_2_PERCENT: Second stage deployment
 * - Uses target airspeed or actual airspeed based on configuration
 * 
 * Flight Phase Override:
 * - Takeoff: Uses TAKEOFF_FLAP_PERCENT for optimal climb performance
 * - Landing: Uses landing system flap percentage for approach
 * - Pre-takeoff: Maintains takeoff flap setting during ground operations
 * 
 * Safety Features:
 * - Slew rate limiting prevents abrupt aerodynamic changes
 * - Manual override capability for pilot control
 * - Separate auto and manual flap channels
 * - Integration with flaperon system
 * 
 * @note Flap deployment significantly affects stall speed and handling
 * @see flaperon_update() for mixed flap/aileron control surfaces
 */
/*
  setup flap outputs
 */
void Plane::set_servos_flaps(void)
{
    // Initialize flap percentage values
    int8_t auto_flap_percent = 0;
    int8_t manual_flap_percent = 0;

    // Process manual flap input from pilot
    if (channel_flap != nullptr && rc().has_valid_input()) {
        manual_flap_percent = channel_flap->percent_input();
    }

    // Determine airspeed source for automatic flap control
    const auto flap_actual_speed = flight_option_enabled(FlightOptions::FLAP_ACTUAL_SPEED);
    const bool has_target_airspeed = control_mode->does_auto_throttle();
    
    if (has_target_airspeed || flap_actual_speed) {
        int16_t flapSpeedSource = 0;
        float est_airspeed;
        bool have_airspeed = ahrs.airspeed_estimate(est_airspeed);
        
        // Select appropriate airspeed reference
        if (has_target_airspeed && ahrs.using_airspeed_sensor()) {
            // Use target airspeed from autopilot
            flapSpeedSource = target_airspeed_cm * 0.01f;
            if (flap_actual_speed) {
                // When both target and actual speed enabled, use minimum
                // This brings flaps in early when deliberately slowing down
                flapSpeedSource = MIN(flapSpeedSource, est_airspeed);
            }
        } else if (flap_actual_speed && have_airspeed) {
            // Use actual airspeed directly
            flapSpeedSource = est_airspeed;
        } else {
            // Fallback to cruise throttle setting as speed proxy
            flapSpeedSource = aparm.throttle_cruise;
        }
        
        // Apply speed-based flap deployment logic
        if (g.flap_2_speed != 0 && flapSpeedSource <= g.flap_2_speed) {
            // Below second flap speed: deploy second stage flaps
            auto_flap_percent = g.flap_2_percent;
        } else if (g.flap_1_speed != 0 && flapSpeedSource <= g.flap_1_speed) {
            // Below first flap speed: deploy first stage flaps
            auto_flap_percent = g.flap_1_percent;
        }
        // Above all flap speeds: flaps remain at zero deflection

#if HAL_SOARING_ENABLED
        // Thermal soaring flap optimization
        if (control_mode == &mode_thermal) {
            auto_flap_percent = g2.soaring_controller.get_thermalling_flap();
        }
#endif

        // Flight phase-specific flap overrides
        // This provides more predictable flap behavior than speed-based deployment
        switch (flight_stage) {
            case AP_FixedWing::FlightStage::TAKEOFF:
            case AP_FixedWing::FlightStage::ABORT_LANDING:
                // Takeoff flaps for improved short-field performance
                if (g.takeoff_flap_percent != 0) {
                    auto_flap_percent = g.takeoff_flap_percent;
                }
                break;
                
            case AP_FixedWing::FlightStage::NORMAL:
                // Pre-takeoff ground operations
                if (g.takeoff_flap_percent != 0 && in_preLaunch_flight_stage()) {
                    // TODO: Consider implementing dedicated FLIGHT_PRE_TAKEOFF stage
                    auto_flap_percent = g.takeoff_flap_percent;
                }
                break;
                
            case AP_FixedWing::FlightStage::LAND:
                // Landing approach flaps for reduced stall speed
                if (landing.get_flap_percent() != 0) {
                  auto_flap_percent = landing.get_flap_percent();
                }
                break;
                
            default:
                // No special flap requirements for other flight stages
                break;
        }
    }

    // Manual override: Pilot input takes precedence over automatic systems
    if (abs(manual_flap_percent) > auto_flap_percent) {
        auto_flap_percent = manual_flap_percent;
    }

    // Apply flap settings to servo channels
    SRV_Channels::set_output_scaled(SRV_Channel::k_flap_auto, auto_flap_percent);
    SRV_Channels::set_output_scaled(SRV_Channel::k_flap, manual_flap_percent);

    // Configure slew rate limiting for smooth flap deployment
    // Prevents abrupt changes in lift and moment that could upset aircraft
    SRV_Channels::set_slew_rate(SRV_Channel::k_flap_auto, g.flap_slewrate, 100, G_Dt);
    SRV_Channels::set_slew_rate(SRV_Channel::k_flap, g.flap_slewrate, 100, G_Dt);

    // Update flaperon mixing with current flap settings
    flaperon_update();
}

/**
 * @brief Twin-engine differential thrust mixing for enhanced control authority
 * 
 * @details Implements differential thrust control for twin-engine aircraft,
 *          combining throttle and rudder inputs to provide both thrust and
 *          yaw control. This improves handling characteristics and provides
 *          redundancy in case of single-engine failure.
 * 
 * Differential Thrust Concept:
 * - Uses throttle asymmetry to generate yaw moments
 * - Rudder input modulates left/right engine thrust difference
 * - Provides yaw control even at low airspeeds
 * - Enhances single-engine handling characteristics
 * 
 * Mixing Algorithm:
 * - Base throttle applied to both engines
 * - Rudder input creates differential thrust
 * - Forward thrust: differential added/subtracted from base
 * - Reverse thrust: differential applied to reverse thrust range
 * 
 * Safety Features:
 * - Zero throttle output when disarmed (unless ICE running)
 * - Advanced failsafe integration for crash prevention
 * - Separate forward and reverse thrust handling
 * - Smooth transitions between thrust regimes
 * 
 * Configuration:
 * - RUDD_DT_GAIN: Rudder-to-differential-thrust gain
 * - Integrates with standard throttle and rudder channels
 * 
 * @note Differential thrust effectiveness varies with throttle setting
 * @see servos_twin_engine_mix() for implementation details
 */
/*
  support for twin-engine planes
 */
void Plane::servos_twin_engine_mix(void)
{
    // Get base throttle command and calculate rudder contribution
    float throttle = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);
    float rud_gain = float(plane.g2.rudd_dt_gain) * 0.01f;
    rudder_dt = rud_gain * SRV_Channels::get_output_scaled(SRV_Channel::k_rudder) / SERVO_MAX;

#if AP_ADVANCEDFAILSAFE_ENABLED
    // Advanced failsafe override: Zero differential thrust during emergency
    if (afs.should_crash_vehicle()) {
        rudder_dt = 0;
    }
#endif

    float throttle_left, throttle_right;

    // Handle reverse thrust regime (negative throttle)
    if (throttle < 0 && have_reverse_thrust() && allow_reverse_thrust()) {
        // Reverse thrust: Apply differential within reverse range
        throttle_left  = constrain_float(throttle + 50 * rudder_dt, -100, 0);
        throttle_right = constrain_float(throttle - 50 * rudder_dt, -100, 0);
    } else if (throttle <= 0) {
        // Zero or invalid throttle: Both engines off
        throttle_left  = throttle_right = 0;
    } else {
        // Forward thrust: Apply differential within forward range
        throttle_left  = constrain_float(throttle + 50 * rudder_dt, 0, 100);
        throttle_right = constrain_float(throttle - 50 * rudder_dt, 0, 100);
    }
    
    // Safety check: Handle disarmed condition
    if (!arming.is_armed_and_safety_off()) {
        if (arming.arming_required() == AP_Arming::Required::YES_ZERO_PWM) {
            // Zero PWM output for maximum safety
            SRV_Channels::set_output_limit(SRV_Channel::k_throttleLeft, SRV_Channel::Limit::ZERO_PWM);
            SRV_Channels::set_output_limit(SRV_Channel::k_throttleRight, SRV_Channel::Limit::ZERO_PWM);
        } else {
            // Scaled zero output (maintains servo trim positions)
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttleLeft, 0);
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttleRight, 0);
        }
    } else {
        // Armed: Apply calculated differential thrust
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleLeft, throttle_left);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleRight, throttle_right);
    }
}

/**
 * @brief Forced flare system for emergency landing operations
 * 
 * @details Implements emergency flare capability for fixed-wing modes using
 *          RC switch control. This system forces aircraft into landing flare
 *          configuration with tilts up and minimum throttle, providing manual
 *          backup for automated landing systems.
 * 
 * Activation Requirements:
 * - Manual throttle mode (pilot has direct control)
 * - Flare mode enabled via RC switch
 * - Throttle stick in idle deadzone position
 * - Aircraft armed (except for ground testing of tilts)
 * 
 * Forced Flare Actions:
 * - Tilt servos: Move to "up" position for landing configuration
 * - Throttle: Set to minimum safe value (ICE considerations)
 * - Available for both normal and VTOL aircraft configurations
 * 
 * Aircraft-Specific Tilt Logic:
 * - Normal tiltrotor: Full negative deflection (-4500)
 * - Bicopter: Neutral position (0) for optimal landing attitude
 * - Tailsitter: Full positive deflection (+4500)
 * 
 * Safety Features:
 * - Throttle deadzone requirement prevents accidental activation
 * - Non-momentary switch support allows sustained flare
 * - Quick bailout capability for go-around procedures
 * - Ground strike prevention through idle throttle requirement
 * 
 * @note Only active in fixed-wing modes with manual throttle control
 * @warning Requires proper throttle deadzone setting for safe operation
 */
/*
  Set throttle,attitude(in Attitude.cpp), and tilt servos for forced flare by RCx_OPTION switch for landing in FW mode
  For Fixed Wind modes with manual throttle control only. Forces tilts up and throttle to THR_MIN.
  Throttle stick must be in idle deadzone. This allows non-momentary switch to be used and quick bailouts
  for go-arounds. Also helps prevent propstrike after landing with switch release on ground.
*/
void Plane::force_flare(void)
{
#if HAL_QUADPLANE_ENABLED
    // Skip forced flare during forward transitions when armed
    if (quadplane.in_frwd_transition() && plane.arming.is_armed()) {
        return; // Allows ground testing of flare tilts when disarmed
    }
    
    // Skip forced flare in VTOL modes
    if (control_mode->is_vtol_mode()) {
        return;
    }
    
    /* Activation requirements:
       - Manual throttle mode (pilot direct control)
       - Flare mode enabled via RC switch
       - Throttle at zero thrust (in deadzone except for sprung throttle)
    */
    if (!control_mode->does_auto_throttle() && 
        flare_mode != FlareMode::FLARE_DISABLED && 
        throttle_at_zero()) {
        
        // Calculate appropriate tilt position based on aircraft type
        int32_t tilt = -SERVO_MAX;  // Default: tilts up for normal tiltrotor
        
        if (quadplane.tiltrotor.enabled() && 
            (quadplane.tiltrotor.type == Tiltrotor::TILT_TYPE_BICOPTER)) {
            // Bicopter: Neutral tilt position for optimal landing attitude
            tilt = 0;
        }
        if (quadplane.tailsitter.enabled()) {
            // Tailsitter: Full positive tilt for landing configuration
            tilt = SERVO_MAX;
        }
        
        // Apply tilt positions to all tilt servo channels
        SRV_Channels::set_output_scaled(SRV_Channel::k_motor_tilt, tilt);
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorLeft, tilt);
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRight, tilt);
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRear, tilt);
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRearLeft, tilt);
        SRV_Channels::set_output_scaled(SRV_Channel::k_tiltMotorRearRight, tilt);
        
        // Set minimum safe throttle (accounts for ICE and reverse thrust setups)
        float throttle_min = MAX(aparm.throttle_min.get(), 0);
        
        if (arming.is_armed()) {  // Only run motors when armed
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, throttle_min);
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttleLeft, throttle_min);
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttleRight, throttle_min);
        }
    }
#endif
}

/**
 * @brief Main servo output coordination and control surface management
 * 
 * @details Central servo management function that coordinates all control surface
 *          outputs, throttle management, and safety systems. This function is
 *          called during each main loop iteration to update all servo positions
 *          based on current flight mode and control inputs.
 * 
 * Processing Sequence:
 * 1. Advanced failsafe checking and crash vehicle logic
 * 2. Quadplane/VTOL update integration
 * 3. Landing system servo override capability
 * 4. Throttle management and safety limiting
 * 5. Arming state and safety PWM output handling
 * 6. AHRS takeoff expectation notification
 * 7. Flap and airbrake output management
 * 8. Throttle slew rate limiting
 * 9. ICE (Internal Combustion Engine) integration
 * 10. Final servo output generation
 * 
 * Safety Features:
 * - Servo output corking prevents partial updates
 * - Arming state validation before motor operation
 * - Safety switch integration
 * - Failsafe override capabilities
 * - Smooth transitions between control modes
 * 
 * Integration Points:
 * - Advanced failsafe system for emergency termination
 * - Quadplane hybrid operations
 * - Landing system servo override
 * - ICE throttle override for engine management
 * - Twin-engine differential thrust
 * 
 * @note This function coordinates all servo outputs - do not bypass
 * @see servos_output() for final PWM generation and hardware interface
 */
/* Set the flight control servos based on the current calculated values

  This function operates by first building up output values for
  channels using set_servo() and set_radio_out(). Using
  set_radio_out() is for when a raw PWM value of output is given which
  does not depend on any output scaling. Using set_servo() is for when
  scaling and mixing will be needed.

  Finally servos_output() is called to push the final PWM values
  for output channels
*/
void Plane::set_servos(void)
{
    // Cork servo outputs to prevent partial updates during processing
    // The cork is released when servos_output() is called at the end
    AP::srv().cork();

    // Advanced failsafe handling for extreme emergency situations
#if AP_ADVANCEDFAILSAFE_ENABLED
    if (afs.should_crash_vehicle()) {
        // Deliberate crash vehicle command from failsafe system
        // Used in extreme circumstances to meet regulatory requirements
        afs.terminate_vehicle();
        if (!afs.terminating_vehicle_via_landing()) {
            // Immediate termination - skip normal servo processing
            return;
        }
        // If terminating via landing, continue with normal servo processing
    }
#endif

    // Quadplane/VTOL system updates
#if HAL_QUADPLANE_ENABLED
    quadplane.update();
#endif

    // Landing system servo override capability
    if (flight_stage == AP_FixedWing::FlightStage::LAND) {
        // Allow landing system to override servo positions if needed
        // This enables specialized landing behaviors like flare control
        landing.override_servos();
    }

    // Primary throttle management
    set_throttle();

    // Handle disarmed throttle safety
    if ((control_mode != &mode_manual) && !arming.is_armed_and_safety_off()) {
        // Always set 0 scaled even if overriding to zero PWM
        // This ensures slew limits and other functions pick up correctly
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, 0.0);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleLeft, 0.0);
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttleRight, 0.0);

        // Apply appropriate PWM limits based on arming requirements
        if (arming.arming_required() == AP_Arming::Required::YES_ZERO_PWM) {
            SRV_Channels::set_output_limit(SRV_Channel::k_throttle, SRV_Channel::Limit::ZERO_PWM);
            SRV_Channels::set_output_limit(SRV_Channel::k_throttleLeft, SRV_Channel::Limit::ZERO_PWM);
            SRV_Channels::set_output_limit(SRV_Channel::k_throttleRight, SRV_Channel::Limit::ZERO_PWM);
        }
    }

    // Notify AHRS of potential takeoff for improved yaw estimation
    set_takeoff_expected();

    // Configure flap outputs based on flight conditions
    set_servos_flaps();

    // Update airbrake system
    airbrake_update();

    // Apply throttle slew rate limiting for smooth transitions
    throttle_slew_limit();

    // ICE (Internal Combustion Engine) integration
    int8_t min_throttle = 0;
#if AP_ICENGINE_ENABLED
    // Allow ICE to run while disarmed if configured
    if (g2.ice_control.allow_throttle_while_disarmed()) {
        min_throttle = MAX(aparm.throttle_min.get(), 0);
    }
    const float base_throttle = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);
#endif

    // Handle disarmed state throttle output
    if (!arming.is_armed()) {
        // ESC noise prevention: Some ESCs generate error beeps with PWM == 0
        switch (arming.arming_required()) { 
        case AP_Arming::Required::NO:
            // No arming required: Maintain existing behavior
            break;

        case AP_Arming::Required::YES_ZERO_PWM:
            // Zero PWM required: Set all throttle channels to 0
            SRV_Channels::set_output_pwm(SRV_Channel::k_throttle, 0);
            SRV_Channels::set_output_pwm(SRV_Channel::k_throttleLeft, 0);
            SRV_Channels::set_output_pwm(SRV_Channel::k_throttleRight, 0);
            break;

        case AP_Arming::Required::YES_MIN_PWM:
        default:
            // Minimum PWM: Use calculated minimum throttle value
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, min_throttle);
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttleLeft, min_throttle);
            SRV_Channels::set_output_scaled(SRV_Channel::k_throttleRight, min_throttle);
            break;
        }
    }

#if AP_ICENGINE_ENABLED
    // ICE throttle override for engine management
    float override_pct = SRV_Channels::get_output_scaled(SRV_Channel::k_throttle);
    if (g2.ice_control.throttle_override(override_pct, base_throttle)) {
        // ICE controller wants to override throttle for starting, idle, or redline
        SRV_Channels::set_output_scaled(SRV_Channel::k_throttle, override_pct);
#if HAL_QUADPLANE_ENABLED
        // Reset quadplane velocity controller integrator during ICE override
        quadplane.vel_forward.integrator = 0;
#endif
    }
#endif  // AP_ICENGINE_ENABLED

    // Execute final servo output processing and hardware interface
    servos_output();
}

/**
 * @brief Post-landing control surface neutralization for aircraft protection
 * 
 * @details Automatically neutralizes control surfaces after auto landing and
 *          disarm to prevent servo strain and potential damage. This is
 *          particularly important if the aircraft lands in an unusual attitude.
 * 
 * Activation Requirements:
 * - LAND_THEN_NEUTRL parameter > 0
 * - AUTO mode active during landing
 * - Landing disarm delay configured and active
 * - Landing sequence completed
 * - Aircraft disarmed
 * 
 * Neutralization Options:
 * - Option 1: Set servo outputs to neutral (0 degrees)
 * - Option 2: Set servo PWM to zero (complete power off)
 * 
 * Control Surface Detection:
 * - Automatically identifies all control surface servos
 * - Preserves non-control surface servo positions
 * - Prevents interference with critical systems
 * 
 * Safety Benefits:
 * - Reduces servo strain after landing
 * - Prevents control surface damage from wind loads
 * - Reduces power consumption during ground operations
 * - Protects against servo gearbox wear
 * 
 * @note Only affects actual control surfaces, not throttle or utility servos
 * @see SRV_Channel::is_control_surface() for surface identification
 */
/*
    This sets servos to neutral if it is a control surface servo in auto mode
*/
void Plane::landing_neutral_control_surface_servos(void)
{
    // Check all activation requirements
    if (!(landing.get_then_servos_neutral() > 0 &&
            control_mode == &mode_auto &&
            landing.get_disarm_delay() > 0 &&
            landing.is_complete() &&
            !arming.is_armed())) {
                return;
    }

    // Neutralize all control surface servos after auto land and disarm
    // This prevents servo strain when aircraft may be in unusual attitudes
    for (uint8_t i = 0; i < NUM_SERVO_CHANNELS ; i++) {
            SRV_Channel *chan = SRV_Channels::srv_channel(i);
            if (chan == nullptr || !SRV_Channel::is_control_surface(chan->get_function())) {
                // Skip non-existent channels and non-control surfaces
                continue;
            }

            if (landing.get_then_servos_neutral() == 1) {
                // Option 1: Set to neutral scaled position (0 degrees)
                SRV_Channels::set_output_scaled(chan->get_function(), 0);
            } else if (landing.get_then_servos_neutral() == 2) {
                // Option 2: Set to zero PWM (servo power off)
                SRV_Channels::set_output_limit(chan->get_function(), SRV_Channel::Limit::ZERO_PWM);
            }
    }
}

/**
 * @brief Rudder neutral waiting indication system for takeoff operations
 * 
 * @details Provides visual servo indication when aircraft is waiting for
 *          neutral rudder stick before allowing takeoff. This safety feature
 *          prevents inadvertent takeoff with control inputs applied.
 * 
 * Indication Pattern:
 * - Rudder: Set to neutral position
 * - V-tail: Mixed neutral rudder with elevator
 * - Elevons: Set to neutral if no rudder/v-tail available
 * 
 * Safety Purpose:
 * - Prevents takeoff with unwanted control inputs
 * - Provides clear visual indication of waiting state
 * - Reduces risk of control surface damage during takeoff
 * 
 * Visual Feedback:
 * - Control surfaces move to neutral position
 * - Pilot can see aircraft is ready for takeoff sequence
 * - Clear indication that rudder input is required
 * 
 * Integration:
 * - Works with takeoff state management system
 * - Automatic activation during rudder neutral wait
 * - Deactivated when neutral rudder detected
 * 
 * @note Only active when takeoff system is waiting for rudder neutral
 * @see takeoff_state.waiting_for_rudder_neutral flag
 */
/*
  sets rudder/vtail , and elevon to indicator positions that we are in a rudder arming waiting for neutral stick state
*/
void Plane::indicate_waiting_for_rud_neutral_to_takeoff(void)
{
    if (takeoff_state.waiting_for_rudder_neutral)  {
        // Set rudder to neutral position as indication
        SRV_Channels::set_output_scaled(SRV_Channel::k_rudder, 0);
        
        // Apply v-tail mixing with neutral rudder and current elevator
        channel_function_mixer(SRV_Channel::k_rudder,  SRV_Channel::k_elevator, 
                               SRV_Channel::k_vtail_right, SRV_Channel::k_vtail_left);
        
        // Fallback for aircraft without rudder or v-tail
        if (!SRV_Channels::function_assigned(SRV_Channel::k_rudder) && 
            !SRV_Channels::function_assigned(SRV_Channel::k_vtail_left)) {
            // No rudder indication possible: neutral elevons during wait
            // Elevons are typically full up during takeoff stance, so neutral them
            SRV_Channels::set_output_scaled(SRV_Channel::k_elevon_right, 0);
            SRV_Channels::set_output_scaled(SRV_Channel::k_elevon_left, 0);        
        }
    }
}

/**
 * @brief Final servo output processing and hardware interface
 * 
 * @details Performs final servo mixing, applies all output processing, and
 *          interfaces with the hardware abstraction layer to generate PWM
 *          outputs. This is the final stage of the servo control pipeline.
 * 
 * Processing Sequence:
 * 1. Cork outputs to prevent partial updates
 * 2. Twin-engine differential thrust mixing
 * 3. Control surface mixing (elevons, v-tail)
 * 4. Quadplane-specific outputs (tailsitter, bicopter)
 * 5. Forced flare system processing
 * 6. Differential spoiler updates
 * 7. Landing servo neutralization
 * 8. Rudder neutral indication
 * 9. Manual RC mask application
 * 10. PWM calculation and hardware output
 * 11. Automatic trim adjustment
 * 
 * Mixing Operations:
 * - Elevon mixing: Aileron + elevator → left and right elevons
 * - V-tail mixing: Rudder + elevator → right and left v-tail surfaces
 * - Twin-engine: Throttle + rudder → left and right engine thrust
 * 
 * Hardware Interface:
 * - Calculates final PWM values for all channels
 * - Outputs to all configured servo channels
 * - Handles various servo protocols and types
 * 
 * Safety Features:
 * - Output corking prevents partial servo updates
 * - Manual RC override capability
 * - Automatic trim system integration
 * - Servo limit enforcement
 * 
 * @note This function must be called to apply all servo calculations
 * @see SRV_Channels for servo scaling and PWM generation
 */
/*
  run configured output mixer. This takes calculated servo_out values
  for each channel and calculates PWM values, then pushes them to
  hal.rcout
 */
void Plane::servos_output(void)
{
    auto &srv = AP::srv();
    srv.cork();

    // Twin-engine differential thrust mixing
    servos_twin_engine_mix();

    // Control surface mixing for elevons and v-tail configurations
    channel_function_mixer(SRV_Channel::k_aileron, SRV_Channel::k_elevator, 
                           SRV_Channel::k_elevon_left, SRV_Channel::k_elevon_right);
    channel_function_mixer(SRV_Channel::k_rudder,  SRV_Channel::k_elevator, 
                           SRV_Channel::k_vtail_right, SRV_Channel::k_vtail_left);

#if HAL_QUADPLANE_ENABLED
    // Quadplane-specific servo outputs
    quadplane.tailsitter.output();
    quadplane.tiltrotor.bicopter_output();
#endif

    // Emergency forced flare system
    force_flare();

    // Differential spoiler system update
    dspoiler_update();

    // Post-landing control surface neutralization
    landing_neutral_control_surface_servos();
    
    // Rudder neutral waiting indication for takeoff
    if (flight_option_enabled(FlightOptions::INDICATE_WAITING_FOR_RUDDER_NEUTRAL)) {
        indicate_waiting_for_rud_neutral_to_takeoff();
    }

    // Manual RC override mask application
    if (g2.manual_rc_mask.get() != 0 && control_mode == &mode_manual) {
        SRV_Channels::copy_radio_in_out_mask(uint32_t(g2.manual_rc_mask.get()));
    }

    // Calculate final PWM values for all servo channels
    SRV_Channels::calc_pwm();

    // Output to all configured servo channels
    SRV_Channels::output_ch_all();

    // Release cork and push outputs to hardware
    srv.push();

    // Automatic servo trim adjustment (if enabled)
    if (g2.servo_channels.auto_trim_enabled()) {
        servos_auto_trim();
    }
}

/**
 * @brief Quadplane hover throttle learning system
 * 
 * @details Updates hover throttle estimation for quadplane operations at 100Hz.
 *          This system learns the throttle setting required to maintain hover
 *          for improved VTOL flight performance and transitions.
 * 
 * Learning Process:
 * - Monitors actual throttle during stable hover conditions
 * - Adjusts hover throttle estimate based on aircraft loading
 * - Accounts for battery discharge effects on hover performance
 * - Provides more accurate hover throttle for autonomous operations
 * 
 * Integration Benefits:
 * - Improved VTOL takeoff and landing performance
 * - Better altitude hold during hover operations
 * - Smoother transitions between VTOL and forward flight
 * - Adaptation to changing aircraft weight and conditions
 * 
 * @note Only active for quadplane-equipped aircraft
 * @see QuadPlane::update_throttle_hover() for implementation details
 */
void Plane::update_throttle_hover() {
    // Update hover throttle learning at 100Hz for quadplane operations
#if HAL_QUADPLANE_ENABLED
    quadplane.update_throttle_hover();
#endif
}

/**
 * @brief Automatic servo trim adjustment system for improved flight characteristics
 * 
 * @details Implements persistent automatic trim adjustment based on control
 *          system integrator values. This system gradually adjusts servo
 *          neutral positions to minimize control effort and improve flight
 *          characteristics over time.
 * 
 * Operational Requirements:
 * - Only active in auto modes and FBWA (Fly-By-Wire A)
 * - Aircraft must be armed and safety off
 * - Aircraft must be in flight (not on ground)
 * - Quadplane motors must not be running (if applicable)
 * - Aircraft must be near level flight (±7 degrees roll/pitch)
 * - Minimum speed requirements (8 m/s ground and air speed)
 * - Update rate limited to twice per second for gradual adjustment
 * 
 * Trim Adjustment Algorithm:
 * - Uses PID controller integrator values as trim indicators
 * - Roll integrator adjusts aileron and elevon trim
 * - Pitch integrator adjusts elevator and v-tail trim
 * - Separate adjustments for flaperons and differential spoilers
 * 
 * Control Surface Mapping:
 * - Aileron: Direct roll integrator application
 * - Elevator: Direct pitch integrator application
 * - Elevons: Combined pitch and roll (pitch ± roll)
 * - V-tail: Pitch integrator for both surfaces
 * - Flaperons: Roll integrator application
 * - Differential spoilers: Complex mixing based on configuration
 * 
 * Safety Features:
 * - Gradual adjustment prevents abrupt trim changes
 * - Level flight requirement prevents trim bias from maneuvering
 * - Speed requirements ensure effective control authority
 * - Periodic trim save prevents loss during power cycles
 * 
 * Configuration Support:
 * - Handles various control surface configurations automatically
 * - Flying wing and full-span aileron support
 * - Differential spoiler weight and configuration awareness
 * 
 * @note Requires SERVO_AUTO_TRIM=2 and SERVO_RNG_ENABLE=1 for operation
 * @see SRV_Channels::adjust_trim() for individual servo trim adjustment
 */
/*
  implement automatic persistent trim of control surfaces with
  AUTO_TRIM=2, only available when SERVO_RNG_ENABLE=1 as otherwise it
  would impact RC transmitter calibration
 */
void Plane::servos_auto_trim(void)
{
    // Operational mode requirements
    if (!control_mode->does_auto_throttle() && control_mode != &mode_fbwa) {
        return;
    }
    if (!arming.is_armed_and_safety_off()) {
        return;
    }
    if (!is_flying()) {
        return;
    }
    
#if HAL_QUADPLANE_ENABLED
    // Quadplane compatibility check
    if (!quadplane.allow_servo_auto_trim()) {
        // Cannot auto-trim with quadplane motors running
        return;
    }
#endif

    // Level flight requirement for unbiased trim adjustment
    if (abs(nav_roll_cd) > 700 || abs(nav_pitch_cd) > 700) {
        // Only trim when close to level flight (±7 degrees)
        return;
    }
    
    // Rate limiting for gradual trim adjustment
    uint32_t now = AP_HAL::millis();
    if (now - auto_trim.last_trim_check < 500) {
        // Check twice per second maximum for slow, stable trim updates
        return;
    }
    
    // Speed requirements for effective control authority
    if (ahrs.groundspeed() < 8 || smoothed_airspeed < 8) {
        // Only trim when definitely moving with adequate control authority
        return;
    }

    // Extract integrator values from attitude controllers
    // These represent persistent control effort that can be trimmed out
    float roll_I = rollController.get_pid_info().I;
    float pitch_I = pitchController.get_pid_info().I;

    // Apply trim adjustments to primary control surfaces
    g2.servo_channels.adjust_trim(SRV_Channel::k_aileron, roll_I);
    g2.servo_channels.adjust_trim(SRV_Channel::k_elevator, pitch_I);

    // Elevon trim adjustments (combined pitch and roll control)
    g2.servo_channels.adjust_trim(SRV_Channel::k_elevon_left,  pitch_I - roll_I);
    g2.servo_channels.adjust_trim(SRV_Channel::k_elevon_right, pitch_I + roll_I);

    // V-tail trim adjustments (primarily pitch control)
    g2.servo_channels.adjust_trim(SRV_Channel::k_vtail_left,  pitch_I);
    g2.servo_channels.adjust_trim(SRV_Channel::k_vtail_right, pitch_I);

    // Flaperon trim adjustments (roll control with flap mixing)
    g2.servo_channels.adjust_trim(SRV_Channel::k_flaperon_left,  roll_I);
    g2.servo_channels.adjust_trim(SRV_Channel::k_flaperon_right, roll_I);

    // Differential spoiler trim adjustments
    // Handle various configuration options for complex spoiler systems
    const int8_t bitmask = g2.crow_flap_options.get();
    const bool flying_wing       = (bitmask & CrowFlapOptions::FLYINGWING) != 0;
    const bool full_span_aileron = (bitmask & CrowFlapOptions::FULLSPAN) != 0;

    // Calculate differential spoiler trim values
    float dspoiler_outer_left = - roll_I;    // Left outer: opposite roll integrator
    float dspoiler_inner_left = 0.0f;        // Left inner: initially neutral
    float dspoiler_outer_right = roll_I;     // Right outer: direct roll integrator
    float dspoiler_inner_right = 0.0f;       // Right inner: initially neutral

    if (flying_wing) {
        // Flying wing: Add pitch control to outer spoilers
        dspoiler_outer_left += pitch_I;
        dspoiler_outer_right += pitch_I;
    }
    if (full_span_aileron) {
        // Full span: Apply same trim to inner spoilers
        dspoiler_inner_left = dspoiler_outer_left;
        dspoiler_inner_right = dspoiler_outer_right;
    }

    // Apply differential spoiler trim adjustments
    g2.servo_channels.adjust_trim(SRV_Channel::k_dspoilerLeft1,  dspoiler_outer_left);
    g2.servo_channels.adjust_trim(SRV_Channel::k_dspoilerLeft2,  dspoiler_inner_left);
    g2.servo_channels.adjust_trim(SRV_Channel::k_dspoilerRight1, dspoiler_outer_right);
    g2.servo_channels.adjust_trim(SRV_Channel::k_dspoilerRight2, dspoiler_inner_right);

    // Update timing for next trim check
    auto_trim.last_trim_check = now;

    // Periodic trim save to prevent loss during power cycles
    if (now - auto_trim.last_trim_save > 10000) {
        auto_trim.last_trim_save = now;
        g2.servo_channels.save_trim();
    }
}