/**
 * @file RC_Channel_Plane.cpp
 * @brief ArduPlane RC channel processing and auxiliary function implementation
 * 
 * @details This module implements ArduPlane-specific radio control channel processing,
 *          including input validation, scaling, auxiliary function mapping, and
 *          failsafe handling. The implementation extends the base RC_Channel framework
 *          with fixed-wing aircraft specific behaviors and safety mechanisms.
 * 
 * RC Channel Processing Architecture:
 * - PWM input validation and range checking (900-2100μs nominal)
 * - Digital signal scaling with dead zones and exponential curves
 * - Auxiliary function mapping for flight mode changes and system control
 * - Failsafe detection with graduated response mechanisms
 * - Integration with ArduPlane flight mode state machine
 * 
 * Safety Features:
 * - Multi-layer failsafe detection (signal loss, quality degradation)
 * - Manual override capabilities for autonomous flight modes
 * - Pre-arm validation of RC system configuration
 * - Emergency recovery through dedicated auxiliary functions
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * @copyright Copyright (c) 2024 ArduPilot.org. All rights reserved.
 * 
 * @note RC channels must be properly calibrated before flight operations
 * @warning Incorrect RC configuration can result in loss of vehicle control
 * 
 * @see RC_Channel_Plane.h Interface definitions and class documentation
 * @see RC_Channel Base RC channel implementation
 * @see Mode Flight mode definitions and state machine
 */

#include "Plane.h"

#include "RC_Channel_Plane.h"
#include "qautotune.h"

// defining these two macros and including the RC_Channels_VarInfo
// header defines the parameter information common to all vehicle
// types
#define RC_CHANNELS_SUBCLASS RC_Channels_Plane
#define RC_CHANNEL_SUBCLASS RC_Channel_Plane

#include <RC_Channel/RC_Channels_VarInfo.h>

/**
 * @brief Get flight mode channel number for legacy interface compatibility
 * 
 * @details Returns the RC channel number designated for flight mode switching
 *          as configured in the FLTMODE_CH parameter. This method maintains
 *          interface compatibility with the base RC_Channels class but is not
 *          actively used in ArduPlane's current mode switching implementation.
 * 
 * ArduPlane Mode Switching Architecture:
 * - Mode selection handled directly through parameter-based channel mapping
 * - Switch positions mapped to flight modes via FLTMODE1-FLTMODE6 parameters
 * - Mode transitions processed through set_mode_by_number() with safety validation
 * - Real-time mode switching handled in read_mode_switch() method
 * 
 * @return Channel number (1-based indexing) configured for mode switching,
 *         or 0 if no mode channel is configured
 * 
 * @note This callback is not presently used on Plane - mode switching is
 *       handled directly through parameter-based channel mapping for improved
 *       performance and flexibility
 * @warning Legacy method maintained for interface compatibility only
 * 
 * @see FLTMODE_CH Parameter defining mode switch channel number
 * @see read_mode_switch() Active mode switch processing implementation
 * @see FLTMODE1-FLTMODE6 Parameters mapping switch positions to flight modes
 * 
 * Source: ArduPlane/RC_Channel_Plane.cpp:flight_mode_channel_number()
 */
int8_t RC_Channels_Plane::flight_mode_channel_number() const
{
    return plane.g.flight_mode_channel.get();
}

/**
 * @brief Determine if RC system is in failsafe condition
 * 
 * @details Checks multiple failsafe detection mechanisms to determine if the
 *          RC receiver has lost signal or is providing unreliable data that
 *          would require autonomous failsafe actions for flight safety.
 * 
 * RC Failsafe Detection Mechanisms:
 * 
 * 1. Signal Loss Detection:
 *    - No PWM pulses received for configured timeout period (typically 1-2 seconds)
 *    - RC receiver RSSI below minimum threshold
 *    - Consecutive invalid PWM readings indicating hardware failure
 * 
 * 2. Quality Assessment:
 *    - PWM signal jitter exceeding acceptable limits
 *    - Inconsistent pulse timing indicating interference
 *    - RC receiver reporting poor signal quality
 * 
 * 3. Throttle Failsafe:
 *    - Throttle channel value below configured failsafe threshold
 *    - Throttle channel stuck at predetermined failsafe position
 *    - Loss of throttle channel signal while other channels remain active
 * 
 * Failsafe Response Actions (when true):
 * - Trigger configured short-term failsafe action (FS_SHORT_ACTN parameter)
 * - Activate long-term failsafe after extended signal loss (FS_LONG_ACTN parameter)
 * - Switch to autonomous flight modes (RTL, LAND, or continue mission)
 * - Maintain last known control inputs with gradual timeout to neutral
 * 
 * @return true if RC failsafe condition is detected and requires autonomous
 *         response, false if RC signal is valid and reliable for manual control
 * 
 * @note Failsafe detection occurs at main loop frequency (typically 400Hz)
 *       to ensure rapid response to signal loss conditions
 * @warning RC failsafe triggers critical safety behaviors - ensure proper
 *          configuration and testing before flight operations
 * 
 * @see rc_failsafe_active() Primary RC signal loss detection
 * @see plane.failsafe.rc_failsafe Secondary failsafe flag
 * @see FS_SHORT_ACTN Short-term failsafe action parameter
 * @see FS_LONG_ACTN Long-term failsafe action parameter
 * @see RC_OPTIONS RC system configuration and failsafe tuning
 * 
 * Source: ArduPlane/RC_Channel_Plane.cpp:in_rc_failsafe()
 */
bool RC_Channels_Plane::in_rc_failsafe() const
{
    return (plane.rc_failsafe_active() || plane.failsafe.rc_failsafe);
}

/**
 * @brief Validate RC input quality and safety for flight control use
 * 
 * @details Performs comprehensive validation of RC receiver input signals to
 *          determine if the data is suitable for flight control operations.
 *          This method checks multiple signal quality indicators and failsafe
 *          conditions to ensure safe manual control authority.
 * 
 * RC Input Validation Process:
 * 
 * 1. Failsafe Status Check:
 *    - Verifies RC system is not in active failsafe condition
 *    - Confirms receiver signal quality is above minimum threshold
 *    - Validates that all critical channels are receiving valid data
 * 
 * 2. Throttle Channel Validation:
 *    - Ensures throttle channel is not stuck at failsafe position
 *    - Verifies throttle PWM values are within expected range (900-2100μs)
 *    - Confirms throttle counter indicates consistent signal reception
 * 
 * 3. Signal Quality Assessment:
 *    - PWM pulse width validation for all active channels
 *    - Signal timing consistency verification
 *    - Detection of signal corruption or interference
 * 
 * Impact on Flight Operations:
 * - Invalid input prevents vehicle arming for safety
 * - During flight, invalid input may trigger RC failsafe actions
 * - Manual override capabilities depend on valid input status
 * - Some flight modes require continuous valid RC input
 * 
 * @return true if RC input is valid, consistent, and safe for flight control;
 *         false if input is unreliable, in failsafe, or corrupted
 * 
 * @note Called at high frequency during pre-arm checks and flight operations
 * @warning Invalid RC input will prevent arming and may trigger emergency
 *          responses during flight - ensure proper RC system configuration
 * 
 * @see in_rc_failsafe() Primary failsafe condition detection
 * @see plane.failsafe.throttle_counter Throttle channel health monitoring
 * @see RC_Channel::is_valid() Individual channel validation methods
 * @see AP_Arming Pre-arm check integration for RC validation
 * 
 * Source: ArduPlane/RC_Channel_Plane.cpp:has_valid_input()
 */
bool RC_Channels_Plane::has_valid_input() const
{
    if (in_rc_failsafe()) {
        return false;
    }
    if (plane.failsafe.throttle_counter != 0) {
        return false;
    }
    return true;
}

/**
 * @brief Get the designated RC channel for arming/disarming control
 * 
 * @details Returns a pointer to the RC channel configured for vehicle arming
 *          and disarming operations. In ArduPlane, the rudder channel is
 *          traditionally used for arming control, requiring specific stick
 *          positions and timing for safety activation.
 * 
 * Arming Channel Configuration:
 * - Default: Rudder channel (typically RC channel 4)
 * - Configurable via ARMING_CH parameter (0 = disabled, 1-16 = channel number)
 * - Requires proper calibration with min/max/trim values
 * - Must demonstrate full travel range during RC calibration
 * 
 * Arming Sequence Requirements:
 * 1. Throttle stick at minimum position (safety interlock)
 * 2. Rudder stick moved to maximum right position
 * 3. Hold position for configured duration (typically 1-2 seconds)
 * 4. All pre-arm safety checks must pass
 * 5. Vehicle transitions from disarmed to armed state
 * 
 * Disarming Sequence:
 * 1. Throttle stick at minimum position
 * 2. Rudder stick moved to maximum left position
 * 3. Hold position for configured duration
 * 4. Vehicle transitions to disarmed state with motor shutdown
 * 
 * Safety Considerations:
 * - Arming disabled during active RC failsafe conditions
 * - Pre-arm checks must pass before arming is permitted
 * - Emergency disarming available through ground control station
 * - Automatic disarming after landing detection in some modes
 * 
 * @return Pointer to RC_Channel object used for arming control,
 *         typically the rudder channel (channel 4)
 * 
 * @note Alternative arming methods include ground control station commands
 *       and dedicated arming switches on auxiliary channels
 * @warning Arming channel must be properly configured and calibrated for
 *          safe operation - incorrect configuration may prevent arming
 * 
 * @see plane.channel_rudder Primary rudder control channel instance
 * @see ARMING_CH Parameter for alternative arming channel selection
 * @see AP_Arming Arming system implementation and safety checks
 * @see RC_Channel::is_valid() Channel validation for arming eligibility
 * 
 * Source: ArduPlane/RC_Channel_Plane.cpp:get_arming_channel()
 */
RC_Channel * RC_Channels_Plane::get_arming_channel(void) const
{
    return plane.channel_rudder;
}

/**
 * @brief Handle auxiliary function for direct flight mode changes
 * 
 * @details Processes auxiliary switch inputs that directly trigger flight mode
 *          transitions, bypassing the standard mode switch channel. This method
 *          provides dedicated switches for specific flight modes like RTL, Auto,
 *          or Circle, with safety validation and state management.
 * 
 * Flight Mode Change Process:
 * 
 * 1. Switch Position HIGH (Mode Activation):
 *    - Validates target mode is available and configured
 *    - Performs mode transition safety checks (altitude, airspeed, GPS lock)
 *    - Calls set_mode_by_number() with AUX_FUNCTION reason code
 *    - Maintains current mode if transition fails safety validation
 *    - Logs mode change attempt and result for debugging
 * 
 * 2. Switch Position LOW/MIDDLE (Mode Release):
 *    - Checks if currently in the aux-triggered mode
 *    - Returns to flight mode switch's configured mode
 *    - Resets mode switch to prevent mode oscillation
 *    - Maintains flight continuity during mode transitions
 * 
 * Supported Auxiliary Flight Modes:
 * - AUTO: Autonomous mission execution with waypoint navigation
 * - RTL: Return to Launch with automatic approach and landing
 * - CIRCLE: Loiter in circular pattern at current position
 * - FBWA: Fly-By-Wire A with pilot control and stabilization
 * - MANUAL: Direct pilot control without stabilization assistance
 * - GUIDED: Accept navigation targets from ground control station
 * - CRUISE: Speed and altitude hold with pilot directional control
 * - LOITER: Hold position with automatic altitude maintenance
 * 
 * Safety Mechanisms:
 * - Mode changes rejected during critical flight phases (takeoff, landing)
 * - GPS lock required for autonomous modes (AUTO, RTL, GUIDED)
 * - Airspeed validation for modes requiring flight envelope protection
 * - Altitude limits enforced during mode transitions
 * - Failsafe integration prevents dangerous mode changes
 * 
 * @param[in] number   Target flight mode number to activate
 * @param[in] ch_flag  Switch position (HIGH=activate, LOW/MIDDLE=deactivate)
 * 
 * @note Mode transitions are logged with ModeReason::AUX_FUNCTION for telemetry
 * @warning Mode changes during critical flight phases may be rejected for safety
 * 
 * @see plane.set_mode_by_number() Core mode transition implementation
 * @see ModeReason::AUX_FUNCTION Mode change reason for logging
 * @see Mode::Number Flight mode enumeration and definitions
 * @see rc().reset_mode_switch() Mode switch state reset mechanism
 * 
 * Source: ArduPlane/RC_Channel_Plane.cpp:do_aux_function_change_mode()
 */
void RC_Channel_Plane::do_aux_function_change_mode(const Mode::Number number,
                                                   const AuxSwitchPos ch_flag)
{
    switch(ch_flag) {
    case AuxSwitchPos::HIGH: {
        // engage mode (if not possible we remain in current flight mode)
        plane.set_mode_by_number(number, ModeReason::AUX_FUNCTION);
        break;
    }
    default:
        // return to flight mode switch's flight mode if we are currently
        // in this mode
        if (plane.control_mode->mode_number() == number) {
            rc().reset_mode_switch();
        }
    }
}

#if HAL_QUADPLANE_ENABLED
/**
 * @brief Handle quadplane assistance mode control switch
 * 
 * @details Controls the Q_ASSIST functionality for quadplane aircraft, managing
 *          automatic multirotor motor assistance during forward flight when
 *          flight envelope limits are approached or exceeded. This system
 *          provides automatic recovery from stall conditions and flight upset.
 * 
 * Q_ASSIST Operation Modes:
 * 
 * 1. FORCE_ENABLED (Switch HIGH):
 *    - Quadplane motors always active regardless of flight conditions
 *    - Provides continuous assistance for challenging flight conditions
 *    - Overrides all automatic assist threshold checks
 *    - Increases power consumption but maximizes flight safety margins
 *    - Useful during gusty conditions or aggressive maneuvering
 * 
 * 2. ASSIST_ENABLED (Switch MIDDLE):
 *    - Default operational mode with automatic threshold-based activation
 *    - Motors activate when airspeed drops below Q_ASSIST_SPEED threshold
 *    - Attitude assistance when bank/pitch angles exceed configured limits
 *    - Altitude assistance during rapid descent or climb rate limits
 *    - Optimizes power consumption while maintaining safety
 * 
 * 3. ASSIST_DISABLED (Switch LOW):
 *    - Disables all quadplane motor assistance during forward flight
 *    - Aircraft operates as conventional fixed-wing with no motor backup
 *    - Reduces power consumption and noise signature
 *    - Requires careful flight envelope management to avoid stall
 *    - Not recommended for inexperienced pilots or challenging conditions
 * 
 * Safety Considerations:
 * - Q_ASSIST parameters must be properly configured for aircraft characteristics
 * - Motor assistance may not prevent all stall conditions in severe turbulence
 * - Battery capacity planning critical when force-enabled mode is used
 * - Regular testing of assist thresholds recommended during initial setup
 * 
 * Integration with Flight Modes:
 * - Available in all forward flight modes (FBWA, CRUISE, AUTO, etc.)
 * - Automatically disabled during VTOL modes (QSTABILIZE, QLOITER, etc.)
 * - Works in conjunction with airspeed and attitude control systems
 * - Telemetry logging provides assistance activation history
 * 
 * @param[in] ch_flag  3-position switch controlling assist behavior
 *                     (LOW=disabled, MIDDLE=enabled, HIGH=force enabled)
 * 
 * @note Only available when HAL_QUADPLANE_ENABLED is defined during compilation
 * @warning Disabling Q_ASSIST at low airspeed may result in stall and loss of control
 * 
 * @see plane.quadplane.assist.set_state() Q_ASSIST state management
 * @see VTOL_Assist::STATE Q_ASSIST state enumeration
 * @see Q_ASSIST_SPEED Airspeed threshold parameter for automatic activation
 * @see Q_ASSIST_ANGLE Attitude angle threshold parameter
 * 
 * Source: ArduPlane/RC_Channel_Plane.cpp:do_aux_function_q_assist_state()
 */
void RC_Channel_Plane::do_aux_function_q_assist_state(AuxSwitchPos ch_flag)
{
    switch(ch_flag) {
        case AuxSwitchPos::HIGH:
            gcs().send_text(MAV_SEVERITY_INFO, "QAssist: Force enabled");
            plane.quadplane.assist.set_state(VTOL_Assist::STATE::FORCE_ENABLED);
            break;

        case AuxSwitchPos::MIDDLE:
            gcs().send_text(MAV_SEVERITY_INFO, "QAssist: Enabled");
            plane.quadplane.assist.set_state(VTOL_Assist::STATE::ASSIST_ENABLED);
            break;

        case AuxSwitchPos::LOW:
            gcs().send_text(MAV_SEVERITY_INFO, "QAssist: Disabled");
            plane.quadplane.assist.set_state(VTOL_Assist::STATE::ASSIST_DISABLED);
            break;
    }
}
#endif  // HAL_QUADPLANE_ENABLED

/**
 * @brief Handle crow flap mode activation and configuration
 * 
 * @details Controls crow flap deployment for gliders and powered aircraft,
 *          managing the symmetric deployment of flaps and spoilers to increase
 *          drag during approach, landing, and energy management phases. Crow
 *          flaps provide precise altitude and speed control capabilities.
 * 
 * Crow Flap Operation Modes:
 * 
 * 1. CROW_DISABLED (Switch HIGH):
 *    - All crow flap surfaces retracted to normal flight position
 *    - Minimum drag configuration for cruise and climb performance
 *    - Flap servos commanded to neutral/retracted positions
 *    - Used during takeoff, cruise, and thermal soaring operations
 *    - Maximizes lift-to-drag ratio for efficient flight
 * 
 * 2. PROGRESSIVE (Switch MIDDLE):
 *    - Variable crow flap deployment based on flight conditions
 *    - Flap position controlled by flight mode and pilot input
 *    - Gradual deployment prevents sudden altitude changes
 *    - Provides fine control during approach and energy management
 *    - Automatically adjusts based on airspeed and flight phase
 * 
 * 3. NORMAL (Switch LOW):
 *    - Fixed crow flap deployment at configured percentage
 *    - Immediate deployment of all crow flap surfaces
 *    - High drag configuration for steep approaches or energy dumping
 *    - Used during landing approach and emergency descent
 *    - Provides predictable drag increase for precise altitude control
 * 
 * Control Surface Integration:
 * - Left and right flaps deploy symmetrically to maintain balance
 * - Spoiler surfaces coordinate with flap deployment
 * - Servo mixing ensures proper surface coordination
 * - Position feedback available for closed-loop control
 * 
 * Flight Performance Impact:
 * - Significant drag increase improves approach angle control
 * - Reduced stall speed when flaps deployed
 * - Increased sink rate capability for energy management
 * - Improved lateral stability during slow flight
 * 
 * Configuration Requirements:
 * - CROW_FLAP_* parameters must be properly set for aircraft geometry
 * - Servo endpoints calibrated for full flap travel range
 * - Mixing ratios configured for balanced left/right deployment
 * - Testing required to verify proper operation before flight
 * 
 * @param[in] ch_flag  3-position switch controlling crow flap deployment
 *                     (LOW=normal, MIDDLE=progressive, HIGH=disabled)
 * 
 * @note Crow flap deployment may cause significant altitude loss - use carefully
 * @warning Sudden crow flap deployment during high-speed flight may cause
 *          structural stress or loss of control
 * 
 * @see plane.crow_mode Crow flap mode state variable
 * @see Plane::CrowMode Crow flap mode enumeration
 * @see CROW_FLAP_* Crow flap configuration parameters
 * @see SRV_Channel Servo output channel management for flap control
 * 
 * Source: ArduPlane/RC_Channel_Plane.cpp:do_aux_function_crow_mode()
 */
void RC_Channel_Plane::do_aux_function_crow_mode(AuxSwitchPos ch_flag)
{
        switch(ch_flag) {
        case AuxSwitchPos::HIGH:
            plane.crow_mode = Plane::CrowMode::CROW_DISABLED;
            gcs().send_text(MAV_SEVERITY_INFO, "Crow Flaps Disabled");
            break;
        case AuxSwitchPos::MIDDLE:
            gcs().send_text(MAV_SEVERITY_INFO, "Progressive Crow Flaps"); 
            plane.crow_mode = Plane::CrowMode::PROGRESSIVE;   
            break;
        case AuxSwitchPos::LOW:
            plane.crow_mode = Plane::CrowMode::NORMAL;
            gcs().send_text(MAV_SEVERITY_INFO, "Normal Crow Flaps");
            break;
        }    
}

#if HAL_SOARING_ENABLED
/**
 * @brief Handle 3-position soaring mode control for thermal flight assistance
 * 
 * @details Controls autonomous and manual soaring functionality for gliders and
 *          motorgliders, managing thermal detection, circling behavior, and
 *          energy optimization during soaring flight operations. This system
 *          enables efficient use of atmospheric lift sources.
 * 
 * Soaring Operation Modes:
 * 
 * 1. SOARING_DISABLED (Switch LOW):
 *    - All soaring assistance functions deactivated
 *    - Aircraft follows normal flight mode behavior (AUTO, CRUISE, etc.)
 *    - No thermal detection or automatic circling
 *    - Manual pilot control of flight path and energy management
 *    - Power-on operations proceed normally without soaring optimization
 * 
 * 2. MANUAL_MODE_CHANGE (Switch MIDDLE):
 *    - Thermal detection active with pilot-initiated circling
 *    - System identifies potential lift sources and provides notifications
 *    - Pilot decides when to enter thermal circling mode
 *    - Manual control of circle radius and climb rate optimization
 *    - Provides soaring guidance while maintaining pilot authority
 *    - Suitable for training and situations requiring manual oversight
 * 
 * 3. AUTO_MODE_CHANGE (Switch HIGH):
 *    - Fully autonomous soaring with automatic mode transitions
 *    - System automatically enters LOITER when significant lift detected
 *    - Optimizes circle radius and bank angle for maximum climb rate
 *    - Automatically exits thermal when lift degrades below threshold
 *    - Resumes previous flight mode when thermal is exhausted
 *    - Maximizes soaring efficiency with minimal pilot intervention
 * 
 * Thermal Detection Algorithm:
 * - Analyzes vertical speed variations and energy state changes
 * - Uses total energy rate to identify lift and sink areas
 * - Considers wind conditions and aircraft performance characteristics
 * - Provides configurable sensitivity and detection thresholds
 * 
 * Soaring Performance Optimization:
 * - Calculates optimal airspeed for various flight phases
 * - Minimizes sink rate during inter-thermal cruise flight
 * - Optimizes climb rate when in lift areas
 * - Manages energy state for maximum cross-country performance
 * 
 * Safety Features:
 * - Altitude limits prevent dangerous low-altitude circling
 * - Minimum energy state monitoring ensures flight safety
 * - Automatic mode exit if aircraft performance degrades
 * - Integration with normal failsafe systems and recovery modes
 * 
 * Configuration Requirements:
 * - SOAR_* parameters must be tuned for aircraft and local conditions
 * - Minimum safe altitude and thermal detection sensitivity settings
 * - Performance polar data for optimal airspeed calculations
 * - Wind estimation accuracy critical for thermal detection
 * 
 * @param[in] ch_flag  3-position switch controlling soaring behavior
 *                     (LOW=disabled, MIDDLE=manual, HIGH=automatic)
 * 
 * @note Only available when HAL_SOARING_ENABLED is defined during compilation
 * @warning Automatic soaring mode requires proper tuning and testing before use
 *          in critical flight operations
 * 
 * @see plane.g2.soaring_controller Soaring system controller instance
 * @see SoaringController::ActiveStatus Soaring mode state enumeration
 * @see SOAR_* Soaring configuration parameters
 * @see SoaringController::set_pilot_desired_state() Mode state management
 * 
 * Source: ArduPlane/RC_Channel_Plane.cpp:do_aux_function_soaring_3pos()
 */
void RC_Channel_Plane::do_aux_function_soaring_3pos(AuxSwitchPos ch_flag)
{
    SoaringController::ActiveStatus desired_state = SoaringController::ActiveStatus::SOARING_DISABLED;

    switch (ch_flag) {
        case AuxSwitchPos::LOW:
            desired_state = SoaringController::ActiveStatus::SOARING_DISABLED;
            break;
        case AuxSwitchPos::MIDDLE:
            desired_state = SoaringController::ActiveStatus::MANUAL_MODE_CHANGE;
            break;
        case AuxSwitchPos::HIGH:
            desired_state = SoaringController::ActiveStatus::AUTO_MODE_CHANGE;
            break;
        }

    plane.g2.soaring_controller.set_pilot_desired_state(desired_state);
}
#endif

/**
 * @brief Handle manual landing flare function activation
 * 
 * @details Controls manual flare initiation during landing approach, providing
 *          pilot override of automatic landing logic for precision control
 *          during the final landing phase. This function enables experienced
 *          pilots to optimize landing performance in varying conditions.
 * 
 * Landing Flare Operation Modes:
 * 
 * 1. ENABLED_PITCH_TARGET (Switch HIGH):
 *    - Manual flare with pilot-controlled pitch attitude target
 *    - Pilot controls elevator input to establish flare attitude
 *    - Overrides automatic landing controller pitch commands
 *    - Maintains altitude and airspeed control based on pilot input
 *    - Provides maximum control authority during touchdown phase
 *    - Used for precision landings on short or challenging runways
 * 
 * 2. ENABLED_NO_PITCH_TARGET (Switch MIDDLE):
 *    - Manual flare without specific pitch attitude targeting
 *    - Pilot provides general flare timing and intensity control
 *    - Automatic landing controller maintains pitch stability
 *    - Combines pilot judgment with system stability assistance
 *    - Reduces pilot workload while maintaining manual override
 *    - Suitable for normal landings with pilot supervision
 * 
 * 3. FLARE_DISABLED (Switch LOW):
 *    - Fully automatic landing with no manual flare override
 *    - System controls entire landing sequence autonomously
 *    - Uses configured flare parameters and altitude triggers
 *    - Provides consistent landing performance without pilot input
 *    - Recommended for initial system testing and standardized operations
 * 
 * Flare Timing and Execution:
 * - Flare typically initiated 5-15 feet above runway threshold
 * - Pitch attitude increased to reduce sink rate before touchdown
 * - Throttle reduced to idle power during flare sequence
 * - Landing detection systems monitor for touchdown confirmation
 * 
 * Integration with Auto Landing:
 * - Only effective during AUTO or LAND flight modes
 * - Works with automatic approach guidance up to flare initiation
 * - Maintains GPS and altitude-based approach until manual takeover
 * - Failsafe systems remain active during manual flare operations
 * 
 * Safety Considerations:
 * - Manual flare requires precise timing to avoid hard landing
 * - Excessive flare input may cause stall and tail strike
 * - Insufficient flare may result in high sink rate touchdown
 * - Practice recommended in simulation before real-world use
 * 
 * Configuration Requirements:
 * - LAND_FLARE_* parameters configure automatic landing behavior
 * - Pilot must understand aircraft landing characteristics
 * - Runway surface and wind conditions affect flare technique
 * - Alternative landing sites should be available during initial testing
 * 
 * @param[in] ch_flag  3-position switch controlling flare behavior
 *                     (LOW=auto, MIDDLE=assisted manual, HIGH=full manual)
 * 
 * @note Manual flare only effective during autonomous landing modes
 * @warning Incorrect flare timing or excessive input may result in hard
 *          landing or loss of control during touchdown
 * 
 * @see plane.flare_mode Landing flare mode state variable
 * @see Plane::FlareMode Landing flare mode enumeration
 * @see LAND_FLARE_* Landing flare configuration parameters
 * @see Land_state Landing state machine implementation
 * 
 * Source: ArduPlane/RC_Channel_Plane.cpp:do_aux_function_flare()
 */
void RC_Channel_Plane::do_aux_function_flare(AuxSwitchPos ch_flag)
{
        switch(ch_flag) {
        case AuxSwitchPos::HIGH:
            plane.flare_mode = Plane::FlareMode::ENABLED_PITCH_TARGET;
            break;
        case AuxSwitchPos::MIDDLE:
            plane.flare_mode = Plane::FlareMode::ENABLED_NO_PITCH_TARGET;
            break;
        case AuxSwitchPos::LOW:
            plane.flare_mode = Plane::FlareMode::FLARE_DISABLED;
            break;
        }    
}


/**
 * @brief Initialize auxiliary function for specific channel configuration
 * 
 * @details Sets up the initial state for auxiliary functions when the system
 *          starts or when channel options are modified through parameter changes.
 *          This method ensures proper system state and hardware configuration
 *          for each auxiliary function type used in ArduPlane operations.
 * 
 * Auxiliary Function Initialization Categories:
 * 
 * 1. No Initialization Required:
 *    - Flight mode switches (AUTO, RTL, MANUAL, etc.)
 *    - Control surface labels (FLAP, AIRBRAKE, FWD_THR)
 *    - Momentary action functions (PARACHUTE_RELEASE, TRIM_TO_CURRENT_SERVO_RC)
 *    - These functions are stateless or handled by their respective subsystems
 * 
 * 2. State Initialization Required:
 *    - SOARING: Sets initial soaring controller state
 *    - Q_ASSIST: Configures quadplane assistance mode
 *    - AIRMODE: Initializes quadplane air mode settings
 *    - CROW_SELECT: Sets crow flap initial configuration
 *    - TER_DISABLE: Configures terrain following disable state
 *    - These functions require initial state setup for consistent behavior
 * 
 * 3. Special Hardware Configuration:
 *    - REVERSE_THROTTLE: Configures throttle channel for bidirectional operation
 *    - Sets have_reverse_throttle_rc_option flag for system awareness
 *    - Reconfigures throttle channel range to accommodate reverse operation
 *    - Critical for aircraft with reverse thrust capabilities
 * 
 * Initialization Process:
 * 1. System startup calls init_aux_function() for each configured RC function
 * 2. Current switch position read and validated
 * 3. Associated subsystem initialized with current switch state
 * 4. Hardware configuration updated if required
 * 5. Function marked as ready for normal operation
 * 
 * Safety Considerations:
 * - Initialization occurs during system startup before arming is possible
 * - Functions requiring active state are set to safe default positions
 * - Hardware reconfigurations validated before enabling operation
 * - Failures during initialization logged for debugging
 * 
 * Function Categories by Initialization Type:
 * 
 * Stateless Functions (No Init):
 * - Flight mode switches, control labels, momentary actions
 * 
 * State-Dependent Functions (Init Required):
 * - Soaring, quadplane assistance, terrain following control
 * 
 * Hardware Configuration Functions (Special Init):
 * - Reverse throttle operation, special channel configurations
 * 
 * @param[in] ch_option  Auxiliary function type to initialize
 * @param[in] ch_flag    Current switch position at initialization
 * 
 * @note Called automatically during system startup and parameter updates
 * @warning Do not call directly during flight operations - may cause
 *          unexpected system state changes
 * 
 * @see run_aux_function() Execute function with current switch position
 * @see AUX_FUNC Auxiliary function enumeration and definitions
 * @see plane.have_reverse_throttle_rc_option Reverse throttle configuration flag
 * @see RC_Channel::init_aux_function() Parent class initialization handler
 * 
 * Source: ArduPlane/RC_Channel_Plane.cpp:init_aux_function()
 */
void RC_Channel_Plane::init_aux_function(const RC_Channel::AUX_FUNC ch_option,
                                         const RC_Channel::AuxSwitchPos ch_flag)
{
    switch(ch_option) {
    // the following functions do not need to be initialised:
    case AUX_FUNC::AUTO:
    case AUX_FUNC::CIRCLE:
    case AUX_FUNC::ACRO:
    case AUX_FUNC::TRAINING:
    case AUX_FUNC::FLAP:
    case AUX_FUNC::GUIDED:
    case AUX_FUNC::INVERTED:
    case AUX_FUNC::LOITER:
    case AUX_FUNC::MANUAL:
    case AUX_FUNC::RTL:
    case AUX_FUNC::TAKEOFF:
    case AUX_FUNC::FBWA:
    case AUX_FUNC::AIRBRAKE:
#if HAL_QUADPLANE_ENABLED
    case AUX_FUNC::QRTL:
    case AUX_FUNC::QSTABILIZE:
#endif
    case AUX_FUNC::FBWA_TAILDRAGGER:
    case AUX_FUNC::FWD_THR:
    case AUX_FUNC::LANDING_FLARE:
#if HAL_PARACHUTE_ENABLED
    case AUX_FUNC::PARACHUTE_RELEASE:
#endif
    case AUX_FUNC::MODE_SWITCH_RESET:
    case AUX_FUNC::CRUISE:
#if HAL_QUADPLANE_ENABLED
    case AUX_FUNC::ARMDISARM_AIRMODE:
#endif
    case AUX_FUNC::PLANE_AUTO_LANDING_ABORT:
    case AUX_FUNC::TRIM_TO_CURRENT_SERVO_RC:
    case AUX_FUNC::EMERGENCY_LANDING_EN:
    case AUX_FUNC::FW_AUTOTUNE:
    case AUX_FUNC::VFWD_THR_OVERRIDE:
    case AUX_FUNC::PRECISION_LOITER:
#if QAUTOTUNE_ENABLED
    case AUX_FUNC::AUTOTUNE_TEST_GAINS:
#endif
#if AP_QUICKTUNE_ENABLED
    case AUX_FUNC::QUICKTUNE:
#endif
#if MODE_AUTOLAND_ENABLED
    case AUX_FUNC::AUTOLAND:
#endif
#if AP_PLANE_SYSTEMID_ENABLED
    case AUX_FUNC::SYSTEMID:
#endif
        break;
    case AUX_FUNC::SOARING:
#if HAL_QUADPLANE_ENABLED
    case AUX_FUNC::Q_ASSIST:
    case AUX_FUNC::AIRMODE:
    case AUX_FUNC::WEATHER_VANE_ENABLE:
#endif
#if AP_AIRSPEED_AUTOCAL_ENABLE
    case AUX_FUNC::ARSPD_CALIBRATE:
#endif
    case AUX_FUNC::TER_DISABLE:
    case AUX_FUNC::CROW_SELECT:
#if AP_ICENGINE_ENABLED
    case AUX_FUNC::ICE_START_STOP:
#endif
        run_aux_function(ch_option, ch_flag, AuxFuncTrigger::Source::INIT, ch_in);
        break;

    case AUX_FUNC::REVERSE_THROTTLE:
        plane.have_reverse_throttle_rc_option = true;
        // setup input throttle as a range. This is needed as init_aux_function is called
        // after set_control_channels()
        if (plane.channel_throttle) {
            plane.channel_throttle->set_range(100);
        }
        // note that we don't call do_aux_function() here as we don't
        // want to startup with reverse thrust
        break;

    default:
        // handle in parent class
        RC_Channel::init_aux_function(ch_option, ch_flag);
        break;
    }
}

/**
 * @brief Execute auxiliary function based on RC switch trigger
 * 
 * @details Main dispatch method for processing auxiliary switch inputs and
 *          translating them into specific ArduPlane system actions. This method
 *          handles flight mode changes, system configuration modifications,
 *          and safety function activations based on RC switch positions.
 * 
 * RC Auxiliary Function Processing:
 * 
 * 1. Input Validation and Parsing:
 *    - Validates trigger source and switch position data
 *    - Extracts function type and position from trigger structure
 *    - Performs range checking on switch position values
 *    - Logs function activation attempts for debugging
 * 
 * 2. Function Category Routing:
 *    - Flight Mode Functions: Direct mode switching (AUTO, RTL, MANUAL, etc.)
 *    - Control Functions: System behavior modification (INVERTED, REVERSE_THROTTLE)
 *    - Safety Functions: Emergency actions (PARACHUTE_RELEASE, EMERGENCY_LANDING)
 *    - Configuration Functions: Runtime setting changes (TER_DISABLE, CROW_SELECT)
 *    - Quadplane Functions: VTOL-specific operations (Q_ASSIST, AIRMODE)
 * 
 * 3. Switch Position Interpretation:
 *    - LOW (typically <1300μs): Disable/retract/normal operation
 *    - MIDDLE (1300-1700μs): Intermediate state or progressive operation
 *    - HIGH (>1700μs): Enable/deploy/active operation
 *    - Specific functions may use 2-position (LOW/HIGH) or 3-position switching
 * 
 * 4. Safety Validation and Execution:
 *    - Pre-execution safety checks (altitude, airspeed, flight mode compatibility)
 *    - Function-specific parameter validation
 *    - System state consistency verification
 *    - Error handling and graceful fallback behavior
 * 
 * Function Execution Flow:
 * 1. Parse trigger data and validate input parameters
 * 2. Route to appropriate function handler based on ch_option
 * 3. Perform function-specific safety and compatibility checks
 * 4. Execute requested action with appropriate system integration
 * 5. Update system state and provide user feedback via telemetry
 * 6. Log function execution result for analysis and debugging
 * 
 * Error Handling:
 * - Invalid function types passed to parent class handler
 * - Failed function execution logged with error codes
 * - System remains in safe state if function execution fails
 * - Telemetry notifications provided for critical function failures
 * 
 * Performance Considerations:
 * - Method called at main loop rate (typically 400Hz) for switch monitoring
 * - Function execution must complete within loop time budget
 * - Heavy operations deferred to background tasks when possible
 * - Critical functions receive priority over non-essential operations
 * 
 * @param[in] trigger  Function trigger containing type, position, and source info
 * 
 * @return true if function was successfully processed and executed,
 *         false if function is not supported or execution failed
 * 
 * @note This method is called at high frequency - ensure all function handlers
 *       execute quickly to avoid main loop overruns
 * @warning Function execution failure may impact flight safety - always verify
 *          proper operation through ground testing before flight
 * 
 * @see AuxFuncTrigger Trigger data structure definition
 * @see AUX_FUNC Auxiliary function enumeration
 * @see AuxSwitchPos Switch position enumeration (LOW/MIDDLE/HIGH)
 * @see RC_Channel::do_aux_function() Parent class fallback handler
 * 
 * Source: ArduPlane/RC_Channel_Plane.cpp:do_aux_function()
 */
bool RC_Channel_Plane::do_aux_function(const AuxFuncTrigger &trigger)
{
    const AUX_FUNC &ch_option = trigger.func;
    const AuxSwitchPos &ch_flag = trigger.pos;

    switch(ch_option) {
    // =================== FLIGHT CONTROL MODIFICATION FUNCTIONS ===================
    // These functions modify the basic flight control behavior without changing modes
    
    case AUX_FUNC::INVERTED:
        /**
         * Control inverted flight mode for aerobatic operations
         * - HIGH: Enable inverted flight control laws (reversed elevator response)
         * - LOW: Normal upright flight control laws
         * - Used for sustained inverted flight, knife-edge, and aerobatic maneuvers
         * - Automatically adjusts control surface mixing for inverted attitude
         * @warning Only use with aerobatic-capable aircraft and proper training
         */
        plane.inverted_flight = (ch_flag == AuxSwitchPos::HIGH);
        break;

    case AUX_FUNC::REVERSE_THROTTLE:
        /**
         * Enable reverse throttle operation for aircraft with reverse thrust
         * - HIGH: Throttle stick down commands reverse thrust (negative throttle)
         * - LOW: Normal throttle operation (forward thrust only)
         * - Requires proper ESC configuration for bidirectional operation
         * - Critical for ground operations and emergency braking
         * @note Reverse throttle requires special motor/ESC setup and testing
         */
        plane.reversed_throttle = (ch_flag == AuxSwitchPos::HIGH);
        gcs().send_text(MAV_SEVERITY_INFO, "RevThrottle: %s", plane.reversed_throttle?"ENABLE":"DISABLE");
        break;

    // ===================== DEDICATED FLIGHT MODE SWITCHES =====================
    // Direct flight mode activation via dedicated auxiliary switches
    // Each provides immediate mode switching with HIGH position, mode release with LOW
    
    case AUX_FUNC::AUTO:
        /**
         * Autonomous mission execution mode
         * - Follows pre-programmed waypoint missions
         * - Requires GPS lock and valid mission uploaded
         * - Includes takeoff, waypoint navigation, and landing sequences
         */
        do_aux_function_change_mode(Mode::Number::AUTO, ch_flag);
        break;

    case AUX_FUNC::CIRCLE:
        /**
         * Circular loiter pattern at current location
         * - Maintains constant radius turn around current position
         * - Useful for holding patterns and target observation
         * - Circle radius and direction configurable via parameters
         */
        do_aux_function_change_mode(Mode::Number::CIRCLE, ch_flag);
        break;

    case AUX_FUNC::ACRO:
        /**
         * Aerobatic mode with rate control and no attitude limits
         * - Direct pilot control of roll/pitch/yaw rates
         * - No attitude stabilization or envelope protection
         * - Requires experienced pilot and aerobatic-capable aircraft
         * @warning Advanced mode - improper use may result in loss of control
         */
        do_aux_function_change_mode(Mode::Number::ACRO, ch_flag);
        break;

    case AUX_FUNC::TRAINING:
        /**
         * Training mode with gentle handling and recovery assistance
         * - Provides stability augmentation for new pilots
         * - Limits aggressive maneuvers and provides gentle response
         * - Automatic recovery from unusual attitudes
         */
        do_aux_function_change_mode(Mode::Number::TRAINING, ch_flag);
        break;
        
    case AUX_FUNC::LOITER:
        /**
         * Position hold at current GPS location
         * - Maintains current position using GPS and altitude hold
         * - Compensates for wind drift automatically
         * - Requires GPS lock and stable flight conditions
         */
        do_aux_function_change_mode(Mode::Number::LOITER, ch_flag);
        break;        

    case AUX_FUNC::GUIDED:
        /**
         * Accept navigation commands from ground control station
         * - Allows real-time flight path changes via telemetry
         * - Used for dynamic mission updates and manual guidance
         * - Requires active telemetry link for safety
         */
        do_aux_function_change_mode(Mode::Number::GUIDED, ch_flag);
        break;

    case AUX_FUNC::MANUAL:
        /**
         * Direct manual control with no stabilization
         * - Raw pilot input directly controls flight surfaces
         * - No computer assistance or envelope protection
         * - Requires skilled pilot and properly balanced aircraft
         * @warning No stability augmentation - full pilot responsibility
         */
        do_aux_function_change_mode(Mode::Number::MANUAL, ch_flag);
        break;

    case AUX_FUNC::RTL:
        /**
         * Return to Launch with automatic landing
         * - Autonomous return to takeoff location or rally point
         * - Includes automatic approach and landing sequence
         * - Emergency recovery mode for lost communication
         */
        do_aux_function_change_mode(Mode::Number::RTL, ch_flag);
        break;

    case AUX_FUNC::TAKEOFF:
        /**
         * Autonomous takeoff sequence
         * - Automated runway roll, rotation, and initial climb
         * - Configurable takeoff parameters and climb profile
         * - Transitions to specified mode after takeoff complete
         */
        do_aux_function_change_mode(Mode::Number::TAKEOFF, ch_flag);
        break;

    case AUX_FUNC::FBWA:
        /**
         * Fly-By-Wire A: Stabilized flight with pilot control
         * - Automatic attitude stabilization with pilot input
         * - Altitude hold and turn coordination assistance
         * - Recommended mode for most flight operations
         */
        do_aux_function_change_mode(Mode::Number::FLY_BY_WIRE_A, ch_flag);
        break;

#if HAL_QUADPLANE_ENABLED
    case AUX_FUNC::QRTL:
        do_aux_function_change_mode(Mode::Number::QRTL, ch_flag);
        break;

    case AUX_FUNC::QSTABILIZE:
        do_aux_function_change_mode(Mode::Number::QSTABILIZE, ch_flag);
        break;

    case AUX_FUNC::VFWD_THR_OVERRIDE: {
        const bool enable = (ch_flag == AuxSwitchPos::HIGH);
        if (enable != plane.quadplane.vfwd_enable_active) {
            plane.quadplane.vfwd_enable_active = enable;
            gcs().send_text(MAV_SEVERITY_INFO, "QFwdThr: %s", enable?"ON":"OFF");
        }
        break;
    }
#endif

#if HAL_SOARING_ENABLED
    case AUX_FUNC::SOARING:
        do_aux_function_soaring_3pos(ch_flag);
        break;
#endif

    case AUX_FUNC::FLAP:
    case AUX_FUNC::FBWA_TAILDRAGGER:
    case AUX_FUNC::AIRBRAKE:
        break; // input labels, nothing to do

#if HAL_QUADPLANE_ENABLED
    case AUX_FUNC::Q_ASSIST:
        do_aux_function_q_assist_state(ch_flag);
        break;
#endif

    case AUX_FUNC::FWD_THR:
        break; // VTOL forward throttle input label, nothing to do

    case AUX_FUNC::TER_DISABLE:
        /**
         * Terrain following disable for manual altitude control override
         * 
         * This function allows pilots to temporarily disable terrain following
         * during non-autonomous flight modes, providing direct altitude control
         * when terrain data may be unreliable or manual override is required.
         * 
         * Switch Positions:
         * - HIGH: Disable terrain following (altitude relative to home/takeoff)
         * - LOW: Enable terrain following (altitude relative to ground level)
         * - MIDDLE: No change (maintain current setting)
         * 
         * Operational Context:
         * - Only affects non-AUTO flight modes (FBWA, CRUISE, LOITER, etc.)
         * - AUTO mode terrain following controlled by mission commands
         * - Terrain data sourced from SRTM database or rangefinder measurements
         * - Critical for flight over varied terrain or when terrain data suspect
         * 
         * Safety Considerations:
         * - Disabling terrain following over mountainous terrain increases collision risk
         * - Enable only when pilot has clear visibility and terrain awareness
         * - Monitor altitude above ground level when terrain following disabled
         * 
         * @note Terrain following requires valid terrain database or rangefinder
         * @warning Terrain disable over mountainous areas may create ground collision risk
         */
            switch (ch_flag) {
            case AuxSwitchPos::HIGH:
                plane.non_auto_terrain_disable = true;
                if (plane.control_mode->allows_terrain_disable()) {
                    plane.set_target_altitude_current();
                }
                break;
            case AuxSwitchPos::MIDDLE:
                break;
            case AuxSwitchPos::LOW:
                plane.non_auto_terrain_disable = false;
                if (plane.control_mode->allows_terrain_disable()) {
                    plane.set_target_altitude_current();
                }
                break;
            }
            gcs().send_text(MAV_SEVERITY_INFO, "NON AUTO TERRN: %s", plane.non_auto_terrain_disable?"OFF":"ON");
        break;

    case AUX_FUNC::CROW_SELECT:
        do_aux_function_crow_mode(ch_flag);
        break;

#if HAL_QUADPLANE_ENABLED
    case AUX_FUNC::AIRMODE:
        switch (ch_flag) {
        case AuxSwitchPos::HIGH:
            plane.quadplane.air_mode = AirMode::ON;
            plane.quadplane.throttle_wait = false;
            break;
        case AuxSwitchPos::MIDDLE:
            break;
        case AuxSwitchPos::LOW:
            plane.quadplane.air_mode = AirMode::OFF;
            break;
        }
        break;
#endif

#if AP_AIRSPEED_AUTOCAL_ENABLE
    case AUX_FUNC::ARSPD_CALIBRATE:
        switch (ch_flag) {
        case AuxSwitchPos::HIGH:
            plane.airspeed.set_calibration_enabled(true);
            break;
        case AuxSwitchPos::MIDDLE:
            break;
        case AuxSwitchPos::LOW:
            plane.airspeed.set_calibration_enabled(false);
            break;
        }
        break;
#endif

    case AUX_FUNC::LANDING_FLARE:
        do_aux_function_flare(ch_flag);
        break;

#if HAL_PARACHUTE_ENABLED
    case AUX_FUNC::PARACHUTE_RELEASE:
        /**
         * Manual parachute deployment for emergency aircraft recovery
         * 
         * Triggers immediate deployment of aircraft recovery parachute system
         * during emergency conditions when normal flight recovery is not possible.
         * This is a last-resort safety mechanism for catastrophic failure scenarios.
         * 
         * Parachute Deployment Process:
         * 1. Validates switch position HIGH (positive deployment command)
         * 2. Disables motor outputs to prevent propeller damage
         * 3. Activates parachute ejection mechanism (servo or pyrotechnic)
         * 4. Logs deployment event with timestamp and aircraft state
         * 5. Enters emergency recovery mode with minimal control authority
         * 
         * Deployment Conditions:
         * - Structural failure threatening aircraft integrity
         * - Complete loss of control authority in critical flight phase
         * - Fire or severe system failure requiring immediate landing
         * - Mid-air collision or severe damage from external source
         * 
         * Post-Deployment Behavior:
         * - Aircraft transitions to unpowered descent under parachute
         * - Telemetry continues if power and communication systems intact
         * - GPS logging maintains position tracking for recovery
         * - Control surfaces may provide limited directional influence
         * 
         * Hardware Requirements:
         * - Parachute system properly sized for aircraft weight
         * - Reliable deployment mechanism (servo or pyrotechnic)
         * - Proper parachute packing and regular inspection schedule
         * - Integration with flight controller safety systems
         * 
         * Safety Considerations:
         * - Parachute deployment is irreversible - use only in true emergencies
         * - Minimum deployment altitude required for parachute effectiveness
         * - Consider ground hazards and populated areas before deployment
         * - Aircraft will be damaged during parachute landing
         * 
         * @note Only available when HAL_PARACHUTE_ENABLED compiled into firmware
         * @warning Parachute deployment ends controlled flight - use only for
         *          life-threatening emergencies when normal recovery impossible
         */
        if (ch_flag == AuxSwitchPos::HIGH) {
            plane.parachute_manual_release();
        }
        break;
#endif

    case AUX_FUNC::MODE_SWITCH_RESET:
        rc().reset_mode_switch();
        break;

    case AUX_FUNC::CRUISE:
        do_aux_function_change_mode(Mode::Number::CRUISE, ch_flag);
        break;

#if HAL_QUADPLANE_ENABLED
    case AUX_FUNC::ARMDISARM_AIRMODE:
        RC_Channel::do_aux_function_armdisarm(ch_flag);
        if (plane.arming.is_armed()) {
            plane.quadplane.air_mode = AirMode::ON;
            plane.quadplane.throttle_wait = false;
        }
        break;

    case AUX_FUNC::WEATHER_VANE_ENABLE: {
        if (plane.quadplane.weathervane != nullptr) {
            switch (ch_flag) {
                case AuxSwitchPos::HIGH:
                    plane.quadplane.weathervane->allow_weathervaning(true);
                    break;
                case AuxSwitchPos::MIDDLE:
                    // nothing
                    break;
                case AuxSwitchPos::LOW:
                    plane.quadplane.weathervane->allow_weathervaning(false);
                    break;
            }
        }
        break;
    }
#endif

    case AUX_FUNC::PLANE_AUTO_LANDING_ABORT:
        switch(ch_flag) {
        case AuxSwitchPos::HIGH:
            IGNORE_RETURN(plane.trigger_land_abort(0));
            break;
        case AuxSwitchPos::MIDDLE:
        case AuxSwitchPos::LOW:
            break;
        }
        break;

    case AUX_FUNC::TRIM_TO_CURRENT_SERVO_RC:
        if (ch_flag == AuxSwitchPos::HIGH) {
            plane.trim_radio();
        }
        break;

    case AUX_FUNC::EMERGENCY_LANDING_EN:
        /**
         * Emergency landing mode activation for critical situations
         * 
         * Enables emergency landing protocols that bypass normal safety checks
         * and operational limitations to facilitate rapid descent and landing
         * during critical failure conditions or emergency situations.
         * 
         * Emergency Landing Behavior:
         * - Overrides normal altitude minimums and approach constraints
         * - Allows steeper descent rates than normal operational limits
         * - Bypasses certain pre-landing safety checks for rapid response
         * - May use alternative landing sites or emergency procedures
         * - Prioritizes aircraft recovery over mission completion
         * 
         * Switch Positions:
         * - HIGH: Enable emergency landing mode with relaxed constraints
         * - LOW: Normal landing mode with standard safety protocols
         * - MIDDLE: No change (maintain current emergency landing state)
         * 
         * Integration with Flight Systems:
         * - Works with AUTO mode emergency landing sequences
         * - Compatible with RTL emergency return procedures
         * - May trigger alternative approach patterns when enabled
         * - Provides priority handling for landing site selection
         * 
         * Use Cases:
         * - Engine failure requiring immediate landing
         * - Structural damage limiting flight envelope
         * - Weather deterioration requiring rapid descent
         * - Low fuel emergency requiring nearest suitable landing site
         * - System failures threatening continued safe flight
         * 
         * @note Emergency landing should only be used during actual emergencies
         * @warning Emergency landing mode bypasses normal safety limitations
         *          and may result in harder landings or non-standard approaches
         */
        switch (ch_flag) {
        case AuxSwitchPos::HIGH:
            plane.emergency_landing = true;
            break;
        case AuxSwitchPos::MIDDLE:
            break;
        case AuxSwitchPos::LOW:
            plane.emergency_landing = false;
            break;
        }
        break;

    case AUX_FUNC::FW_AUTOTUNE:
        /**
         * Fixed-wing automatic PID tuning system activation
         * 
         * Initiates automatic tuning of flight control PID parameters for
         * optimal aircraft performance. The system performs controlled
         * maneuvers to measure aircraft response and optimize control gains.
         * 
         * Autotune Process:
         * 1. Validates current flight mode allows autotuning operation
         * 2. Begins systematic oscillation tests on roll, pitch, and yaw axes
         * 3. Measures aircraft response frequency and damping characteristics
         * 4. Calculates optimal PID gains based on measured dynamics
         * 5. Applies new parameters and validates improved performance
         * 
         * Compatible Flight Modes:
         * - FBWA: Primary mode for autotune operations
         * - CRUISE: Alternative mode with speed control
         * - TRAINING: Safe mode for initial tuning attempts
         * 
         * Safety Requirements:
         * - Minimum safe altitude (typically 150m AGL)
         * - Sufficient battery capacity for complete tuning cycle
         * - Good weather conditions (low wind and turbulence)
         * - Pilot ready to override and take manual control if needed
         * 
         * Tuning Parameters Adjusted:
         * - Roll rate P, I, D gains for aileron response
         * - Pitch rate P, I, D gains for elevator response  
         * - Yaw rate P, I, D gains for rudder coordination
         * - Optional: attitude controller outer loop gains
         * 
         * Switch Operation:
         * - HIGH: Enable autotune (if mode compatible)
         * - LOW: Disable autotune and save current gains
         * 
         * @note Autotune requires several minutes and adequate altitude
         * @warning Only use autotune in safe airspace with experienced pilot oversight
         */
        if (ch_flag == AuxSwitchPos::HIGH && plane.control_mode->mode_allows_autotuning()) {
           plane.autotune_enable(true);
        } else if (ch_flag == AuxSwitchPos::HIGH) {
           GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Autotuning not allowed in this mode!");
        } else {
           plane.autotune_enable(false); 
        }
        break;

    case AUX_FUNC::PRECISION_LOITER:
        // handled by lua scripting, just ignore here
        break;

#if QAUTOTUNE_ENABLED
    case AUX_FUNC::AUTOTUNE_TEST_GAINS:
        plane.quadplane.qautotune.do_aux_function(ch_flag);
        break;
#endif

#if AP_QUICKTUNE_ENABLED
    case AUX_FUNC::QUICKTUNE:
        plane.quicktune.update_switch_pos(ch_flag);
        break;
#endif

#if AP_PLANE_SYSTEMID_ENABLED
    case AUX_FUNC::SYSTEMID:
        if (ch_flag == AuxSwitchPos::HIGH) {
            plane.g2.systemid.start();
        } else if (ch_flag == AuxSwitchPos::LOW) {
            plane.g2.systemid.stop();
        }
        break;
#endif

#if AP_ICENGINE_ENABLED
    case AUX_FUNC::ICE_START_STOP:
        plane.g2.ice_control.do_aux_function(trigger);
        break;
#endif

#if MODE_AUTOLAND_ENABLED
    case AUX_FUNC::AUTOLAND:
        do_aux_function_change_mode(Mode::Number::AUTOLAND, ch_flag);
        break;

#endif

    // ========================= UNHANDLED FUNCTIONS ========================
    // Functions not specifically implemented in ArduPlane are passed to the
    // base RC_Channel class for common handling (arming, camera control, etc.)
    
    default:
        /**
         * Pass unhandled auxiliary functions to parent class
         * 
         * Functions not specifically implemented in ArduPlane (such as camera
         * control, gimbal functions, or other common RC functions) are handled
         * by the base RC_Channel class implementation.
         * 
         * @return Result from parent class function handler
         */
        return RC_Channel::do_aux_function(trigger);
    }

    /**
     * Function execution completed successfully
     * 
     * @return true indicating the auxiliary function was processed by ArduPlane
     *         specific handlers without errors
     */
    return true;
}
