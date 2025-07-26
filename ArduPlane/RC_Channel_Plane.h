/**
 * @file RC_Channel_Plane.h
 * @brief ArduPlane RC channel interface and processing
 * 
 * @details This module provides ArduPlane-specific radio control channel
 *          handling, including auxiliary function mapping, flight mode switching,
 *          and failsafe detection. It extends the base RC_Channel framework
 *          with plane-specific behaviors for fixed-wing aircraft control.
 * 
 * The implementation supports standard PWM radio control inputs (typically
 * 1000-2000 microseconds) and provides mapping between RC stick/switch
 * positions and vehicle control functions.
 * 
 * @author ArduPilot Development Team
 * @copyright Copyright (c) 2024 ArduPilot.org. All rights reserved.
 * 
 * @see RC_Channel Base RC channel implementation
 * @see Mode Flight mode definitions and transitions
 * 
 * @note This module requires proper RC calibration through ground control
 *       station before first flight operations
 * @warning Incorrect RC channel mapping can result in loss of vehicle control
 */

#pragma once

#include <RC_Channel/RC_Channel.h>

/**
 * @class RC_Channel_Plane
 * @brief ArduPlane-specific RC channel implementation
 * 
 * @details Extends the base RC_Channel class with fixed-wing aircraft specific
 *          functionality including auxiliary function mapping, crow flaps,
 *          soaring mode control, and quadplane assistance modes.
 * 
 * This class handles the interpretation of RC channel inputs for ArduPlane,
 * translating PWM values into flight mode changes, auxiliary function triggers,
 * and control surface commands specific to fixed-wing aircraft operations.
 * 
 * Key Features:
 * - Flight mode switching via dedicated mode switch channel
 * - Auxiliary function mapping (flaps, landing gear, camera gimbal, etc.)
 * - Crow flap configuration for gliders and powered aircraft
 * - Soaring mode control for thermal flight assistance
 * - Quadplane transition and assistance mode control
 * - Flare function for precision landing control
 * 
 * @note RC channels must be calibrated with min/max/trim values before use
 * @warning Incorrect auxiliary function mapping can cause unexpected behavior
 * 
 * @see RC_Channel Base class for standard RC channel functionality
 * @see RC_Channels_Plane Multi-channel management class
 */
class RC_Channel_Plane : public RC_Channel
{

public:

protected:

    /**
     * @brief Initialize auxiliary function for specific channel option
     * 
     * @details Sets up the initial state for auxiliary functions when the
     *          system starts or when channel options are changed. This method
     *          is called during system initialization and parameter updates.
     * 
     * @param[in] ch_option  Auxiliary function type to initialize
     * @param[in] ch_flag    Initial switch position (LOW/MIDDLE/HIGH)
     * 
     * @note Called automatically during system startup
     * @warning Do not call directly during flight operations
     * 
     * @see AUX_FUNC Auxiliary function definitions
     * @see AuxSwitchPos Switch position enumeration
     */
    void init_aux_function(AUX_FUNC ch_option,
                           AuxSwitchPos ch_flag) override;

    /**
     * @brief Execute auxiliary function based on trigger conditions
     * 
     * @details Processes auxiliary function triggers including switch position
     *          changes, momentary button presses, and range-based activations.
     *          Routes function calls to appropriate plane-specific handlers.
     * 
     * @param[in] trigger  Trigger information including function type, switch
     *                     position, and activation source
     * 
     * @return true if function was successfully processed, false if function
     *         is not supported or execution failed
     * 
     * @note This method is called at main loop rate (typically 400Hz)
     * @warning Function execution should be fast to avoid loop overruns
     * 
     * @see AuxFuncTrigger Trigger data structure
     * @see do_aux_function_* Individual auxiliary function handlers
     */
    bool do_aux_function(const AuxFuncTrigger &trigger) override;

    /**
     * @brief Handle flight mode switch position changes
     * 
     * @details Called when the designated mode switch channel changes position,
     *          translating switch positions to flight mode numbers and
     *          initiating mode transitions with appropriate safety checks.
     * 
     * Flight mode mapping typically follows:
     * - Position 1: Manual or Stabilize mode
     * - Position 2: FBWA (Fly-By-Wire A) or intermediate mode
     * - Position 3: FBWB (Fly-By-Wire B) or advanced mode
     * - Position 4: Circle or loiter mode
     * - Position 5: RTL (Return to Launch) mode
     * - Position 6: Auto mission mode
     * 
     * @param[in] new_pos  New mode switch position (1-6 for 6-position switch)
     * 
     * @note Mode switch channel is configured via FLTMODE_CH parameter
     * @warning Invalid mode numbers will result in no mode change
     * 
     * @see Mode Flight mode implementations
     * @see modeswitch_pos_t Mode switch position type
     */
    void mode_switch_changed(modeswitch_pos_t new_pos) override;

private:

    /**
     * @brief Handle auxiliary function for direct flight mode changes
     * 
     * @details Processes auxiliary switch inputs that directly trigger flight
     *          mode changes, bypassing the standard mode switch channel.
     *          Performs mode validation and safety checks before transition.
     * 
     * @param[in] number   Target flight mode number to activate
     * @param[in] ch_flag  Switch position triggering the change
     * 
     * @note Used for dedicated mode switches (e.g., RTL switch, Auto switch)
     * @warning Mode changes during critical flight phases may be restricted
     * 
     * @see Mode::Number Flight mode enumeration
     */
    void do_aux_function_change_mode(Mode::Number number,
                                     AuxSwitchPos ch_flag);

#if HAL_QUADPLANE_ENABLED
    /**
     * @brief Handle quadplane assistance mode control
     * 
     * @details Controls the quadplane Q_ASSIST functionality, enabling or
     *          disabling automatic quadplane motor assistance during forward
     *          flight when airspeed or attitude limits are exceeded.
     * 
     * @param[in] ch_flag  Switch position (LOW=disabled, HIGH=enabled)
     * 
     * @note Only available when HAL_QUADPLANE_ENABLED is defined
     * @warning Disabling Q_ASSIST at low airspeed may result in stall
     * 
     * @see QuadPlane Quadplane implementation class
     * @see Q_ASSIST_* Quadplane assistance parameters
     */
    void do_aux_function_q_assist_state(AuxSwitchPos ch_flag);
#endif

    /**
     * @brief Handle crow flap mode activation
     * 
     * @details Controls crow flap configuration for gliders and powered aircraft,
     *          deploying flaps and spoilers symmetrically for increased drag
     *          during approach and landing phases.
     * 
     * Crow flap operation:
     * - LOW: Crow flaps retracted (normal flight configuration)
     * - HIGH: Crow flaps deployed (high drag configuration)
     * 
     * @param[in] ch_flag  Switch position controlling crow flap deployment
     * 
     * @note Requires proper crow flap mixing configuration in parameters
     * @warning Sudden crow flap deployment may cause significant altitude loss
     * 
     * @see CROW_FLAP_* Crow flap configuration parameters
     * @see SRV_Channel Servo output channel management
     */
    void do_aux_function_crow_mode(AuxSwitchPos ch_flag);

    /**
     * @brief Handle 3-position soaring mode control
     * 
     * @details Controls autonomous soaring functionality with three operating
     *          modes for thermal flight assistance and energy management.
     * 
     * Soaring mode positions:
     * - LOW: Soaring disabled (normal flight control)
     * - MIDDLE: Soaring enabled with thermal detection
     * - HIGH: Forced thermal mode (continuous circling)
     * 
     * @param[in] ch_flag  3-position switch controlling soaring behavior
     * 
     * @note Requires soaring-capable aircraft configuration
     * @warning Forced thermal mode may interfere with mission execution
     * 
     * @see Soaring Autonomous soaring implementation
     * @see SOAR_* Soaring configuration parameters
     */
    void do_aux_function_soaring_3pos(AuxSwitchPos ch_flag);

    /**
     * @brief Handle landing flare function activation
     * 
     * @details Controls manual flare initiation during landing approach,
     *          overriding automatic landing logic to provide pilot control
     *          over the final landing phase.
     * 
     * @param[in] ch_flag  Switch position (HIGH=flare active, LOW=auto landing)
     * 
     * @note Only effective during AUTO or LAND flight modes
     * @warning Manual flare requires precise timing to avoid hard landing
     * 
     * @see Land_state Landing state machine implementation
     * @see LAND_FLARE_* Landing flare configuration parameters
     */
    void do_aux_function_flare(AuxSwitchPos ch_flag);
};

/**
 * @class RC_Channels_Plane
 * @brief ArduPlane RC channel collection and management
 * 
 * @details Manages the complete set of RC channels for ArduPlane, providing
 *          centralized access to individual channels, failsafe detection,
 *          and input validation. This class coordinates multiple RC_Channel_Plane
 *          instances and provides the primary interface for RC system status.
 * 
 * The class handles:
 * - RC receiver input validation and signal quality assessment
 * - Failsafe condition detection and reporting
 * - Mode switch reading and interpretation
 * - Arming channel identification and safety interlocks
 * - Channel configuration and calibration validation
 * 
 * RC Channel Configuration Requirements:
 * - Minimum 4 channels required (elevator, aileron, throttle, rudder)
 * - Channels 1-4 typically mapped to primary control surfaces
 * - Channel 5+ available for auxiliary functions and mode switching
 * - PWM range typically 1000-2000 microseconds with 1500μs center
 * 
 * Calibration Process:
 * 1. Set RC transmitter to default settings (no mixing, no expo)
 * 2. Move all sticks and switches to extreme positions
 * 3. Perform RC calibration through ground control station
 * 4. Verify proper channel mapping and direction
 * 5. Configure auxiliary function assignments
 * 
 * @note All RC channels must be properly calibrated before first flight
 * @warning RC failsafe configuration is critical for flight safety
 * 
 * @see RC_Channel_Plane Individual channel implementation
 * @see RC_Channel Base RC channel functionality
 */
class RC_Channels_Plane : public RC_Channels
{
public:

    /** 
     * @brief Array of plane-specific RC channel objects
     * @details Static array containing all RC channel instances for the aircraft
     */
    RC_Channel_Plane obj_channels[NUM_RC_CHANNELS];

    /**
     * @brief Get pointer to specific RC channel
     * 
     * @details Provides access to individual RC channel objects with bounds
     *          checking to prevent array overflow conditions.
     * 
     * @param[in] chan  Channel number (0-based indexing, 0-15 typical)
     * 
     * @return Pointer to RC_Channel_Plane object, or nullptr if channel
     *         number is out of range
     * 
     * @note Channel numbering is zero-based (channel 1 = index 0)
     * @warning Always check return value for nullptr before use
     * 
     * @see NUM_RC_CHANNELS Maximum channel count definition
     */
    RC_Channel_Plane *channel(const uint8_t chan) override {
        if (chan >= NUM_RC_CHANNELS) {
            return nullptr;
        }
        return &obj_channels[chan];
    }

    /**
     * @brief Check if RC system is in failsafe condition
     * 
     * @details Determines if the RC receiver has lost signal or is providing
     *          invalid data, indicating a potential failsafe condition that
     *          may require autonomous recovery actions.
     * 
     * Failsafe conditions include:
     * - No RC signal received for configured timeout period
     * - RC signal quality below acceptable threshold
     * - Throttle channel stuck at failsafe position
     * - Critical channels providing invalid PWM values
     * 
     * @return true if RC failsafe is active, false if RC signal is valid
     * 
     * @note Failsafe timeout configured via RC_OPTIONS parameter
     * @warning RC failsafe triggers automated recovery behaviors
     * 
     * @see RC_OPTIONS RC system configuration options
     * @see FS_SHORT_ACTN Short failsafe action parameter
     */
    bool in_rc_failsafe() const override;

    /**
     * @brief Check if RC input is valid and usable
     * 
     * @details Validates that RC receiver is providing consistent, properly
     *          formatted PWM signals within expected ranges for flight control.
     * 
     * Input validation checks:
     * - PWM values within 900-2100 microsecond range
     * - Consistent signal timing without excessive jitter
     * - All critical channels (1-4) providing valid data
     * - RC receiver reporting good signal quality
     * 
     * @return true if RC input is valid and safe to use for control,
     *         false if input is unreliable or missing
     * 
     * @note Called at high frequency during main control loop
     * @warning Invalid RC input may prevent arming or trigger failsafe
     * 
     * @see RC_Channel::is_valid() Individual channel validation
     */
    bool has_valid_input() const override;

    /**
     * @brief Get the designated arming channel
     * 
     * @details Returns pointer to the RC channel configured for arming/disarming
     *          control, or nullptr if no arming channel is configured.
     * 
     * @return Pointer to arming channel, or nullptr if arming via RC disabled
     * 
     * @note Arming channel configured via ARMING_CH parameter
     * @warning Arming channel must be properly configured for safe operation
     * 
     * @see ARMING_CH Arming channel selection parameter
     * @see AP_Arming Arming system implementation
     */
    RC_Channel *get_arming_channel(void) const override;

    /**
     * @brief Read and process mode switch channel
     * 
     * @details Reads the designated flight mode switch channel and processes
     *          any position changes, translating switch positions to flight
     *          mode requests with appropriate validation and safety checks.
     * 
     * @note Called periodically to detect mode switch changes
     * @warning Mode switch must be properly configured before flight
     * 
     * @see FLTMODE_CH Flight mode channel parameter
     * @see mode_switch_changed() Mode switch change handler
     */
    void read_mode_switch() override;

protected:

    /**
     * @brief Get flight mode channel number
     * 
     * @details Returns the RC channel number designated for flight mode
     *          switching, or -1 if no mode channel is configured.
     * 
     * @return Channel number (1-based) for mode switching, or -1 if disabled
     * 
     * @note This callback is not presently used on Plane - mode switching
     *       is handled directly through parameter-based channel mapping
     * @warning Legacy method maintained for interface compatibility
     * 
     * @see FLTMODE_CH Parameter-based mode channel configuration
     * @see read_mode_switch() Active mode switch processing method
     */
    int8_t flight_mode_channel_number() const override;

};
