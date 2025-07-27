/**
 * @file RC_Channel_Blimp.h
 * @brief ArduPilot Blimp RC Channel Management and Input Processing
 * 
 * @details This header defines the RC channel management system specifically designed for
 *          lighter-than-air blimp vehicles. It provides specialized input processing,
 *          auxiliary function handling, and failsafe management tailored to the unique
 *          flight characteristics and control requirements of blimps.
 *
 *          The implementation extends the base ArduPilot RC_Channel framework with
 *          blimp-specific features including:
 *          - Specialized flight mode switching for blimp operations
 *          - Air mode control for buoyancy and lift management
 *          - Custom auxiliary function mapping for blimp-specific payloads
 *          - Enhanced failsafe detection and response for safe operations
 *
 * @author ArduPilot Development Team
 * @see RC_Channel.h for base RC channel implementation
 * @see Blimp.h for main blimp vehicle implementation
 * @see Fins.h for blimp fin control systems
 */

#pragma once

#include <RC_Channel/RC_Channel.h>
#include "Fins.h"
#include "mode.h" //this includes Blimp.h which includes Fins.h

/**
 * @class RC_Channel_Blimp
 * @brief Blimp-specific RC channel implementation for input processing and control
 * 
 * @details This class extends the base RC_Channel functionality to provide specialized
 *          input processing and auxiliary function handling specifically designed for
 *          blimp vehicle operations. It manages the unique control requirements of
 *          lighter-than-air vehicles including buoyancy control, vectored thrust,
 *          and specialized flight modes.
 *
 *          Key features include:
 *          - Blimp-specific auxiliary function mapping and execution
 *          - Specialized mode switching logic for lighter-than-air operations
 *          - Air mode control for buoyancy and lift management
 *          - Custom input validation and scaling for blimp control surfaces
 *
 * @note This class inherits from RC_Channel and overrides methods to provide
 *       blimp-specific behavior while maintaining compatibility with the base
 *       ArduPilot RC channel framework.
 *
 * @warning Proper calibration of RC inputs is critical for safe blimp operation.
 *          Incorrect scaling or mapping can result in unexpected vehicle behavior
 *          or loss of control, particularly in air mode transitions.
 */
class RC_Channel_Blimp : public RC_Channel
{

public:

protected:

    /**
     * @brief Initialize auxiliary function handling for blimp-specific operations
     * 
     * @details Sets up auxiliary function configuration for the specified channel option,
     *          enabling blimp-specific features such as air mode control, specialized
     *          payload operations, and custom flight mode transitions. This method
     *          configures the initial state and validates compatibility with blimp
     *          vehicle requirements.
     *
     * @param[in] ch_option The auxiliary function type to initialize (e.g., mode switch,
     *                      air mode toggle, payload control)
     * @param[in] AuxSwitchPos Initial switch position for configuration validation
     *
     * @note This method is called during system initialization and when auxiliary
     *       function assignments are changed via parameter updates.
     *
     * @warning Invalid auxiliary function configurations can compromise blimp safety.
     *          Ensure proper validation of function assignments before flight operations.
     *
     * @see do_aux_function() for auxiliary function execution
     * @see AUX_FUNC enumeration for available function types
     */
    void init_aux_function(AUX_FUNC ch_option, AuxSwitchPos) override;

    /**
     * @brief Execute auxiliary function based on trigger conditions
     * 
     * @details Processes auxiliary function triggers and executes the corresponding
     *          blimp-specific actions. This includes mode changes, air mode transitions,
     *          payload operations, and other specialized functions unique to blimp
     *          operations. The method validates trigger conditions and ensures safe
     *          execution within current flight state constraints.
     *
     * @param[in] trigger Auxiliary function trigger containing function type, switch
     *                    position, and timing information for execution validation
     *
     * @return true if auxiliary function was successfully executed
     * @return false if execution failed due to invalid conditions or safety constraints
     *
     * @warning Auxiliary function execution during critical flight phases may affect
     *          vehicle stability. Some functions are inhibited during takeoff, landing,
     *          or emergency situations to maintain safe operation.
     *
     * @note Function execution is logged for post-flight analysis and debugging.
     *       Check system logs if unexpected auxiliary function behavior occurs.
     *
     * Usage Example:
     * @code
     * AuxFuncTrigger trigger = {AUX_FUNC_AIR_MODE, AuxSwitchPos::HIGH, 1000};
     * if (rc_channel->do_aux_function(trigger)) {
     *     gcs().send_text(MAV_SEVERITY_INFO, "Air mode activated");
     * } else {
     *     gcs().send_text(MAV_SEVERITY_WARNING, "Air mode activation failed");
     * }
     * @endcode
     *
     * @see init_aux_function() for function initialization
     * @see AuxFuncTrigger structure for trigger parameter details
     */
    bool do_aux_function(const AuxFuncTrigger &trigger) override;

private:

    /**
     * @brief Execute flight mode change via auxiliary function
     * 
     * @details Processes flight mode transitions initiated through auxiliary channel
     *          inputs, ensuring safe mode switching based on current vehicle state
     *          and operational constraints. This method validates the requested mode
     *          change against blimp-specific safety requirements and vehicle capabilities.
     *
     * @param[in] mode Target flight mode number (e.g., Mode::Number::LAND,
     *                 Mode::Number::LOITER, Mode::Number::MANUAL)
     * @param[in] ch_flag Channel switch position that triggered the mode change
     *                    (LOW, MIDDLE, HIGH)
     *
     * @warning Mode changes during critical flight phases may be restricted for safety.
     *          Some modes require specific pre-conditions (GPS lock, sensor health) to
     *          be met before activation. Invalid mode transitions will be rejected and
     *          logged as warnings.
     *
     * @note Mode change requests are validated against current vehicle state including:
     *       - Sensor health and availability
     *       - GPS position accuracy and lock status  
     *       - Battery voltage and remaining capacity
     *       - Critical system functionality status
     *
     * Usage Example:
     * @code
     * // Auxiliary switch in HIGH position requests LOITER mode
     * do_aux_function_change_mode(Mode::Number::LOITER, AuxSwitchPos::HIGH);
     * @endcode
     *
     * @see Mode::Number for available flight modes
     * @see do_aux_function() for general auxiliary function handling
     */
    void do_aux_function_change_mode(const Mode::Number mode,
                                     const AuxSwitchPos ch_flag);

    /**
     * @brief Control air mode activation and deactivation for blimp operations
     * 
     * @details Manages the specialized air mode functionality unique to blimp vehicles,
     *          which controls buoyancy compensation, lift management, and vectored thrust
     *          behavior. Air mode enables enhanced stability and precise positioning
     *          control by adjusting internal pressure and fin control algorithms.
     *
     * @param[in] ch_flag Channel switch position determining air mode state:
     *                    - LOW: Air mode disabled (standard atmospheric operation)
     *                    - MIDDLE: Transition state (not used for air mode)
     *                    - HIGH: Air mode enabled (enhanced buoyancy control)
     *
     * @warning Air mode transitions should only occur during stable flight conditions.
     *          Rapid transitions during turbulent conditions or near obstacles may
     *          cause temporary altitude variations or control instability until the
     *          system stabilizes in the new mode.
     *
     * @note Air mode affects multiple blimp subsystems including:
     *       - Buoyancy control system responsiveness
     *       - Fin deflection algorithms and mixing
     *       - Altitude hold performance and aggressiveness
     *       - Power consumption for active pressure management
     *
     * Usage Example (typical auxiliary switch configuration):
     * @code
     * // Configure auxiliary channel 7 for air mode control
     * // Channel HIGH = air mode ON, Channel LOW = air mode OFF
     * if (ch_flag == AuxSwitchPos::HIGH) {
     *     // Air mode activation - enhanced buoyancy control enabled
     *     do_aux_function_change_air_mode(ch_flag);
     * }
     * @endcode
     *
     * @see Fins.h for fin control system integration
     * @see Blimp buoyancy control parameters for configuration details
     */
    void do_aux_function_change_air_mode(const AuxSwitchPos ch_flag);

    /**
     * @brief Handle flight mode switch position changes with blimp-specific logic
     * 
     * @details Called automatically when the designated mode switch changes position,
     *          implementing blimp-specific mode transition logic and safety validation.
     *          This method ensures smooth transitions between flight modes while
     *          maintaining vehicle stability and operational safety.
     *
     * @param[in] new_pos New position of the mode switch (typically 3-position or
     *                    6-position switch mapping to different flight modes)
     *
     * @note This method is called by the RC input processing system whenever a change
     *       in the mode switch position is detected. The mapping between switch positions
     *       and flight modes is configured via the FLTMODE_CH parameter and individual
     *       FLTMODEx parameters.
     *
     * @warning Ensure proper mode switch calibration before flight operations. Incorrect
     *          calibration can result in unexpected mode changes or inability to access
     *          critical flight modes such as manual control or emergency landing.
     *
     * Mode Switch Configuration Example:
     * @code
     * // Typical 3-position switch mapping for blimp operations:
     * // Position 1 (LOW):    MANUAL mode - direct pilot control
     * // Position 2 (MIDDLE): LOITER mode - position hold with altitude
     * // Position 3 (HIGH):   AUTO mode - mission execution
     * @endcode
     *
     * @see RC_Channel::read_mode_switch() for switch position detection
     * @see Mode class implementations for available flight modes
     */
    void mode_switch_changed(modeswitch_pos_t new_pos) override;

};

/**
 * @class RC_Channels_Blimp
 * @brief Collection management class for all blimp RC channels and input validation
 * 
 * @details This class extends RC_Channels to provide comprehensive management of all
 *          RC input channels for blimp vehicles. It handles channel validation,
 *          failsafe detection, arming channel identification, and provides access
 *          to individual blimp-specific RC channel objects.
 *
 *          The class manages the complete RC input system including:
 *          - Multi-channel input validation and health monitoring
 *          - RC failsafe detection and response coordination
 *          - Channel mapping and configuration management
 *          - Integration with blimp flight mode selection system
 *
 * @note This class maintains an array of RC_Channel_Blimp objects, each providing
 *       blimp-specific functionality while inheriting base RC channel capabilities.
 *
 * @warning Proper RC system setup and calibration is critical for blimp safety.
 *          Invalid channel configuration or poor signal quality can result in
 *          unexpected vehicle behavior or loss of control.
 *
 * Integration Example:
 * @code
 * RC_Channels_Blimp* rc_channels = RC_Channels_Blimp::get_singleton();
 * if (rc_channels->has_valid_input()) {
 *     // Process normal RC input
 *     RC_Channel_Blimp* throttle_ch = rc_channels->channel(CH_3);
 *     int16_t throttle_input = throttle_ch->get_control_in();
 * } else if (rc_channels->in_rc_failsafe()) {
 *     // Handle RC failsafe condition
 *     gcs().send_text(MAV_SEVERITY_CRITICAL, "RC FAILSAFE - RTL activated");
 * }
 * @endcode
 */
class RC_Channels_Blimp : public RC_Channels
{
public:

    /**
     * @brief Validate RC input signal quality and channel availability
     * 
     * @details Performs comprehensive validation of RC input signals to determine
     *          if reliable control input is available from the pilot. This includes
     *          checking signal strength, channel data validity, update rates, and
     *          overall system health for safe blimp operation.
     *
     * @return true if RC input is valid and reliable for vehicle control
     * @return false if RC input is invalid, unreliable, or unavailable
     *
     * @note This method checks multiple criteria for input validity:
     *       - Signal strength above minimum threshold
     *       - Channel update rate within acceptable range
     *       - Critical channels (throttle, mode) providing valid data
     *       - No excessive signal noise or dropouts detected
     *
     * @warning Operating with invalid RC input can be extremely dangerous.
     *          The vehicle should enter failsafe mode immediately when this
     *          method returns false to prevent loss of control.
     *
     * Validation Criteria:
     * @code
     * // RC input is considered valid when:
     * // 1. Signal strength > minimum RSSI threshold
     * // 2. Channel update rate >= 10Hz (typical)
     * // 3. Throttle channel within 900-2100μs range
     * // 4. Mode channel providing stable readings
     * // 5. No communication timeouts in last 500ms
     * @endcode
     *
     * @see in_rc_failsafe() for failsafe condition detection
     * @see RC_Channel::get_radio_in() for individual channel validation
     */
    bool has_valid_input() const override;
    /**
     * @brief Determine if the system is in RC failsafe condition
     * 
     * @details Evaluates current RC system status to determine if a failsafe condition
     *          exists that requires autonomous safety actions. RC failsafe occurs when
     *          pilot control input is lost, degraded, or unreliable, necessitating
     *          automatic vehicle protection measures.
     *
     * @return true if RC failsafe condition is active (input lost or unreliable)
     * @return false if RC input is available and reliable for normal operation
     *
     * @warning When in RC failsafe, the vehicle will execute predetermined safety
     *          actions such as Return-to-Launch (RTL), emergency landing, or position
     *          hold depending on current flight mode and configuration parameters.
     *
     * @note RC failsafe detection considers multiple factors:
     *       - Signal loss timeout (configurable, typically 1-3 seconds)
     *       - Signal quality degradation below safe thresholds
     *       - Throttle channel indicating failsafe condition
     *       - Communication link health and stability
     *
     * Failsafe Trigger Conditions:
     * @code
     * // RC failsafe is triggered when:
     * // 1. No RC data received for > FS_TIMEOUT_SHORT (1-3 sec)
     * // 2. Throttle channel reads failsafe PWM value (~900μs)
     * // 3. Signal quality (RSSI) below FS_THR_VALUE threshold
     * // 4. Receiver reports failsafe status via protocol
     * @endcode
     *
     * @see has_valid_input() for general input validation
     * @see RC failsafe parameters (FS_THR_ENABLE, FS_TIMEOUT_SHORT, etc.)
     */
    bool in_rc_failsafe() const override;

    /**
     * @brief Get the RC channel designated for vehicle arming control
     * 
     * @details Returns a pointer to the RC channel configured for vehicle arming
     *          and disarming operations. This channel provides pilot control over
     *          the vehicle's armed state, enabling motor activation and safety
     *          system management through dedicated switch or stick position.
     *
     * @return Pointer to the RC channel configured for arming control
     * @return nullptr if no arming channel is configured or available
     *
     * @note The arming channel is typically configured via the RCx_OPTION parameter
     *       set to auxiliary function 153 (ARM/DISARM). Common configurations include:
     *       - Dedicated toggle switch for arm/disarm control
     *       - Momentary switch requiring specific stick positions
     *       - Combined with other safety interlocks and pre-arm checks
     *
     * @warning The arming channel should be configured to prevent accidental activation.
     *          Ensure proper switch placement and pilot training to avoid unintended
     *          motor startup during ground handling or maintenance operations.
     *
     * Configuration Example:
     * @code
     * // Configure RC channel 7 as arming channel:
     * // RC7_OPTION = 153 (ARM/DISARM function)
     * // Switch HIGH = ARM, Switch LOW = DISARM
     * 
     * RC_Channel* arming_ch = rc_channels->get_arming_channel();
     * if (arming_ch != nullptr) {
     *     AuxSwitchPos pos = arming_ch->get_aux_switch_pos();
     *     if (pos == AuxSwitchPos::HIGH) {
     *         // Pilot requesting vehicle arm
     *         if (pre_arm_checks_pass()) {
     *             vehicle.arm();
     *         }
     *     }
     * }
     * @endcode
     *
     * @see RC_Channel::get_aux_switch_pos() for switch position reading
     * @see Vehicle arming system for complete arming logic
     */
    RC_Channel *get_arming_channel(void) const override;

    /**
     * @brief Array of blimp-specific RC channel objects
     * 
     * @details Static array containing all RC channel objects with blimp-specific
     *          functionality. Each element provides specialized input processing,
     *          auxiliary function handling, and calibration management tailored
     *          for blimp vehicle operations.
     *
     * @note Array size is determined by NUM_RC_CHANNELS (typically 16-32 channels
     *       depending on receiver and flight controller capabilities). Each channel
     *       object inherits base RC_Channel functionality while adding blimp-specific
     *       features such as air mode control and specialized flight mode handling.
     *
     * @warning Direct access to array elements should be avoided. Use the channel()
     *          method instead to ensure proper bounds checking and error handling.
     *
     * @see channel() for safe channel access with bounds checking
     * @see RC_Channel_Blimp class for individual channel capabilities
     */
    RC_Channel_Blimp obj_channels[NUM_RC_CHANNELS];

    /**
     * @brief Get blimp-specific RC channel object by index with bounds checking
     * 
     * @details Provides safe access to individual RC channel objects with automatic
     *          bounds checking and error handling. Returns a pointer to the requested
     *          blimp-specific RC channel object, enabling access to specialized
     *          functionality and input processing capabilities.
     *
     * @param[in] chan Zero-based channel index (0 to NUM_RC_CHANNELS-1)
     *                 Typical channels: 0=Roll, 1=Pitch, 2=Throttle, 3=Yaw,
     *                 4-15=Auxiliary channels for mode switches and functions
     *
     * @return Pointer to RC_Channel_Blimp object for the specified channel
     * @return nullptr if channel index is out of bounds or invalid
     *
     * @note Channel indexing follows ArduPilot conventions:
     *       - Channels 0-3: Primary control inputs (roll, pitch, throttle, yaw)
     *       - Channels 4+: Auxiliary functions (mode switch, arm/disarm, etc.)
     *       - Channel mapping can vary based on RC transmitter configuration
     *
     * @warning Always check for nullptr return value before using the channel pointer.
     *          Invalid channel access can cause system crashes or unpredictable behavior.
     *
     * Usage Example:
     * @code
     * // Access throttle channel (typically channel 2)
     * RC_Channel_Blimp* throttle_ch = rc_channels->channel(2);
     * if (throttle_ch != nullptr) {
     *     int16_t throttle_input = throttle_ch->get_control_in();
     *     if (throttle_input > 0) {
     *         // Apply throttle input to blimp motors
     *         motors.set_throttle(throttle_input);
     *     }
     * }
     * 
     * // Access mode switch channel (typically channel 4)
     * RC_Channel_Blimp* mode_ch = rc_channels->channel(4);
     * if (mode_ch != nullptr) {
     *     uint8_t mode_switch_pos = mode_ch->get_radio_in();
     *     // Process mode switch position for flight mode selection
     * }
     * @endcode
     *
     * @see NUM_RC_CHANNELS for maximum channel count
     * @see RC_Channel_Blimp for channel-specific functionality
     */
    RC_Channel_Blimp *channel(const uint8_t chan) override
    {
        if (chan >= NUM_RC_CHANNELS) {
            return nullptr;
        }
        return &obj_channels[chan];
    }

protected:

    /**
     * @brief Get the RC channel number designated for flight mode selection
     * 
     * @details Returns the channel number (1-based) that is configured to control
     *          flight mode selection for the blimp vehicle. This channel typically
     *          connects to a multi-position switch on the pilot's transmitter,
     *          allowing selection between different autonomous and manual flight modes.
     *
     * @return Channel number (1-based) used for flight mode selection
     * @return -1 if no flight mode channel is configured or invalid
     *
     * @note The flight mode channel is configured via the FLTMODE_CH parameter,
     *       which specifies which RC input channel should be used for mode selection.
     *       Individual flight modes are then mapped to specific channel PWM ranges
     *       using parameters FLTMODE1 through FLTMODE6.
     *
     * @warning Ensure proper calibration of the flight mode channel before flight.
     *          Incorrect calibration can result in inability to access critical flight
     *          modes such as manual control or emergency landing modes.
     *
     * Typical Flight Mode Configuration:
     * @code
     * // FLTMODE_CH = 5 (RC channel 5 for mode selection)
     * // 6-position switch mapping:
     * // FLTMODE1 = 0  (MANUAL - direct pilot control)
     * // FLTMODE2 = 1  (ACRO - rate control mode)  
     * // FLTMODE3 = 2  (LOITER - position hold)
     * // FLTMODE4 = 3  (AUTO - mission execution)
     * // FLTMODE5 = 4  (LAND - autonomous landing)
     * // FLTMODE6 = 5  (RTL - return to launch)
     * 
     * int8_t mode_ch = flight_mode_channel_number();
     * if (mode_ch > 0) {
     *     RC_Channel_Blimp* ch = channel(mode_ch - 1); // Convert to 0-based
     *     if (ch != nullptr) {
     *         uint16_t pwm = ch->get_radio_in();
     *         // Determine flight mode based on PWM value
     *     }
     * }
     * @endcode
     *
     * @see Mode class implementations for available blimp flight modes
     * @see FLTMODE_CH parameter for channel configuration
     * @see FLTMODEx parameters for individual mode assignments
     */
    int8_t flight_mode_channel_number() const override;

};
