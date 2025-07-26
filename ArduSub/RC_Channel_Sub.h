/**
 * @file RC_Channel_Sub.h
 * @brief ArduSub RC Channel Interface
 * 
 * @details This file implements the submarine-specific RC channel interface,
 *          providing specialized handling for underwater vehicle control inputs
 *          including depth control, buoyancy adjustment, and thruster management.
 *          The implementation extends the base RC_Channel framework with
 *          submarine-specific features and failsafe behaviors.
 * 
 * @note This system operates in challenging underwater environments where
 *       RC signal penetration is limited and failsafe responses must account
 *       for neutral buoyancy and depth safety
 * 
 * @warning Improper RC channel configuration can result in loss of vehicle
 *          control in underwater environments where manual recovery is difficult
 * 
 * Source: /ArduSub/RC_Channel_Sub.h
 */

#pragma once

#include <RC_Channel/RC_Channel.h>
#include "config.h"

#if AP_SUB_RC_ENABLED

/**
 * @brief Submarine-specific RC channel implementation
 * 
 * @details The RC_Channel_Sub class extends the base RC_Channel functionality
 *          to provide specialized handling for underwater vehicle control.
 *          This includes depth control inputs, thruster management, and
 *          submarine-specific auxiliary functions such as lights, cameras,
 *          and gripper controls.
 * 
 * Key submarine-specific features:
 * - Depth control through vertical thrust input
 * - Six degrees of freedom control (surge, sway, heave, roll, pitch, yaw)
 * - Specialized auxiliary functions for underwater operations
 * - Failsafe behaviors appropriate for underwater environments
 * 
 * @note RC signal penetration underwater is severely limited, typically
 *       to depths of 1-2 meters maximum depending on frequency and conditions
 * 
 * @warning Loss of RC control underwater requires immediate failsafe action
 *          as manual recovery may be impossible depending on depth and conditions
 */
class RC_Channel_Sub : public RC_Channel
{

public:

protected:

    /**
     * @brief Initialize auxiliary function for submarine-specific operations
     * 
     * @details This function sets up submarine-specific auxiliary functions
     *          including lights, cameras, gripper controls, and payload management.
     *          The initialization configures the channel for the specified
     *          auxiliary function and sets appropriate default parameters.
     * 
     * @param[in] ch_option  The auxiliary function type to initialize
     *                       (e.g., SUB_LIGHTS, SUB_CAMERA, SUB_GRIPPER)
     * @param[in] switch_pos Initial switch position for the auxiliary function
     * 
     * @note This function is called during system initialization to configure
     *       all enabled auxiliary functions
     * 
     * @warning Incorrect auxiliary function initialization can result in
     *          unexpected behavior of submarine systems during operation
     */
    __INITFUNC__ void init_aux_function(AUX_FUNC ch_option, AuxSwitchPos) override;

    /**
     * @brief Execute submarine auxiliary function based on trigger
     * 
     * @details Processes auxiliary function triggers for submarine-specific
     *          operations such as light control, camera activation, gripper
     *          operation, and emergency surface commands. The function validates
     *          the trigger and executes the appropriate submarine action.
     * 
     * @param[in] trigger The auxiliary function trigger containing channel
     *                    information and switch position
     * 
     * @return true if the auxiliary function was successfully executed,
     *         false if the function is not supported or execution failed
     * 
     * @note Auxiliary functions are processed at main loop rate for responsive
     *       control of submarine systems
     * 
     * @warning Some auxiliary functions (like emergency surface) override
     *          normal control inputs and should be used with caution
     */
    bool do_aux_function(const AuxFuncTrigger &trigger) override;
    
private:

    /**
     * @brief Handle flight mode switch changes for submarine operation
     * 
     * @details Processes flight mode switch position changes to transition
     *          between submarine flight modes such as Manual, Stabilize,
     *          Depth Hold, Position Hold, and Auto mode. The function validates
     *          mode transitions and ensures safe operation underwater.
     * 
     * @param[in] new_pos The new position of the mode switch
     *                    (LOW, MIDDLE, HIGH positions typically)
     * 
     * Supported submarine flight modes:
     * - Manual: Direct thruster control with no stabilization
     * - Stabilize: Attitude stabilization with manual thrust control
     * - Depth Hold: Automatic depth maintenance with manual horizontal control
     * - Position Hold: Automatic position and depth hold
     * - Auto: Autonomous mission execution underwater
     * 
     * @note Mode changes are validated against current vehicle state and
     *       environmental conditions before execution
     * 
     * @warning Inappropriate mode changes underwater can result in loss of
     *          control or unexpected vehicle behavior
     */
    void mode_switch_changed(modeswitch_pos_t new_pos) override;
};

/**
 * @brief Submarine RC channels collection manager
 * 
 * @details The RC_Channels_Sub class manages the complete set of RC channels
 *          for submarine operation, providing centralized validation, failsafe
 *          detection, and channel access functionality. This class handles
 *          the unique requirements of underwater RC control including limited
 *          signal penetration and specialized thruster control mapping.
 * 
 * Key submarine RC channel functionality:
 * - Multi-axis thruster control (6DOF: surge, sway, heave, roll, pitch, yaw)
 * - Depth control through vertical thrust management
 * - Specialized auxiliary channel management for underwater operations
 * - Underwater-specific failsafe detection and response
 * - Arming safety checks appropriate for submarine operation
 * 
 * @note Standard submarine RC mapping:
 *       CH1: Roll (sway), CH2: Pitch (surge), CH3: Throttle (heave),
 *       CH4: Yaw, CH5: Flight Mode, CH6+: Auxiliary functions
 * 
 * @warning RC signal loss underwater is critical as manual recovery may be
 *          impossible depending on depth and environmental conditions
 */
class RC_Channels_Sub : public RC_Channels
{
public:

    /**
     * @brief Check if RC input is valid for submarine operation
     * 
     * @details Validates RC input signal quality and determines if the input
     *          is suitable for safe submarine operation. This includes checking
     *          signal strength, channel consistency, and underwater-specific
     *          signal quality requirements.
     * 
     * @return true if RC input is valid and safe for submarine control,
     *         false if input is invalid or unreliable
     * 
     * @note This function is called at high frequency (typically 50Hz) to
     *       ensure continuous monitoring of RC input quality
     * 
     * @warning Invalid RC input underwater can lead to loss of control with
     *          limited recovery options due to signal propagation constraints
     */
    bool has_valid_input() const override;

    /**
     * @brief Determine if submarine is in RC failsafe condition
     * 
     * @details Evaluates current RC signal state to determine if a failsafe
     *          condition exists. For submarines, this includes signal timeout,
     *          signal quality degradation, and underwater-specific failure modes.
     *          The function triggers appropriate failsafe responses for underwater
     *          environments.
     * 
     * @return true if submarine is in RC failsafe state requiring emergency
     *         response, false if RC control is operating normally
     * 
     * Failsafe triggers:
     * - RC signal timeout (typically 1-3 seconds configurable)
     * - Signal quality below minimum threshold
     * - Inconsistent channel data indicating interference
     * - Hardware failure detection in RC receiver
     * 
     * @note Underwater RC failsafe typically triggers emergency surface or
     *       depth hold mode depending on configuration and depth
     * 
     * @warning RC failsafe underwater is critical as pilot recovery options
     *          are severely limited by signal propagation constraints
     */
    bool in_rc_failsafe() const override;

    /**
     * @brief Determine if throttle arming checks should be performed
     * 
     * @details Evaluates whether throttle-based arming safety checks are
     *          appropriate for current submarine configuration and operational
     *          state. Submarines may disable throttle arming checks when
     *          operating in neutrally buoyant conditions where throttle
     *          position is not safety-critical for arming.
     * 
     * @return true if throttle arming checks should be enforced,
     *         false if throttle position is not critical for safe arming
     * 
     * @note Submarines often operate with throttle at mid-position for
     *       neutral buoyancy, making traditional throttle-low arming
     *       requirements inappropriate
     * 
     * @warning Disabling throttle arming checks requires careful consideration
     *          of submarine buoyancy characteristics and operational environment
     */
    bool arming_check_throttle() const override;

    /**
     * @brief Array of submarine-specific RC channel objects
     * 
     * @details Collection of RC_Channel_Sub objects representing all available
     *          RC channels for submarine operation. Each channel provides
     *          submarine-specific functionality and configuration options.
     * 
     * @note NUM_RC_CHANNELS is typically 16 for most flight controllers,
     *       though actual usage varies by submarine configuration
     */
    RC_Channel_Sub obj_channels[NUM_RC_CHANNELS];

    /**
     * @brief Access specific RC channel by number
     * 
     * @details Provides safe access to individual RC channels with bounds
     *          checking to prevent array overflow. Returns nullptr for
     *          invalid channel numbers to enable safe error handling.
     * 
     * @param[in] chan RC channel number (0-based index, 0 = channel 1)
     * 
     * @return Pointer to RC_Channel_Sub object for valid channel numbers,
     *         nullptr for invalid channel numbers
     * 
     * @note Channel numbering follows RC convention where channel 1 = index 0
     * 
     * @warning Always check return value for nullptr before using channel
     *          pointer to prevent null pointer dereference
     */
    RC_Channel_Sub *channel(const uint8_t chan) override {
        if (chan >= NUM_RC_CHANNELS) {
            return nullptr;
        }
        return &obj_channels[chan];
    }

protected:

    /**
     * @brief Get flight mode channel number for submarine operation
     * 
     * @details Returns the RC channel number configured for flight mode
     *          switching on submarines. This channel controls transitions
     *          between Manual, Stabilize, Depth Hold, Position Hold, and
     *          Auto modes appropriate for underwater operation.
     * 
     * @return RC channel number (1-based) used for flight mode switching,
     *         or -1 if no flight mode channel is configured
     * 
     * @note Flight mode channel assignment is configurable via FLTMODE_CH
     *       parameter, typically defaulting to channel 5
     * 
     * @warning Incorrect flight mode channel configuration can prevent
     *          mode switching and limit operational flexibility underwater
     */
    int8_t flight_mode_channel_number() const override;

};

#else

/**
 * @brief Submarine RC channel stub implementation (RC disabled)
 * 
 * @details This is a minimal stub implementation of RC_Channel_Sub used when
 *          submarine RC functionality is disabled via AP_SUB_RC_ENABLED=0.
 *          This stub maintains API compatibility while providing no actual
 *          RC channel functionality.
 * 
 * @note This implementation is used in minimal builds or when RC control
 *       is not required for the submarine configuration
 * 
 * @warning Using this stub implementation disables all RC control functionality
 *          and should only be used in autonomous-only submarine configurations
 */
class RC_Channel_Sub : public RC_Channel
{

public:

protected:

private:

};

/**
 * @brief Submarine RC channels stub implementation (RC disabled)
 * 
 * @details This is a minimal stub implementation of RC_Channels_Sub used when
 *          submarine RC functionality is disabled. Provides basic API compatibility
 *          and safe defaults for RC-related queries while offering no actual
 *          RC processing capability.
 * 
 * Key stub behaviors:
 * - Always reports RC failsafe as false (no RC expected)
 * - Provides channel access for API compatibility
 * - Maintains minimal memory footprint
 * - Supports throttle arming checks if configured
 * 
 * @note This implementation allows compilation of submarine code without
 *       full RC support for autonomous-only configurations
 * 
 * @warning This stub disables all RC control and should only be used when
 *          submarine operates in fully autonomous mode without pilot control
 */
class RC_Channels_Sub : public RC_Channels
{
public:

    /**
     * @brief Array of submarine RC channel stub objects
     * 
     * @details Collection of RC_Channel_Sub stub objects that provide API
     *          compatibility without actual RC functionality. Used to maintain
     *          consistent interface across enabled/disabled RC configurations.
     */
    RC_Channel_Sub obj_channels[NUM_RC_CHANNELS];

    /**
     * @brief Access specific RC channel stub by number
     * 
     * @details Provides access to RC channel stub objects with bounds checking.
     *          Returns nullptr for invalid channel numbers to maintain API
     *          compatibility with full RC implementation.
     * 
     * @param[in] chan RC channel number (0-based index)
     * 
     * @return Pointer to RC_Channel_Sub stub object for valid channel numbers,
     *         nullptr for invalid channel numbers
     * 
     * @note Stub channels provide no actual RC functionality but maintain
     *       API compatibility for code that queries channel state
     */
    RC_Channel_Sub *channel(const uint8_t chan) override {
        if (chan >= NUM_RC_CHANNELS) {
            return nullptr;
        }
        return &obj_channels[chan];
    }

    /**
     * @brief Report RC failsafe status for stub implementation
     * 
     * @details Always returns false indicating no RC failsafe condition
     *          since no RC functionality is expected in this configuration.
     *          This prevents failsafe triggers when RC is intentionally disabled.
     * 
     * @return false Always returns false as no RC is expected
     * 
     * @note This behavior is appropriate for autonomous-only submarine
     *       configurations where RC control is not available or required
     */
    bool in_rc_failsafe() const override { return false; };

    /**
     * @brief Determine if throttle arming checks should be performed (stub)
     * 
     * @details Evaluates whether throttle-based arming safety checks are
     *          appropriate even in RC-disabled configuration. May still
     *          enforce safety checks based on other input sources or
     *          configuration requirements.
     * 
     * @return Configuration-dependent boolean indicating if throttle checks
     *         should be performed despite RC being disabled
     * 
     * @note Implementation may still enforce safety checks through other
     *       input mechanisms or configuration parameters
     */
    bool arming_check_throttle() const override;

protected:

    /**
     * @brief Get flight mode channel number for stub implementation
     * 
     * @details Returns flight mode channel configuration even in RC-disabled
     *          mode to maintain API compatibility. May return -1 to indicate
     *          no flight mode channel is available in this configuration.
     * 
     * @return RC channel number for flight mode switching or -1 if not available
     * 
     * @note Stub implementation maintains API compatibility but provides
     *       no actual mode switching capability via RC
     */
    int8_t flight_mode_channel_number() const override;

};
#endif


