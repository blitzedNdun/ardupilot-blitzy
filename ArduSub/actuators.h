/**
 * @file actuators.h
 * @brief ArduSub actuator control system for underwater vehicle propulsion
 * 
 * @details This module provides the actuator control interface for ArduSub underwater vehicles,
 *          managing auxiliary actuators such as grippers, cameras, lights, and other payload
 *          devices. The system operates independently from the main motor mixing system
 *          and provides direct PWM control for auxiliary functions.
 * 
 * @note This is separate from the main thruster mixing system handled by AP_Motors_6DOF
 * @warning Actuator operations underwater require careful consideration of water ingress
 *          and electrical safety. Ensure all actuators are rated for underwater operation.
 */

#pragma once

/**
 * @def ACTUATOR_CHANNELS
 * @brief Maximum number of auxiliary actuator channels supported by ArduSub
 * 
 * @details Defines the total number of auxiliary actuator channels available for
 *          controlling external devices like grippers, cameras, lights, and payload systems.
 *          This is separate from the 8 thruster channels used for vehicle propulsion.
 * 
 * @note Value: 6 channels (typically servo outputs 9-14 on flight controller)
 * @see AP_Motors_6DOF for main thruster control system
 */
#define ACTUATOR_CHANNELS 6

/**
 * @class Actuators
 * @brief Auxiliary actuator control system for ArduSub underwater vehicles
 * 
 * @details The Actuators class provides comprehensive control over auxiliary actuators
 *          in ArduSub underwater vehicles. This system handles non-propulsion actuators
 *          such as manipulators, cameras, lights, and other payload devices that require
 *          precise PWM control independent of the main thruster mixing system.
 * 
 * ## Architecture Overview
 * 
 * The actuator system operates as a standalone control interface that:
 * - Manages up to 6 auxiliary actuator channels independently
 * - Provides incremental control with configurable step sizes
 * - Supports both momentary and toggle operation modes
 * - Integrates with ArduSub's parameter system for persistent configuration
 * - Operates at the main loop rate for responsive control
 * 
 * ## Underwater Propulsion System Integration
 * 
 * ```
 * ArduSub Actuator Architecture:
 * 
 * ┌─────────────────────┐    ┌──────────────────────┐
 * │   Main Thrusters    │    │  Auxiliary Actuators │
 * │  (AP_Motors_6DOF)   │    │    (This Class)      │
 * ├─────────────────────┤    ├──────────────────────┤
 * │ • 6DOF Movement     │    │ • Gripper Control    │
 * │ • Thrust Vectoring  │    │ • Camera Tilt        │
 * │ • Depth Control     │    │ • Light Intensity    │
 * │ • Attitude Control  │    │ • Tool Operation     │
 * └─────────────────────┘    └──────────────────────┘
 *           │                           │
 *           └───────────┬───────────────┘
 *                       │
 *              ┌─────────────────┐
 *              │  PWM Outputs    │
 *              │ Channels 1-8:   │
 *              │   Thrusters     │
 *              │ Channels 9-14:  │
 *              │   Actuators     │
 *              └─────────────────┘
 * ```
 * 
 * ## Safety Considerations
 * 
 * @warning All auxiliary actuators must be rated for underwater operation
 * @warning Verify electrical connections are properly sealed before submersion
 * @warning Test actuator operation in shallow water before deep deployment
 * @warning Monitor battery consumption as underwater actuators may draw significant current
 * 
 * ## Parameter Configuration
 * 
 * Each actuator channel supports the following parameters:
 * - Increment step size for fine control adjustment
 * - Operating speed for smooth movement
 * - Min/max limits for safe operation range
 * 
 * @see AP_Motors_6DOF for main propulsion system
 * @see SRV_Channel for underlying servo control implementation
 * @see AP_Param for parameter management system
 */
class Actuators
{
public:
    /**
     * @brief Parameter information structure for ArduPilot parameter system integration
     * 
     * @details Defines the parameter metadata for all actuator-related configuration
     *          parameters. This structure is used by the AP_Param system to handle
     *          parameter storage, validation, and ground control station integration.
     * 
     * @note This follows the standard ArduPilot parameter system conventions
     * @see AP_Param::GroupInfo for parameter system documentation
     */
    static const struct AP_Param::GroupInfo var_info[];

    /**
     * @brief Constructor for Actuators class
     * 
     * @details Initializes the actuator control system with default values.
     *          Sets up initial parameter values and prepares the system for
     *          operation. Does not perform hardware initialization.
     * 
     * @note Hardware initialization occurs in initialize_actuators()
     * @see initialize_actuators() for hardware setup
     */
    Actuators();

    /**
     * @brief Initialize actuator hardware and control systems
     * 
     * @details Performs hardware initialization for all auxiliary actuator channels.
     *          This function configures PWM outputs, sets initial positions, and
     *          prepares the actuator system for operation. Must be called during
     *          vehicle initialization before actuator control functions are used.
     * 
     * @note Call this function once during vehicle startup sequence
     * @warning Ensure actuators are in safe positions before initialization
     * @warning Verify all connections are secure before powering actuators
     * 
     * @see update_actuators() for runtime actuator control
     */
    void initialize_actuators();

    /**
     * @brief Update actuator positions and control outputs
     * 
     * @details Main actuator control function called at the main loop rate.
     *          Updates PWM outputs based on current actuator commands and applies
     *          smooth movement control based on configured speed parameters.
     *          This function handles the conversion from logical actuator values
     *          to physical PWM outputs.
     * 
     * @note Called automatically by ArduSub main loop at ~50Hz
     * @note Smooth movement is applied to prevent jerky actuator motion
     * 
     * Implementation details:
     * - Applies incremental changes based on aux_actuator_change_speed
     * - Converts logical values to PWM microsecond outputs
     * - Handles servo output through SRV_Channels interface
     * 
     * @warning Actuator movements underwater create drag and may affect vehicle stability
     * @see initialize_actuators() for system initialization
     */
    void update_actuators();

    /**
     * @brief Incrementally increase actuator position
     * 
     * @details Increases the target position of the specified actuator by the
     *          configured increment step. The actual movement is smoothed over
     *          multiple update cycles based on the actuator's speed parameter.
     *          Useful for fine adjustment of actuator positions.
     * 
     * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
     * 
     * @note Movement is applied gradually over multiple update cycles
     * @note Actuator will not exceed maximum configured limit
     * 
     * @warning Verify actuator_num is within valid range (0-5)
     * @warning Rapid actuator movements may cause vehicle instability underwater
     * 
     * @see decrease_actuator() for opposite movement
     * @see actuator_increment_step parameter for step size configuration
     */
    void increase_actuator(uint8_t actuator_num);

    /**
     * @brief Incrementally decrease actuator position
     * 
     * @details Decreases the target position of the specified actuator by the
     *          configured increment step. The actual movement is smoothed over
     *          multiple update cycles based on the actuator's speed parameter.
     *          Useful for fine adjustment of actuator positions.
     * 
     * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
     * 
     * @note Movement is applied gradually over multiple update cycles
     * @note Actuator will not go below minimum configured limit
     * 
     * @warning Verify actuator_num is within valid range (0-5)
     * @warning Rapid actuator movements may cause vehicle instability underwater
     * 
     * @see increase_actuator() for opposite movement
     * @see actuator_increment_step parameter for step size configuration
     */
    void decrease_actuator(uint8_t actuator_num);

    /**
     * @brief Move actuator to minimum position
     * 
     * @details Immediately commands the specified actuator to its minimum
     *          configured position. This is typically used for fully retracting
     *          grippers, closing camera shutters, or turning off lights.
     * 
     * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
     * 
     * @note Movement is immediate and not smoothed
     * @note Minimum position is typically 1000 microseconds PWM
     * 
     * @warning Verify actuator_num is within valid range (0-5)
     * @warning Sudden actuator movements may cause vehicle disturbance
     * @warning Ensure minimum position is safe for current operating conditions
     * 
     * @see max_actuator() for maximum position
     * @see center_actuator() for center position
     */
    void min_actuator(uint8_t actuator_num);

    /**
     * @brief Move actuator to maximum position
     * 
     * @details Immediately commands the specified actuator to its maximum
     *          configured position. This is typically used for fully extending
     *          grippers, opening camera shutters, or turning on lights at full intensity.
     * 
     * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
     * 
     * @note Movement is immediate and not smoothed
     * @note Maximum position is typically 2000 microseconds PWM
     * 
     * @warning Verify actuator_num is within valid range (0-5)
     * @warning Sudden actuator movements may cause vehicle disturbance
     * @warning Ensure maximum position is safe for current operating conditions
     * @warning High-power actuators at maximum may draw significant current
     * 
     * @see min_actuator() for minimum position
     * @see center_actuator() for center position
     */
    void max_actuator(uint8_t actuator_num);

    /**
     * @brief Toggle actuator between current position and minimum
     * 
     * @details If the actuator is not at minimum position, moves it to minimum.
     *          If the actuator is already at minimum, moves it to the position
     *          it was at before the last min command. Useful for binary operation
     *          of devices like lights or grippers.
     * 
     * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
     * 
     * @note Maintains memory of previous position for toggle operation
     * @note Movement is immediate and not smoothed
     * 
     * @warning Verify actuator_num is within valid range (0-5)
     * @warning Toggle operation may cause unexpected actuator movement
     * @warning Not suitable for actuators requiring precise positioning
     * 
     * @see max_toggle_actuator() for maximum toggle operation
     * @see min_actuator() for direct minimum positioning
     */
    void min_toggle_actuator(uint8_t actuator_num);

    /**
     * @brief Toggle actuator between current position and maximum
     * 
     * @details If the actuator is not at maximum position, moves it to maximum.
     *          If the actuator is already at maximum, moves it to the position
     *          it was at before the last max command. Useful for binary operation
     *          of devices like lights or grippers.
     * 
     * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
     * 
     * @note Maintains memory of previous position for toggle operation
     * @note Movement is immediate and not smoothed
     * 
     * @warning Verify actuator_num is within valid range (0-5)
     * @warning Toggle operation may cause unexpected actuator movement
     * @warning Not suitable for actuators requiring precise positioning
     * @warning High-power actuators may draw significant current at maximum
     * 
     * @see min_toggle_actuator() for minimum toggle operation
     * @see max_actuator() for direct maximum positioning
     */
    void max_toggle_actuator(uint8_t actuator_num);

    /**
     * @brief Move actuator to center/neutral position
     * 
     * @details Commands the specified actuator to its center position,
     *          typically 1500 microseconds PWM. This is useful for centering
     *          camera gimbals, setting servos to neutral, or establishing
     *          a known reference position.
     * 
     * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
     * 
     * @note Center position is typically 1500 microseconds PWM
     * @note Movement is immediate and not smoothed
     * @note Useful for establishing neutral reference position
     * 
     * @warning Verify actuator_num is within valid range (0-5)
     * @warning Ensure center position is mechanically safe for the actuator
     * @warning Center position may not be appropriate for all actuator types
     * 
     * @see min_actuator() for minimum position
     * @see max_actuator() for maximum position
     */
    void center_actuator(uint8_t actuator_num);

protected:
    /**
     * @brief Increment step size parameters for each actuator channel
     * 
     * @details Array of AP_Float parameters that define the increment step size
     *          for each actuator when using increase_actuator() or decrease_actuator().
     *          These parameters are persistent and can be configured via ground
     *          control station or parameter files.
     * 
     * @note Parameter range: 0.001 to 1.0 (0.1% to 100% of full range)
     * @note Default value: typically 0.01 (1% of full range per step)
     * @note Index corresponds to actuator channel number (0-5)
     * 
     * Parameter names in ArduPilot:
     * - BTN_INC_STEP1 through BTN_INC_STEP6
     * 
     * @warning Smaller values provide finer control but require more button presses
     * @warning Larger values provide coarse control but may overshoot desired position
     * 
     * @see increase_actuator() and decrease_actuator() for usage
     */
    AP_Float actuator_increment_step[ACTUATOR_CHANNELS];

    /**
     * @brief Movement speed control for each actuator channel
     * 
     * @details Array of float values that control the rate of actuator movement
     *          during transitions. Higher values result in faster movement, while
     *          lower values provide smoother, more gradual transitions. These values
     *          are applied in the update_actuators() function to provide smooth
     *          movement between target positions.
     * 
     * @note Units: Fraction of full range per update cycle (typically ~50Hz)
     * @note Range: 0.001 to 1.0 (0.1% to 100% per update)
     * @note Default: typically 0.1 (10% per update = ~5Hz full range transition)
     * @note Index corresponds to actuator channel number (0-5)
     * 
     * Speed calculation:
     * - Time to full range = 1.0 / (change_speed * update_rate)
     * - Example: 0.1 speed at 50Hz = 0.2 seconds full range
     * 
     * @warning Very high speeds (>0.5) may cause jerky movement
     * @warning Very low speeds (<0.01) may result in imperceptibly slow movement
     * @warning Underwater drag affects actual movement speed significantly
     * 
     * @see update_actuators() for implementation details
     */
    float aux_actuator_change_speed[ACTUATOR_CHANNELS];

    /**
     * @brief Current target values for each actuator channel
     * 
     * @details Array of float values representing the current target position
     *          for each actuator channel. These values are normalized between
     *          -1.0 and +1.0, where:
     *          - -1.0 represents minimum position (1000µs PWM)
     *          -  0.0 represents center position (1500µs PWM)  
     *          - +1.0 represents maximum position (2000µs PWM)
     * 
     * @note Value range: -1.0 to +1.0 (normalized actuator position)
     * @note PWM conversion: PWM_µs = 1500 + (value * 500)
     * @note Index corresponds to actuator channel number (0-5)
     * @note Values are updated by actuator control functions
     * 
     * Position mapping:
     * ```
     * Normalized Value | PWM Output | Typical Usage
     * ──────────────────────────────────────────────
     *      -1.0        |   1000µs   | Fully retracted/off
     *       0.0        |   1500µs   | Center/neutral
     *      +1.0        |   2000µs   | Fully extended/on
     * ```
     * 
     * @warning Direct modification of these values bypasses safety checks
     * @warning Values outside [-1.0, +1.0] may cause undefined behavior
     * @warning Underwater actuators may not reach target positions due to drag
     * 
     * @see update_actuators() for PWM output conversion
     * @see SRV_Channel for underlying servo control implementation
     */
    float aux_actuator_value[ACTUATOR_CHANNELS];

public:
    /**
     * @brief Get current actuator value for external monitoring
     * 
     * @details Provides read-only access to current actuator target values
     *          for telemetry, logging, or external monitoring systems.
     *          Values are normalized between -1.0 and +1.0.
     * 
     * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
     * @return Current normalized actuator value (-1.0 to +1.0)
     * 
     * @note Returns 0.0 for invalid actuator numbers
     * @warning This returns target value, not actual physical position
     * 
     * @see aux_actuator_value for internal storage details
     */
    float get_actuator_value(uint8_t actuator_num) const {
        if (actuator_num >= ACTUATOR_CHANNELS) {
            return 0.0f;
        }
        return aux_actuator_value[actuator_num];
    }
};
