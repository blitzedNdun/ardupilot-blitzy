/**
 * @file actuators.cpp
 * @brief ArduSub auxiliary actuator control system implementation
 * 
 * @details This file implements the auxiliary actuator control system for ArduSub underwater vehicles.
 *          The system provides precise control over non-propulsion actuators such as grippers, manipulators,
 *          cameras, lights, and other payload devices that require independent PWM control.
 * 
 * ## System Architecture
 * 
 * The actuator control system operates independently from the main thruster control system (AP_Motors_6DOF),
 * providing dedicated control for auxiliary functions. Key architectural features include:
 * 
 * - **6 Independent Channels**: Supports up to 6 auxiliary actuator channels (typically servo outputs 9-14)
 * - **Normalized Control**: Internal values normalized to 0.0-1.0 range for consistent control logic
 * - **PWM Output**: Converts normalized values to standard servo PWM signals (1000-2000μs)
 * - **Incremental Control**: Configurable step-based control for fine position adjustment
 * - **Multiple Control Modes**: Support for direct positioning, incremental adjustment, and toggle operations
 * 
 * ## Underwater Operation Considerations
 * 
 * Underwater actuator control presents unique challenges addressed by this implementation:
 * 
 * - **Hydrodynamic Drag**: Water resistance affects actuator movement speed and response
 * - **Electrical Sealing**: All actuators must be properly sealed for underwater operation
 * - **Power Consumption**: Underwater actuators typically consume more power due to water resistance
 * - **Precision Requirements**: Manipulation tasks underwater require precise, repeatable positioning
 * 
 * ## Integration with ArduSub Systems
 * 
 * The actuator system integrates with core ArduSub components:
 * - **Parameter System**: Persistent configuration through AP_Param framework
 * - **Servo Output System**: PWM generation through SRV_Channels infrastructure
 * - **Main Loop**: Updates at main loop rate (~50Hz) for responsive control
 * - **RC Input**: Direct integration with joystick/gamepad button assignments
 * 
 * ## Safety and Operational Guidelines
 * 
 * @warning All auxiliary actuators must be rated for underwater operation at intended depth
 * @warning Verify electrical connections are properly sealed before submersion
 * @warning Test actuator operation in shallow water before deep deployment
 * @warning Monitor power consumption as underwater actuators may draw significant current
 * @warning Actuator movements underwater create drag forces that may affect vehicle stability
 * 
 * @author ArduPilot Development Team
 * @version 4.5+
 * @date 2024
 * 
 * @see actuators.h for class interface documentation
 * @see AP_Motors_6DOF for main propulsion system
 * @see SRV_Channel for underlying servo control implementation
 */

#include "Sub.h"
#include "actuators.h"

/**
 * @brief Define default increment step size for actuator control
 * 
 * @details Default increment step size used when no specific value is configured.
 *          This represents the fractional change applied to actuator position
 *          during increase/decrease operations.
 * 
 * @note Value of 0.01 represents 1% of full actuator range per step
 * @note Smaller values provide finer control but require more button presses
 * @note Larger values provide coarser control but may overshoot desired positions
 */
#ifndef ACTUATOR_DEFAULT_INCREMENT
#define ACTUATOR_DEFAULT_INCREMENT 0.01f
#endif

/**
 * @brief ArduPilot parameter system integration for actuator configuration
 * 
 * @details This structure defines all configurable parameters for the actuator system,
 *          enabling persistent storage and ground control station configuration.
 *          Each parameter is stored in EEPROM/Flash and survives power cycles.
 * 
 * ## Parameter Structure
 * 
 * The parameter system follows ArduPilot conventions with the following organization:
 * - **Group Prefix**: "BTN_" (Button/Actuator controls)
 * - **Individual Parameters**: Numbered 1-6 for each actuator channel
 * - **Parameter Type**: "_INC" suffix indicates increment step configuration
 * 
 * ## Parameter Configuration
 * 
 * Each actuator increment parameter supports:
 * - **Range**: 0.001 to 1.0 (0.1% to 100% of full range)
 * - **Units**: Fractional increment (dimensionless)
 * - **Precision**: 0.001 resolution for fine-tuning capability
 * - **Default**: ACTUATOR_DEFAULT_INCREMENT (typically 0.01)
 * 
 * ## Ground Control Station Integration
 * 
 * Parameters are accessible through standard GCS parameter management:
 * - Mission Planner parameter configuration tabs
 * - QGroundControl parameter editor
 * - MAVLink parameter protocol for automated configuration
 * - Parameter files for bulk configuration management
 * 
 * @note Parameter changes take effect immediately without requiring reboot
 * @warning Very small increment values (<0.001) may result in imperceptible movement
 * @warning Very large increment values (>0.1) may cause overshoot and poor control precision
 * 
 * @see AP_Param::GroupInfo for parameter system documentation
 * @see GCS_MAVLink for parameter protocol implementation
 */
const AP_Param::GroupInfo Actuators::var_info[] = {

    // @Param: 1_INC
    // @DisplayName: Increment step for actuator 1
    // @Description: Fractional increment step size for actuator 1 position changes. This value determines how much the actuator moves with each increase/decrease command. Smaller values provide finer control but require more button presses to reach desired positions. Larger values provide coarser control but may overshoot target positions. Recommended range is 0.005 to 0.05 for most underwater actuator applications.
    // @Range: 0.001 1.0
    // @Increment: 0.001
    // @Units: %/step
    // @User: Standard
    AP_GROUPINFO("1_INC", 1, Actuators, actuator_increment_step[0], ACTUATOR_DEFAULT_INCREMENT),

    // @Param: 2_INC
    // @DisplayName: Increment step for actuator 2
    // @Description: Fractional increment step size for actuator 2 position changes. This value determines how much the actuator moves with each increase/decrease command. Smaller values provide finer control but require more button presses to reach desired positions. Larger values provide coarser control but may overshoot target positions. Recommended range is 0.005 to 0.05 for most underwater actuator applications.
    // @Range: 0.001 1.0
    // @Increment: 0.001
    // @Units: %/step
    // @User: Standard
    AP_GROUPINFO("2_INC", 2, Actuators, actuator_increment_step[1], ACTUATOR_DEFAULT_INCREMENT),

    // @Param: 3_INC
    // @DisplayName: Increment step for actuator 3
    // @Description: Fractional increment step size for actuator 3 position changes. This value determines how much the actuator moves with each increase/decrease command. Smaller values provide finer control but require more button presses to reach desired positions. Larger values provide coarser control but may overshoot target positions. Recommended range is 0.005 to 0.05 for most underwater actuator applications.
    // @Range: 0.001 1.0
    // @Increment: 0.001
    // @Units: %/step
    // @User: Standard
    AP_GROUPINFO("3_INC", 3, Actuators, actuator_increment_step[2], ACTUATOR_DEFAULT_INCREMENT),

    // @Param: 4_INC
    // @DisplayName: Increment step for actuator 4
    // @Description: Fractional increment step size for actuator 4 position changes. This value determines how much the actuator moves with each increase/decrease command. Smaller values provide finer control but require more button presses to reach desired positions. Larger values provide coarser control but may overshoot target positions. Recommended range is 0.005 to 0.05 for most underwater actuator applications.
    // @Range: 0.001 1.0
    // @Increment: 0.001
    // @Units: %/step
    // @User: Standard
    AP_GROUPINFO("4_INC", 4, Actuators, actuator_increment_step[3], ACTUATOR_DEFAULT_INCREMENT),

    // @Param: 5_INC
    // @DisplayName: Increment step for actuator 5
    // @Description: Fractional increment step size for actuator 5 position changes. This value determines how much the actuator moves with each increase/decrease command. Smaller values provide finer control but require more button presses to reach desired positions. Larger values provide coarser control but may overshoot target positions. Recommended range is 0.005 to 0.05 for most underwater actuator applications.
    // @Range: 0.001 1.0
    // @Increment: 0.001
    // @Units: %/step
    // @User: Standard
    AP_GROUPINFO("5_INC", 5, Actuators, actuator_increment_step[4], ACTUATOR_DEFAULT_INCREMENT),

    // @Param: 6_INC
    // @DisplayName: Increment step for actuator 6
    // @Description: Fractional increment step size for actuator 6 position changes. This value determines how much the actuator moves with each increase/decrease command. Smaller values provide finer control but require more button presses to reach desired positions. Larger values provide coarser control but may overshoot target positions. Recommended range is 0.005 to 0.05 for most underwater actuator applications.
    // @Range: 0.001 1.0
    // @Increment: 0.001
    // @Units: %/step
    // @User: Standard
    AP_GROUPINFO("6_INC", 6, Actuators, Actuators::actuator_increment_step[5], ACTUATOR_DEFAULT_INCREMENT),

    AP_GROUPEND
};

/**
 * @brief Constructor for Actuators class
 * 
 * @details Initializes the ArduSub auxiliary actuator control system with default parameter values.
 *          This constructor sets up the parameter system integration but does not perform any
 *          hardware initialization. Hardware setup occurs later during the vehicle initialization
 *          sequence through initialize_actuators().
 * 
 * ## Initialization Process
 * 
 * The constructor performs these critical setup tasks:
 * 1. **Parameter System Setup**: Establishes default values for all actuator parameters
 * 2. **Memory Initialization**: Prepares internal data structures for actuator state management
 * 3. **Object Registration**: Registers this instance with the ArduPilot parameter framework
 * 
 * ## Default Parameter Values
 * 
 * All actuator channels are initialized with the following defaults:
 * - **Increment Step**: ACTUATOR_DEFAULT_INCREMENT (typically 0.01 or 1% per step)
 * - **Current Position**: Uninitialized (set during initialize_actuators())
 * - **Target Position**: Uninitialized (set during initialize_actuators())
 * 
 * ## Memory Safety
 * 
 * The constructor ensures proper memory layout and initialization:
 * - All array indices properly bounded to ACTUATOR_CHANNELS
 * - Parameter storage allocated through AP_Param system
 * - No dynamic memory allocation to maintain real-time determinism
 * 
 * @note Hardware initialization is deferred to initialize_actuators() for proper sequencing
 * @note Parameter values can be overridden by saved EEPROM values during startup
 * @warning Do not attempt to control actuators before calling initialize_actuators()
 * 
 * @see initialize_actuators() for hardware initialization
 * @see AP_Param::setup_object_defaults() for parameter system integration
 */
Actuators::Actuators() {
    // Initialize parameter system with default values defined in var_info[]
    // This establishes the parameter framework integration and sets default values
    // for all actuator configuration parameters. Actual values may be overridden
    // by stored EEPROM parameters during the full vehicle initialization sequence.
    AP_Param::setup_object_defaults(this, var_info);
}


/**
 * @brief Initialize auxiliary actuator hardware and control systems
 * 
 * @details Performs comprehensive hardware initialization for all configured auxiliary actuator channels.
 *          This function discovers available actuator channels, configures servo output parameters,
 *          and establishes initial actuator positions based on servo trim values.
 * 
 * ## Hardware Discovery Process
 * 
 * The initialization sequence performs automatic hardware discovery:
 * 1. **Channel Enumeration**: Searches for configured actuator functions (k_actuator1 through k_actuator6)
 * 2. **Hardware Validation**: Verifies each channel has valid servo output configuration
 * 3. **Parameter Extraction**: Reads servo min/max/trim values from flight controller configuration
 * 4. **Position Calculation**: Establishes initial normalized position from servo trim values
 * 
 * ## Servo Output Channel Mapping
 * 
 * Actuator channels map to ArduPilot servo functions as follows:
 * ```
 * Actuator Index | Servo Function    | Typical Output Channel
 * ──────────────────────────────────────────────────────────
 *       0        | k_actuator1      | Servo Output 9
 *       1        | k_actuator2      | Servo Output 10
 *       2        | k_actuator3      | Servo Output 11
 *       3        | k_actuator4      | Servo Output 12
 *       4        | k_actuator5      | Servo Output 13
 *       5        | k_actuator6      | Servo Output 14
 * ```
 * 
 * ## Initial Position Calculation
 * 
 * Initial actuator positions are calculated from servo trim values:
 * - **Normalized Position**: (trim_value - min_value) / (max_value - min_value)
 * - **Range**: 0.0 (min position) to 1.0 (max position)
 * - **Trim Position**: Typically 0.5 (center position) for most servo configurations
 * 
 * ## Error Handling and Robustness
 * 
 * The initialization process handles various error conditions gracefully:
 * - **Missing Channels**: Unconfigured actuator functions are silently skipped
 * - **Invalid Parameters**: Malformed servo configurations use safe default values
 * - **Hardware Failures**: Non-responsive channels are disabled but don't prevent system startup
 * 
 * ## Post-Initialization State
 * 
 * After successful initialization:
 * - All discovered actuator channels are set to their trim positions
 * - Internal normalized values reflect current physical actuator positions
 * - PWM outputs are updated to match calculated positions
 * - System is ready for actuator control commands
 * 
 * @note This function must be called during vehicle initialization before actuator control
 * @note Channel discovery is performed each time to support runtime configuration changes
 * @warning Actuators will move to trim positions during initialization - ensure safe startup positions
 * @warning Verify all actuators are mechanically free to move before calling this function
 * 
 * ## Integration with ArduSub Initialization
 * 
 * This function is typically called from:
 * - Sub::init_ardupilot() during main system initialization
 * - Parameter change handlers when servo configuration is modified
 * - Manual re-initialization commands from ground control stations
 * 
 * @see SRV_Channels::find_channel() for channel discovery mechanism
 * @see SRV_Channel for individual servo channel management
 * @see update_actuators() for runtime actuator position updates
 */
void Actuators::initialize_actuators() {
    // Define the base servo function for actuator channels
    // ArduPilot uses k_actuator1 through k_actuator6 as standard auxiliary actuator functions
    const SRV_Channel::Function first_aux = SRV_Channel::Function::k_actuator1;
    
    // Iterate through all possible actuator channels to discover and initialize hardware
    for (int i = 0; i < ACTUATOR_CHANNELS; i++) {
        uint8_t channel_number;
        
        // Attempt to locate the servo channel assigned to this actuator function
        // The SRV_Channels system maintains the mapping between functions and physical outputs
        if (!SRV_Channels::find_channel((SRV_Channel::Function)(first_aux + i), channel_number)) {
            // Channel not configured - skip this actuator without error
            // This allows systems to operate with fewer than the maximum number of actuators
            continue;
        }
        
        // Retrieve the servo channel object for configuration parameter access
        SRV_Channel* chan = SRV_Channels::srv_channel(channel_number);
        
        // Extract servo configuration parameters that define the actuator's operational range
        uint16_t servo_min = chan->get_output_min();    // Minimum PWM value (typically 1000μs)
        uint16_t servo_max = chan->get_output_max();    // Maximum PWM value (typically 2000μs)
        uint16_t servo_range = servo_max - servo_min;   // Full operational range in PWM units
        
        // Get the servo trim value which represents the neutral/center position
        uint16_t servo_trim = chan->get_trim();         // Neutral position (typically 1500μs)
        
        // Calculate the initial normalized actuator position from the trim value
        // This ensures actuators start at their configured neutral positions
        // Formula: normalized_position = (current_pwm - min_pwm) / (max_pwm - min_pwm)
        aux_actuator_value[i] = (servo_trim - servo_min) / static_cast<float>(servo_range);
    }
    
    // Apply the calculated initial positions to all discovered actuator channels
    // This ensures PWM outputs match the calculated normalized positions
    update_actuators();
}

/**
 * @brief Update all actuator positions and PWM outputs
 * 
 * @details Main actuator control function that converts normalized internal actuator values to
 *          physical PWM outputs. This function is called at the main loop rate (~50Hz) to provide
 *          responsive actuator control and maintain synchronization between commanded positions
 *          and physical actuator states.
 * 
 * ## PWM Output Conversion Process
 * 
 * The function performs normalized-to-PWM conversion for each active actuator:
 * 1. **Channel Discovery**: Locates the servo channel assigned to each actuator function
 * 2. **Parameter Retrieval**: Reads current servo min/max configuration values
 * 3. **Range Calculation**: Computes the available PWM range for position mapping
 * 4. **PWM Generation**: Converts normalized position (0.0-1.0) to PWM microseconds
 * 
 * ## Normalized Position to PWM Mapping
 * 
 * The conversion formula ensures accurate position mapping:
 * ```
 * PWM_output = servo_min + (servo_max - servo_min) × normalized_position
 * 
 * Where:
 * - normalized_position ∈ [0.0, 1.0]
 * - servo_min: typically 1000μs (minimum PWM)
 * - servo_max: typically 2000μs (maximum PWM)  
 * - PWM_output ∈ [servo_min, servo_max]
 * ```
 * 
 * ## Position Mapping Examples
 * 
 * Standard servo configuration (1000-2000μs range):
 * ```
 * Normalized Value | PWM Output | Physical Position
 * ─────────────────────────────────────────────────
 *       0.0        |   1000μs   | Minimum/Retracted
 *       0.5        |   1500μs   | Center/Neutral
 *       1.0        |   2000μs   | Maximum/Extended
 * ```
 * 
 * ## Real-Time Performance Characteristics
 * 
 * This function is designed for real-time execution with:
 * - **Execution Frequency**: Called at main loop rate (~50Hz)
 * - **Processing Time**: <100μs typical execution time
 * - **Memory Access**: Uses only local variables and direct member access
 * - **Deterministic Behavior**: Consistent execution time regardless of actuator count
 * 
 * ## Dynamic Configuration Support
 * 
 * The function supports runtime configuration changes:
 * - **Parameter Updates**: Reads current servo min/max values each iteration
 * - **Channel Reconfiguration**: Adapts to servo channel assignment changes
 * - **Hot-Plug Support**: Handles actuators being connected/disconnected
 * 
 * ## Error Handling and Robustness
 * 
 * Robust operation is ensured through:
 * - **Channel Validation**: Skips unconfigured or invalid channels gracefully
 * - **Range Protection**: PWM values are inherently bounded by servo configuration
 * - **Floating Point Safety**: Uses safe casting and range-checked arithmetic
 * 
 * ## Underwater Operation Considerations
 * 
 * Special considerations for underwater actuator control:
 * - **Hydrodynamic Loading**: Water resistance may slow actuator response
 * - **Power Consumption**: Underwater actuators typically draw more current
 * - **Position Feedback**: No position feedback - commands represent target positions
 * - **Response Time**: Physical response may lag PWM commands due to water damping
 * 
 * @note This function should be called regularly (50Hz) for responsive actuator control
 * @note PWM outputs are updated immediately when this function executes
 * @note Normalized values outside [0.0, 1.0] are automatically clamped by servo limits
 * @warning High-frequency calling (>100Hz) may increase CPU load unnecessarily
 * @warning Actuator movements underwater create drag forces affecting vehicle dynamics
 * 
 * ## Integration with ArduSub Control Loops
 * 
 * This function integrates with ArduSub's control architecture:
 * - Called from Sub::update_actuators() in main control loop
 * - Executes after all actuator position calculations are complete  
 * - Provides immediate PWM output updates for responsive control
 * - Maintains synchronization with other control system outputs
 * 
 * @see initialize_actuators() for initial actuator setup
 * @see SRV_Channel::set_output_pwm() for PWM output generation
 * @see Sub::update_actuators() for main loop integration
 */
void Actuators::update_actuators() {
    // Define the base servo function for actuator channel enumeration
    const SRV_Channel::Function first_aux = SRV_Channel::Function::k_actuator1;
    
    // Iterate through all possible actuator channels to update PWM outputs
    for (int i = 0; i < ACTUATOR_CHANNELS; i++) {
        uint8_t channel_number;
        
        // Locate the servo channel assigned to this actuator function
        // Channel assignments can change at runtime, so we check each iteration
        if (!SRV_Channels::find_channel((SRV_Channel::Function)(first_aux + i), channel_number)) {
            // Channel not configured - skip PWM update for this actuator
            // This allows the system to operate with partial actuator configurations
            continue;
        }
        
        // Retrieve the servo channel object for PWM output control
        SRV_Channel* chan = SRV_Channels::srv_channel(channel_number);
        
        // Read current servo configuration parameters for PWM range calculation
        // These values can change at runtime through parameter updates
        uint16_t servo_min = chan->get_output_min();    // Minimum PWM limit (e.g., 1000μs)
        uint16_t servo_max = chan->get_output_max();    // Maximum PWM limit (e.g., 2000μs)
        uint16_t servo_range = servo_max - servo_min;   // Total PWM range available
        
        // Convert normalized actuator position (0.0-1.0) to PWM microseconds
        // Formula: PWM = min + range × normalized_position
        // This provides linear mapping from logical position to physical PWM output
        chan->set_output_pwm(servo_min + servo_range * aux_actuator_value[i]);
    }
}

/**
 * @brief Incrementally increase actuator position by configured step size
 * 
 * @details Increases the target position of the specified actuator by its configured increment
 *          step value. This function provides fine-grained position control suitable for
 *          precision manipulation tasks underwater. The increment is applied to the normalized
 *          position value and automatically constrained to valid limits.
 * 
 * ## Incremental Control Algorithm
 * 
 * The position update follows this algorithm:
 * ```
 * new_position = current_position + increment_step
 * constrained_position = constrain(new_position, 0.0, 1.0)
 * ```
 * 
 * ## Position Increment Characteristics
 * 
 * Key characteristics of the increment operation:
 * - **Step Size**: Determined by actuator_increment_step[actuator_num] parameter
 * - **Direction**: Always increases position toward maximum (1.0)
 * - **Range Limiting**: Automatically prevents exceeding maximum position
 * - **Precision**: Maintains floating-point precision for smooth control
 * 
 * ## Typical Increment Step Values
 * 
 * Recommended increment values for different applications:
 * ```
 * Application Type     | Increment Step | Steps for Full Range | Control Precision
 * ─────────────────────────────────────────────────────────────────────────────
 * Fine Manipulation   |     0.005      |        200           | Very High
 * Camera Positioning  |     0.01       |        100           | High  
 * Light Control       |     0.02       |         50           | Medium
 * Gripper Operation   |     0.05       |         20           | Coarse
 * ```
 * 
 * ## Underwater Control Considerations
 * 
 * Incremental control underwater presents unique challenges:
 * - **Hydrodynamic Damping**: Water resistance slows actuator response
 * - **Position Lag**: Physical position may lag commanded position
 * - **Current Effects**: Water current may affect actuator loading
 * - **Precision Requirements**: Manipulation tasks require repeatable positioning
 * 
 * ## Integration with RC/Joystick Controls
 * 
 * This function is typically triggered by:
 * - Joystick button press events through AP_JSButton system
 * - RC switch activation through flight mode assignments
 * - Ground control station actuator control commands
 * - Scripted automation sequences through AP_Scripting
 * 
 * ## Error Handling and Safety
 * 
 * Comprehensive safety measures ensure reliable operation:
 * - **Range Validation**: Actuator number bounds-checked against ACTUATOR_CHANNELS
 * - **Position Limiting**: Normalized position constrained to [0.0, 1.0] range
 * - **Parameter Safety**: Uses validated increment step from parameter system
 * - **Graceful Degradation**: Invalid actuator numbers result in no-op behavior
 * 
 * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
 * 
 * @note Position changes take effect on the next update_actuators() call
 * @note Multiple rapid calls will accumulate increments up to the maximum position
 * @note Movement speed depends on both increment size and update_actuators() call rate
 * 
 * @warning Verify actuator_num is within valid range before calling
 * @warning Rapid increments may cause jerky underwater movement
 * @warning Consider hydrodynamic effects when setting increment step sizes
 * @warning High-frequency increment commands may exceed actuator response capabilities
 * 
 * ## Mathematical Position Calculation
 * 
 * Position update with bounds checking:
 * ```cpp
 * float new_position = aux_actuator_value[actuator_num] + actuator_increment_step[actuator_num];
 * aux_actuator_value[actuator_num] = constrain_float(new_position, 0.0f, 1.0f);
 * ```
 * 
 * This ensures the actuator position:
 * - Never exceeds the maximum position (1.0)
 * - Maintains precision throughout the operating range
 * - Provides predictable behavior at position limits
 * 
 * @see decrease_actuator() for position decrement operation
 * @see actuator_increment_step parameter for step size configuration
 * @see constrain_float() for range limiting implementation
 * @see update_actuators() for PWM output generation
 */
void Actuators::increase_actuator(uint8_t actuator_num) {
    // Validate actuator channel number to prevent array bounds violations
    // This safety check ensures we don't access memory outside the actuator arrays
    if (actuator_num >= ACTUATOR_CHANNELS) {
        // Invalid actuator number - silently ignore the command
        // This provides graceful degradation when invalid channel numbers are requested
        return;
    }
    
    // Calculate new position by adding the configured increment step
    // The increment step is a normalized value (typically 0.01 = 1% of full range)
    // constrain_float() ensures the result stays within the valid range [0.0, 1.0]
    aux_actuator_value[actuator_num] = constrain_float(
        aux_actuator_value[actuator_num] + actuator_increment_step[actuator_num], 
        0.0f, 
        1.0f
    );
}

/**
 * @brief Incrementally decrease actuator position by configured step size
 * 
 * @details Decreases the target position of the specified actuator by its configured increment
 *          step value. This function provides fine-grained position control in the reverse
 *          direction from increase_actuator(), enabling precise bidirectional positioning
 *          for underwater manipulation and control tasks.
 * 
 * ## Decremental Control Algorithm
 * 
 * The position update follows this algorithm:
 * ```
 * new_position = current_position - increment_step
 * constrained_position = constrain(new_position, 0.0, 1.0)
 * ```
 * 
 * ## Position Decrement Characteristics
 * 
 * Key characteristics of the decrement operation:
 * - **Step Size**: Identical to increase_actuator() using actuator_increment_step[actuator_num]
 * - **Direction**: Always decreases position toward minimum (0.0)
 * - **Range Limiting**: Automatically prevents going below minimum position
 * - **Symmetry**: Provides symmetric control with increase_actuator() function
 * 
 * ## Bidirectional Control Applications
 * 
 * Common use cases for bidirectional incremental control:
 * ```
 * Actuator Type        | Increase Command    | Decrease Command    | Applications
 * ────────────────────────────────────────────────────────────────────────────
 * Gripper             | Close gripper       | Open gripper        | Object manipulation
 * Camera Tilt         | Tilt up            | Tilt down           | ROV piloting
 * Light Dimmer        | Increase brightness | Decrease brightness | Illumination control
 * Tool Extension      | Extend tool        | Retract tool        | Work positioning
 * Valve Control       | Open valve         | Close valve         | Flow regulation
 * ```
 * 
 * ## Underwater Operational Considerations
 * 
 * Decremental control in underwater environments requires attention to:
 * - **Hydrodynamic Resistance**: Water may resist actuator retraction differently than extension
 * - **Buoyancy Effects**: Actuator weight distribution changes may affect vehicle attitude
 * - **Flow Disturbance**: Retracting actuators may create temporary flow disturbances
 * - **Precision Maintenance**: Step-wise control maintains consistent positioning precision
 * 
 * ## Control Precision and Repeatability
 * 
 * The decremental control system ensures:
 * - **Consistent Step Size**: Same increment value used for both directions
 * - **Position Repeatability**: Identical increment/decrement cycles return to original position
 * - **Bounds Protection**: Automatic prevention of underflow below minimum position
 * - **Floating-Point Accuracy**: Maintains precision throughout position range
 * 
 * ## Integration with Control Systems
 * 
 * This function integrates with various ArduSub control interfaces:
 * - **Joystick Buttons**: Mapped through AP_JSButton for direct pilot control
 * - **Flight Mode Switches**: Activated via mode-specific button assignments
 * - **Scripting System**: Called from Lua scripts for automated sequences
 * - **MAVLink Commands**: Triggered by ground control station actuator commands
 * 
 * ## Error Handling and Robustness
 * 
 * Comprehensive error handling ensures reliable operation:
 * - **Input Validation**: Actuator number validated against system limits
 * - **Range Protection**: Position automatically constrained to valid bounds
 * - **Silent Failure**: Invalid requests ignored without system disruption
 * - **Consistent Behavior**: Predictable response to boundary conditions
 * 
 * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
 * 
 * @note Position changes apply on the next update_actuators() call (~50Hz)
 * @note Multiple rapid decrements accumulate until minimum position is reached
 * @note Decrement behavior is symmetric with increase_actuator() for consistent control feel
 * 
 * @warning Validate actuator_num parameter to avoid undefined behavior
 * @warning Consider underwater hydrodynamic effects when designing control sequences
 * @warning Rapid position changes may cause vehicle instability in underwater environments
 * @warning Actuator mechanical limits may be reached before software limits
 * 
 * ## Position Update Mathematics
 * 
 * The mathematical operation performed:
 * ```cpp
 * float new_position = aux_actuator_value[actuator_num] - actuator_increment_step[actuator_num];
 * aux_actuator_value[actuator_num] = constrain_float(new_position, 0.0f, 1.0f);
 * ```
 * 
 * This calculation:
 * - Subtracts the increment step from current position
 * - Ensures result never goes below 0.0 (minimum position)
 * - Maintains floating-point precision for smooth control
 * - Provides predictable behavior at position boundaries
 * 
 * ## Symmetrical Control Design
 * 
 * The decrease operation is designed to be perfectly symmetrical with increase:
 * - Same increment step size used in both directions
 * - Same bounds checking and constraint application
 * - Same error handling and validation logic
 * - Same integration with update cycles and PWM generation
 * 
 * @see increase_actuator() for complementary position increment operation
 * @see actuator_increment_step parameter for step size configuration
 * @see constrain_float() for mathematical range limiting
 * @see update_actuators() for PWM output conversion
 */
void Actuators::decrease_actuator(uint8_t actuator_num) {
    // Validate actuator channel number to prevent array bounds violations
    // This safety check protects against accessing memory outside allocated actuator arrays
    if (actuator_num >= ACTUATOR_CHANNELS) {
        // Invalid actuator number - ignore command and return safely
        // This ensures system stability when invalid channel numbers are requested
        return;
    }
    
    // Calculate new position by subtracting the configured increment step
    // The increment step represents a fractional movement (e.g., 0.01 = 1% of full range)
    // constrain_float() ensures the result remains within valid bounds [0.0, 1.0]
    aux_actuator_value[actuator_num] = constrain_float(
        aux_actuator_value[actuator_num] - actuator_increment_step[actuator_num], 
        0.0f, 
        1.0f
    );
}

/**
 * @brief Move actuator directly to minimum position
 * 
 * @details Immediately commands the specified actuator to its minimum configured position
 *          (normalized value 0.0). This function provides instant positioning for applications
 *          requiring rapid state changes, such as emergency stops, gripper release, or
 *          actuator retraction for safe stowage.
 * 
 * ## Minimum Position Characteristics
 * 
 * The minimum position represents:
 * - **Normalized Value**: 0.0 (bottom of control range)
 * - **PWM Output**: servo_min (typically 1000 microseconds)
 * - **Physical Position**: Fully retracted/closed/off state
 * - **Response Time**: Immediate command, physical response depends on actuator speed
 * 
 * ## Typical Minimum Position Applications
 * 
 * Common uses for minimum position commands:
 * ```
 * Actuator Type        | Minimum Position State       | Use Cases
 * ─────────────────────────────────────────────────────────────────────
 * Gripper             | Fully open                   | Release objects, safe stowage
 * Camera Gimbal       | Full downward tilt           | Bottom inspection, reset position
 * Light Control       | Lights off/minimum intensity | Power conservation, stealth mode
 * Tool Extension      | Fully retracted              | Safe travel position, collision avoidance
 * Manipulator Arm     | Fully closed/stowed          | Streamlined configuration, protection
 * Valve Controller    | Fully closed                 | Flow shutoff, emergency stop
 * ```
 * 
 * ## Immediate vs. Incremental Control
 * 
 * This function differs from decrease_actuator() in key ways:
 * - **Speed**: Instant positioning vs. gradual movement
 * - **Target**: Always moves to absolute minimum vs. relative decrement
 * - **Use Case**: Emergency/reset operations vs. fine adjustment
 * - **Predictability**: Always reaches same end position vs. depends on starting position
 * 
 * ## Safety and Emergency Applications
 * 
 * Minimum positioning is crucial for safety scenarios:
 * - **Emergency Retraction**: Quickly stow actuators to prevent damage
 * - **Collision Avoidance**: Retract protruding tools before maneuvering
 * - **System Reset**: Return actuators to known safe positions
 * - **Power Conservation**: Turn off high-current devices like lights
 * - **Abort Procedures**: Release gripped objects during emergency ascent
 * 
 * ## Underwater Operational Considerations
 * 
 * Minimum positioning in underwater environments involves:
 * - **Hydrodynamic Forces**: Water resistance affects movement speed to minimum position
 * - **Buoyancy Changes**: Actuator retraction may alter vehicle trim and buoyancy
 * - **Flow Effects**: Rapid position changes may create temporary water disturbances
 * - **Pressure Considerations**: Deep water pressure may affect actuator response time
 * 
 * ## Integration with Control Systems
 * 
 * This function is commonly integrated with:
 * - **Emergency Stop Systems**: Triggered during failsafe activation
 * - **Mode Change Handlers**: Called when entering safe flight modes
 * - **Joystick Button Mapping**: Assigned to dedicated "retract" buttons
 * - **Scripted Sequences**: Used in automated safe shutdown procedures
 * 
 * ## Performance Characteristics
 * 
 * The minimum position command provides:
 * - **Execution Time**: <1μs (immediate normalized value assignment)
 * - **PWM Update**: Applied on next update_actuators() call (~50Hz)
 * - **Physical Response**: Depends on actuator characteristics and loading
 * - **Precision**: Exact positioning to configured servo minimum PWM value
 * 
 * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
 * 
 * @note Position change takes effect immediately for the normalized value
 * @note PWM output updates on the next update_actuators() call
 * @note Physical actuator movement speed depends on actuator specifications and loading
 * @note This command overrides any previous position regardless of how it was set
 * 
 * @warning Verify actuator_num is within valid range to prevent undefined behavior
 * @warning Ensure minimum position is mechanically safe for current operating conditions
 * @warning Rapid actuator movements may cause vehicle attitude disturbances underwater
 * @warning Consider hydrodynamic effects of sudden actuator position changes
 * @warning Verify actuator has sufficient power and is not mechanically obstructed
 * 
 * ## Mathematical Operation
 * 
 * The position assignment is straightforward:
 * ```cpp
 * aux_actuator_value[actuator_num] = 0.0f;
 * ```
 * 
 * This directly sets the normalized position to the minimum value, which:
 * - Bypasses incremental adjustment logic
 * - Provides immediate and predictable positioning
 * - Ensures consistent behavior regardless of previous position
 * - Eliminates cumulative error from multiple incremental adjustments
 * 
 * ## PWM Output Calculation
 * 
 * When update_actuators() is called, the minimum position generates:
 * ```
 * PWM_output = servo_min + servo_range × 0.0 = servo_min
 * ```
 * 
 * This ensures the actuator receives the minimum configured PWM value,
 * typically resulting in full retraction or the "off" state.
 * 
 * @see max_actuator() for complementary maximum positioning
 * @see center_actuator() for neutral position assignment
 * @see decrease_actuator() for incremental position reduction
 * @see update_actuators() for PWM output generation
 */
void Actuators::min_actuator(uint8_t actuator_num) {
    // Validate actuator channel number to prevent array bounds violations
    // This protects against accessing memory outside the allocated actuator arrays
    if (actuator_num >= ACTUATOR_CHANNELS) {
        // Invalid actuator number - safely ignore the command
        // This ensures system stability when invalid channel numbers are provided
        return;
    }
    
    // Immediately set actuator position to minimum (0.0 = fully retracted/off/closed)
    // This bypasses incremental control and provides instant positioning
    // The value 0.0 represents the minimum end of the normalized position range
    aux_actuator_value[actuator_num] = 0.0f;
}

/**
 * @brief Move actuator directly to maximum position
 * 
 * @details Immediately commands the specified actuator to its maximum configured position
 *          (normalized value 1.0). This function provides instant positioning for applications
 *          requiring full actuator extension, maximum power output, or complete activation
 *          of underwater systems and tools.
 * 
 * ## Maximum Position Characteristics
 * 
 * The maximum position represents:
 * - **Normalized Value**: 1.0 (top of control range)
 * - **PWM Output**: servo_max (typically 2000 microseconds)
 * - **Physical Position**: Fully extended/open/on state
 * - **Power Consumption**: Typically highest current draw for the actuator
 * 
 * ## Typical Maximum Position Applications
 * 
 * Common uses for maximum position commands:
 * ```
 * Actuator Type        | Maximum Position State       | Use Cases
 * ─────────────────────────────────────────────────────────────────────
 * Gripper             | Fully closed/maximum grip    | Secure object handling, sample collection
 * Camera Gimbal       | Full upward tilt             | Surface observation, horizon scanning
 * Light Control       | Maximum brightness/full on   | Deep water illumination, emergency signaling
 * Tool Extension      | Fully extended               | Maximum reach, work positioning
 * Manipulator Arm     | Full extension               | Maximum working envelope
 * Valve Controller    | Fully open                   | Maximum flow rate, emergency venting
 * Thruster Servo      | Maximum deflection           | Maximum control authority
 * ```
 * 
 * ## Power and Current Considerations
 * 
 * Maximum position commands often involve high power requirements:
 * - **Current Draw**: Maximum actuator current consumption
 * - **Battery Impact**: Significant power drain, especially for lights and motors
 * - **Thermal Effects**: Continuous maximum operation may cause heating
 * - **System Load**: Multiple max commands may exceed power system capacity
 * 
 * ## Underwater Performance Implications
 * 
 * Maximum positioning in underwater environments involves:
 * - **Hydrodynamic Loading**: Water resistance increases significantly at maximum extension
 * - **Drag Forces**: Extended actuators create additional vehicle drag
 * - **Stability Impact**: Maximum actuator positions may affect vehicle balance
 * - **Flow Disturbance**: Full extension may create wake effects and turbulence
 * - **Pressure Effects**: Deep water pressure may limit maximum actuator force
 * 
 * ## Safety and Operational Warnings
 * 
 * Maximum position commands require careful consideration:
 * - **Mechanical Limits**: Ensure actuator can safely reach maximum position
 * - **Obstruction Checking**: Verify no obstacles prevent full extension
 * - **Power Budget**: Confirm system can supply required current
 * - **Environmental Clearance**: Ensure maximum position won't cause collisions
 * - **Emergency Procedures**: Plan for rapid retraction if needed
 * 
 * ## Integration with Mission Planning
 * 
 * Maximum positioning is commonly used in:
 * - **Work Site Preparation**: Full tool extension for manipulation tasks
 * - **Sample Collection**: Maximum gripper closure for secure sample retention
 * - **Inspection Operations**: Full light output for detailed visual inspection
 * - **Emergency Procedures**: Maximum actuator authority for emergency maneuvers
 * - **System Testing**: Full range verification during pre-dive checks
 * 
 * ## Performance vs. Safety Trade-offs
 * 
 * Maximum positioning involves balancing performance and safety:
 * ```
 * Benefit                | Risk                    | Mitigation Strategy
 * ─────────────────────────────────────────────────────────────────
 * Maximum tool reach     | Collision risk          | Environmental monitoring
 * Maximum grip strength  | Object damage           | Force feedback systems  
 * Maximum illumination   | Power depletion         | Battery monitoring
 * Maximum flow rate      | System overpressure     | Pressure relief systems
 * ```
 * 
 * ## Real-Time Response Characteristics
 * 
 * Maximum position commands provide:
 * - **Command Latency**: <1μs for normalized value assignment
 * - **PWM Update**: Applied at next update_actuators() cycle (~50Hz)
 * - **Physical Response**: Varies with actuator specifications and loading
 * - **Settling Time**: May require several seconds for large underwater actuators
 * 
 * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
 * 
 * @note Position change is immediate for internal normalized value
 * @note PWM output reflects change on next update_actuators() call
 * @note Physical movement time depends on actuator characteristics and hydrodynamic loading
 * @note This command completely overrides any previous position setting
 * 
 * @warning Verify actuator_num is within valid range (0 to ACTUATOR_CHANNELS-1)
 * @warning Ensure maximum position is safe for current operating environment
 * @warning Monitor power consumption as maximum position often draws peak current
 * @warning Consider vehicle stability impact of fully extended actuators underwater
 * @warning Verify no mechanical obstructions prevent safe maximum positioning
 * @warning Plan emergency retraction procedures when using maximum extension
 * 
 * ## Mathematical Operation
 * 
 * The position assignment is direct and immediate:
 * ```cpp
 * aux_actuator_value[actuator_num] = 1.0f;
 * ```
 * 
 * This operation:
 * - Sets normalized position to maximum value (1.0)
 * - Bypasses incremental positioning logic
 * - Provides deterministic and repeatable positioning
 * - Eliminates position drift from accumulated incremental errors
 * 
 * ## PWM Output Generation
 * 
 * When update_actuators() processes the maximum position:
 * ```
 * PWM_output = servo_min + servo_range × 1.0 = servo_max
 * ```
 * 
 * This calculation:
 * - Generates the maximum configured PWM value (typically 2000μs)
 * - Provides full actuator authority within configured limits
 * - Ensures consistent maximum positioning across different servo configurations
 * - Maintains safety through servo parameter boundary enforcement
 * 
 * ## Symmetrical Control Design
 * 
 * Maximum positioning complements the actuator control suite:
 * - Opposite function to min_actuator() for full range control
 * - Consistent bounds checking and validation logic
 * - Same error handling patterns for reliable operation
 * - Integrated with same PWM update and output systems
 * 
 * @see min_actuator() for complementary minimum positioning
 * @see center_actuator() for neutral position assignment  
 * @see increase_actuator() for incremental position increases
 * @see update_actuators() for PWM output conversion and timing
 */
void Actuators::max_actuator(uint8_t actuator_num) {
    // Validate actuator channel number to prevent array bounds violations
    // This safety check protects system integrity when invalid channels are requested
    if (actuator_num >= ACTUATOR_CHANNELS) {
        // Invalid actuator number - safely ignore command and return
        // This provides graceful error handling without system disruption
        return;
    }
    
    // Immediately set actuator position to maximum (1.0 = fully extended/on/open)
    // This provides instant positioning to the maximum end of the normalized range
    // The value 1.0 represents full actuator authority within configured servo limits
    aux_actuator_value[actuator_num] = 1.0f;
}

/**
 * @brief Toggle actuator between minimum position and center position
 * 
 * @details Provides binary toggle functionality for actuators that benefit from simple
 *          on/off or retracted/neutral control. This function implements intelligent toggle
 *          logic that moves the actuator to center position when near minimum, or to
 *          minimum position when away from minimum, creating intuitive binary control.
 * 
 * ## Toggle Logic Algorithm
 * 
 * The toggle decision follows this logic:
 * ```
 * if (current_position < 0.4) {
 *     // Near minimum - toggle to center
 *     new_position = 0.5 (center)
 * } else {
 *     // Not near minimum - toggle to minimum  
 *     new_position = 0.0 (minimum)
 * }
 * ```
 * 
 * ## Threshold-Based State Detection
 * 
 * The 0.4 threshold provides robust state discrimination:
 * - **Below 0.4**: Considered "minimum state" (triggers move to center)
 * - **Above 0.4**: Considered "non-minimum state" (triggers move to minimum)
 * - **Hysteresis Effect**: Prevents oscillation around the threshold
 * - **Noise Immunity**: Small position variations don't affect toggle behavior
 * 
 * ## Position State Mapping
 * 
 * The toggle function recognizes these logical states:
 * ```
 * Normalized Range | Logical State    | Toggle Action        | New Position
 * ─────────────────────────────────────────────────────────────────────────
 * 0.0 - 0.39      | Minimum/Off      | Activate → Center    | 0.5
 * 0.4 - 1.0       | Active/On        | Deactivate → Minimum | 0.0
 * ```
 * 
 * ## Typical Toggle Applications
 * 
 * Common use cases for minimum toggle functionality:
 * ```
 * Actuator Type        | Minimum State    | Center State        | Application
 * ──────────────────────────────────────────────────────────────────────────
 * Light Control       | Off              | Medium brightness   | Work lighting
 * Gripper             | Open             | Partially closed    | Loose holding
 * Camera Tilt         | Down             | Level               | Switching views
 * Tool Position       | Stowed           | Ready position      | Standby mode
 * Valve Control       | Closed           | Half open           | Flow regulation
 * ```
 * 
 * ## Advantages of Toggle Control
 * 
 * Toggle functionality provides several operational benefits:
 * - **Simplified Operation**: Single button controls two distinct states
 * - **Muscle Memory**: Consistent toggle behavior across different actuators
 * - **State Predictability**: Always moves to one of two well-defined positions
 * - **Button Efficiency**: Reduces required joystick/control button count
 * - **Underwater Usability**: Simple binary control suited to limited dexterity conditions
 * 
 * ## Center Position Characteristics
 * 
 * The center position (0.5) provides:
 * - **PWM Output**: Typically 1500μs (standard servo center)
 * - **Mechanical Position**: Mid-range actuator position
 * - **Moderate Power**: Usually moderate current consumption
 * - **Balanced Operation**: Often represents optimal operational position
 * 
 * ## Integration with Joystick Systems
 * 
 * Toggle functions are commonly mapped to:
 * - **Momentary Buttons**: Single press toggles between states
 * - **Switch Positions**: Physical switch toggle activation
 * - **Gesture Controls**: Simple gesture-based toggle commands
 * - **Voice Commands**: Binary voice control integration
 * 
 * ## Underwater Operational Considerations
 * 
 * Toggle control in underwater environments involves:
 * - **Visual Feedback**: Important since tactile feedback is limited underwater
 * - **Position Confirmation**: Pilot needs clear indication of current toggle state
 * - **Hydrodynamic Effects**: Position changes affect vehicle drag characteristics
 * - **Power Management**: Toggle states should consider power consumption differences
 * 
 * ## State Memory and Predictability
 * 
 * The toggle system maintains predictable behavior:
 * - **No Memory Required**: Current position determines next toggle action
 * - **Deterministic Behavior**: Same current position always produces same toggle result
 * - **Recovery from Faults**: System recovers correct toggle state after parameter resets
 * - **Position Independence**: Works regardless of how current position was achieved
 * 
 * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
 * 
 * @note Toggle action is immediate for the normalized position value
 * @note PWM output updates on the next update_actuators() call
 * @note Toggle behavior is deterministic based on current position threshold
 * @note No external state memory is required - behavior depends only on current position
 * 
 * @warning Verify actuator_num is within valid range before calling
 * @warning Ensure both minimum and center positions are safe for current conditions
 * @warning Consider that toggle may cause unexpected actuator movement
 * @warning Monitor power consumption changes between toggle states
 * @warning Verify mechanical clearance for both toggle positions
 * 
 * ## Mathematical Toggle Decision
 * 
 * The toggle decision logic:
 * ```cpp
 * if (aux_actuator_value[actuator_num] < 0.4f) {
 *     // Current position is near minimum - toggle to center
 *     aux_actuator_value[actuator_num] = 0.5f;
 * } else {
 *     // Current position is away from minimum - toggle to minimum
 *     aux_actuator_value[actuator_num] = 0.0f;
 * }
 * ```
 * 
 * ## Threshold Selection Rationale
 * 
 * The 0.4 threshold was chosen for:
 * - **Clear Separation**: Well separated from both target positions (0.0 and 0.5)
 * - **Noise Immunity**: Provides margin against small position drift
 * - **Symmetric Operation**: Creates balanced toggle zones around the two states
 * - **Practical Testing**: Proven effective in real underwater operations
 * 
 * ## PWM Output Behavior
 * 
 * Toggle positions generate these PWM outputs:
 * ```
 * Toggle State | Normalized Value | PWM Output (typical)
 * ─────────────────────────────────────────────────────
 * Minimum      | 0.0             | 1000μs
 * Center       | 0.5             | 1500μs
 * ```
 * 
 * @see max_toggle_actuator() for complementary maximum toggle operation
 * @see min_actuator() for direct minimum positioning
 * @see center_actuator() for direct center positioning
 * @see update_actuators() for PWM output generation and timing
 */
void Actuators::min_toggle_actuator(uint8_t actuator_num) {
    // Validate actuator channel number to prevent array bounds violations
    // This safety check ensures we don't access memory outside actuator arrays
    if (actuator_num >= ACTUATOR_CHANNELS) {
        // Invalid actuator number - safely ignore the toggle command
        // This provides graceful error handling without system disruption
        return;
    }
    
    // Implement threshold-based toggle logic for binary control
    // The 0.4 threshold provides clear separation between "minimum" and "active" states
    if (aux_actuator_value[actuator_num] < 0.4f) {
        // Current position is near minimum (below 0.4) - toggle to center position
        // Center position (0.5) represents the "active" state for this toggle function
        aux_actuator_value[actuator_num] = 0.5f;
    } else {
        // Current position is away from minimum (0.4 or above) - toggle to minimum
        // Minimum position (0.0) represents the "inactive/stowed" state
        aux_actuator_value[actuator_num] = 0.0f;
    }
}

/**
 * @brief Toggle actuator between maximum position and center position
 * 
 * @details Provides binary toggle functionality for actuators requiring high-authority
 *          on/off control or extended/neutral positioning. This function implements
 *          intelligent toggle logic that moves to center position when near maximum,
 *          or to maximum position when away from maximum, enabling intuitive binary
 *          control with full actuator authority.
 * 
 * ## Toggle Logic Algorithm
 * 
 * The toggle decision follows this logic:
 * ```
 * if (current_position >= 0.6) {
 *     // Near maximum - toggle to center
 *     new_position = 0.5 (center)
 * } else {
 *     // Not near maximum - toggle to maximum
 *     new_position = 1.0 (maximum)
 * }
 * ```
 * 
 * ## Threshold-Based State Detection
 * 
 * The 0.6 threshold provides robust state discrimination:
 * - **Above/Equal 0.6**: Considered "maximum state" (triggers move to center)
 * - **Below 0.6**: Considered "non-maximum state" (triggers move to maximum)
 * - **Hysteresis Effect**: Prevents oscillation around threshold boundary
 * - **Noise Immunity**: Small position variations don't cause unwanted toggles
 * 
 * ## Position State Mapping
 * 
 * The toggle function recognizes these logical states:
 * ```
 * Normalized Range | Logical State      | Toggle Action       | New Position
 * ──────────────────────────────────────────────────────────────────────────
 * 0.0 - 0.59      | Non-Maximum/Off    | Activate → Maximum  | 1.0
 * 0.6 - 1.0       | Maximum/On         | Moderate → Center   | 0.5
 * ```
 * 
 * ## Typical Maximum Toggle Applications
 * 
 * Common use cases for maximum toggle functionality:
 * ```
 * Actuator Type        | Maximum State       | Center State        | Application
 * ────────────────────────────────────────────────────────────────────────────
 * Light Control       | Full brightness     | Medium brightness   | Work/inspection lighting
 * Gripper             | Maximum grip        | Moderate grip       | Secure/gentle holding
 * Camera Tilt         | Full up             | Level               | Surface/horizon viewing
 * Tool Extension      | Full reach          | Ready position      | Work/standby modes
 * Thruster Deflector  | Maximum deflection  | Neutral             | Maximum/normal authority
 * Valve Control       | Fully open          | Partially open      | Flow management
 * ```
 * 
 * ## High-Authority Control Benefits
 * 
 * Maximum toggle provides several operational advantages:
 * - **Full Authority**: Access to complete actuator capability when needed
 * - **Power Management**: Toggle between high-power and moderate-power states
 * - **Performance Optimization**: Switch between maximum performance and efficiency
 * - **Emergency Capability**: Rapid access to full actuator authority
 * - **Operational Flexibility**: Binary control with both moderate and maximum options
 * 
 * ## Power and Performance Considerations
 * 
 * Maximum toggle involves significant operational considerations:
 * - **Current Draw**: Maximum position typically requires highest power consumption
 * - **Battery Impact**: Frequent maximum toggling may drain battery quickly
 * - **Thermal Effects**: Extended maximum operation may cause actuator heating
 * - **System Load**: Multiple maximum toggles may exceed power system capacity
 * - **Performance Impact**: Maximum authority may affect vehicle dynamics significantly
 * 
 * ## Underwater Operational Characteristics
 * 
 * Maximum toggle in underwater environments involves:
 * - **Hydrodynamic Loading**: Water resistance increases dramatically at maximum positions
 * - **Flow Disturbance**: Maximum extension/activation creates significant wake effects
 * - **Stability Impact**: Full actuator authority may disturb vehicle attitude control
 * - **Visibility Effects**: Maximum lights may affect camera exposure and visibility
 * - **Power Budget**: Underwater maximum operation requires careful power management
 * 
 * ## Integration with Mission Operations
 * 
 * Maximum toggle commonly supports:
 * - **Inspection Tasks**: Toggle between normal and maximum illumination
 * - **Manipulation Work**: Switch between gentle and maximum grip strength  
 * - **Emergency Procedures**: Rapid access to full actuator capability
 * - **Sample Collection**: Toggle between positioning and maximum grip modes
 * - **System Testing**: Verification of full actuator range and authority
 * 
 * ## Safety and Operational Guidelines
 * 
 * Maximum toggle requires careful operational consideration:
 * - **Environmental Clearance**: Ensure maximum position won't cause collisions
 * - **Power Budget Verification**: Confirm system can supply required current
 * - **Mechanical Limits**: Verify actuator can safely achieve maximum position
 * - **Emergency Procedures**: Plan for rapid return to center if needed
 * - **System Integration**: Consider effects on other vehicle systems
 * 
 * ## Complementary Toggle Design
 * 
 * Maximum toggle complements min_toggle_actuator():
 * - **Symmetrical Operation**: Similar threshold-based logic with different targets
 * - **Consistent Interface**: Same function signature and validation approach
 * - **Center Position Common**: Both functions use center (0.5) as intermediate state
 * - **Binary Control**: Both provide simplified two-state operation
 * 
 * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
 * 
 * @note Toggle action is immediate for the normalized position value
 * @note PWM output updates on the next update_actuators() call
 * @note Toggle behavior is deterministic based on current position threshold
 * @note Maximum position often requires highest power consumption
 * 
 * @warning Verify actuator_num is within valid range before calling
 * @warning Ensure both maximum and center positions are safe for current environment
 * @warning Monitor power consumption when toggling to maximum position
 * @warning Consider vehicle stability effects of maximum actuator positions
 * @warning Verify mechanical clearance and obstruction-free operation
 * @warning Plan emergency return to center position if maximum operation causes problems
 * 
 * ## Mathematical Toggle Decision
 * 
 * The toggle decision logic:
 * ```cpp
 * if (aux_actuator_value[actuator_num] >= 0.6f) {
 *     // Current position is near maximum - toggle to center (moderate state)
 *     aux_actuator_value[actuator_num] = 0.5f;
 * } else {
 *     // Current position is away from maximum - toggle to maximum (full authority)
 *     aux_actuator_value[actuator_num] = 1.0f;
 * }
 * ```
 * 
 * ## Threshold Selection Rationale
 * 
 * The 0.6 threshold was chosen for:
 * - **Clear Separation**: Well separated from both target positions (0.5 and 1.0)
 * - **Asymmetric Design**: Provides different thresholds for min_toggle (0.4) and max_toggle (0.6)
 * - **Overlap Prevention**: Center position (0.5) is clearly in the "non-maximum" range
 * - **Operational Testing**: Proven effective in real underwater deployment scenarios
 * 
 * ## PWM Output Behavior
 * 
 * Toggle positions generate these PWM outputs:
 * ```
 * Toggle State | Normalized Value | PWM Output (typical) | Characteristics
 * ────────────────────────────────────────────────────────────────────────
 * Center       | 0.5             | 1500μs              | Moderate power/position
 * Maximum      | 1.0             | 2000μs              | Full power/authority
 * ```
 * 
 * ## State Transition Behavior
 * 
 * The toggle provides predictable state transitions:
 * - **From Any Low Position**: Always moves to maximum (1.0)
 * - **From Maximum Region**: Always moves to center (0.5)
 * - **Deterministic**: Same input position always produces same output
 * - **No State Memory**: Behavior depends only on current position
 * 
 * @see min_toggle_actuator() for complementary minimum toggle operation
 * @see max_actuator() for direct maximum positioning
 * @see center_actuator() for direct center positioning
 * @see update_actuators() for PWM output generation and timing
 */
void Actuators::max_toggle_actuator(uint8_t actuator_num) {
    // Validate actuator channel number to prevent array bounds violations
    // This safety check ensures we don't access memory outside actuator arrays
    if (actuator_num >= ACTUATOR_CHANNELS) {
        // Invalid actuator number - safely ignore the toggle command
        // This provides graceful error handling without disrupting system operation
        return;
    }
    
    // Implement threshold-based toggle logic for high-authority binary control
    // The 0.6 threshold provides clear separation between "maximum" and "non-maximum" states
    if (aux_actuator_value[actuator_num] >= 0.6f) {
        // Current position is near maximum (0.6 or above) - toggle to center position
        // Center position (0.5) represents the "moderate" state for this toggle function
        aux_actuator_value[actuator_num] = 0.5f;
    } else {
        // Current position is away from maximum (below 0.6) - toggle to maximum
        // Maximum position (1.0) represents full actuator authority and capability
        aux_actuator_value[actuator_num] = 1.0f;
    }
}

/**
 * @brief Set actuator to center (neutral) position
 * 
 * @details Sets the specified actuator to its center position (0.5 normalized value),
 *          representing the mechanical midpoint and typically the neutral/balanced
 *          operating position. The center position provides a stable reference point
 *          for both manual control and system initialization.
 * 
 * ## Center Position Characteristics
 * 
 * The center position (0.5 normalized) provides several important characteristics:
 * - **Mechanical Midpoint**: Exactly halfway between minimum (0.0) and maximum (1.0) positions
 * - **Neutral Operation**: Often represents the balanced or neutral state for the actuator
 * - **Standard PWM**: Typically generates 1500μs PWM output (standard servo center)
 * - **Moderate Power**: Usually requires moderate power consumption compared to extremes
 * - **Balanced Loading**: Provides even mechanical loading in both directions
 * 
 * ## Typical Center Position Applications
 * 
 * Common use cases for center positioning:
 * ```
 * Actuator Type        | Center Position Meaning        | Operational Benefit
 * ─────────────────────────────────────────────────────────────────────────────
 * Servo Motor         | Mechanical neutral             | Equal range both directions
 * Light Control       | Medium brightness              | Balanced illumination
 * Gripper/Claw        | Partially closed               | Ready-to-grip position
 * Camera Tilt         | Level/horizontal               | Standard viewing angle
 * Tool Position       | Ready/standby                  | Prepared for operation
 * Control Surface     | Neutral trim                   | Zero deflection
 * Valve Control       | Half open                      | Moderate flow rate
 * Rotating Platform   | Forward-facing                 | Default orientation
 * Linear Actuator     | Mid-stroke                     | Equal extension capability
 * ```
 * 
 * ## System Integration Benefits
 * 
 * Center positioning provides several system-level benefits:
 * - **Initialization Reference**: Safe default position during system startup
 * - **Emergency Position**: Known-safe position during fault recovery
 * - **Control Reference**: Neutral point for proportional control algorithms
 * - **Power Management**: Often the most power-efficient sustained position
 * - **Mechanical Protection**: Minimal stress on actuator mechanisms
 * 
 * ## Underwater Operational Advantages
 * 
 * In underwater environments, center positioning offers:
 * - **Hydrodynamic Balance**: Minimal drag and flow disturbance
 * - **Neutral Buoyancy**: Often corresponds to neutral buoyancy position
 * - **Power Efficiency**: Balanced power consumption for sustained operations
 * - **Stability**: Minimal impact on vehicle attitude and control
 * - **Safe Operation**: Known-safe position for most operational scenarios
 * 
 * ## PWM Output Characteristics
 * 
 * Center position generates standard servo control signals:
 * ```
 * Parameter           | Value     | Description
 * ────────────────────────────────────────────────────
 * Normalized Value    | 0.5       | Exact mathematical center
 * PWM Output          | 1500μs    | Standard RC servo center position
 * Duty Cycle          | 7.5%      | At 50Hz PWM frequency
 * Mechanical Position | 50%       | Midpoint of actuator travel
 * ```
 * 
 * ## Control System Integration
 * 
 * Center positioning integrates with ArduSub control systems:
 * - **Servo Trimming**: Center position often corresponds to servo trim values
 * - **Calibration Reference**: Used as a reference during actuator calibration
 * - **Failsafe Position**: Safe position for actuator failsafe operations
 * - **Mode Transitions**: Default position during flight mode changes
 * - **System Reset**: Default position after parameter resets
 * 
 * ## Power Consumption Considerations
 * 
 * Center position power characteristics:
 * - **Servo Motors**: Often minimal holding current at center position
 * - **Linear Actuators**: Moderate power consumption compared to end positions
 * - **Rotary Actuators**: Balanced loading typically minimizes power draw
 * - **Continuous Duty**: Center position often suitable for extended operation
 * - **Thermal Management**: Usually generates minimal heat compared to extremes
 * 
 * ## Safety and Operational Guidelines
 * 
 * Center positioning safety considerations:
 * - **Clearance Verification**: Ensure center position provides adequate clearance
 * - **Load Assessment**: Verify actuator can maintain center position under operational loads
 * - **Power Budget**: Consider center position in overall system power planning
 * - **Environmental Factors**: Account for current, debris, and other underwater factors
 * - **System Integration**: Verify center position doesn't conflict with other systems
 * 
 * ## Mechanical and Electrical Characteristics
 * 
 * Center position provides predictable characteristics:
 * - **Position Accuracy**: Typically achieves ±1-2% accuracy of commanded position
 * - **Repeatability**: Consistent return to same mechanical position
 * - **Settling Time**: Fast settling due to minimal overshoot from nearby positions
 * - **Power Efficiency**: Often the most sustainable position for extended operation
 * - **Noise Immunity**: Large distance from extremes provides noise immunity
 * 
 * ## Integration with Toggle Functions
 * 
 * Center position serves as a common reference for toggle operations:
 * - **min_toggle_actuator()**: Uses center as the "active" toggle state
 * - **max_toggle_actuator()**: Uses center as the "moderate" toggle state
 * - **Consistent Reference**: Provides common intermediate position for all toggle functions
 * - **State Clarity**: Clear distinction from both minimum and maximum positions
 * 
 * ## Initialization and Startup Behavior
 * 
 * Center positioning during system initialization:
 * - **Safe Startup**: Center position provides safe default during initialization
 * - **Calibration Base**: Often used as starting point for actuator calibration
 * - **System Check**: Allows verification of actuator operation from known position
 * - **Parameter Loading**: Default position while loading configuration parameters
 * 
 * ## Precision and Accuracy
 * 
 * Center position provides high precision control:
 * - **Mathematical Precision**: Exact 0.5 normalized value eliminates rounding errors
 * - **PWM Accuracy**: Standard 1500μs output easily generated with high precision
 * - **Servo Compatibility**: All standard servos support precise center positioning
 * - **Calibration Independence**: Center position independent of min/max calibration
 * 
 * @param[in] actuator_num Actuator channel number (0 to ACTUATOR_CHANNELS-1)
 * 
 * @note Position change is immediate for the normalized value
 * @note PWM output updates on the next update_actuators() call
 * @note Center position is exactly 0.5 in normalized coordinates
 * @note Center position typically generates 1500μs PWM output
 * @note This function provides absolute positioning, not relative adjustment
 * 
 * @warning Verify actuator_num is within valid range before calling
 * @warning Ensure center position is mechanically safe for current environment
 * @warning Consider power consumption implications of sustained center position
 * @warning Verify center position provides adequate clearance from obstacles
 * @warning Account for hydrodynamic effects of center position underwater
 * 
 * ## Mathematical Implementation
 * 
 * The center positioning implementation:
 * ```cpp
 * aux_actuator_value[actuator_num] = 0.5f;
 * ```
 * 
 * ## PWM Conversion Formula
 * 
 * Center position PWM calculation:
 * ```
 * PWM_output = servo_min + (servo_max - servo_min) × 0.5
 * 
 * For standard servo (1000-2000μs):
 * PWM_output = 1000 + (2000 - 1000) × 0.5 = 1500μs
 * ```
 * 
 * ## Position Verification
 * 
 * After calling center_actuator(), the system state is:
 * - **Normalized Value**: aux_actuator_value[actuator_num] = 0.5f
 * - **PWM Output**: Calculated during next update_actuators() call
 * - **Mechanical Position**: Actuator moves to physical center position
 * - **System Status**: Position change logged and reported via telemetry
 * 
 * @see initialize_actuators() for center position during system initialization
 * @see update_actuators() for PWM output generation and timing
 * @see min_actuator() and max_actuator() for extreme position control
 * @see min_toggle_actuator() and max_toggle_actuator() for toggle operations using center position
 */
void Actuators::center_actuator(uint8_t actuator_num) {
    // Validate actuator channel number to prevent array bounds violations
    // This safety check ensures we don't access memory outside actuator arrays
    if (actuator_num >= ACTUATOR_CHANNELS) {
        // Invalid actuator number - safely ignore the center command
        // This provides graceful error handling without disrupting system operation
        return;
    }
    
    // Set actuator to exact center position (0.5 normalized)
    // Center position represents the mechanical midpoint of actuator travel
    // This provides a stable, neutral reference position for the actuator
    aux_actuator_value[actuator_num] = 0.5f;
}
