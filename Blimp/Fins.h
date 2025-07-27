/**
 * @file Fins.h
 * @brief Airship Fins Control Interface for Blimp Autonomous Navigation
 * 
 * @details This class implements a sophisticated sinusoidal fin-flapping control system
 *          for airship/blimp navigation, converting horizontal acceleration commands into
 *          coordinated fin movements. The system uses biomimetic oscillatory patterns
 *          to achieve efficient propulsion and precise maneuvering control.
 * 
 * Mathematical Foundation:
 * Each fin position is calculated using the sinusoidal equation:
 * fin_position(t) = amplitude * sin(2π * frequency * t + phase) + offset
 * 
 * Where:
 * - amplitude: Maximum deflection range (±45° typical)
 * - frequency: Base oscillation frequency (0.5-5.0 Hz operational range)
 * - phase: Phase offset for coordinated multi-fin operation
 * - offset: Steady-state bias for directional control
 * 
 * Control Mixing:
 * The system combines four primary control axes:
 * - Right/Left Translation: Differential amplitude modulation
 * - Forward/Backward Translation: Synchronized phase control
 * - Yaw Rotation: Counter-rotating fin pairs
 * - Vertical Control: Collective amplitude adjustment
 * 
 * @author ArduPilot Development Team
 * @version 1.0
 * @date 2024
 * 
 * @note This implementation is specifically designed for airfish-type fin configurations
 * @warning Improper fin configuration can result in vehicle instability or loss of control
 * @warning Always validate fin amplitude and frequency parameters before flight operations
 * 
 * @see AP_Notify for arming state integration
 * @see AP_Param for persistent parameter storage
 * 
 * Example Usage:
 * @code
 * // Initialize fins system with 400Hz control loop
 * Fins fins(400);
 * 
 * // Setup fins with amplitude and offset factors
 * fins.add_fin(0, 1.0, 0.8, 0.6, 0.9,    // Fin 0: right, front, yaw, down amplitude factors
 *                 0.1, 0.0, 0.0, 0.0);    // Fin 0: right, front, yaw, down offset factors
 * 
 * // Configure operating frequency
 * fins.freq_hz = 2.5;  // 2.5 Hz base frequency
 * 
 * // Set control inputs (normalized -1.0 to +1.0)
 * fins.right_out = 0.3;   // Move right
 * fins.front_out = 0.7;   // Move forward
 * fins.yaw_out = -0.2;    // Yaw left
 * fins.down_out = 0.1;    // Slight descent
 * 
 * // Generate fin outputs
 * fins.output();
 * @endcode
 */
#pragma once
#include <AP_Notify/AP_Notify.h>

extern const AP_HAL::HAL& hal;

/**
 * @brief Maximum number of fins supported by the control system
 * @details Current implementation supports up to 4 fins in various configurations.
 *          This limit is based on computational constraints and typical airship designs.
 * @warning Increasing NUM_FINS requires validation of control loop timing performance
 */
#define NUM_FINS 4

/**
 * @brief RC scaling factor for PWM signal conversion
 * @details Converts normalized control values to PWM microsecond values.
 *          Standard RC PWM range: 1000-2000 microseconds (1000 scale factor)
 */
#define RC_SCALE 1000
/**
 * @class Fins
 * @brief Airship Fins Control System for Blimp Navigation
 * 
 * @details The Fins class implements a biomimetic propulsion system that converts
 *          translational and rotational movement commands into coordinated fin
 *          oscillations. The system uses sinusoidal control patterns to achieve
 *          efficient thrust generation while maintaining precise directional control.
 * 
 * The control system operates on four primary axes:
 * - Lateral movement (right/left translation)
 * - Longitudinal movement (forward/backward translation)  
 * - Vertical movement (up/down translation)
 * - Rotational movement (yaw control)
 * 
 * Each fin's position is computed using the mathematical model:
 * position(t) = base_amplitude * control_factor * sin(2π * freq * t) + offset_factor * control_input
 * 
 * @note Friend classes Blimp and Loiter have direct access to internal state for
 *       high-frequency control loop integration
 * 
 * @warning This class contains safety-critical flight control functionality.
 *          Incorrect parameters or timing can result in vehicle loss of control.
 */
class Fins
{
public:
    friend class Blimp;    ///< Main blimp control class requires direct access
    friend class Loiter;   ///< Loiter mode requires direct access for position control

    /**
     * @enum motor_frame_class
     * @brief Defines the general frame classification for fin configurations
     * 
     * @details Frame classes determine the basic geometric arrangement and
     *          control characteristics of the fin system.
     */
    enum motor_frame_class {
        MOTOR_FRAME_UNDEFINED = 0,  ///< Undefined or unconfigured frame type
        MOTOR_FRAME_AIRFISH = 1,    ///< Airfish biomimetic configuration with undulating fins
    };

    /**
     * @enum motor_frame_type
     * @brief Specific frame type implementations within each frame class
     * 
     * @details Frame types provide detailed configuration parameters for
     *          specific airship designs and fin arrangements.
     */
    enum motor_frame_type {
        MOTOR_FRAME_TYPE_AIRFISH = 1,   ///< Standard airfish implementation with 4-fin configuration
    };

    /**
     * @brief Constructs the Fins control system with specified control loop rate
     * 
     * @details Initializes the sinusoidal fin control system with the specified
     *          update frequency. The loop rate determines the temporal resolution
     *          of the sinusoidal control signals and affects control smoothness.
     * 
     * @param[in] loop_rate Control loop frequency in Hz (typically 50-400Hz)
     * 
     * @note Higher loop rates provide smoother control but increase CPU load
     * @warning Loop rates below 50Hz may result in jerky fin movement
     * @warning Loop rates above 400Hz may exceed processor capabilities on some hardware
     * 
     * Example:
     * @code
     * // Create fins controller with 400Hz update rate
     * Fins fins_controller(400);
     * @endcode
     */
    Fins(uint16_t loop_rate);

    /**
     * @brief Parameter group information for persistent configuration storage
     * 
     * @details Static parameter table defining all configurable fins parameters
     *          including frequencies, amplitudes, and operational modes. Parameters
     *          are automatically loaded from EEPROM on system initialization.
     * 
     * @note This structure is used by the AP_Param system for automatic
     *       parameter management and ground station integration
     */
    static const struct AP_Param::GroupInfo        var_info[];

    /**
     * @brief Check if the fins system has been successfully initialized
     * 
     * @details Verifies that all fins have been properly configured and the
     *          control system is ready for operation. This method should be
     *          called before attempting any fin control operations.
     * 
     * @return true if initialization completed successfully
     * @return false if initialization failed or is incomplete
     * 
     * @note Currently always returns true for compatibility with existing code
     * @warning Future implementations may include actual initialization validation
     * 
     * Example:
     * @code
     * if (fins.initialised_ok()) {
     *     fins.setup_fins();
     *     fins.output();
     * } else {
     *     // Handle initialization failure
     *     AP_Logger::write_error("Fins initialization failed");
     * }
     * @endcode
     */
    bool initialised_ok() const
    {
        return true;
    }

    /**
     * @brief Set the armed state of the fins control system
     * 
     * @details Controls whether the fins are enabled for active control output.
     *          When disarmed, fins are held in a safe neutral position. When armed,
     *          fins respond to control inputs with sinusoidal oscillations.
     * 
     * @param[in] arm true to arm fins for active control, false to disarm
     * 
     * @note This method integrates with AP_Notify to provide system-wide arming
     *       status indication through LEDs, buzzers, and telemetry
     * 
     * @warning Only arm fins when the vehicle is in a safe configuration
     * @warning Disarm immediately if any unsafe conditions are detected
     * 
     * Safety Integration:
     * - Updates AP_Notify::flags.armed for ground station indication
     * - Triggers audio/visual arming state notifications
     * - Enables safety interlock for fin movement
     * 
     * Example:
     * @code
     * // Arm fins after pre-flight checks
     * if (pre_flight_checks_passed()) {
     *     fins.armed(true);
     *     AP_Logger::write_event("FINS_ARMED");
     * }
     * 
     * // Emergency disarm
     * if (emergency_condition_detected()) {
     *     fins.armed(false);
     *     fins.output_min();  // Force fins to neutral
     * }
     * @endcode
     */
    void armed(bool arm)
    {
        if (arm != _armed) {
            _armed = arm;
            AP_Notify::flags.armed = arm;
        }

    }

    /**
     * @brief Get the current armed state of the fins system
     * 
     * @details Returns whether the fins are currently armed and capable of
     *          active control output. This state determines if fins will
     *          respond to control commands or remain in neutral position.
     * 
     * @return true if fins are armed and active
     * @return false if fins are disarmed and held neutral
     * 
     * @note This state is synchronized with the global vehicle arming status
     * 
     * Example:
     * @code
     * if (fins.armed()) {
     *     // Normal flight operations
     *     fins.output();
     * } else {
     *     // Pre-flight or emergency state
     *     fins.output_min();
     * }
     * @endcode
     */
    bool armed() const
    {
        return _armed;
    }

protected:
    /**
     * @name Core Timing and Control Parameters
     * @{
     */
    
    /**
     * @brief Control loop frequency in Hz
     * @details Determines the rate at which the output() function is called.
     *          Higher rates provide smoother sinusoidal control but increase CPU load.
     * @note Typically set to 400Hz for optimal performance/smoothness balance
     * @warning Must match the main vehicle control loop rate for proper timing
     */
    const uint16_t      _loop_rate;

    /**
     * @brief Motor update frequency in Hz
     * @details Rate at which PWM signals are sent to fin servo actuators.
     *          May be different from loop_rate for optimization.
     * @note Default: 50Hz for standard servos, up to 400Hz for digital servos
     */
    uint16_t            _speed_hz;

    /**
     * @brief Maximum average throttle input
     * @details Stores the last maximum throttle value for scaling and limiting.
     *          Used for power management and control authority limiting.
     */
    float               _throttle_avg_max;

    /**
     * @brief Current system timestamp in seconds
     * @details Used for sinusoidal time-base calculations. Critical for
     *          maintaining smooth oscillatory motion across all fins.
     * @note Updated each control loop cycle for precise timing
     */
    float               _time;

    /**
     * @brief Armed state flag
     * @details Internal storage for armed/disarmed state. When false (0),
     *          fins are held in neutral position for safety.
     * @warning Direct modification bypasses safety notifications
     */
    bool _armed;

    /** @} */

    /**
     * @name Per-Fin Sinusoidal Control Parameters
     * @brief Arrays containing individual fin control parameters
     * @details These arrays store the instantaneous control values for each
     *          fin in the system. Array indices correspond to fin numbers.
     * @{
     */

    /**
     * @brief Individual fin oscillation amplitudes
     * @details Controls the maximum deflection range for each fin.
     *          Calculated as: amplitude = base_amp * control_mixing_factors
     * @note Range: 0.0 to 1.0 (normalized), mapped to servo limits
     * @warning Excessive amplitudes can cause servo overtravel or stall
     */
    float              _amp[NUM_FINS];

    /**
     * @brief Individual fin neutral position offsets  
     * @details Static bias applied to each fin's neutral position.
     *          Used for trim adjustment and steady-state directional control.
     * @note Range: -1.0 to +1.0 (normalized servo range)
     */
    float              _off[NUM_FINS];

    /**
     * @brief Individual fin frequency multipliers
     * @details Per-fin scaling factors applied to the base frequency.
     *          Allows asymmetric oscillation patterns for advanced control.
     * @note Typically 1.0 for symmetric operation
     * @warning Non-unity values may cause control coupling
     */
    float              _freq[NUM_FINS];

    /**
     * @brief Current fin servo positions
     * @details Instantaneous calculated positions for each fin servo.
     *          Final output values sent to PWM generation system.
     * @note Range: -1.0 to +1.0, converted to PWM microseconds
     */
    float              _pos[NUM_FINS];

    /** @} */

    /**
     * @name Control Mixing Matrix - Amplitude Factors
     * @brief Amplitude scaling factors for each control axis and fin
     * @details These arrays define how each control input (right, front, down, yaw)
     *          affects the oscillation amplitude of each individual fin.
     * 
     * Mathematical Implementation:
     * fin_amplitude[i] = base_amplitude * (
     *     right_amp_factor[i] * right_out +
     *     front_amp_factor[i] * front_out +
     *     down_amp_factor[i] * down_out +
     *     yaw_amp_factor[i] * yaw_out
     * )
     * @{
     */

    /**
     * @brief Right/left translation amplitude factors per fin
     * @details Positive values: fin amplitude increases with rightward command
     * @note Typical values: ±0.5 to ±1.0 depending on fin position
     */
    float               _right_amp_factor[NUM_FINS];

    /**
     * @brief Forward/backward translation amplitude factors per fin
     * @details Positive values: fin amplitude increases with forward command
     * @note All fins typically have positive factors for forward thrust
     */
    float               _front_amp_factor[NUM_FINS];

    /**
     * @brief Up/down translation amplitude factors per fin
     * @details Positive values: fin amplitude increases with down command
     * @note May be asymmetric based on fin orientation and effectiveness
     */
    float               _down_amp_factor[NUM_FINS];

    /**
     * @brief Yaw rotation amplitude factors per fin
     * @details Creates differential fin action for rotational control
     * @note Typically alternating positive/negative for counter-rotation
     */
    float               _yaw_amp_factor[NUM_FINS];

    /** @} */

    /**
     * @name Control Mixing Matrix - Offset Factors
     * @brief Offset scaling factors for each control axis and fin
     * @details These arrays define how each control input affects the
     *          neutral position offset of each individual fin.
     * 
     * Mathematical Implementation:
     * fin_offset[i] = base_offset + (
     *     right_off_factor[i] * right_out +
     *     front_off_factor[i] * front_out +
     *     down_off_factor[i] * down_out +
     *     yaw_off_factor[i] * yaw_out
     * )
     * @{
     */

    /**
     * @brief Right/left translation offset factors per fin
     * @details Controls steady-state fin bias for lateral translation
     * @note Smaller values than amplitude factors for control authority balance
     */
    float               _right_off_factor[NUM_FINS];

    /**
     * @brief Forward/backward translation offset factors per fin
     * @details Controls steady-state fin bias for longitudinal translation
     * @note May be used for cruise efficiency optimization
     */
    float               _front_off_factor[NUM_FINS];

    /**
     * @brief Up/down translation offset factors per fin
     * @details Controls steady-state fin bias for vertical translation
     * @note Critical for maintaining neutral buoyancy trim
     */
    float               _down_off_factor[NUM_FINS];

    /**
     * @brief Yaw rotation offset factors per fin
     * @details Controls steady-state fin bias for heading maintenance
     * @note Usually zero to avoid unwanted yaw bias
     */
    float               _yaw_off_factor[NUM_FINS];

    /** @} */

    /**
     * @brief Number of fins currently configured in the system
     * @details Tracks how many fins have been added via add_fin() calls.
     *          Used for validation and array bounds checking.
     * @note Range: 0 to NUM_FINS
     * @warning Must not exceed NUM_FINS to prevent array overflow
     */
    int8_t              _num_added;

    /**
     * @note MIR: These control inputs should probably become private in future
     *       implementations to enforce proper encapsulation and validation
     */
public:
    /**
     * @name Primary Control Inputs
     * @brief Normalized control input commands for vehicle motion
     * @details These variables receive control commands from the higher-level
     *          flight control system and are mixed into individual fin commands.
     * @{
     */

    /**
     * @brief Lateral (right/left) translation command
     * @details Controls sideways movement of the airship.
     *          Positive values command rightward movement.
     * @range -1.0 to +1.0 (normalized)
     * @note Negative values command leftward movement
     * @warning Values outside ±1.0 may cause control authority saturation
     * 
     * Example:
     * @code
     * fins.right_out = 0.5;   // 50% rightward command
     * fins.right_out = -0.3;  // 30% leftward command
     * @endcode
     */
    float               right_out;

    /**
     * @brief Longitudinal (forward/backward) translation command
     * @details Controls forward/backward movement of the airship.
     *          Positive values command forward movement.
     * @range -1.0 to +1.0 (normalized)
     * @note Negative values command backward movement
     * @warning Excessive backward commands may cause flow separation
     * 
     * Example:
     * @code
     * fins.front_out = 0.8;   // 80% forward thrust
     * fins.front_out = -0.2;  // 20% reverse thrust
     * @endcode
     */
    float               front_out;

    /**
     * @brief Yaw (rotational) control command
     * @details Controls rotational movement about the vertical axis.
     *          Positive values command clockwise rotation (nose right).
     * @range -1.0 to +1.0 (normalized)
     * @note Negative values command counter-clockwise rotation (nose left)
     * @warning High yaw rates may induce secondary rolling moments
     * 
     * Example:
     * @code
     * fins.yaw_out = 0.4;   // Moderate right turn
     * fins.yaw_out = -0.6;  // Strong left turn
     * @endcode
     */
    float               yaw_out;

    /**
     * @brief Vertical (up/down) translation command
     * @details Controls vertical movement of the airship.
     *          Positive values command downward movement.
     * @range -1.0 to +1.0 (normalized)
     * @note Negative values command upward movement
     * @warning Vertical control effectiveness depends on airship buoyancy trim
     * 
     * Example:
     * @code
     * fins.down_out = 0.3;   // Gentle descent
     * fins.down_out = -0.5;  // Moderate climb
     * @endcode
     */
    float               down_out;

    /** @} */

    /**
     * @name Configuration Parameters
     * @brief Persistent configuration parameters for fins operation
     * @{
     */

    /**
     * @brief Base oscillation frequency in Hertz
     * @details Sets the fundamental frequency for all fin oscillations.
     *          Higher frequencies provide more thrust but consume more power.
     * @range 0.1 to 10.0 Hz (practical operational range)
     * @default 2.0 Hz (optimal for most airship configurations)
     * @warning Frequencies above 5.0 Hz may cause servo overheating
     * @warning Frequencies below 0.5 Hz provide insufficient thrust
     * 
     * Mathematical Implementation:
     * fin_position(t) = amplitude * sin(2π * freq_hz * t) + offset
     * 
     * Example:
     * @code
     * fins.freq_hz = 2.5;     // Set to 2.5 Hz for high-efficiency operation
     * fins.freq_hz = 1.0;     // Reduce to 1.0 Hz for low-power mode
     * @endcode
     */
    AP_Float            freq_hz;

    /**
     * @brief Turbo mode configuration parameter
     * @details Enables enhanced performance mode with increased frequency
     *          and amplitude limits for high-speed operations.
     * 
     * Mode Values:
     * - 0: Normal operation mode (default)
     * - 1: Turbo mode enabled (1.5x frequency multiplier)
     * - 2: High turbo mode (2.0x frequency multiplier)
     * 
     * @default 0 (normal mode)
     * @warning Turbo mode increases power consumption and servo wear
     * @warning Extended turbo operation may cause thermal issues
     * @warning Only use turbo mode for short duration maneuvers
     * 
     * Turbo Mode Effects:
     * - Multiplies base frequency by turbo factor
     * - Increases maximum amplitude limits by 20%
     * - Reduces servo lifetime due to increased duty cycle
     * 
     * Example:
     * @code
     * fins.turbo_mode = 0;    // Normal operation
     * fins.turbo_mode = 1;    // Enable turbo for quick maneuver
     * fins.turbo_mode = 2;    // Maximum performance mode
     * @endcode
     */
    AP_Int8             turbo_mode;

    /** @} */

    /**
     * @name System State Variables
     * @brief Internal system state tracking variables
     * @{
     */

    /**
     * @brief Motor interlock safety flag
     * @details Safety interlock that prevents fin movement when disabled.
     *          Must be enabled (true) for fins to respond to control inputs.
     * @note True enables fin movement, false disables all fin outputs
     * @warning Always disable interlock during maintenance or testing
     * 
     * Safety Integration:
     * - Linked to master arming system
     * - Automatically disabled on critical failures
     * - Required for any fin servo movement
     */
    bool _interlock;

    /**
     * @brief Initialization success flag
     * @details Indicates whether the fins system completed initialization
     *          successfully and is ready for operation.
     * @note True indicates successful initialization
     * @warning Do not operate fins if initialization failed
     */
    bool _initialised_ok;

    /** @} */

    /**
     * @brief Set all fins to minimum/neutral position for safety
     * 
     * @details Forces all fin servos to their neutral (minimum deflection) position
     *          immediately. Used for emergency stops, initialization, and disarmed states.
     *          This function bypasses normal sinusoidal control and overrides all inputs.
     * 
     * @note Call this function when transitioning to disarmed state
     * @warning Does not disable the control loop - fins will resume normal operation
     *          on the next output() call unless system is disarmed
     * 
     * Safety Applications:
     * - Emergency stop procedures
     * - Pre-flight initialization
     * - Failsafe activation
     * - System shutdown sequence
     * 
     * Example:
     * @code
     * // Emergency stop all fin movement
     * if (emergency_detected()) {
     *     fins.output_min();
     *     fins.armed(false);
     * }
     * 
     * // Safe pre-flight state
     * fins.output_min();
     * perform_pre_flight_checks();
     * if (checks_passed()) {
     *     fins.armed(true);
     * }
     * @endcode
     */
    void output_min();

    /**
     * @brief Add a fin to the control system with specified mixing parameters
     * 
     * @details Configures an individual fin with amplitude and offset factors
     *          that determine how each control axis affects that fin's behavior.
     *          This function must be called for each fin during system setup.
     * 
     * @param[in] fin_num      Fin identifier (0 to NUM_FINS-1)
     * @param[in] right_amp_fac  Right/left amplitude mixing factor (-2.0 to +2.0)
     * @param[in] front_amp_fac  Forward/back amplitude mixing factor (-2.0 to +2.0)
     * @param[in] yaw_amp_fac    Yaw rotation amplitude mixing factor (-2.0 to +2.0)
     * @param[in] down_amp_fac   Up/down amplitude mixing factor (-2.0 to +2.0)
     * @param[in] right_off_fac  Right/left offset mixing factor (-1.0 to +1.0)
     * @param[in] front_off_fac  Forward/back offset mixing factor (-1.0 to +1.0)
     * @param[in] yaw_off_fac    Yaw rotation offset mixing factor (-1.0 to +1.0)
     * @param[in] down_off_fac   Up/down offset mixing factor (-1.0 to +1.0)
     * 
     * @warning fin_num must be within valid range (0 to NUM_FINS-1)
     * @warning Excessive mixing factors can cause control instability
     * @warning Call setup_fins() after adding all fins to complete configuration
     * 
     * Mixing Factor Guidelines:
     * - Amplitude factors: Larger absolute values = more responsive control
     * - Offset factors: Generally smaller than amplitude factors
     * - Positive factors: fin deflection follows control input sign
     * - Negative factors: fin deflection opposes control input sign
     * 
     * Example for 4-fin airfish configuration:
     * @code
     * // Fin 0: Right side, forward position
     * fins.add_fin(0,  1.0,  0.8,  0.5,  0.7,    // amplitude factors
     *                  0.2,  0.1,  0.0,  0.1);   // offset factors
     * 
     * // Fin 1: Left side, forward position  
     * fins.add_fin(1, -1.0,  0.8, -0.5,  0.7,    // amplitude factors
     *                 -0.2,  0.1,  0.0,  0.1);   // offset factors
     * 
     * // Fin 2: Right side, rear position
     * fins.add_fin(2,  0.8, -0.6,  0.3,  0.5,    // amplitude factors
     *                  0.1, -0.1,  0.0,  0.0);   // offset factors
     * 
     * // Fin 3: Left side, rear position
     * fins.add_fin(3, -0.8, -0.6, -0.3,  0.5,    // amplitude factors
     *                 -0.1, -0.1,  0.0,  0.0);   // offset factors
     * @endcode
     */
    void add_fin(int8_t fin_num, float right_amp_fac, float front_amp_fac, float yaw_amp_fac, float down_amp_fac,
                 float right_off_fac, float front_off_fac, float yaw_off_fac, float down_off_fac);

    /**
     * @brief Complete fins system setup after configuration
     * 
     * @details Performs final initialization of the fins control system after
     *          all fins have been added via add_fin(). This function validates
     *          the configuration and prepares the system for operation.
     * 
     * @note Must be called after all add_fin() calls are complete
     * @note Should be called during vehicle initialization sequence
     * @warning Do not call output() before setup_fins() is complete
     * 
     * Setup Process:
     * 1. Validates fin configuration parameters
     * 2. Initializes internal control arrays
     * 3. Sets up PWM output channels
     * 4. Establishes neutral positions
     * 5. Prepares sinusoidal control state
     * 
     * Example initialization sequence:
     * @code
     * // Create fins controller
     * Fins fins(400);
     * 
     * // Add all fins to system
     * for (int i = 0; i < 4; i++) {
     *     fins.add_fin(i, amp_factors[i], off_factors[i]);
     * }
     * 
     * // Complete setup
     * fins.setup_fins();
     * 
     * // System ready for operation
     * if (fins.initialised_ok()) {
     *     fins.armed(true);
     * }
     * @endcode
     */
    void setup_fins();

    /**
     * @brief Generate sinusoidal fin control outputs based on current inputs
     * 
     * @details This is the main control function that converts the current
     *          right_out, front_out, yaw_out, and down_out commands into
     *          sinusoidal fin positions using the configured mixing parameters.
     * 
     * Mathematical Implementation:
     * For each fin i:
     * 1. Calculate amplitude: amp[i] = Σ(control_input[j] * amp_factor[i][j])
     * 2. Calculate offset: off[i] = Σ(control_input[j] * off_factor[i][j])  
     * 3. Update time: t += dt
     * 4. Generate position: pos[i] = amp[i] * sin(2π * freq_hz * freq[i] * t) + off[i]
     * 5. Convert to PWM: pwm[i] = 1500 + pos[i] * 500 (microseconds)
     * 
     * @note This function should be called at the configured loop_rate frequency
     * @note Outputs are automatically limited to safe servo ranges
     * @warning Do not call faster than the configured loop_rate
     * @warning Ensure armed() is true for active output generation
     * 
     * Control Flow:
     * - Updates internal timestamp for sinusoidal generation
     * - Applies turbo mode frequency scaling if enabled
     * - Mixes control inputs with configuration factors
     * - Generates sinusoidal positions for each fin
     * - Converts to PWM signals and sends to servos
     * - Respects arming state and safety interlocks
     * 
     * Example usage in main control loop:
     * @code
     * void vehicle_main_loop() {
     *     // Update control inputs from navigation system
     *     fins.right_out = nav_controller.get_lateral_demand();
     *     fins.front_out = nav_controller.get_longitudinal_demand();
     *     fins.yaw_out = nav_controller.get_yaw_demand();
     *     fins.down_out = nav_controller.get_vertical_demand();
     *     
     *     // Generate fin outputs (called at loop_rate frequency)
     *     if (fins.armed()) {
     *         fins.output();
     *     } else {
     *         fins.output_min();
     *     }
     * }
     * @endcode
     */
    void output();

    /**
     * @brief Get current throttle indication for telemetry and monitoring
     * 
     * @details Calculates a normalized throttle value representing how hard
     *          the fins are working. This is used for MAVLink telemetry and
     *          ground station displays to provide pilot feedback.
     * 
     * @return float Throttle indication (0.0 to >1.0)
     *         - 0.0: No fin activity (neutral control inputs)
     *         - 1.0: Maximum normal control effort
     *         - >1.0: Control inputs exceed normal limits (saturation)
     * 
     * @note This is an unconstrained calculation - values can exceed 1.0
     * @note If higher level control gives excessive input, throttle display
     *       will show more than 100% to indicate saturation
     * @note This value is for display purposes only and does not limit actual output
     * 
     * Calculation Method:
     * throttle = max(|down_out|, |front_out|, |right_out|, |yaw_out|)
     * 
     * Usage Examples:
     * - Ground station throttle bar display
     * - Power consumption estimation
     * - Control authority monitoring
     * - Performance analysis logging
     * 
     * @code
     * float current_throttle = fins.get_throttle();
     * if (current_throttle > 0.8) {
     *     AP_Logger::write_message("High fins workload: %.1f%%", current_throttle * 100);
     * }
     * 
     * // Send to ground station via MAVLink
     * mavlink_msg_sys_status_pack(system_id, component_id, &msg,
     *                            sensors_present, sensors_enabled, sensors_health,
     *                            load, voltage_battery, current_battery,
     *                            battery_remaining, 0, 0, 0, 0, 0, 0);
     * @endcode
     */
    float get_throttle()
    {
        //Only for Mavlink - essentially just an indicator of how hard the fins are working.
        //Note that this is the unconstrained version, so if the higher level control gives too high input,
        //throttle will be displayed as more than 100.
        return fmaxf(fmaxf(fabsf(down_out),fabsf(front_out)), fmaxf(fabsf(right_out),fabsf(yaw_out)));
    }

    /**
     * @brief Write PWM value directly to specified RC output channel
     * 
     * @details Low-level function to send PWM signals directly to servo channels.
     *          This bypasses the normal sinusoidal control system and sends
     *          raw PWM values to the specified channel.
     * 
     * @param[in] chan RC output channel number (0-15 typically)
     * @param[in] pwm  PWM pulse width in microseconds (typically 1000-2000)
     * 
     * @note This function is used internally by output() for servo control
     * @note Can be used for direct servo testing and calibration
     * @warning Direct PWM commands bypass safety limits and mixing
     * @warning Ensure servos are mechanically safe before using raw PWM
     * @warning Do not mix direct PWM calls with normal output() operations
     * 
     * PWM Signal Specifications:
     * - Standard servo range: 1000-2000 microseconds
     * - Neutral position: 1500 microseconds
     * - Update rate: 50-400 Hz (configured via _speed_hz)
     * - Signal tolerance: ±5 microseconds typical
     * 
     * Example usage for servo testing:
     * @code
     * // Test servo sweep for channel 0
     * for (uint16_t pwm = 1000; pwm <= 2000; pwm += 100) {
     *     fins.rc_write(0, pwm);
     *     hal.scheduler->delay(500);  // Wait 500ms
     * }
     * 
     * // Set all servos to neutral for calibration
     * for (uint8_t ch = 0; ch < NUM_FINS; ch++) {
     *     fins.rc_write(ch, 1500);
     * }
     * @endcode
     */
    void rc_write(uint8_t chan, uint16_t pwm);

}; // class Fins

/**
 * @example Fins_Configuration_Example
 * @brief Complete example of fins system configuration and operation
 * 
 * @code
 * #include "Fins.h"
 * 
 * // Global fins controller instance
 * Fins* fins_controller = nullptr;
 * 
 * void setup_airship_fins() {
 *     // Initialize fins system with 400Hz control rate
 *     fins_controller = new Fins(400);
 *     
 *     // Configure base operating frequency
 *     fins_controller->freq_hz = 2.0;  // 2 Hz optimal for most airships
 *     fins_controller->turbo_mode = 0; // Normal mode initially
 *     
 *     // Add fins for typical airfish configuration
 *     // Fin 0: Right side, forward position
 *     fins_controller->add_fin(0,  1.0,  0.8,  0.6,  0.7,    // amplitude factors
 *                                  0.2,  0.1,  0.0,  0.1);   // offset factors
 *     
 *     // Fin 1: Left side, forward position
 *     fins_controller->add_fin(1, -1.0,  0.8, -0.6,  0.7,    // amplitude factors
 *                                 -0.2,  0.1,  0.0,  0.1);   // offset factors
 *     
 *     // Fin 2: Right side, rear position
 *     fins_controller->add_fin(2,  0.8, -0.6,  0.4,  0.6,    // amplitude factors
 *                                  0.1, -0.1,  0.0,  0.0);   // offset factors
 *     
 *     // Fin 3: Left side, rear position
 *     fins_controller->add_fin(3, -0.8, -0.6, -0.4,  0.6,    // amplitude factors
 *                                 -0.1, -0.1,  0.0,  0.0);   // offset factors
 *     
 *     // Complete setup
 *     fins_controller->setup_fins();
 *     
 *     // Verify initialization
 *     if (fins_controller->initialised_ok()) {
 *         AP_Logger::write_message("Fins system initialized successfully");
 *     } else {
 *         AP_Logger::write_error("Fins system initialization failed");
 *     }
 * }
 * 
 * void control_loop_400hz() {
 *     if (!fins_controller) return;
 *     
 *     // Get navigation commands from flight controller
 *     float lateral_demand = get_lateral_navigation_demand();    // -1.0 to +1.0
 *     float longitudinal_demand = get_longitudinal_navigation_demand(); // -1.0 to +1.0
 *     float yaw_demand = get_yaw_navigation_demand();           // -1.0 to +1.0
 *     float vertical_demand = get_vertical_navigation_demand();  // -1.0 to +1.0
 *     
 *     // Apply control inputs
 *     fins_controller->right_out = lateral_demand;
 *     fins_controller->front_out = longitudinal_demand;
 *     fins_controller->yaw_out = yaw_demand;
 *     fins_controller->down_out = vertical_demand;
 *     
 *     // Generate fin outputs
 *     if (fins_controller->armed()) {
 *         fins_controller->output();
 *         
 *         // Monitor workload
 *         float throttle = fins_controller->get_throttle();
 *         if (throttle > 0.9) {
 *             // Consider enabling turbo mode for high demands
 *             fins_controller->turbo_mode = 1;
 *         } else if (throttle < 0.3) {
 *             // Return to normal mode for efficiency
 *             fins_controller->turbo_mode = 0;
 *         }
 *     } else {
 *         // Safety: hold fins neutral when disarmed
 *         fins_controller->output_min();
 *     }
 * }
 * 
 * void handle_arming_transition(bool should_arm) {
 *     if (!fins_controller) return;
 *     
 *     if (should_arm && perform_pre_flight_checks()) {
 *         fins_controller->armed(true);
 *         AP_Logger::write_event("FINS_ARMED");
 *     } else {
 *         fins_controller->armed(false);
 *         fins_controller->output_min();
 *         AP_Logger::write_event("FINS_DISARMED");
 *     }
 * }
 * 
 * void emergency_stop() {
 *     if (fins_controller) {
 *         fins_controller->armed(false);
 *         fins_controller->output_min();
 *         AP_Logger::write_error("FINS_EMERGENCY_STOP");
 *     }
 * }
 * @endcode
 */
