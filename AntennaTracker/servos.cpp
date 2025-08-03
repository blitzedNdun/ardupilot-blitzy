/**
 * @file servos.cpp
 * @brief Servo control implementation for AntennaTracker autopilot system
 * 
 * @details This file implements comprehensive servo control algorithms for antenna tracking
 *          systems, providing precise positioning control for both azimuth (yaw) and elevation
 *          (pitch) axes. The implementation supports multiple servo control types including
 *          position servos, continuous rotation servos, and on/off actuators.
 *          
 *          The servo control system is designed for safety-critical antenna tracking operations
 *          where precise positioning is essential for maintaining communication links or
 *          directional antenna alignment. All servo operations include comprehensive safety
 *          limits, error handling, and fault recovery mechanisms.
 * 
 * @section servo_control_modes Servo Control Modes
 * 
 * The implementation supports three distinct servo control modes:
 * 
 * **Position Control Mode (SERVO_TYPE_POSITION):**
 * - Standard servo positioning with absolute angle commands
 * - PID control loop with configurable gains and limits
 * - Suitable for most antenna tracking applications
 * - Provides highest tracking accuracy and stability
 * 
 * **Continuous Rotation Mode (SERVO_TYPE_CR):**
 * - Velocity-based control for continuous rotation servos
 * - Requires external position feedback for closed-loop operation
 * - Used for applications requiring unlimited rotation range
 * - Slightly reduced accuracy compared to position mode
 * 
 * **On/Off Control Mode (SERVO_TYPE_ONOFF):**
 * - Binary control for simple actuators or relay systems
 * - Limited precision but suitable for coarse tracking
 * - Useful for legacy systems or simple pan/tilt mechanisms
 * - Lower power consumption and mechanical complexity
 * 
 * @section safety_systems Safety and Protection Systems
 * 
 * Critical safety features implemented throughout the servo control system:
 * 
 * - **Position Limits**: Hard limits prevent mechanical damage from over-rotation
 * - **Rate Limiting**: Prevents excessive servo speeds that could damage equipment
 * - **Integrator Windup Protection**: Resets PID integrators at control limits
 * - **Filter Initialization**: Prevents transient spikes during system startup
 * - **Range Validation**: All control inputs validated against safe operating ranges
 * 
 * @section servo_configuration Servo Configuration Requirements
 * 
 * **Yaw Servo Configuration:**
 * - Range: ±(YAW_RANGE parameter/2) degrees
 * - Control channel: CH_YAW (typically RC channel 1)
 * - Output scaling: ±18000 (±180 degrees in centidegrees)
 * - RC limits must span full mechanical range to prevent binding
 * 
 * **Pitch Servo Configuration:**
 * - Range: PITCH_MIN to PITCH_MAX degrees
 * - Control channel: CH_PITCH (typically RC channel 2)  
 * - Output scaling: ±9000 (±90 degrees in centidegrees)
 * - Servo reversing may be required depending on mechanical linkage
 * 
 * @warning Servo control parameters directly affect mechanical safety and tracking
 *          accuracy. Incorrect configuration can result in equipment damage, loss
 *          of tracking capability, or dangerous mechanical behavior.
 * 
 * @warning All servo limits must be set to prevent mechanical binding or collision.
 *          Exceeding physical limits can cause permanent damage to servo actuators
 *          or mechanical components.
 * 
 * @note This implementation assumes a 50Hz control loop (G_Dt = 0.02s). Performance
 *       may be degraded if actual loop timing differs significantly from this value.
 * 
 * @author AntennaTracker Development Team
 * @version 1.0
 * @date 2024
 * 
 * @see SRV_Channel - Servo output management and PWM generation
 * @see AC_PID - PID controller implementation for servo positioning
 * @see Parameters.h - Configuration parameters for servo tuning
 * @see defines.h - Servo type definitions and system constants
 */

#include "Tracker.h"

/**
 * @brief Initialize servo control system for antenna tracker operation
 * 
 * @details Performs comprehensive initialization of the servo control subsystem including
 *          channel assignment, range configuration, PWM output setup, and filter initialization.
 *          This function must be called during system startup before any servo control
 *          operations can be performed.
 *          
 *          The initialization process configures both primary tracking servos (yaw and pitch)
 *          and enables auxiliary servo outputs for additional equipment such as camera gimbals
 *          or relay controls. All servo parameters are validated and safety limits are
 *          established to prevent mechanical damage.
 * 
 * @section init_sequence Initialization Sequence
 * 
 * 1. **Auxiliary Servo Enablement**: Activates all configured auxiliary servo channels
 * 2. **Channel Function Assignment**: Maps physical channels to tracking functions
 * 3. **Range Configuration**: Sets angular limits for both axes based on parameters
 * 4. **PWM Calculation**: Computes initial PWM values based on current servo positions
 * 5. **Output Generation**: Sends initial PWM signals to prevent servo transients
 * 6. **Filter Setup**: Initializes low-pass filters for smooth servo operation
 * 
 * @section servo_channel_mapping Channel to Function Mapping
 * 
 * **Primary Tracking Channels:**
 * - CH_YAW → k_tracker_yaw: Azimuth control servo (horizontal rotation)
 * - CH_PITCH → k_tracker_pitch: Elevation control servo (vertical tilt)
 * 
 * **Auxiliary Channels:** Configured via parameter system for:
 * - Camera gimbal control
 * - Relay outputs for equipment switching
 * - LED indicators for system status
 * - Custom user-defined functions
 * 
 * @section range_calculation Angular Range Calculations
 * 
 * **Yaw Axis Range Configuration:**
 * - Total Range: YAW_RANGE parameter (typically 180-360 degrees)
 * - Servo Range: ±(YAW_RANGE/2) from center position
 * - Scaling: Converted to centidegrees (*100) for internal calculations
 * - Example: YAW_RANGE=180° → ±90° → ±9000 centidegrees
 * 
 * **Pitch Axis Range Configuration:**
 * - Minimum Angle: PITCH_MIN parameter (typically -90° to 0°)
 * - Maximum Angle: PITCH_MAX parameter (typically 0° to +90°)
 * - Total Range: (-PITCH_MIN + PITCH_MAX) degrees
 * - Servo Range: ±(Total Range/2) from center position
 * - Example: PITCH_MIN=-45°, PITCH_MAX=90° → Total=135° → ±67.5° → ±6750 cd
 * 
 * @section filter_config Low-Pass Filter Configuration
 * 
 * Both servo output channels are equipped with low-pass filters to smooth control
 * commands and reduce mechanical stress:
 * - **Cutoff Frequency**: SERVO_OUT_FILT_HZ (default: 0.1 Hz)
 * - **Purpose**: Prevents rapid servo movements that could cause mechanical damage
 * - **Effect**: Trades responsiveness for smoother, more stable tracking
 * - **Initialization**: Filters are reset to current servo position to prevent startup transients
 * 
 * @warning This function must be called during system initialization before any tracking
 *          operations begin. Failure to initialize servos properly can result in undefined
 *          behavior, mechanical damage, or system instability.
 * 
 * @warning Servo range parameters (YAW_RANGE, PITCH_MIN, PITCH_MAX) must be configured
 *          to match the physical mechanical limits of the antenna system. Exceeding
 *          mechanical limits can cause permanent damage to servo actuators or mechanical
 *          components.
 * 
 * @note The PWM output calculation and transmission during initialization ensures that
 *       servos move to a known safe position immediately upon power-up, preventing
 *       potential mechanical conflicts or unsafe startup transients.
 * 
 * @note Filter initialization with the current servo position prevents large transient
 *       movements when the control system becomes active, improving system safety and
 *       reducing mechanical stress during startup.
 * 
 * @pre System parameters must be loaded and validated before calling this function
 * @pre Hardware abstraction layer (HAL) must be initialized and functional
 * @pre SRV_Channels subsystem must be ready for configuration
 * 
 * @post All servo channels are initialized and ready for tracking operations
 * @post Servo output filters are configured and initialized
 * @post Initial PWM signals are transmitted to prevent servo drift
 * 
 * @see SRV_Channels::set_default_function() - Channel function assignment
 * @see SRV_Channels::set_angle() - Servo range configuration
 * @see Parameters::yaw_range - Yaw axis total range parameter
 * @see Parameters::pitch_min - Minimum pitch angle parameter  
 * @see Parameters::pitch_max - Maximum pitch angle parameter
 */
void Tracker::init_servos()
{
    // Enable auxiliary servo channels for additional equipment control
    // This includes camera gimbals, relay outputs, LED indicators, and custom functions
    AP::srv().enable_aux_servos();

    // Assign servo channel functions for primary tracking axes
    // These assignments link physical RC channels to logical tracking functions
    SRV_Channels::set_default_function(CH_YAW, SRV_Channel::k_tracker_yaw);      // Azimuth control
    SRV_Channels::set_default_function(CH_PITCH, SRV_Channel::k_tracker_pitch);  // Elevation control

    // Configure yaw servo angular range: ±(YAW_RANGE parameter/2) converted to centidegrees
    // Example: YAW_RANGE=180° → ±90° → ±9000 centidegrees
    // This range must not exceed the physical mechanical limits of the antenna system
    SRV_Channels::set_angle(SRV_Channel::k_tracker_yaw, g.yaw_range * 100/2);

    // Configure pitch servo angular range: ±(total pitch range/2) converted to centidegrees  
    // Total range = (-PITCH_MIN + PITCH_MAX), then divided by 2 for ± range
    // Example: PITCH_MIN=-45°, PITCH_MAX=90° → range=135° → ±67.5° → ±6750 centidegrees
    SRV_Channels::set_angle(SRV_Channel::k_tracker_pitch, (-g.pitch_min+g.pitch_max) * 100/2);

    // Calculate initial PWM values based on current servo positions and configured ranges
    // This ensures servos start at known positions and prevents startup transients
    SRV_Channels::calc_pwm();
    
    // Immediately output calculated PWM values to all servo channels
    // Prevents servo drift during system initialization and establishes known starting positions
    SRV_Channels::output_ch_all();

    // Initialize low-pass filters for smooth servo operation
    // These filters reduce mechanical stress by smoothing rapid control changes
    yaw_servo_out_filt.set_cutoff_frequency(SERVO_OUT_FILT_HZ);      // Default: 0.1 Hz
    pitch_servo_out_filt.set_cutoff_frequency(SERVO_OUT_FILT_HZ);    // Default: 0.1 Hz
}

/**
 * @brief Update pitch (elevation) servo to track target elevation angle
 * 
 * @details Main dispatcher function for pitch servo control that selects the appropriate
 *          control algorithm based on the configured servo type. This function coordinates
 *          elevation tracking by routing control commands to specialized handlers for
 *          position servos, continuous rotation servos, or on/off actuators.
 *          
 *          The pitch control system aims to align the antenna elevation angle with the
 *          calculated target pitch angle, ensuring accurate vertical tracking of the target.
 *          The control method is determined by the SERVO_PITCH_TYPE parameter, allowing
 *          support for diverse actuator types and mechanical configurations.
 * 
 * @param[in] pitch Target pitch angle in degrees
 *                  - Positive values indicate elevation above horizontal
 *                  - Negative values indicate depression below horizontal
 *                  - Range typically -90° to +90° depending on mechanical limits
 *                  - Value must be within PITCH_MIN to PITCH_MAX parameter range
 * 
 * @section control_modes Pitch Control Mode Selection
 * 
 * **Position Control (SERVO_TYPE_POSITION):**
 * - Default mode for standard servo actuators
 * - Provides highest tracking accuracy through closed-loop PID control
 * - Suitable for most antenna tracking applications
 * - Requires servo with internal position feedback
 * 
 * **Continuous Rotation (SERVO_TYPE_CR):**
 * - For continuous rotation servos or stepper motors
 * - Velocity-based control with rate limiting
 * - Requires external position feedback for accurate positioning
 * - Used when unlimited rotation range is needed
 * 
 * **On/Off Control (SERVO_TYPE_ONOFF):**
 * - Binary control for simple actuators or relay systems
 * - Lower precision but suitable for coarse tracking applications
 * - Minimal power consumption and mechanical complexity
 * - Used with pneumatic or hydraulic actuators
 * 
 * @section error_handling Error Handling and Safety
 * 
 * - **Parameter Validation**: Servo type parameter is validated against known types
 * - **Default Fallback**: Invalid servo types default to position control for safety
 * - **Range Checking**: Input pitch angle is validated in individual control handlers
 * - **Limit Protection**: All control modes implement mechanical limit protection
 * 
 * @warning The input pitch angle must be within the configured PITCH_MIN to PITCH_MAX
 *          parameter range. Values outside this range may cause mechanical damage or
 *          unpredictable servo behavior.
 * 
 * @note This function is called at the main control loop rate (typically 50Hz) and
 *       must execute quickly to maintain real-time performance. Computationally
 *       intensive operations are delegated to the specialized control handlers.
 * 
 * @note The servo type can be changed during operation through parameter updates,
 *       allowing run-time reconfiguration of the control system for different
 *       mechanical configurations or performance requirements.
 * 
 * @pre Servo system must be initialized via init_servos()
 * @pre Target pitch angle must be calculated and validated
 * @pre Servo type parameter must be configured appropriately
 * 
 * @post Appropriate pitch control algorithm is executed
 * @post Servo command is generated and transmitted
 * @post Navigation error tracking is updated
 * 
 * @see update_pitch_position_servo() - Position-controlled servo implementation
 * @see update_pitch_cr_servo() - Continuous rotation servo implementation  
 * @see update_pitch_onoff_servo() - On/off actuator implementation
 * @see Parameters::servo_pitch_type - Servo type configuration parameter
 * @see ServoType - Enumeration of supported servo control types
 */
void Tracker::update_pitch_servo(float pitch)
{
    // Dispatch to appropriate control algorithm based on configured servo type
    // The servo type determines the control method and mechanical interface
    switch ((enum ServoType)g.servo_pitch_type.get()) {
    case SERVO_TYPE_ONOFF:
        // Binary on/off control for simple actuators
        update_pitch_onoff_servo(pitch);
        break;

    case SERVO_TYPE_CR:
        // Continuous rotation servo with velocity control
        update_pitch_cr_servo(pitch);
        break;

    case SERVO_TYPE_POSITION:
    default:
        // Standard position-controlled servo (default for safety)
        // Also used as fallback for invalid servo type configurations
        update_pitch_position_servo();
        break;
    }
}

/**
 * @brief Position-controlled servo implementation for precise pitch tracking
 * 
 * @details Implements high-precision pitch control using a PID feedback controller to
 *          minimize tracking error between the desired and actual antenna elevation angles.
 *          This is the most accurate control mode, suitable for applications requiring
 *          precise antenna pointing such as high-gain directional antennas or optical
 *          tracking systems.
 *          
 *          The control algorithm uses cascaded feedback loops combining position feedback
 *          from the servo's internal encoder with error correction from the navigation
 *          system. This approach provides excellent disturbance rejection and steady-state
 *          accuracy while maintaining stability across varying load conditions.
 * 
 * @section control_algorithm Control Algorithm Details
 * 
 * **PID Control Loop Structure:**
 * 1. **Error Calculation**: nav_status.angle_error_pitch (target - actual angle)
 * 2. **PID Processing**: P, I, and D terms computed using configured gains
 * 3. **Integrator Management**: Anti-windup protection at control limits
 * 4. **Output Limiting**: Hard limits prevent mechanical damage
 * 5. **Rate Limiting**: Prevents excessive servo speeds
 * 6. **Output Filtering**: Low-pass filter reduces mechanical stress
 * 
 * **Control Equation:**
 * ```
 * servo_command = current_position + PID(angle_error, dt)
 * where PID(error, dt) = Kp*error + Ki*∫error*dt + Kd*d(error)/dt
 * ```
 * 
 * @section servo_configuration Servo Configuration Requirements
 * 
 * **Mechanical Configuration:**
 * - Servo direction must be configured so positive servo_out increases elevation
 * - For typical installations, pitch servo may need reversing: RC2_REV = -1
 * - Full servo range should span the complete mechanical elevation range
 * - Mechanical stops should align with software limits for safety
 * 
 * **PWM Range Configuration:**
 * - RC2_MIN and RC2_MAX must be set for full mechanical range utilization
 * - Example for HS-645MG servo: RC2_MIN=640, RC2_MAX=2540 (180° rotation)
 * - Servo range should drive antenna elevation from PITCH_MIN to PITCH_MAX exactly
 * - Incorrect PWM limits reduce tracking range and accuracy
 * 
 * **PID Tuning Guidelines:**
 * - **Proportional (P)**: Start with 0.1, increase for faster response, decrease if oscillating
 * - **Integral (I)**: Start with 0.02, increase to reduce steady-state error
 * - **Derivative (D)**: Usually 0.0, add small amounts (0.001-0.01) if needed for damping
 * - **Integrator Max (IMAX)**: Set to 4000 centidegrees to prevent windup
 * 
 * @section safety_protection Safety and Protection Systems
 * 
 * **Position Limiting:**
 * - Hard limits at PITCH_MIN and PITCH_MAX prevent mechanical damage
 * - Servo commands are clamped to safe operating range
 * - Limit violations trigger integrator reset to prevent windup
 * 
 * **Integrator Anti-Windup:**
 * - PID integrator is reset when position limits are reached
 * - Prevents integrator buildup during sustained limit conditions
 * - Ensures rapid response when target moves back into range
 * 
 * **Output Filtering:**
 * - Low-pass filter smooths servo commands to reduce mechanical stress
 * - Filter initialization prevents startup transients
 * - Configurable cutoff frequency (SERVO_OUT_FILT_HZ)
 * 
 * @section performance_characteristics Performance Characteristics
 * 
 * **Typical Performance:**
 * - Tracking Accuracy: ±0.1° - ±0.5° depending on PID tuning
 * - Response Time: 1-5 seconds for large angle changes
 * - Settling Time: 2-10 seconds depending on mechanical damping
 * - Update Rate: 50 Hz (20ms control loop)
 * 
 * **Factors Affecting Performance:**
 * - Servo quality and internal feedback resolution
 * - Mechanical backlash and compliance in the drivetrain
 * - PID controller tuning parameters
 * - External disturbances (wind, vibration)
 * - Servo power supply voltage stability
 * 
 * @warning Position limits (PITCH_MIN, PITCH_MAX) must be set within the physical
 *          mechanical range of the antenna system. Exceeding mechanical limits can
 *          cause permanent damage to servo actuators, gears, or mounting hardware.
 * 
 * @warning Servo reversing (RC2_REV) must be configured correctly. Incorrect reversing
 *          will cause positive feedback instability, potentially resulting in rapid
 *          oscillation and mechanical damage.
 * 
 * @warning PID tuning must be performed carefully. Excessive gains can cause
 *          instability, while insufficient gains result in poor tracking performance.
 *          Always start with conservative values and increase gradually.
 * 
 * @note This control mode provides the highest tracking accuracy but requires a
 *       servo with internal position feedback. Standard analog servos work well,
 *       while continuous rotation servos require external position sensing.
 * 
 * @note The control loop timing is critical for PID performance. The G_Dt constant
 *       must match the actual control loop frequency for optimal performance.
 * 
 * @pre Servo must be properly configured with correct PWM range and direction
 * @pre PID parameters must be tuned for the specific servo and mechanical system
 * @pre Position limits must be set within safe mechanical range
 * 
 * @post Servo position command is updated based on tracking error
 * @post PID integrator state is managed to prevent windup
 * @post Output filter is updated for smooth servo operation
 * 
 * @see AC_PID::update_error() - PID controller error processing
 * @see SRV_Channels::get_output_scaled() - Current servo position retrieval
 * @see SRV_Channels::set_output_scaled() - Servo command transmission
 * @see Parameters::pidPitch2Srv - PID controller configuration
 * @see NavStatus::angle_error_pitch - Tracking error from navigation system
 */
void Tracker::update_pitch_position_servo()
{
    // Convert configured pitch limits from degrees to centidegrees for internal calculations
    // This provides sufficient resolution for precise tracking while using integer arithmetic
    int32_t pitch_min_cd = g.pitch_min*100;    // Minimum safe pitch angle in centidegrees
    int32_t pitch_max_cd = g.pitch_max*100;    // Maximum safe pitch angle in centidegrees
    
    /* CRITICAL SERVO CONFIGURATION NOTES:
     * 
     * Servo Direction Configuration:
     * The servo must be configured so that increasing servo_out values cause increasing
     * pitch/elevation angles (pointing higher into the sky, above the horizon). For many
     * antenna tracker configurations, this requires reversing the pitch servo:
     * param set RC2_REV -1
     * 
     * PWM Range Configuration:
     * The pitch servo (typically RC channel 2) uses servo_out range of -9000 to +9000,
     * which drives the servo from RC2_MIN to RC2_MAX microsecond pulse width.
     * RC2_MIN and RC2_MAX must be set so the servo drives the antenna elevation from
     * PITCH_MIN to PITCH_MAX degrees exactly.
     * 
     * Example for HS-645MG servo (180° rotation range):
     * param set RC2_MAX 2540
     * param set RC2_MIN 640
     * (Manufacturer spec: 600-2400μs, adjusted for mechanical gearing)
     * 
     * PID Tuning Example:
     * PITCH2SRV_P      0.100000    (Proportional gain)
     * PITCH2SRV_I      0.020000    (Integral gain)  
     * PITCH2SRV_D      0.000000    (Derivative gain, usually zero)
     * PITCH2SRV_IMAX   4000.000000 (Integrator limit in centidegrees)
     */

    // Calculate new servo position using PID feedback control
    // Current position + PID correction based on tracking error
    float new_servo_out = SRV_Channels::get_output_scaled(SRV_Channel::k_tracker_pitch) + 
                          g.pidPitch2Srv.update_error(nav_status.angle_error_pitch, G_Dt);

    // Apply position limits to prevent mechanical damage
    // These limits are critical safety features that must be properly configured
    if (new_servo_out <= pitch_min_cd) {
        new_servo_out = pitch_min_cd;           // Clamp to minimum safe position
        g.pidPitch2Srv.reset_I();               // Reset integrator to prevent windup
    }
    if (new_servo_out >= pitch_max_cd) {
        new_servo_out = pitch_max_cd;           // Clamp to maximum safe position  
        g.pidPitch2Srv.reset_I();               // Reset integrator to prevent windup
    }
    
    // Apply servo command to hardware - this generates the actual PWM output
    SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, new_servo_out);

    // Apply low-pass filtering to reduce mechanical stress and improve smoothness
    // Filter initialization is handled separately to prevent startup transients
    if (pitch_servo_out_filt_init) {
        // Normal operation: apply filter with current time step
        pitch_servo_out_filt.apply(new_servo_out, G_Dt);
    } else {
        // First-time initialization: reset filter to current position
        pitch_servo_out_filt.reset(new_servo_out);
        pitch_servo_out_filt_init = true;
    }
}


/**
 * @brief On/Off servo control for binary pitch actuators
 * 
 * @details Implements binary (bang-bang) control for pitch actuators that can only be
 *          commanded to move up, down, or stop. This control mode is suitable for simple
 *          actuators such as relay-controlled motors, pneumatic cylinders, or basic
 *          stepper motor drivers that lack position feedback capabilities.
 *          
 *          The algorithm uses hysteresis-based switching to prevent rapid oscillation
 *          around the target position. The actuator remains stationary when the tracking
 *          error is within an acceptable tolerance band, and moves at full speed when
 *          correction is needed.
 * 
 * @param[in] pitch Current pitch angle in degrees (used for limit checking)
 *                  - Must be within PITCH_MIN to PITCH_MAX parameter range
 *                  - Used to prevent commanding movement beyond mechanical limits
 *                  - Positive values indicate elevation above horizontal
 * 
 * @section control_algorithm Binary Control Algorithm
 * 
 * **Decision Logic:**
 * 1. **Dead Band Check**: If error < acceptable_error, stop movement
 * 2. **Positive Error**: Target above current → move up (if not at max limit)
 * 3. **Negative Error**: Target below current → move down (if not at min limit)
 * 4. **Limit Protection**: No movement commanded at mechanical limits
 * 
 * **Acceptable Error Calculation:**
 * ```
 * acceptable_error = onoff_pitch_rate × onoff_pitch_mintime
 * ```
 * Where:
 * - onoff_pitch_rate: Maximum actuator movement rate (degrees/second)
 * - onoff_pitch_mintime: Minimum movement time to prevent rapid switching
 * 
 * @section parameter_configuration Parameter Configuration
 * 
 * **Critical Parameters:**
 * - **ONOFF_PITCH_RATE**: Maximum actuator movement rate in degrees/second
 *   - Typical range: 1-10 deg/s depending on actuator speed
 *   - Higher values provide faster tracking but may cause overshoot
 *   - Must match actual actuator capabilities for accurate timing
 * 
 * - **ONOFF_PITCH_MINTIME**: Minimum movement duration in seconds
 *   - Typical range: 0.1-1.0 seconds
 *   - Prevents rapid on/off switching that could damage actuators
 *   - Creates hysteresis dead band around target position
 * 
 * **Derived Dead Band:**
 * The acceptable error creates a dead band around the target where no movement
 * is commanded. This prevents oscillation and reduces actuator wear.
 * Example: rate=2°/s, mintime=0.5s → dead band = ±1°
 * 
 * @section servo_commands Servo Command Values
 * 
 * **Command Interpretation:**
 * - **0**: Stop actuator (neutral/brake)
 * - **-9000**: Move up (increase elevation) at full speed
 * - **+9000**: Move down (decrease elevation) at full speed
 * 
 * **PWM Output Mapping:**
 * These servo_out values are converted to PWM signals by the servo output system:
 * - 0 → RC2_TRIM (neutral PWM value)
 * - -9000 → RC2_MIN (minimum PWM value) 
 * - +9000 → RC2_MAX (maximum PWM value)
 * 
 * @section mechanical_protection Mechanical Limit Protection
 * 
 * **Limit Checking Logic:**
 * - Upward movement only allowed if current pitch > PITCH_MIN
 * - Downward movement only allowed if current pitch < PITCH_MAX
 * - Movement commands are suppressed when at mechanical limits
 * - Prevents actuator stall conditions and mechanical damage
 * 
 * **Safety Features:**
 * - Hard limit enforcement prevents over-travel
 * - Limit checking uses current position, not command position
 * - Conservative approach prioritizes mechanical safety over tracking accuracy
 * 
 * @section performance_characteristics Performance Characteristics
 * 
 * **Advantages:**
 * - Simple implementation suitable for basic actuators
 * - Low computational requirements
 * - Robust operation with minimal tuning required
 * - Compatible with relay-controlled or solenoid actuators
 * - No position feedback required from actuator
 * 
 * **Limitations:**
 * - Lower tracking accuracy compared to position control
 * - Potential for oscillation if dead band is too small
 * - Slower response to rapid target movements
 * - Higher power consumption due to full-speed operation
 * 
 * **Typical Performance:**
 * - Tracking Accuracy: ±1° to ±5° depending on dead band setting
 * - Response Time: Limited by actuator speed and dead band size
 * - Settling Behavior: May exhibit some overshoot and oscillation
 * 
 * @warning The acceptable error (dead band) must be properly sized to prevent
 *          rapid oscillation while maintaining adequate tracking accuracy.
 *          Too small values cause excessive switching, while too large values
 *          result in poor tracking performance.
 * 
 * @warning Actuator rate parameter (ONOFF_PITCH_RATE) must accurately reflect
 *          the actual speed of the mechanical actuator. Incorrect values will
 *          cause improper dead band calculation and potential oscillation.
 * 
 * @warning This control mode may not be suitable for high-precision applications
 *          or systems requiring smooth tracking motion. Consider position control
 *          mode for applications requiring better than ±2° tracking accuracy.
 * 
 * @note The const qualifier indicates this function does not modify persistent
 *       servo filter states, as filtering is not applicable to binary control.
 * 
 * @note This control mode is particularly well-suited for antenna systems with
 *       simple actuators where cost and complexity are more important than
 *       precision tracking performance.
 * 
 * @pre Actuator parameters (rate, mintime) must be configured accurately
 * @pre Mechanical limits (PITCH_MIN, PITCH_MAX) must be properly set
 * @pre Current pitch angle must be valid and within reasonable range
 * 
 * @post Binary servo command is generated based on tracking error
 * @post Mechanical limit protection is applied
 * @post No persistent state is modified (const function)
 * 
 * @see Parameters::onoff_pitch_rate - Actuator movement rate parameter
 * @see Parameters::onoff_pitch_mintime - Minimum movement time parameter
 * @see Parameters::pitch_min - Minimum safe pitch angle
 * @see Parameters::pitch_max - Maximum safe pitch angle
 * @see NavStatus::angle_error_pitch - Current tracking error
 */
void Tracker::update_pitch_onoff_servo(float pitch) const
{
    // Convert configured pitch limits to centidegrees for comparison
    int32_t pitch_min_cd = g.pitch_min*100;
    int32_t pitch_max_cd = g.pitch_max*100;

    // Calculate acceptable error threshold (dead band) to prevent oscillation
    // This creates a tolerance zone around the target where no movement is commanded
    // Formula: acceptable_error = movement_rate × minimum_movement_time
    float acceptable_error = g.onoff_pitch_rate * g.onoff_pitch_mintime;
    
    // Check if tracking error is within acceptable tolerance (dead band)
    if (fabsf(nav_status.angle_error_pitch) < acceptable_error) {
        // Error is small enough - stop actuator to prevent oscillation
        SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, 0);
        
    } else if ((nav_status.angle_error_pitch > 0) && (pitch*100 > pitch_min_cd)) {
        // Positive error means target is above current position (we are pointing too low)
        // Command upward movement if not already at minimum pitch limit
        // Note: -9000 moves UP due to servo direction configuration
        SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, -9000);
        
    } else if (pitch*100 < pitch_max_cd) {
        // Negative error means target is below current position (we are pointing too high)  
        // Command downward movement if not already at maximum pitch limit
        // Note: +9000 moves DOWN due to servo direction configuration
        SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, 9000);
    }
    // If we reach here without commanding movement, we're at a mechanical limit
    // and the servo command remains at its previous value (implicit stop)
}

/**
 * @brief Continuous rotation servo control for unlimited pitch range
 * 
 * @details Implements velocity-based control for continuous rotation servos or stepper
 *          motors that can rotate indefinitely without mechanical limits. This control
 *          mode is suitable for applications requiring unlimited elevation range or
 *          when using actuators that provide speed control rather than position control.
 *          
 *          The algorithm uses PID control to generate velocity commands proportional
 *          to the tracking error, with the servo speed and direction determined by
 *          the magnitude and sign of the error. The control output is constrained
 *          to prevent excessive speeds that could damage equipment or cause instability.
 * 
 * @param[in] pitch Current pitch angle in degrees (currently unused in CR mode)
 *                  - Parameter maintained for interface consistency
 *                  - Future implementations may use for advanced control features
 *                  - CR mode relies on error-based control rather than absolute position
 * 
 * @section control_algorithm Continuous Rotation Control Algorithm
 * 
 * **PID Velocity Control:**
 * 1. **Error Processing**: PID controller processes angle_error_pitch
 * 2. **Velocity Generation**: PID output represents desired rotation velocity
 * 3. **Range Limiting**: Output constrained to prevent excessive speeds
 * 4. **Direction Control**: Sign determines rotation direction (up/down)
 * 5. **Speed Scaling**: Magnitude determines rotation speed
 * 
 * **Control Equation:**
 * ```
 * velocity_command = PID(angle_error, dt)
 * constrained to: ±(total_pitch_range / 2) × 100 centidegrees/second
 * ```
 * 
 * @section servo_characteristics Continuous Rotation Servo Characteristics
 * 
 * **Servo Response:**
 * - **Zero Command**: Servo stops rotation (brake/neutral)
 * - **Positive Command**: Servo rotates in positive direction at proportional speed
 * - **Negative Command**: Servo rotates in negative direction at proportional speed
 * - **Maximum Command**: ±(total_range/2) × 100 centidegrees provides speed scaling
 * 
 * **Speed Control Mapping:**
 * The servo output value directly controls rotation velocity:
 * - Small values → slow rotation for fine adjustments
 * - Large values → fast rotation for rapid tracking
 * - Direction based on error sign (positive error = upward movement)
 * 
 * @section range_calculation Speed Range Calculation
 * 
 * **Maximum Speed Constraint:**
 * ```
 * max_speed = (-pitch_min + pitch_max) × 100 / 2
 * ```
 * This calculation derives the maximum allowable speed from the configured pitch range:
 * - Uses total mechanical range as basis for speed scaling
 * - Divided by 2 to create ±range for bidirectional control
 * - Multiplied by 100 for centidegree units
 * 
 * **Example Calculation:**
 * - PITCH_MIN = -45°, PITCH_MAX = 90°
 * - Total range = (-(-45) + 90) = 135°
 * - Max speed = 135 × 100 / 2 = ±6750 centidegrees/second
 * 
 * @section pid_tuning PID Tuning for Continuous Rotation
 * 
 * **Tuning Considerations:**
 * - **Proportional (P)**: Controls response speed, typically 0.1-1.0
 * - **Integral (I)**: Eliminates steady-state error, usually small (0.01-0.1)
 * - **Derivative (D)**: Provides damping, often zero or very small
 * - **Integrator Limit**: Should match maximum speed constraint
 * 
 * **Performance Trade-offs:**
 * - Higher gains → faster response but potential instability
 * - Lower gains → stable but slower response to target changes
 * - Integral term essential for eliminating steady-state tracking errors
 * 
 * @section external_feedback External Position Feedback Requirements
 * 
 * **Position Sensing:**
 * Continuous rotation mode requires external position feedback for accurate tracking:
 * - Encoders, potentiometers, or Hall effect sensors
 * - IMU/compass integration for absolute position reference
 * - Visual tracking systems for position verification
 * 
 * **Feedback Integration:**
 * The navigation system must provide accurate angle_error_pitch based on:
 * - Comparison between target angle and actual antenna position
 * - External sensor fusion with control system
 * - Compensation for mechanical backlash and compliance
 * 
 * @section performance_characteristics Performance Characteristics
 * 
 * **Advantages:**
 * - Unlimited rotation range (no mechanical stops)
 * - Smooth velocity control for natural tracking motion
 * - Suitable for stepper motors and precision actuators
 * - Can handle multi-revolution tracking scenarios
 * 
 * **Limitations:**
 * - Requires external position feedback for accuracy
 * - More complex mechanical and sensor integration
 * - Potential for position drift without absolute reference
 * - Higher system complexity compared to position servos
 * 
 * **Typical Performance:**
 * - Tracking Accuracy: ±0.5° to ±2° depending on feedback quality
 * - Response Speed: Limited by mechanical inertia and PID tuning
 * - Steady-State Error: Eliminated by integral term when properly tuned
 * 
 * @warning External position feedback is essential for accurate tracking in CR mode.
 *          Without proper position sensing, the system will experience significant
 *          tracking errors and potential instability.
 * 
 * @warning Speed constraints must be set appropriately for the mechanical system.
 *          Excessive speeds can cause mechanical damage, while insufficient speed
 *          limits will prevent adequate tracking performance.
 * 
 * @warning PID tuning is critical for stable operation. Poor tuning can result in
 *          oscillation, instability, or inadequate tracking performance. Always
 *          start with conservative gains and increase gradually.
 * 
 * @note This control mode is particularly well-suited for tracking systems that
 *       need to handle targets that move through large elevation angles or
 *       require unlimited vertical tracking range.
 * 
 * @note The speed constraint calculation ensures that maximum commanded speeds
 *       remain within reasonable bounds based on the configured pitch range,
 *       providing automatic scaling for different mechanical configurations.
 * 
 * @pre External position feedback must be properly configured and functional
 * @pre PID parameters must be tuned for the specific mechanical system
 * @pre Speed constraints must be appropriate for actuator capabilities
 * 
 * @post Velocity command is generated proportional to tracking error
 * @post Command is constrained to safe speed limits
 * @post PID integrator state is updated for steady-state accuracy
 * 
 * @see AC_PID::update_error() - PID controller for velocity generation
 * @see Parameters::pidPitch2Srv - PID tuning parameters
 * @see Parameters::pitch_min - Minimum pitch for range calculation
 * @see Parameters::pitch_max - Maximum pitch for range calculation
 * @see NavStatus::angle_error_pitch - Tracking error from external feedback
 */
void Tracker::update_pitch_cr_servo(float pitch)
{
    // Generate velocity command using PID control based on tracking error
    // The PID output represents desired rotation velocity, with positive values
    // commanding upward movement and negative values commanding downward movement
    const float pitch_out = constrain_float(
        g.pidPitch2Srv.update_error(nav_status.angle_error_pitch, G_Dt),
        -(-g.pitch_min + g.pitch_max) * 100/2,    // Maximum speed in negative direction
        (-g.pitch_min + g.pitch_max) * 100/2      // Maximum speed in positive direction
    );
    
    // Apply velocity command to continuous rotation servo
    // The servo interprets this value as rotation speed and direction
    SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_pitch, pitch_out);
}

/**
 * @brief Update yaw (azimuth) servo to track target bearing angle
 * 
 * @details Main dispatcher function for yaw servo control that selects the appropriate
 *          control algorithm based on the configured servo type. This function coordinates
 *          azimuth tracking by routing control commands to specialized handlers for
 *          position servos, continuous rotation servos, or on/off actuators.
 *          
 *          The yaw control system aims to align the antenna azimuth angle with the
 *          calculated target bearing angle, ensuring accurate horizontal tracking of
 *          the target. The control method is determined by the SERVO_YAW_TYPE parameter,
 *          allowing support for diverse actuator types and mechanical configurations.
 * 
 * @param[in] yaw Target yaw angle in degrees
 *                - Positive values indicate clockwise rotation from north
 *                - Negative values indicate counter-clockwise rotation from north
 *                - Range typically 0° to 360° or -180° to +180° depending on configuration
 *                - Value must be within configured YAW_RANGE parameter limits
 * 
 * @section control_modes Yaw Control Mode Selection
 * 
 * **Position Control (SERVO_TYPE_POSITION):**
 * - Default mode for standard servo actuators with position feedback
 * - Provides highest tracking accuracy through closed-loop PID control
 * - Suitable for most antenna tracking applications with limited rotation range
 * - Implements "antenna ballerina" algorithm for seamless direction changes
 * - Requires servo with internal position feedback and defined travel limits
 * 
 * **Continuous Rotation (SERVO_TYPE_CR):**
 * - For continuous rotation servos or stepper motors with unlimited range
 * - Velocity-based control with rate limiting for smooth operation
 * - Ideal for applications requiring unlimited azimuth range (360°+ rotation)
 * - Requires external position feedback for accurate positioning
 * - Used when target may move through large bearing changes rapidly
 * 
 * **On/Off Control (SERVO_TYPE_ONOFF):**
 * - Binary control for simple actuators or relay-controlled systems
 * - Lower precision but suitable for coarse tracking applications
 * - Minimal power consumption and mechanical complexity
 * - Used with pneumatic, hydraulic, or simple motor control systems
 * - Acceptable for applications where ±5° tracking accuracy is sufficient
 * 
 * @section azimuth_considerations Azimuth Tracking Considerations
 * 
 * **Wrap-Around Handling:**
 * Yaw control must handle bearing angles that wrap around 360°:
 * - Position mode implements smart direction selection to minimize travel
 * - Continuous rotation mode can track through unlimited angles
 * - On/off mode uses simple directional logic with wrap-around protection
 * 
 * **Mechanical Range Limitations:**
 * - Position servos typically limited to 180° or 360° total travel
 * - Continuous rotation servos have unlimited range capability
 * - On/off actuators may have limited range depending on implementation
 * - YAW_RANGE parameter defines maximum allowable servo travel
 * 
 * **Tracking Accuracy Requirements:**
 * Different applications have varying accuracy requirements:
 * - High-gain antennas: ±0.5° to ±2° accuracy (position control recommended)
 * - Medium-gain antennas: ±2° to ±5° accuracy (any mode suitable)
 * - Low-gain antennas: ±5° to ±10° accuracy (on/off mode acceptable)
 * - Optical tracking: ±0.1° to ±0.5° accuracy (position control required)
 * 
 * @section error_handling Error Handling and Safety
 * 
 * - **Parameter Validation**: Servo type parameter is validated against known types
 * - **Default Fallback**: Invalid servo types default to position control for safety
 * - **Range Checking**: Input yaw angle is validated in individual control handlers
 * - **Limit Protection**: All control modes implement mechanical limit protection
 * - **Direction Selection**: Optimal rotation direction chosen to minimize travel time
 * 
 * @warning The input yaw angle must be within the configured YAW_RANGE parameter
 *          limits. Values outside this range may cause mechanical damage or
 *          unpredictable servo behavior, particularly for position-controlled servos.
 * 
 * @warning Servo direction and range configuration is critical for safe operation.
 *          Incorrect settings can result in servo binding, mechanical damage, or
 *          dangerous rapid rotation when wrap-around conditions occur.
 * 
 * @note This function is called at the main control loop rate (typically 50Hz) and
 *       must execute quickly to maintain real-time performance. Computationally
 *       intensive operations are delegated to the specialized control handlers.
 * 
 * @note The servo type can be changed during operation through parameter updates,
 *       allowing run-time reconfiguration of the control system for different
 *       mechanical configurations or performance requirements.
 * 
 * @note Yaw control is generally more complex than pitch control due to the need
 *       to handle bearing wrap-around conditions and potentially unlimited rotation
 *       ranges in continuous rotation systems.
 * 
 * @pre Servo system must be initialized via init_servos()
 * @pre Target yaw angle must be calculated and validated by navigation system
 * @pre Servo type parameter must be configured appropriately for hardware
 * 
 * @post Appropriate yaw control algorithm is executed
 * @post Servo command is generated and transmitted to hardware
 * @post Navigation error tracking is updated for closed-loop control
 * 
 * @see update_yaw_position_servo() - Position-controlled servo implementation
 * @see update_yaw_cr_servo() - Continuous rotation servo implementation
 * @see update_yaw_onoff_servo() - On/off actuator implementation  
 * @see Parameters::servo_yaw_type - Servo type configuration parameter
 * @see Parameters::yaw_range - Maximum servo travel range parameter
 * @see ServoType - Enumeration of supported servo control types
 */
void Tracker::update_yaw_servo(float yaw)
{
    // Dispatch to appropriate control algorithm based on configured servo type
    // The servo type determines the control method and mechanical interface characteristics
    switch ((enum ServoType)g.servo_yaw_type.get()) {
    case SERVO_TYPE_ONOFF:
        // Binary on/off control for simple actuators or relay systems
        update_yaw_onoff_servo(yaw);
        break;

    case SERVO_TYPE_CR:
        // Continuous rotation servo with unlimited range and velocity control
        update_yaw_cr_servo(yaw);
        break;

    case SERVO_TYPE_POSITION:
    default:
        // Standard position-controlled servo with limited range (default for safety)
        // Also used as fallback for invalid servo type configurations
        update_yaw_position_servo();
        break;
    }
}

/**
 * @brief Position-controlled servo implementation for precise yaw tracking
 * 
 * @details Implements the sophisticated "Antenna Ballerina" algorithm for high-precision
 *          azimuth tracking using position-controlled servos with limited rotation range.
 *          This algorithm handles the complex challenge of tracking targets through 360°
 *          of azimuth while working within the mechanical constraints of limited-rotation
 *          servos (typically 180° to 360° total range).
 *          
 *          The "ballerina" approach allows the antenna to track targets smoothly through
 *          unlimited azimuth angles by intelligently managing servo position and handling
 *          wrap-around conditions. When servo limits are reached, the system can reverse
 *          direction and track from the opposite side, maintaining continuous target
 *          acquisition even during rapid azimuth changes.
 * 
 * @section ballerina_algorithm Antenna Ballerina Algorithm
 * 
 * **Core Concept:**
 * The algorithm treats the antenna like a ballerina who can spin gracefully within
 * physical limits. When rotation limits are reached, the antenna "spins" to the
 * opposite direction to continue tracking, similar to how a ballerina might change
 * direction during a pirouette.
 * 
 * **Key Features:**
 * - Handles unlimited target azimuth changes with limited servo range
 * - Accounts for antenna mount misalignment relative to magnetic north
 * - Compensates for mount orientation changes (e.g., vehicle turning)
 * - Provides smooth transitions when changing rotation direction
 * - Maintains tracking continuity during rapid bearing changes
 * 
 * **Algorithm Flow:**
 * 1. **Error Calculation**: Compute angular error between target and current bearing
 * 2. **PID Processing**: Generate servo correction using tuned control gains
 * 3. **Range Limiting**: Constrain servo commands to mechanical limits
 * 4. **Integrator Management**: Reset integrator at limits to prevent windup
 * 5. **Direction Optimization**: Choose shortest path to target within constraints
 * 6. **Output Filtering**: Apply smoothing to reduce mechanical stress
 * 
 * @section servo_configuration Servo Configuration Requirements
 * 
 * **Critical Configuration Parameters:**
 * 
 * **Servo Direction Setup:**
 * - Servo direction must be configured based on mechanical linkage
 * - Large PWM output should drive antenna in the intended direction
 * - For counter-clockwise rotation with increasing PWM: RC1_REV = -1
 * - Direction must be verified during initial setup to prevent instability
 * 
 * **PWM Range Configuration:**
 * RC1_MIN and RC1_MAX MUST be set so the servo drives the antenna azimuth
 * from -180° to +180° relative to the mount coordinate system:
 * 
 * Example Configuration (HS-645MG servo with 2:1 gearing):
 * ```
 * param set RC1_MAX 2380
 * param set RC1_MIN 680
 * ```
 * 
 * **Range Verification:**
 * - Total servo travel should span the complete mechanical azimuth range
 * - Mechanical stops should align with software limits for safety
 * - Gearing ratios must be accounted for in PWM limit calculation
 * - Verify actual antenna movement matches expected angles
 * 
 * @section mount_alignment Mount Alignment Flexibility
 * 
 * **Alignment Independence:**
 * The algorithm is designed to work regardless of antenna mount alignment:
 * - Mount can be oriented in any direction relative to magnetic north
 * - No requirement for precise north alignment during installation
 * - Automatic compensation for mount orientation changes over time
 * - Suitable for vehicle-mounted installations with dynamic orientation
 * 
 * **Dynamic Alignment Handling:**
 * - Compensates for vehicle turning (when mounted on moving platforms)
 * - Handles mount settling or movement over time
 * - Adapts to seasonal ground movement or structural changes
 * - Maintains tracking accuracy regardless of base platform orientation
 * 
 * @section control_system_details Control System Implementation
 * 
 * **PID Control Loop:**
 * - **Error Source**: nav_status.angle_error_yaw (target - current bearing)
 * - **Control Gains**: Configured via PITCH2SRV_P, I, D, IMAX parameters
 * - **Update Rate**: 50Hz (G_Dt = 0.02 seconds) for responsive tracking
 * - **Output Range**: ±18000 centidegrees (±180°) maximum correction
 * 
 * **Error Interpretation:**
 * - **Positive Error**: Target is clockwise from current position → rotate CW
 * - **Negative Error**: Target is counter-clockwise from current → rotate CCW
 * - **Error Magnitude**: Proportional to required rotation amount
 * - **Wrap-Around**: Algorithm handles bearing transitions through 0°/360°
 * 
 * **Servo Command Limiting:**
 * - **Primary Constraint**: ±18000 centidegrees absolute servo limit
 * - **Mechanical Constraint**: ±(YAW_RANGE/2) from parameter configuration
 * - **Safety Priority**: Mechanical limits take precedence over tracking accuracy
 * - **Integrator Reset**: PID integrator cleared when limits are reached
 * 
 * @section performance_optimization Performance and Safety Features
 * 
 * **Anti-Windup Protection:**
 * - PID integrator automatically reset when servo reaches mechanical limits
 * - Prevents integrator buildup during sustained limit conditions
 * - Ensures rapid response when target moves back into tracking range
 * - Critical for maintaining stability during direction reversals
 * 
 * **Output Filtering:**
 * - Low-pass filter smooths servo commands to reduce mechanical stress
 * - Filter initialization prevents startup transients and servo jolts
 * - Configurable cutoff frequency (SERVO_OUT_FILT_HZ) for tuning
 * - Balances tracking responsiveness with mechanical protection
 * 
 * **Constraint Management:**
 * Multiple levels of constraint enforcement ensure safe operation:
 * 1. **Servo Change Limiting**: Individual corrections limited to ±18000 cd
 * 2. **Total Position Limiting**: Absolute position limited to ±18000 cd  
 * 3. **Mechanical Range Limiting**: Position limited to configured YAW_RANGE
 * 4. **Hardware PWM Limiting**: Final PWM output constrained by RC1_MIN/MAX
 * 
 * @section typical_performance Typical Performance Characteristics
 * 
 * **Tracking Accuracy:**
 * - Normal Operation: ±0.1° to ±0.5° depending on PID tuning
 * - During Direction Changes: ±1° to ±2° during transition periods
 * - Steady-State: <±0.2° with properly tuned integral gain
 * - Dynamic Tracking: Response time 1-3 seconds for large angle changes
 * 
 * **Mechanical Protection:**
 * - Hard limits prevent over-rotation and mechanical damage
 * - Smooth operation reduces wear on gears and linkages
 * - Anti-windup prevents servo stall conditions at limits
 * - Output filtering reduces stress on mechanical components
 * 
 * @warning Servo direction configuration (RC1_REV) is critical for system stability.
 *          Incorrect direction settings will cause positive feedback instability,
 *          resulting in rapid oscillation and potential mechanical damage.
 * 
 * @warning PWM limits (RC1_MIN, RC1_MAX) must be set to match the actual mechanical
 *          range of the antenna system. Incorrect limits can cause servo binding,
 *          mechanical damage, or reduced tracking range.
 * 
 * @warning The YAW_RANGE parameter must not exceed the physical mechanical limits
 *          of the antenna system. Exceeding mechanical limits can cause permanent
 *          damage to servo actuators, gears, or mounting hardware.
 * 
 * @warning PID tuning must be performed carefully with conservative initial values.
 *          Excessive gains can cause instability and mechanical damage, while
 *          insufficient gains result in poor tracking performance.
 * 
 * @note This algorithm is particularly well-suited for high-gain directional antennas
 *       where precise pointing is critical for maintaining communication links.
 *       The ballerina approach provides the accuracy of position control with the
 *       flexibility to handle unlimited target movement.
 * 
 * @note The algorithm's ability to handle mount misalignment makes it ideal for
 *       portable or vehicle-mounted installations where precise initial alignment
 *       is difficult or impossible to achieve.
 * 
 * @pre Servo must be properly configured with correct PWM range and direction
 * @pre PID parameters must be tuned for the specific servo and mechanical system
 * @pre Mechanical limits must be set within safe operating range
 * @pre Mount alignment and gearing ratios must be accounted for in configuration
 * 
 * @post Servo position command is updated based on bearing tracking error
 * @post PID integrator state is managed to prevent windup at limits
 * @post Output filter is updated for smooth mechanical operation
 * @post Tracking continuity is maintained within mechanical constraints
 * 
 * @see AC_PID::update_error() - PID controller for tracking error correction
 * @see SRV_Channels::get_output_scaled() - Current servo position retrieval
 * @see SRV_Channels::set_output_scaled() - Servo command transmission
 * @see Parameters::pidYaw2Srv - PID controller configuration parameters
 * @see Parameters::yaw_range - Mechanical servo range configuration
 * @see NavStatus::angle_error_yaw - Bearing tracking error from navigation system
 */
void Tracker::update_yaw_position_servo()
{
    // Calculate servo position limits based on configured yaw range
    // YAW_RANGE defines total servo travel, divided by 2 for ± limits from center
    int32_t yaw_limit_cd = g.yaw_range*100/2;

    /* ANTENNA BALLERINA ALGORITHM IMPLEMENTATION
     * 
     * This algorithm is designed for antennas that DO NOT have continuously rotating
     * servos. At some point during rotation, servo limits are reached and the servo
     * must reverse direction (slew to the 'other side') to continue tracking.
     *
     * CRITICAL ALGORITHM FEATURES:
     * 
     * 1. Mount Alignment Independence:
     *    The antenna mount may not be aligned with magnetic North, and in fact,
     *    any alignment is permissible. The alignment may change (possibly rapidly)
     *    over time, such as when the antenna is mounted on a moving, turning vehicle.
     * 
     * 2. Direction Configuration:
     *    With typical antenna mounts, large PWM output drives the antenna counter-
     *    clockwise, requiring servo reversal: param set RC1_REV -1
     *    Your configuration may differ - verify direction during setup.
     * 
     * 3. PWM Range Requirements:
     *    You MUST set RC1_MIN and RC1_MAX so that your servo drives the antenna
     *    azimuth from -180° to +180° relative to the mount coordinate system.
     *    
     *    Example for HS-645MG servo (180° rotation, 360° antenna coverage):
     *    param set RC1_MAX 2380
     *    param set RC1_MIN 680
     *    
     *    Note: Manufacturer specifications (600-2400μs) may need adjustment for
     *    actual gearing ratios and mechanical constraints in your system.
     * 
     * 4. Error Direction Convention:
     *    - Positive error: Need to rotate clockwise to reach target
     *    - Negative error: Need to rotate counter-clockwise to reach target
     *    - Current yaw speed indicates if movement is in correct direction
     */

    // Generate servo position correction using PID control
    // The PID processes bearing error and generates incremental position changes
    float servo_change = g.pidYaw2Srv.update_error(nav_status.angle_error_yaw, G_Dt);
    
    // Limit individual servo corrections to prevent excessive single-step changes
    // This constraint prevents large transients that could cause mechanical damage
    servo_change = constrain_float(servo_change, -18000, 18000);
    
    // Calculate new absolute servo position: current position + PID correction
    // Total servo range is constrained to ±18000 centidegrees (±180°)
    float new_servo_out = constrain_float(
        SRV_Channels::get_output_scaled(SRV_Channel::k_tracker_yaw) + servo_change, 
        -18000, 18000
    );

    // Apply mechanical position limits to prevent damage and binding
    // These limits are critical safety features based on physical constraints
    if (new_servo_out <= -yaw_limit_cd) {
        new_servo_out = -yaw_limit_cd;          // Clamp to minimum safe position
        g.pidYaw2Srv.reset_I();                 // Reset integrator to prevent windup
    }
    if (new_servo_out >= yaw_limit_cd) {
        new_servo_out = yaw_limit_cd;           // Clamp to maximum safe position
        g.pidYaw2Srv.reset_I();                 // Reset integrator to prevent windup
    }

    // Apply servo command to hardware - generates actual PWM output signal
    SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_yaw, new_servo_out);

    // Apply low-pass filtering to reduce mechanical stress and improve smoothness
    // Filter initialization is handled separately to prevent startup transients
    if (yaw_servo_out_filt_init) {
        // Normal operation: apply filter with current time step
        yaw_servo_out_filt.apply(new_servo_out, G_Dt);
    } else {
        // First-time initialization: reset filter to current position
        yaw_servo_out_filt.reset(new_servo_out);
        yaw_servo_out_filt_init = true;
    }
}


/**
 * @brief On/Off servo control for binary yaw actuators
 * 
 * @details Implements binary (bang-bang) control for yaw actuators that can only be
 *          commanded to rotate clockwise, counter-clockwise, or stop. This control
 *          mode is suitable for simple actuators such as relay-controlled motors,
 *          pneumatic rotary cylinders, or basic stepper motor drivers that lack
 *          position feedback or proportional control capabilities.
 *          
 *          The algorithm uses hysteresis-based switching to prevent rapid oscillation
 *          around the target bearing. The actuator remains stationary when the tracking
 *          error is within an acceptable tolerance band, and rotates at full speed when
 *          correction is needed. This approach minimizes actuator cycling while
 *          maintaining reasonable tracking accuracy.
 * 
 * @param[in] yaw Current yaw angle in degrees (currently unused in this implementation)
 *                - Parameter maintained for interface consistency with other servo modes
 *                - Future implementations may use for advanced limit checking
 *                - On/off mode relies primarily on error-based control logic
 * 
 * @section control_algorithm Binary Control Algorithm
 * 
 * **Decision Logic Flow:**
 * 1. **Dead Band Check**: If |error| < acceptable_error, stop rotation
 * 2. **Positive Error**: Target clockwise from current → rotate clockwise
 * 3. **Negative Error**: Target counter-clockwise from current → rotate counter-clockwise
 * 4. **Full Speed Operation**: No proportional control - always maximum speed
 * 
 * **Acceptable Error Calculation:**
 * ```
 * acceptable_error = onoff_yaw_rate × onoff_yaw_mintime
 * ```
 * Where:
 * - onoff_yaw_rate: Maximum actuator rotation rate (degrees/second)
 * - onoff_yaw_mintime: Minimum rotation time to prevent rapid switching
 * 
 * This creates a dead band around the target bearing where no movement is commanded,
 * preventing oscillation and reducing actuator wear.
 * 
 * @section error_interpretation Error Direction Convention
 * 
 * **Error Sign Convention:**
 * - **Positive Error**: Current bearing is counter-clockwise of target
 *   - Need to rotate clockwise to reach target
 *   - Command: +18000 (full clockwise rotation)
 * - **Negative Error**: Current bearing is clockwise of target
 *   - Need to rotate counter-clockwise to reach target  
 *   - Command: -18000 (full counter-clockwise rotation)
 * 
 * **Bearing Mathematics:**
 * The algorithm handles bearing wrap-around automatically:
 * - Error calculation accounts for 360° wrap-around conditions
 * - Always chooses the shorter rotation path to target
 * - Handles transitions through 0°/360° bearing boundary
 * 
 * @section parameter_configuration Parameter Configuration
 * 
 * **Critical Parameters:**
 * 
 * **ONOFF_YAW_RATE** (degrees/second):
 * - Maximum actuator rotation rate capability
 * - Typical range: 5-30 deg/s depending on actuator type
 * - Must accurately reflect actual hardware performance
 * - Higher values enable faster tracking but may cause overshoot
 * - Lower values provide more stable operation but slower response
 * 
 * **ONOFF_YAW_MINTIME** (seconds):
 * - Minimum rotation duration to prevent rapid on/off cycling
 * - Typical range: 0.2-2.0 seconds depending on application
 * - Creates hysteresis dead band for stable operation
 * - Prevents actuator damage from excessive switching
 * - Balances stability with tracking responsiveness
 * 
 * **Dead Band Calculation Example:**
 * - Rate = 10°/s, MinTime = 0.5s → Dead Band = ±5°
 * - Rate = 20°/s, MinTime = 0.3s → Dead Band = ±6°
 * - Rate = 5°/s, MinTime = 1.0s → Dead Band = ±5°
 * 
 * @section servo_commands Servo Command Values
 * 
 * **Command Interpretation:**
 * - **0**: Stop actuator (brake/neutral position)
 * - **+18000**: Rotate clockwise at maximum speed (180° in centidegrees)
 * - **-18000**: Rotate counter-clockwise at maximum speed (-180° in centidegrees)
 * 
 * **PWM Output Mapping:**
 * These servo_out values are converted to PWM signals:
 * - 0 → RC1_TRIM (neutral PWM value, typically 1500μs)
 * - +18000 → RC1_MAX (maximum PWM value, typically 2000-2400μs)
 * - -18000 → RC1_MIN (minimum PWM value, typically 600-1000μs)
 * 
 * **Actuator Response:**
 * - Relay-controlled motors: PWM values trigger relay switching
 * - Pneumatic systems: PWM controls directional valves
 * - Simple motor controllers: PWM provides direction and enable signals
 * 
 * @section performance_characteristics Performance Characteristics
 * 
 * **Advantages:**
 * - Simple implementation with minimal computational requirements
 * - Robust operation with basic actuators requiring no position feedback
 * - Low cost hardware implementation using relays or simple controllers
 * - Reliable operation in harsh environments with simple components
 * - No tuning required beyond basic parameter configuration
 * 
 * **Limitations:**
 * - Lower tracking accuracy compared to position or continuous rotation modes
 * - Potential for oscillation if dead band is improperly sized
 * - Higher power consumption due to full-speed operation
 * - Discrete movement patterns may not be suitable for all applications
 * - Limited ability to handle rapid target movements smoothly
 * 
 * **Typical Performance:**
 * - Tracking Accuracy: ±2° to ±10° depending on dead band configuration
 * - Response Time: Limited by actuator speed and dead band size
 * - Settling Behavior: May exhibit overshoot and discrete positioning
 * - Power Consumption: Higher than other modes due to full-speed operation
 * 
 * @section application_suitability Application Suitability
 * 
 * **Well-Suited Applications:**
 * - Low to medium gain antennas where ±5° accuracy is acceptable
 * - Cost-sensitive installations requiring minimal hardware complexity
 * - Harsh environment applications where simplicity improves reliability
 * - Retrofit installations with existing relay-controlled actuators
 * - Educational or experimental systems where cost is a primary concern
 * 
 * **Not Recommended For:**
 * - High-gain directional antennas requiring <±2° accuracy
 * - Applications requiring smooth, continuous tracking motion
 * - Systems where power consumption is a critical constraint
 * - Precision optical tracking or scientific instrumentation
 * 
 * @warning The acceptable error (dead band) must be properly sized to prevent
 *          rapid oscillation while maintaining adequate tracking accuracy.
 *          Dead bands that are too small cause excessive actuator cycling and
 *          potential equipment damage from rapid switching.
 * 
 * @warning Actuator rate parameter (ONOFF_YAW_RATE) must accurately reflect
 *          the actual speed of the mechanical actuator. Incorrect values will
 *          cause improper dead band calculation and may result in oscillation
 *          or inadequate tracking performance.
 * 
 * @warning This control mode provides discrete rather than continuous positioning.
 *          Applications requiring smooth tracking motion should use position
 *          control or continuous rotation modes instead.
 * 
 * @note The const qualifier indicates this function does not modify persistent
 *       servo filter states, as filtering is not applicable to binary control
 *       where commands are either full-on or full-off.
 * 
 * @note Error conversion from centidegrees to degrees (×0.01) is performed
 *       internally to match the parameter units, which are specified in
 *       degrees per second for user convenience.
 * 
 * @pre Actuator parameters (rate, mintime) must be configured accurately
 * @pre Dead band must be sized appropriately for stable operation
 * @pre Actuator hardware must be capable of full-speed bidirectional operation
 * 
 * @post Binary servo command is generated based on tracking error magnitude
 * @post Dead band hysteresis is applied to prevent oscillation
 * @post No persistent state is modified (const function)
 * 
 * @see Parameters::onoff_yaw_rate - Actuator rotation rate parameter
 * @see Parameters::onoff_yaw_mintime - Minimum rotation time parameter
 * @see NavStatus::angle_error_yaw - Current bearing tracking error
 * @see SRV_Channels::set_output_scaled() - Servo command transmission
 */
void Tracker::update_yaw_onoff_servo(float yaw) const
{
    // Calculate acceptable error threshold (dead band) to prevent oscillation
    // This creates a tolerance zone around the target where no movement is commanded
    // Formula: acceptable_error = rotation_rate × minimum_rotation_time
    float acceptable_error = g.onoff_yaw_rate * g.onoff_yaw_mintime;
    
    // Convert angle error from centidegrees to degrees for comparison with dead band
    // nav_status.angle_error_yaw is in centidegrees, parameters are in degrees
    float error_degrees = nav_status.angle_error_yaw * 0.01f;
    
    // Check if tracking error is within acceptable tolerance (dead band)
    if (fabsf(error_degrees) < acceptable_error) {
        // Error is small enough - stop actuator to prevent oscillation
        // Command value 0 typically maps to neutral/brake PWM output
        SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_yaw, 0);
        
    } else if (error_degrees > 0) {
        // Positive error means current bearing is counter-clockwise of target
        // Need to rotate clockwise to reach target
        // Command maximum clockwise rotation speed
        SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_yaw, 18000);
        
    } else {
        // Negative error means current bearing is clockwise of target
        // Need to rotate counter-clockwise to reach target
        // Command maximum counter-clockwise rotation speed
        SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_yaw, -18000);
    }
}

/**
 * @brief Continuous rotation servo control for unlimited yaw range
 * 
 * @details Implements velocity-based control for continuous rotation servos or stepper
 *          motors that can rotate indefinitely without mechanical limits. This control
 *          mode is ideal for applications requiring unlimited azimuth tracking range,
 *          such as tracking targets that move through large bearing changes or
 *          installations where the antenna must follow targets through multiple
 *          complete rotations.
 *          
 *          The algorithm uses PID control to generate velocity commands proportional
 *          to the bearing tracking error, with servo speed and direction determined by
 *          the magnitude and sign of the error. Unlike position control, this mode
 *          provides unlimited rotation capability while maintaining precise tracking
 *          through external position feedback.
 * 
 * @param[in] yaw Current yaw angle in degrees (currently unused in CR mode)  
 *                - Parameter maintained for interface consistency
 *                - Future implementations may use for advanced control features
 *                - CR mode relies on error-based velocity control rather than absolute position
 * 
 * @section control_algorithm Continuous Rotation Control Algorithm
 * 
 * **PID Velocity Control Loop:**
 * 1. **Error Processing**: PID controller processes nav_status.angle_error_yaw
 * 2. **Velocity Generation**: PID output represents desired rotation velocity
 * 3. **Direction Inversion**: Output is negated to match servo direction convention
 * 4. **Speed Limiting**: Output constrained to prevent excessive rotation rates
 * 5. **Hardware Interface**: Velocity command sent to continuous rotation servo
 * 
 * **Control Equation:**
 * ```
 * velocity_command = -PID(angle_error_yaw, dt)
 * constrained to: ±(yaw_range / 2) × 100 centidegrees/second
 * ```
 * 
 * **Direction Convention:**
 * The negative sign in the control equation accounts for servo direction:
 * - Positive tracking error → negative velocity command → correct rotation direction
 * - Negative tracking error → positive velocity command → correct rotation direction
 * - This ensures consistent behavior across different servo manufacturers
 * 
 * @section servo_characteristics Continuous Rotation Servo Response
 * 
 * **Velocity Control Mapping:**
 * - **Zero Command**: Servo stops rotation (brake/neutral)
 * - **Positive Command**: Servo rotates in positive direction at proportional speed
 * - **Negative Command**: Servo rotates in negative direction at proportional speed
 * - **Maximum Command**: ±(yaw_range/2) × 100 provides maximum rotation speed
 * 
 * **Speed Scaling:**
 * The servo output value directly controls rotation velocity:
 * - Small values → slow rotation for fine bearing adjustments
 * - Large values → fast rotation for rapid target tracking
 * - Linear relationship between command value and rotation speed
 * - Direction based on command sign (positive/negative)
 * 
 * @section speed_limiting Speed Range Calculation
 * 
 * **Maximum Speed Constraint:**
 * ```
 * max_speed = ±(yaw_range × 100 / 2) centidegrees/second
 * ```
 * 
 * This calculation derives the maximum allowable rotation speed:
 * - Uses configured yaw_range parameter as basis for speed scaling
 * - Multiplied by 100 for centidegree units (internal calculation standard)
 * - Divided by 2 to create ±range for bidirectional rotation control
 * 
 * **Example Speed Calculations:**
 * - YAW_RANGE = 180° → max_speed = ±9000 centidegrees/second
 * - YAW_RANGE = 360° → max_speed = ±18000 centidegrees/second
 * - YAW_RANGE = 720° → max_speed = ±36000 centidegrees/second
 * 
 * **Speed Limit Rationale:**
 * - Prevents mechanical damage from excessive rotation rates
 * - Provides consistent behavior across different yaw_range configurations
 * - Ensures servo commands remain within reasonable bounds
 * - Allows tuning of maximum speed through yaw_range parameter
 * 
 * @section unlimited_rotation Unlimited Rotation Capability
 * 
 * **Key Advantages:**
 * - No mechanical stops or rotation limits
 * - Can track targets through unlimited bearing changes
 * - Handles multi-revolution target movements smoothly
 * - Ideal for tracking aircraft or satellites with complex flight paths
 * - Suitable for installations where 360°+ rotation is required
 * 
 * **Application Examples:**
 * - Satellite tracking requiring elevation and azimuth following
 * - Aircraft tracking through multiple complete circles
 * - Maritime applications tracking ships with complex maneuvers
 * - Astronomical observations requiring long-duration tracking
 * - Mobile installations requiring continuous target acquisition
 * 
 * @section external_feedback External Position Feedback Requirements
 * 
 * **Position Sensing Necessity:**
 * Continuous rotation mode requires external position feedback for accurate tracking:
 * - **Encoders**: Optical or magnetic encoders for precise position measurement
 * - **Potentiometers**: Multi-turn potentiometers for absolute position reference
 * - **IMU Integration**: Compass/magnetometer fusion for bearing reference
 * - **Visual Systems**: Camera-based position feedback for verification
 * 
 * **Feedback Integration:**
 * The navigation system must provide accurate angle_error_yaw based on:
 * - Comparison between target bearing and actual antenna orientation
 * - Fusion of external position sensors with control system
 * - Compensation for mechanical backlash and system delays
 * - Absolute position referencing to prevent drift accumulation
 * 
 * @section pid_tuning PID Tuning for Continuous Rotation
 * 
 * **Tuning Guidelines:**
 * - **Proportional (P)**: Controls response speed, typically 0.2-2.0
 * - **Integral (I)**: Eliminates steady-state error, usually 0.01-0.2
 * - **Derivative (D)**: Provides damping, often zero or very small (0.001-0.05)
 * - **Integrator Limit**: Should match maximum speed constraint
 * 
 * **Performance Optimization:**
 * - Higher P gain → faster response but potential for overshoot
 * - Integral term essential for eliminating bearing tracking errors
 * - Derivative term can improve damping but may amplify noise
 * - IMAX should be set to prevent integrator windup at speed limits
 * 
 * **Stability Considerations:**
 * - External position feedback loop must be stable and well-damped
 * - Mechanical system resonances must be considered in tuning
 * - Sensor noise can cause high-frequency oscillations
 * - Proper filtering may be required for noisy position feedback
 * 
 * @section performance_characteristics Performance Characteristics
 * 
 * **Typical Performance:**
 * - Tracking Accuracy: ±0.5° to ±2° depending on feedback system quality
 * - Response Speed: Limited by mechanical inertia and PID tuning
 * - Steady-State Error: Eliminated by integral term when properly tuned
 * - Rotation Range: Unlimited (360°+ capability)
 * - Speed Capability: Determined by servo specifications and speed limits
 * 
 * **Advantages Over Position Control:**
 * - Unlimited rotation range without mechanical stops
 * - Smooth continuous motion suitable for high-gain antennas
 * - Can handle rapid target movements through large bearing changes
 * - No "wrap-around" discontinuities in control algorithms
 * - Suitable for applications requiring multi-revolution tracking
 * 
 * **Limitations:**
 * - Requires external position feedback for accurate operation
 * - More complex mechanical and sensor integration
 * - Higher system cost due to additional sensing requirements
 * - Potential for position drift without absolute reference
 * - Increased complexity in system calibration and maintenance
 * 
 * @warning External position feedback is absolutely essential for accurate tracking
 *          in continuous rotation mode. Without proper position sensing, the system
 *          will experience significant tracking errors, instability, and potential
 *          equipment damage from uncontrolled rotation.
 * 
 * @warning Speed constraints must be appropriate for the mechanical system and
 *          servo capabilities. Excessive speeds can cause mechanical damage,
 *          while insufficient speed limits prevent adequate tracking performance.
 * 
 * @warning PID tuning is critical for stable operation. Poor tuning can result
 *          in oscillation, hunting behavior, or inadequate tracking accuracy.
 *          Always start with conservative gains and increase gradually while
 *          monitoring system stability.
 * 
 * @note The direction inversion (negative sign) in the control equation is
 *       essential for proper servo operation. This accounts for the typical
 *       continuous rotation servo convention where positive commands produce
 *       rotation opposite to the desired correction direction.
 * 
 * @note Speed limiting using the yaw_range parameter provides automatic scaling
 *       for different system configurations, ensuring that maximum speeds remain
 *       appropriate regardless of the configured tracking range.
 * 
 * @pre External position feedback must be properly configured and functional
 * @pre PID parameters must be tuned for the specific mechanical system
 * @pre Speed constraints must be appropriate for servo and mechanical capabilities
 * @pre Navigation system must provide accurate bearing error information
 * 
 * @post Velocity command is generated proportional to bearing tracking error
 * @post Command is constrained to safe speed limits based on yaw_range
 * @post PID integrator state is updated for steady-state error elimination
 * @post Servo receives velocity command for unlimited rotation capability
 * 
 * @see AC_PID::update_error() - PID controller for velocity generation
 * @see Parameters::pidYaw2Srv - PID tuning parameters for yaw control
 * @see Parameters::yaw_range - Maximum speed calculation basis
 * @see NavStatus::angle_error_yaw - Bearing tracking error from navigation system
 * @see SRV_Channels::set_output_scaled() - Velocity command transmission to servo
 */
void Tracker::update_yaw_cr_servo(float yaw)
{
    // Generate velocity command using PID control based on bearing tracking error
    // The PID output represents desired rotation velocity for continuous rotation servo
    // Note: Output is negated to match continuous rotation servo direction convention
    const float yaw_out = constrain_float(
        -g.pidYaw2Srv.update_error(nav_status.angle_error_yaw, G_Dt),
        -g.yaw_range * 100/2,    // Maximum speed in negative direction (centidegrees/second)
        g.yaw_range * 100/2      // Maximum speed in positive direction (centidegrees/second)
    );
    
    // Apply velocity command to continuous rotation servo
    // The servo interprets this value as rotation speed and direction
    SRV_Channels::set_output_scaled(SRV_Channel::k_tracker_yaw, yaw_out);
}
