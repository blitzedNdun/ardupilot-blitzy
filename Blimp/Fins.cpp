/**
 * @file Fins.cpp
 * @brief Fin control system for blimp/airship vehicles implementing sinusoidal fin actuation
 * 
 * @details This module provides comprehensive fin control for lighter-than-air vehicles,
 *          converting pilot inputs and autopilot commands into coordinated fin movements.
 *          The system uses sinusoidal oscillation patterns to generate thrust and control
 *          forces through bio-inspired fin actuation mechanisms.
 * 
 * @note The fin control system is designed for airfish-type vehicles with 4 fins
 *       positioned at Back, Front, Right, and Left locations around the vehicle body.
 * 
 * @warning Fin operations are safety-critical - improper configuration can lead to
 *          loss of vehicle control or structural damage to fin mechanisms.
 * 
 * Source: /Blimp/Fins.cpp
 */

#include "Blimp.h"

#include <SRV_Channel/SRV_Channel.h>

/**
 * @brief Maximum scaling factor for fin servo outputs and RC input normalization
 * 
 * @details This constant defines the maximum PWM scaling range used for:
 *          - Converting normalized control outputs (-1.0 to +1.0) to PWM values
 *          - Scaling RC inputs to match floating-point calculations
 *          - Setting servo channel angle limits for fin deflection
 * 
 * @note Value of 1000 provides sufficient resolution for precise fin control
 *       while maintaining compatibility with standard servo PWM ranges (1000-2000μs)
 */
#define FIN_SCALE_MAX 1000

/**
 * @brief Parameter definition table for fin control system configuration
 * 
 * @details Defines persistent parameters that control fin behavior and can be
 *          modified via ground control station or parameter files. These parameters
 *          directly affect vehicle performance and control characteristics.
 * 
 * @warning Incorrect parameter values can cause vehicle instability or loss of control.
 *          Always test parameter changes in safe environments before operational use.
 */
const AP_Param::GroupInfo Fins::var_info[] = {

    /**
     * @Param: FREQ_HZ
     * @DisplayName: Fins oscillation frequency
     * @Description: Base oscillation frequency for fin sinusoidal movement in Hertz.
     *               Higher frequencies provide more responsive control but increase
     *               power consumption and mechanical stress on fin servos.
     * @Range: 1 10
     * @Units: Hz
     * @Increment: 0.1
     * @User: Standard
     * @note Default value of 3Hz provides good balance between responsiveness and efficiency
     * @warning Frequencies above 10Hz may exceed servo bandwidth and cause overheating
     */
    AP_GROUPINFO("FREQ_HZ", 1, Fins, freq_hz, 3),

    /**
     * @Param: TURBO_MODE
     * @DisplayName: Enable turbo mode for enhanced control authority
     * @Description: When enabled, doubles fin oscillation frequency when large offset
     *               values are detected (amplitude ≤ 0.6 and |offset| ≥ 0.4).
     *               Provides increased control authority in high-demand situations.
     * @Values: 0:Disabled, 1:Enabled
     * @User: Standard
     * @note Turbo mode automatically activates based on control demand thresholds
     * @warning Increased frequency in turbo mode may cause servo overheating during
     *          extended operation - monitor servo temperatures when enabled
     */
    AP_GROUPINFO("TURBO_MODE", 2, Fins, turbo_mode, 0),

    AP_GROUPEND
};

/**
 * @brief Fins class constructor - initializes fin control system
 * 
 * @param[in] loop_rate Control loop execution frequency in Hz (typically 400Hz)
 * 
 * @details Initializes the fin control system with the specified loop rate and
 *          sets up default parameter values from the parameter table. The loop
 *          rate determines the precision of sinusoidal wave generation and
 *          control response timing.
 * 
 * @note Higher loop rates provide smoother sinusoidal output but increase
 *       computational load on the flight controller.
 * 
 * @warning Loop rate must match the main vehicle control loop frequency to
 *          ensure proper integration with autopilot timing systems.
 */
Fins::Fins(uint16_t loop_rate) :
    _loop_rate(loop_rate)
{
    // Initialize all parameters to their default values as defined in var_info table
    // This ensures consistent behavior across different vehicle configurations
    AP_Param::setup_object_defaults(this, var_info);
}

/**
 * @brief Configure fin layout and servo channel assignments for airfish vehicle
 * 
 * @details Sets up the standard 4-fin configuration with amplitude and offset
 *          factors that define how each fin responds to pilot inputs and autopilot
 *          commands. Each fin is configured with specific mixing coefficients
 *          that translate vehicle motion commands into individual fin movements.
 * 
 * @note Fin configuration follows airfish design principles:
 *       - Back/Front fins primarily handle pitch (forward/backward) movement
 *       - Right/Left fins primarily handle roll (left/right) movement  
 *       - All fins contribute to yaw and vertical movement through coordinated motion
 * 
 * @warning Modifying fin configuration requires understanding of vehicle dynamics.
 *          Incorrect mixing can cause coupling between control axes or instability.
 */
void Fins::setup_fins()
{
    /**
     * Fin Configuration Matrix:
     * Parameters: (fin_num, right_amp, front_amp, down_amp, yaw_amp, right_off, front_off, down_off, yaw_off)
     * 
     * Amplitude factors control sinusoidal oscillation strength for each movement axis
     * Offset factors control steady-state deflection for sustained control forces
     */
    
    /**
     * Back Fin (Index 0) - Primary pitch control (nose up/down)
     * - Responds to front/back commands with oscillation amplitude
     * - Provides vertical control through steady offset
     * - No lateral movement contribution (right/left amplitude = 0)
     */
    add_fin(0,  0,  1, 0.5,   0,    0,  0,  0.5,    0); //Back fin

    /**
     * Front Fin (Index 1) - Secondary pitch control (complementary to back fin)
     * - Responds to front/back commands with opposite phase (-1 amplitude)
     * - Provides vertical control through steady offset
     * - No lateral movement contribution
     */
    add_fin(1,  0, -1, 0.5,   0,    0,  0,  0.5,    0); //Front fin

    /**
     * Right Fin (Index 2) - Primary roll control and yaw assistance
     * - Responds to right/left commands with oscillation amplitude (-1 = rightward)
     * - Provides yaw control through both amplitude and offset (0.5 factor)
     * - No pitch contribution (front amplitude = 0)
     */
    add_fin(2, -1,  0,   0, 0.5,    0,  0,    0,  0.5); //Right fin

    /**
     * Left Fin (Index 3) - Secondary roll control and yaw assistance  
     * - Responds to right/left commands with oscillation amplitude (1 = leftward)
     * - Provides yaw control with opposite offset to right fin (-0.5 factor)
     * - No pitch contribution
     */
    add_fin(3,  1,  0,   0, 0.5,    0,  0,    0, -0.5); //Left fin

    /**
     * Configure servo channel angle limits for all fin servos
     * 
     * @details Sets maximum deflection angle for each servo channel to match
     *          FIN_SCALE_MAX (1000). This ensures proper PWM scaling and prevents
     *          servo over-travel that could damage fin mechanisms.
     * 
     * @warning Servo angle limits must match physical fin travel limits to prevent
     *          mechanical damage. Verify servo endpoints before flight operations.
     */
    SRV_Channels::set_angle(SRV_Channel::k_motor1, FIN_SCALE_MAX); // Back fin servo limits
    SRV_Channels::set_angle(SRV_Channel::k_motor2, FIN_SCALE_MAX); // Front fin servo limits  
    SRV_Channels::set_angle(SRV_Channel::k_motor3, FIN_SCALE_MAX); // Right fin servo limits
    SRV_Channels::set_angle(SRV_Channel::k_motor4, FIN_SCALE_MAX); // Left fin servo limits
}

/**
 * @brief Configure individual fin mixing parameters for multi-axis control
 * 
 * @param[in] fin_num      Fin index (0-3: Back, Front, Right, Left)
 * @param[in] right_amp_fac Amplitude factor for right/left oscillatory motion (-1.0 to +1.0)
 * @param[in] front_amp_fac Amplitude factor for forward/backward oscillatory motion (-1.0 to +1.0)  
 * @param[in] down_amp_fac  Amplitude factor for up/down oscillatory motion (-1.0 to +1.0)
 * @param[in] yaw_amp_fac   Amplitude factor for yaw oscillatory motion (-1.0 to +1.0)
 * @param[in] right_off_fac Offset factor for sustained right/left deflection (-1.0 to +1.0)
 * @param[in] front_off_fac Offset factor for sustained forward/backward deflection (-1.0 to +1.0)
 * @param[in] down_off_fac  Offset factor for sustained up/down deflection (-1.0 to +1.0)
 * @param[in] yaw_off_fac   Offset factor for sustained yaw deflection (-1.0 to +1.0)
 * 
 * @details This function defines how each fin responds to the four primary control
 *          axes (right, front, down, yaw). Each fin has both amplitude factors (for
 *          oscillatory motion) and offset factors (for steady deflection).
 * 
 * Mathematical relationships:
 * - Amplitude factors control sinusoidal oscillation strength: A * sin(ωt)
 * - Offset factors control mean deflection position: constant bias
 * - Final position = Amplitude * cos(frequency * time * 2π) + Offset
 * 
 * @note Positive values indicate positive contribution to that axis:
 *       - right_*: positive = rightward force/moment
 *       - front_*: positive = forward force/moment  
 *       - down_*: positive = downward force/moment
 *       - yaw_*: positive = clockwise yaw moment
 * 
 * @warning Invalid fin numbers are silently ignored for safety. Verify fin
 *          configuration during setup to ensure all fins are properly configured.
 */
void Fins::add_fin(int8_t fin_num, float right_amp_fac, float front_amp_fac, float down_amp_fac, float yaw_amp_fac,
                   float right_off_fac, float front_off_fac, float down_off_fac, float yaw_off_fac)
{
    /**
     * Validate fin number to prevent array bounds violations
     * 
     * @details NUM_FINS is defined as 4 in Fins.h, supporting standard airfish
     *          configuration with Back (0), Front (1), Right (2), Left (3) fins.
     * 
     * @warning Invalid fin numbers are silently ignored to prevent crashes,
     *          but this may lead to incomplete vehicle configuration.
     */
    if (fin_num >= 0 && fin_num < NUM_FINS) {

        /**
         * Store amplitude factors for sinusoidal motion generation
         * 
         * @details These factors determine how strongly each fin oscillates in
         *          response to control inputs. The oscillation creates periodic
         *          thrust forces that propel the vehicle.
         */
        _right_amp_factor[fin_num] = right_amp_fac; // Lateral oscillation strength
        _front_amp_factor[fin_num] = front_amp_fac; // Longitudinal oscillation strength  
        _down_amp_factor[fin_num] = down_amp_fac;   // Vertical oscillation strength
        _yaw_amp_factor[fin_num] = yaw_amp_fac;     // Rotational oscillation strength

        /**
         * Store offset factors for steady-state deflection
         * 
         * @details These factors provide constant fin deflection that creates
         *          steady forces for sustained motion or attitude control.
         *          Offsets are averaged when multiple control axes are active.
         */
        _right_off_factor[fin_num] = right_off_fac; // Lateral steady deflection
        _front_off_factor[fin_num] = front_off_fac; // Longitudinal steady deflection
        _down_off_factor[fin_num] = down_off_fac;   // Vertical steady deflection  
        _yaw_off_factor[fin_num] = yaw_off_fac;     // Rotational steady deflection
    }
}

/**
 * @brief Main fin control output function - generates sinusoidal fin movements
 * 
 * @details This is the core fin control algorithm that converts pilot inputs and
 *          autopilot commands into coordinated sinusoidal fin movements. Called at
 *          the main loop rate (typically 400Hz) to generate smooth, continuous
 *          fin actuation for vehicle propulsion and control.
 * 
 * Algorithm Overview:
 * 1. Safety check: Disable all outputs when disarmed
 * 2. Log unconstrained inputs for tuning analysis  
 * 3. Constrain control inputs to safe ranges (-1 to +1)
 * 4. Calculate amplitude and offset for each fin based on mixing factors
 * 5. Apply turbo mode frequency doubling when appropriate
 * 6. Generate sinusoidal position commands and output to servos
 * 
 * Mathematical Model:
 * fin_position(t) = Amplitude * cos(frequency * time * 2π) + Offset
 * 
 * Where:
 * - Amplitude: Combined oscillation strength from all active control axes
 * - Frequency: Base frequency (freq_hz) multiplied by turbo factor (1 or 2)  
 * - Offset: Averaged steady deflection from all active control axes
 * 
 * @note Fin indexing: B=0 (Back), F=1 (Front), R=2 (Right), L=3 (Left)
 * 
 * @warning This function contains safety-critical code paths. Modifications
 *          must preserve fail-safe behavior when vehicle is disarmed.
 */
void Fins::output()
{
    /**
     * SAFETY-CRITICAL: Disarming fail-safe protection
     * 
     * @details When vehicle is disarmed, all control outputs are forced to zero
     *          to prevent unexpected fin movement that could cause injury or
     *          damage during ground handling or maintenance operations.
     * 
     * @warning This safety check must remain the first operation in this function.
     *          Any code that bypasses this check creates a safety hazard.
     */
    if (!_armed) {
        // Force all control outputs to zero for safety during disarmed state
        // This ensures fins remain stationary during ground operations
        right_out = 0;  // Lateral movement command = 0
        front_out = 0;  // Longitudinal movement command = 0  
        down_out  = 0;  // Vertical movement command = 0
        yaw_out   = 0;  // Rotational movement command = 0
    }

#if HAL_LOGGING_ENABLED
    /**
     * Log unconstrained control inputs for analysis and tuning
     * 
     * @details Records the raw control demands before constraining to reveal
     *          when higher-level controllers are requesting impossible outputs.
     *          This data is crucial for identifying control system saturation
     *          and tuning issues.
     */
    blimp.Write_FINI(right_out, front_out, down_out, yaw_out);
#endif

    /**
     * SAFETY-CRITICAL: Constrain control inputs to safe operating ranges
     * 
     * @details Limits all control inputs to [-1, +1] range to prevent servo
     *          over-travel and ensure fin deflections remain within mechanical
     *          limits. Constraining occurs after logging to preserve visibility
     *          into control system performance issues.
     * 
     * @warning Values outside [-1, +1] range can cause servo damage or
     *          unpredictable vehicle behavior. These constraints are mandatory.
     */
    right_out = constrain_float(right_out, -1, 1); // Lateral control constraint
    front_out = constrain_float(front_out, -1, 1); // Longitudinal control constraint  
    down_out = constrain_float(down_out, -1, 1);   // Vertical control constraint
    yaw_out = constrain_float(yaw_out, -1, 1);     // Rotational control constraint

    /**
     * Update time reference for sinusoidal wave generation
     * 
     * @details Converts microsecond timestamp to floating-point seconds for
     *          mathematical calculations. High precision timing is essential
     *          for smooth sinusoidal wave generation at the target frequency.
     * 
     * @note Time resolution of 1μs provides adequate precision for frequencies
     *       up to several hundred Hz without significant quantization error.
     */
    _time = AP_HAL::micros() * 1.0e-6; // Convert μs to seconds with double precision

    /**
     * Calculate fin-specific amplitude, offset, and frequency for each fin
     * 
     * @details For each of the 4 fins, compute the oscillation parameters that
     *          will generate the desired forces and moments. This involves mixing
     *          the 4 control axes (right, front, down, yaw) according to each
     *          fin's configuration factors.
     */
    for (int8_t i=0; i<NUM_FINS; i++) {
        
        /**
         * Calculate oscillation amplitude for fin i
         * 
         * @details Amplitude determines the strength of sinusoidal oscillation.
         *          Uses fmaxf(0, value) for right/front to allow directional
         *          control, and fabsf(value) for down/yaw to use absolute magnitude.
         * 
         * Mathematical formula:
         * A[i] = max(0, kr[i]*Ur) + max(0, kf[i]*Uf) + |kd[i]*Ud| + |ky[i]*Uy|
         * 
         * Where:
         * - A[i] = amplitude for fin i
         * - k*[i] = amplitude factor for fin i, axis *
         * - U* = control input for axis *
         */
        _amp[i] =  fmaxf(0,_right_amp_factor[i]*right_out) +  // Right axis contribution
                   fmaxf(0,_front_amp_factor[i]*front_out) +  // Front axis contribution
                   fabsf(_down_amp_factor[i]*down_out) +       // Down axis contribution (absolute)
                   fabsf(_yaw_amp_factor[i]*yaw_out);         // Yaw axis contribution (absolute)

        /**
         * Calculate steady offset for fin i  
         * 
         * @details Offset provides constant deflection for sustained forces.
         *          Unlike amplitude, offset factors can be negative to provide
         *          bidirectional control authority.
         * 
         * Mathematical formula:
         * O[i] = ko_r[i]*Ur + ko_f[i]*Uf + ko_d[i]*Ud + ko_y[i]*Uy
         */
        _off[i] = _right_off_factor[i]*right_out +  // Right axis offset contribution
                  _front_off_factor[i]*front_out +  // Front axis offset contribution
                  _down_off_factor[i]*down_out +    // Down axis offset contribution  
                  _yaw_off_factor[i]*yaw_out;       // Yaw axis offset contribution

        /**
         * Initialize frequency multiplier (may be modified by turbo mode)
         */
        _freq[i] = 1; // Default frequency multiplier

        /**
         * Count number of active control axes for offset averaging
         * 
         * @details When multiple control axes are active simultaneously, their
         *          offset contributions are averaged to prevent excessive steady
         *          deflection that could saturate the fin's range of motion.
         */
        _num_added = 0;
        if (fmaxf(0,_right_amp_factor[i]*right_out) > 0.0f) {
            _num_added++; // Right axis is active
        }
        if (fmaxf(0,_front_amp_factor[i]*front_out) > 0.0f) {
            _num_added++; // Front axis is active
        }
        if (fabsf(_down_amp_factor[i]*down_out) > 0.0f) {
            _num_added++; // Down axis is active
        }
        if (fabsf(_yaw_amp_factor[i]*yaw_out) > 0.0f) {
            _num_added++; // Yaw axis is active
        }

        /**
         * Average offset contributions when multiple axes are active
         * 
         * @details Prevents offset saturation by distributing the total offset
         *          across active control axes. This maintains control authority
         *          while preventing fin deflection limits from being exceeded.
         */
        if (_num_added > 0) {
            _off[i] = _off[i]/_num_added; // Average the offset contributions
        }

        /**
         * SAFETY-CRITICAL: Amplitude limiting to prevent servo over-travel
         * 
         * @details Ensures that the combination of amplitude and offset never
         *          exceeds the servo's mechanical limits. When total deflection
         *          would exceed ±1.0, amplitude is reduced while preserving offset.
         * 
         * @warning This constraint prevents mechanical damage to fin servos and
         *          maintains predictable control behavior near deflection limits.
         */
        if ((_amp[i]+fabsf(_off[i])) > 1) {
            _amp[i] = 1 - fabsf(_off[i]); // Reduce amplitude to fit within limits
        }

        /**
         * Turbo Mode: Enhanced frequency control for high-demand situations
         * 
         * @details When turbo mode is enabled and specific conditions are met,
         *          double the oscillation frequency to provide increased control
         *          authority. Activation criteria:
         *          - Amplitude ≤ 0.6 (moderate oscillation demand)
         *          - |Offset| ≥ 0.4 (high steady deflection demand)
         * 
         * @note Turbo mode provides more aggressive control when steady deflection
         *       is high but oscillation demand is moderate, indicating a need for
         *       enhanced control authority without excessive oscillation.
         * 
         * @warning Double frequency increases servo load and power consumption.
         *          Monitor servo temperatures during extended turbo mode operation.
         */
        if (turbo_mode) {
            // Activate turbo mode when amplitude is low but offset is high
            if (_amp[i] <= 0.6 && fabsf(_off[i]) >= 0.4) {
                _freq[i] = 2; // Double the oscillation frequency
            }
        }

        /**
         * Generate sinusoidal fin position command
         * 
         * @details Calculates instantaneous fin position using cosine function:
         *          
         *          position(t) = A * cos(f * t * 2π) + O
         * 
         *          Where:
         *          - A = amplitude (oscillation strength)
         *          - f = freq_hz * freq_multiplier (effective frequency)  
         *          - t = current time in seconds
         *          - O = offset (steady deflection)
         * 
         * @note Cosine function provides smooth, continuous motion with zero
         *       initial velocity (position derivative = 0 at t=0).
         */
        _pos[i]= _amp[i]*cosf(freq_hz * _freq[i] * _time * 2 * M_PI) + _off[i];
        
        /**
         * Output scaled position command to servo channel
         * 
         * @details Converts normalized position (-1 to +1) to PWM microseconds
         *          using FIN_SCALE_MAX scaling factor. The servo channel mapping
         *          is determined by get_motor_function(i) which returns the
         *          appropriate SRV_Channel enum for fin index i.
         * 
         * @warning Servo output occurs immediately and affects vehicle motion.
         *          Ensure all calculations are complete and validated before
         *          this point to prevent erratic vehicle behavior.
         */
        SRV_Channels::set_output_scaled(SRV_Channels::get_motor_function(i), _pos[i] * FIN_SCALE_MAX);
    }

#if HAL_LOGGING_ENABLED
    /**
     * Log calculated amplitude and offset values for performance analysis
     * 
     * @details Records the computed amplitude and offset arrays to enable
     *          post-flight analysis of fin behavior, tuning validation,
     *          and troubleshooting of control issues.
     */
    blimp.Write_FINO(_amp, _off);
#endif
}

/**
 * @brief Output minimum/neutral fin positions - all fins at rest position
 * 
 * @details Forces all control inputs to zero and calls the main output function
 *          to set fins to their neutral positions. This function is typically
 *          used during initialization, emergency stops, or when transitioning
 *          to a safe state.
 * 
 * @note This function effectively creates a "safe mode" where all fins are
 *       positioned at their mechanical neutral points with no oscillation
 *       or steady deflection.
 * 
 * @warning This function immediately affects vehicle motion by stopping all
 *          fin-based propulsion and control. Use only when safe vehicle state
 *          is required (initialization, emergency, or controlled shutdown).
 * 
 * Usage scenarios:
 * - Vehicle initialization before arming
 * - Emergency stop procedures  
 * - Failsafe activation when control authority must be minimized
 * - Ground testing with fins in known neutral positions
 */
void Fins::output_min()
{
    // Force all control axes to neutral/minimum position
    right_out = 0;  // No lateral movement demand
    front_out = 0;  // No longitudinal movement demand
    down_out  = 0;  // No vertical movement demand
    yaw_out   = 0;  // No rotational movement demand
    
    /**
     * Call main output function to process neutral commands
     * 
     * @details Executes the full output pipeline with zero inputs, which will:
     *          - Generate zero amplitude oscillations (fins stationary)
     *          - Generate zero offset deflections (fins at neutral position)  
     *          - Output neutral PWM commands to all servo channels
     *          - Log the neutral state for analysis
     */
    Fins::output();
}
