#pragma once

/// @file    AC_AttitudeControl_Multi.h
/// @brief   ArduCopter attitude control library for multicopter aircraft
/// 
/// This file contains the multicopter-specific attitude control implementation that
/// extends the base AC_AttitudeControl class. It provides specialized algorithms
/// for stabilizing multirotor aircraft including quadcopters, hexacopters, and
/// octocopters through coordinated motor thrust control.
/// 
/// The attitude control system operates in a cascaded loop structure:
/// - Outer loop: Angle control (roll/pitch/yaw angles to angular rates)
/// - Inner loop: Rate control (angular rates to motor commands)
/// 
/// Key features include:
/// - PID-based angular rate control with configurable gains
/// - Throttle vs attitude control mixing for improved low-throttle stability
/// - Adaptive lean angle limiting to maintain altitude during aggressive maneuvers
/// - Vibration rejection through configurable notch filters
/// - Motor mixing integration for multi-rotor thrust vectoring
/// 
/// Control Loop Execution:
/// - Attitude controller: 400Hz default (configurable)
/// - Rate controller: 400-8000Hz depending on hardware capabilities
/// - Motor output: Matches rate controller frequency for minimal latency

#include "AC_AttitudeControl.h"
#include <AP_Motors/AP_MotorsMulticopter.h>

// Default Rate Controller PID Gains for Multicopter Aircraft
// These values are tuned for typical multirotor characteristics and provide
// a good starting point for most multicopter configurations

/**
 * @defgroup MultiRateGains Multicopter Rate Controller Default Gains
 * @brief Default PID controller gains optimized for multicopter dynamics
 * 
 * These gains are derived from empirical tuning on various multicopter platforms
 * and represent conservative values suitable for initial flight testing. Final
 * tuning should be performed for each specific airframe.
 * 
 * Roll/Pitch Rate Controller Design:
 * - Higher P and I gains due to multirotor's symmetric aerodynamics
 * - D term provides damping for rapid attitude changes
 * - IMAX limits prevent integrator windup during sustained disturbances
 * 
 * Yaw Rate Controller Design:
 * - Lower I gain reduces oscillations common in yaw axis
 * - Zero D term by default (most multicopters don't need yaw derivative)
 * - Lower filter frequency accounts for slower yaw dynamics
 * @{
 */

/// @brief Roll/Pitch rate controller proportional gain
/// Higher values increase responsiveness but may cause oscillations
/// Typical range: 0.08-0.25 depending on frame size and motor response
#ifndef AC_ATC_MULTI_RATE_RP_P
  # define AC_ATC_MULTI_RATE_RP_P           0.135f
#endif

/// @brief Roll/Pitch rate controller integral gain
/// Eliminates steady-state errors and compensates for asymmetries
/// Should typically match P gain for critically damped response
#ifndef AC_ATC_MULTI_RATE_RP_I
  # define AC_ATC_MULTI_RATE_RP_I           0.135f
#endif

/// @brief Roll/Pitch rate controller derivative gain
/// Provides damping and improves stability margins
/// Too high values amplify sensor noise and cause jittery response
#ifndef AC_ATC_MULTI_RATE_RP_D
  # define AC_ATC_MULTI_RATE_RP_D           0.0036f
#endif

/// @brief Roll/Pitch rate controller integrator maximum (0-1 scale)
/// Limits integrator windup during large attitude errors
/// Prevents excessive control authority from accumulated I term
#ifndef AC_ATC_MULTI_RATE_RP_IMAX
 # define AC_ATC_MULTI_RATE_RP_IMAX         0.5f
#endif

/// @brief Roll/Pitch/Yaw rate controller target filter frequency (Hz)
/// Low-pass filters the rate targets to reduce noise and improve tracking
/// 20Hz provides good balance between responsiveness and noise rejection
#ifndef AC_ATC_MULTI_RATE_RPY_FILT_HZ
 # define AC_ATC_MULTI_RATE_RPY_FILT_HZ      20.0f
#endif

/// @brief Yaw rate controller proportional gain
/// Slightly higher than roll/pitch to overcome aerodynamic coupling
/// Conservative value to prevent yaw oscillations common in multirotors
#ifndef AC_ATC_MULTI_RATE_YAW_P
 # define AC_ATC_MULTI_RATE_YAW_P           0.180f
#endif

/// @brief Yaw rate controller integral gain
/// Much lower than P gain to reduce yaw axis oscillations
/// Yaw axis typically has slower dynamics and less disturbance rejection needs
#ifndef AC_ATC_MULTI_RATE_YAW_I
 # define AC_ATC_MULTI_RATE_YAW_I           0.018f
#endif

/// @brief Yaw rate controller derivative gain
/// Typically zero for multicopters as yaw D-term often causes oscillations
/// Can be increased slightly for larger frames with significant yaw inertia
#ifndef AC_ATC_MULTI_RATE_YAW_D
 # define AC_ATC_MULTI_RATE_YAW_D           0.0f
#endif

/// @brief Yaw rate controller integrator maximum (0-1 scale)
/// Same limit as roll/pitch to maintain consistent control authority
#ifndef AC_ATC_MULTI_RATE_YAW_IMAX
 # define AC_ATC_MULTI_RATE_YAW_IMAX        0.5f
#endif

/// @brief Yaw rate controller error filter frequency (Hz)
/// Lower frequency than roll/pitch due to slower yaw dynamics
/// Helps reduce noise coupling from roll/pitch disturbances into yaw
#ifndef AC_ATC_MULTI_RATE_YAW_FILT_HZ
 # define AC_ATC_MULTI_RATE_YAW_FILT_HZ     2.5f
#endif

/// @} // End of MultiRateGains group


/**
 * @class AC_AttitudeControl_Multi
 * @brief Multicopter-specific attitude control implementation
 * 
 * This class extends the base AC_AttitudeControl to provide specialized attitude
 * control algorithms optimized for multirotor aircraft. It implements a cascaded
 * control system with separate angle and rate controllers for each axis.
 * 
 * Control Architecture:
 * - Angle Controllers: Convert angle errors to angular rate targets
 * - Rate Controllers: Convert rate errors to motor thrust commands via motor mixing
 * - Throttle Mixing: Balances attitude control authority vs pilot throttle commands
 * 
 * Key Multicopter-Specific Features:
 * - Symmetric aerodynamics assumptions for roll/pitch control
 * - Coordinated motor thrust for attitude control (no control surfaces)
 * - Altitude-aware lean angle limiting to prevent altitude loss
 * - Vibration rejection through configurable notch filters
 * - Throttle gain boosting during rapid throttle changes
 * 
 * Safety Features:
 * - Pre-arm parameter validation for safe operation
 * - Lean angle limits to maintain vertical thrust component
 * - Integrator windup protection with configurable limits
 * - Rate limiting to prevent excessive angular accelerations
 * 
 * Performance Characteristics:
 * - Control loop rates: 400-8000Hz depending on hardware
 * - Typical attitude accuracy: ±1-2 degrees in stabilized flight
 * - Rate tracking bandwidth: 10-50Hz depending on airframe dynamics
 * 
 * @note This class requires a properly configured AP_MotorsMulticopter instance
 *       for motor mixing and output generation
 */
class AC_AttitudeControl_Multi : public AC_AttitudeControl {
public:
    /**
     * @brief Constructor for multicopter attitude control
     * 
     * Initializes the attitude control system with multicopter-specific parameters
     * and establishes connections to required subsystems.
     * 
     * @param[in] ahrs Reference to AHRS system for attitude estimation
     * @param[in] aparm Reference to vehicle parameters for configuration
     * @param[in] motors Reference to multicopter motor control system
     * 
     * @note The constructor initializes PID controllers with default gains
     *       defined by the AC_ATC_MULTI_* constants. These should be tuned
     *       for each specific airframe during initial setup.
     */
	AC_AttitudeControl_Multi(AP_AHRS_View &ahrs, const AP_MultiCopter &aparm, AP_MotorsMulticopter& motors);

	/**
     * @brief Virtual destructor
     * 
     * Empty destructor to suppress compiler warnings about missing virtual destructor
     * in derived classes.
     */
	virtual ~AC_AttitudeControl_Multi() {}

    /**
     * @name PID Controller Accessors
     * @brief Access to individual axis rate PID controllers for tuning and monitoring
     * 
     * These methods provide access to the underlying PID controllers for each axis,
     * allowing external systems to read/modify gains, monitor performance, and
     * reset integrators when needed.
     * 
     * @note PID parameters are typically adjusted through the parameter system
     *       rather than direct controller access
     * @{
     */

    /// @brief Get reference to roll rate PID controller
    /// @return Non-const reference to roll rate PID for parameter modification
    AC_PID& get_rate_roll_pid() override { return _pid_rate_roll; }
    
    /// @brief Get reference to pitch rate PID controller  
    /// @return Non-const reference to pitch rate PID for parameter modification
    AC_PID& get_rate_pitch_pid() override { return _pid_rate_pitch; }
    
    /// @brief Get reference to yaw rate PID controller
    /// @return Non-const reference to yaw rate PID for parameter modification
    AC_PID& get_rate_yaw_pid() override { return _pid_rate_yaw; }
    
    /// @brief Get const reference to roll rate PID controller
    /// @return Const reference to roll rate PID for monitoring/logging
    const AC_PID& get_rate_roll_pid() const override { return _pid_rate_roll; }
    
    /// @brief Get const reference to pitch rate PID controller
    /// @return Const reference to pitch rate PID for monitoring/logging  
    const AC_PID& get_rate_pitch_pid() const override { return _pid_rate_pitch; }
    
    /// @brief Get const reference to yaw rate PID controller
    /// @return Const reference to yaw rate PID for monitoring/logging
    const AC_PID& get_rate_yaw_pid() const override { return _pid_rate_yaw; }

    /// @} // End of PID Controller Accessors

    /**
     * @brief Update maximum lean angle for altitude hold mode
     * 
     * Calculates and updates the maximum allowable lean angle to maintain altitude
     * during aggressive attitude maneuvers. This function implements a dynamic
     * lean angle limit that considers the available throttle authority.
     * 
     * Algorithm:
     * - Estimates required throttle to maintain altitude at current lean angle
     * - Reduces maximum lean angle if insufficient throttle authority exists
     * - Prevents altitude loss during aggressive attitude commands
     * 
     * @param[in] throttle_in Current throttle setting (0.0-1.0)
     * 
     * @note This function should be called at the attitude controller update rate
     *       (typically 400Hz) to maintain responsive altitude protection
     * 
     * @warning Excessive lean angles can cause altitude loss or loss of control
     *          This function provides a safety mechanism to prevent such scenarios
     */
    void update_althold_lean_angle_max(float throttle_in) override;

    /**
     * @name Throttle Control and Motor Mixing
     * @brief Throttle management functions optimized for multicopter dynamics
     * 
     * These functions manage the relationship between pilot throttle commands and
     * attitude control authority. The throttle mixing system ensures stable
     * attitude control even at low throttle settings where traditional control
     * authority would be limited.
     * @{
     */

    /**
     * @brief Set motor throttle output with optional angle compensation
     * 
     * This function processes the pilot/autopilot throttle command and applies
     * it to the motor system with optional angle-based thrust boosting to
     * maintain vertical thrust component during attitude maneuvers.
     * 
     * @param[in] throttle_in Desired throttle (0.0-1.0 scale)
     * @param[in] apply_angle_boost If true, boost throttle to compensate for vehicle tilt
     * @param[in] filt_cutoff Low-pass filter cutoff frequency for throttle smoothing (Hz)
     * 
     * @note Angle boost increases total throttle to maintain vertical thrust when
     *       the vehicle is tilted, preventing altitude loss during aggressive maneuvers
     */
    void set_throttle_out(float throttle_in, bool apply_angle_boost, float filt_cutoff) override;

    /**
     * @brief Calculate angle-compensated throttle for vertical thrust maintenance
     * 
     * Computes the total throttle required to produce the desired vertical thrust
     * component when the vehicle is tilted. This accounts for the cosine loss
     * of vertical thrust as the vehicle leans.
     * 
     * Formula: throttle_boosted = throttle_in / cos(lean_angle)
     * 
     * @param[in] throttle_in Desired vertical thrust component (0.0-1.0)
     * @return Total throttle required to maintain vertical thrust
     * 
     * @warning At extreme lean angles (>60°), the required throttle may exceed
     *          motor capabilities, potentially causing altitude loss
     */
    float get_throttle_boosted(float throttle_in);

    /**
     * @brief Set minimum throttle vs attitude mixing ratio
     * 
     * Sets the mixing ratio to minimum value, prioritizing pilot throttle commands
     * over attitude control. Used during landing and other phases where altitude
     * control takes precedence over attitude precision.
     * 
     * @note Low mixing values (0.1-0.3) favor throttle commands
     */
    void set_throttle_mix_min() override { _throttle_rpy_mix_desired = _thr_mix_min; }
    
    /**
     * @brief Set manual throttle vs attitude mixing ratio
     * 
     * Sets mixing ratio for manual flight modes where pilot has direct throttle
     * control but still needs attitude stabilization.
     * 
     * @note Medium mixing values (0.1-0.5) balance throttle and attitude control
     */
    void set_throttle_mix_man() override { _throttle_rpy_mix_desired = _thr_mix_man; }
    
    /**
     * @brief Set maximum throttle vs attitude mixing ratio
     * 
     * Sets mixing ratio to prioritize attitude control over throttle commands.
     * Used during autonomous flight where precise attitude control is critical.
     * 
     * @param[in] ratio Scaling factor applied to maximum mix value
     * 
     * @note High mixing values (0.5-1.0) prioritize attitude control
     */
    void set_throttle_mix_max(float ratio) override;
    
    /**
     * @brief Set explicit throttle vs attitude mixing value
     * 
     * Directly sets both desired and current mixing ratios, bypassing the
     * normal slew rate limiting. Used for immediate mixing changes.
     * 
     * @param[in] value Direct mixing ratio (0.0-1.0)
     */
    void set_throttle_mix_value(float value) override { _throttle_rpy_mix_desired = _throttle_rpy_mix = value; }
    
    /**
     * @brief Get current throttle vs attitude mixing ratio
     * 
     * @return Current mixing ratio (0.0-1.0)
     *         0.0 = Full throttle priority, no attitude authority at low throttle
     *         1.0 = Full attitude priority, throttle command ignored at low throttle
     */
    float get_throttle_mix(void) const override { return _throttle_rpy_mix; }

    /**
     * @brief Check if throttle mixing is near minimum value
     * 
     * Determines if the current mixing ratio prioritizes throttle commands over
     * attitude control, indicating reduced attitude control authority.
     * 
     * @return True if mixing is within 25% of minimum value
     * 
     * @note This is used by flight modes to determine available attitude authority
     */
    bool is_throttle_mix_min() const override { return (_throttle_rpy_mix < 1.25f * _thr_mix_min); }

    /// @} // End of Throttle Control and Motor Mixing

    /**
     * @name Rate Controller Core Functions
     * @brief Low-level angular rate control implementation
     * 
     * These functions implement the innermost control loop that converts angular
     * rate targets into motor thrust commands. The rate controller operates at
     * the highest frequency (400-8000Hz) to provide precise attitude control.
     * @{
     */

    /**
     * @brief Execute rate controller with explicit time step
     * 
     * Runs the PID rate controllers for all three axes using the provided gyroscope
     * measurements and time step. This function performs the core attitude control
     * computation and sends motor commands to maintain desired angular rates.
     * 
     * Controller Sequence:
     * 1. Calculate rate errors (target - actual rates)
     * 2. Apply PID control law for each axis
     * 3. Scale outputs for motor mixing limits
     * 4. Send commands to motor mixing system
     * 
     * @param[in] gyro_rads Current angular rates from gyroscope (rad/s)
     * @param[in] dt Time step since last update (seconds)
     * 
     * @note This function should be called at a consistent high rate (400Hz+)
     *       for optimal attitude control performance
     * 
     * @warning Irregular timing or low update rates can cause control instability
     */
    void rate_controller_run_dt(const Vector3f& gyro_rads, float dt) override;
    
    /**
     * @brief Reset rate controller targets and integrators
     * 
     * Resets all rate targets to zero and clears PID integrator states.
     * Used during mode transitions, disarming, or after control disruptions
     * to prevent integrator windup and smooth control transitions.
     * 
     * Reset Actions:
     * - Zero all angular rate targets
     * - Clear PID integrator terms  
     * - Reset derivative filters
     * - Initialize control state for smooth restart
     * 
     * @note Call this function when switching from non-stabilized to stabilized modes
     */
    void rate_controller_target_reset() override;
    
    /**
     * @brief Execute rate controller using default scheduler timing
     * 
     * Convenience function that runs the rate controller using the main scheduler's
     * timing information. Internally calls rate_controller_run_dt() with the
     * appropriate time step.
     * 
     * @note This is the standard entry point for rate controller execution
     *       in the main control loop
     */
    void rate_controller_run() override;

    /// @} // End of Rate Controller Core Functions

    /**
     * @brief Validate attitude control parameters for safe operation
     * 
     * Performs comprehensive parameter validation to ensure safe flight operation.
     * This function checks all attitude control parameters for reasonable ranges
     * and consistency, helping prevent configuration errors that could cause
     * dangerous flight behavior.
     * 
     * Validation Checks:
     * - PID gain ranges (prevent excessive gains that cause oscillations)
     * - Filter frequency limits (ensure stable filtering)
     * - Throttle mixing ranges (prevent loss of attitude authority)  
     * - Lean angle limits (prevent altitude loss or instability)
     * - Rate limits (prevent excessive angular accelerations)
     * 
     * @warning This function should be called during pre-arm checks to validate
     *          the vehicle configuration before flight
     * 
     * @note Failed validation typically prevents arming until parameters are corrected
     */
    void parameter_sanity_check() override;

    /**
     * @brief Configure notch filter sample rates for vibration rejection
     * 
     * Sets the sample rate for notch filters used in the PID controllers to
     * reject specific vibration frequencies. Proper sample rate configuration
     * is essential for effective vibration rejection without introducing
     * unwanted phase lag.
     * 
     * @param[in] sample_rate Controller sample rate in Hz (typically 400-8000Hz)
     * 
     * @note Notch filters are only active when AP_FILTER_ENABLED is defined
     *       and appropriate notch parameters are configured
     * 
     * Vibration Rejection Strategy:
     * - Common vibration sources: Motor/prop imbalance, frame resonances
     * - Typical notch frequencies: 50-300Hz depending on motor configuration
     * - Multiple notch filters can target different vibration modes
     * 
     * @warning Incorrect notch filter configuration can degrade control performance
     *          or introduce unwanted resonances
     */
    void set_notch_sample_rate(float sample_rate) override;

    /// @brief User-configurable parameters definition table
    /// Contains all parameters that can be modified through the ground control station
    static const struct AP_Param::GroupInfo var_info[];

protected:

    /**
     * @name Internal Control Functions
     * @brief Protected helper functions for attitude control implementation
     * @{
     */

    /**
     * @brief Boost angle controller gains during rapid throttle changes
     * 
     * Dynamically increases angle controller gains when rapid throttle changes
     * are detected to improve attitude control responsiveness during aggressive
     * maneuvers. This helps maintain attitude precision during rapid climbs,
     * descents, or throttle inputs.
     * 
     * Algorithm:
     * - Monitors throttle rate of change
     * - Applies temporary gain boost when threshold exceeded  
     * - Gradually returns gains to normal values
     * - Prevents degraded attitude control during throttle transients
     * 
     * @note This function is called automatically during each control cycle
     *       when throttle gain boost is enabled via parameters
     */
    void update_throttle_gain_boost();

    /**
     * @brief Slew throttle-to-attitude mixing ratio toward target value
     * 
     * Gradually adjusts the current throttle/attitude mixing ratio toward the
     * desired value to prevent abrupt changes in control behavior. The slew
     * rate is designed to be fast enough for mode transitions but slow enough
     * to prevent pilot-noticeable control changes.
     * 
     * Slew Characteristics:
     * - Time constant: 1-2 seconds for full range change
     * - Updates at attitude controller rate (400Hz typical)
     * - Prevents step changes that could affect flight stability
     * 
     * @note This function maintains smooth control transitions between flight modes
     *       with different throttle mixing requirements
     */
    void update_throttle_rpy_mix();

    /**
     * @brief Calculate average maximum throttle for attitude/throttle blending
     * 
     * Computes the effective maximum throttle available for attitude control
     * based on the current throttle/attitude mixing ratio. This function
     * implements the core logic for blending pilot throttle commands with
     * attitude control requirements.
     * 
     * Blending Logic:
     * - At low throttle: Blend between pilot command and attitude needs
     * - At high throttle: Pilot command takes precedence
     * - Mixing ratio determines blend characteristics
     * 
     * @param[in] throttle_in Current pilot/autopilot throttle command
     * @return Effective maximum throttle for attitude control system
     * 
     * @note This function is critical for maintaining attitude control authority
     *       at low throttle settings where motor response is limited
     */
    float get_throttle_avg_max(float throttle_in);

    /// @} // End of Internal Control Functions

    /**
     * @name Core System References and Controllers
     * @brief Essential system components for multicopter attitude control
     * @{
     */

    /**
     * @brief Reference to multicopter motor control system
     * 
     * Provides interface to the motor mixing and output system that converts
     * attitude control commands into individual motor thrust commands. This
     * reference enables the attitude controller to:
     * 
     * - Send roll/pitch/yaw moment commands for attitude control
     * - Coordinate with throttle commands for vertical thrust
     * - Access motor mixing matrix for control authority calculations
     * - Monitor motor limits and saturation conditions
     * 
     * Motor Integration:
     * - Attitude commands converted to motor thrust differentials
     * - Throttle command distributed across all motors
     * - Motor mixing accounts for frame geometry and motor placement
     * - Saturation handling prevents control authority loss
     */
    AP_MotorsMulticopter& _motors_multi;

    /**
     * @brief Roll axis angular rate PID controller
     * 
     * Controls roll axis angular rate to achieve desired roll attitude.
     * Configured with multicopter-optimized default gains that provide
     * good stability margins for most airframe configurations.
     * 
     * Default Configuration Rationale:
     * - P gain (0.135): Provides responsive roll control without oscillation
     * - I gain (0.135): Matches P gain for critically damped response
     * - D gain (0.0036): Light damping to reduce overshoot and noise sensitivity
     * - IMAX (0.5): Limits integrator to 50% of full control authority
     * - Filters (20Hz): Balance between noise rejection and responsiveness
     * 
     * @note Roll and pitch controllers use identical gains due to symmetric
     *       multicopter dynamics in these axes
     */
    AC_PID                _pid_rate_roll {
        AC_PID::Defaults{
            .p         = AC_ATC_MULTI_RATE_RP_P,      ///< Proportional gain
            .i         = AC_ATC_MULTI_RATE_RP_I,      ///< Integral gain
            .d         = AC_ATC_MULTI_RATE_RP_D,      ///< Derivative gain
            .ff        = 0.0f,                        ///< Feedforward (unused in rate control)
            .imax      = AC_ATC_MULTI_RATE_RP_IMAX,   ///< Integrator limit (0-1 scale)
            .filt_T_hz = AC_ATC_MULTI_RATE_RPY_FILT_HZ, ///< Target filter frequency
            .filt_E_hz = 0.0f,                        ///< Error filter (disabled)
            .filt_D_hz = AC_ATC_MULTI_RATE_RPY_FILT_HZ, ///< Derivative filter frequency
            .srmax     = 0,                           ///< Slew rate limit (disabled)
            .srtau     = 1.0                          ///< Slew rate time constant
        }
    };

    /**
     * @brief Pitch axis angular rate PID controller
     * 
     * Controls pitch axis angular rate to achieve desired pitch attitude.
     * Uses identical configuration to roll controller due to symmetric
     * multicopter aerodynamics.
     * 
     * Pitch-Specific Considerations:
     * - Identical gains to roll for consistent feel across axes
     * - May require slight detuning on asymmetric frames (X8, etc.)
     * - Center of gravity offsets can affect optimal tuning
     * 
     * @note Any significant pitch/roll gain differences typically indicate
     *       airframe asymmetries or center of gravity issues
     */
    AC_PID                _pid_rate_pitch{
        AC_PID::Defaults{
            .p         = AC_ATC_MULTI_RATE_RP_P,      ///< Proportional gain (matches roll)
            .i         = AC_ATC_MULTI_RATE_RP_I,      ///< Integral gain (matches roll)
            .d         = AC_ATC_MULTI_RATE_RP_D,      ///< Derivative gain (matches roll)
            .ff        = 0.0f,                        ///< Feedforward (unused)
            .imax      = AC_ATC_MULTI_RATE_RP_IMAX,   ///< Integrator limit
            .filt_T_hz = AC_ATC_MULTI_RATE_RPY_FILT_HZ, ///< Target filter frequency
            .filt_E_hz = 0.0f,                        ///< Error filter (disabled)
            .filt_D_hz = AC_ATC_MULTI_RATE_RPY_FILT_HZ, ///< Derivative filter frequency
            .srmax     = 0,                           ///< Slew rate limit (disabled)
            .srtau     = 1.0                          ///< Slew rate time constant
        }
    };

    /**
     * @brief Yaw axis angular rate PID controller
     * 
     * Controls yaw axis angular rate with configuration optimized for
     * multicopter yaw dynamics, which differ significantly from roll/pitch.
     * 
     * Yaw-Specific Configuration:
     * - Higher P gain (0.18 vs 0.135) to overcome aerodynamic coupling
     * - Much lower I gain (0.018 vs 0.135) to prevent yaw oscillations
     * - Zero D gain by default (yaw D-term often causes instability)
     * - Lower error filter (2.5Hz) due to slower yaw dynamics
     * 
     * Yaw Control Challenges:
     * - Weaker control authority compared to roll/pitch
     * - Aerodynamic coupling from roll/pitch maneuvers
     * - Higher moment of inertia on most frames
     * - Susceptible to oscillations from excessive gains
     * 
     * @warning Yaw gains require careful tuning as excessive values
     *          commonly cause yaw oscillations that are difficult to eliminate
     */
    AC_PID                _pid_rate_yaw{
        AC_PID::Defaults{
            .p         = AC_ATC_MULTI_RATE_YAW_P,     ///< Proportional gain (higher than roll/pitch)
            .i         = AC_ATC_MULTI_RATE_YAW_I,     ///< Integral gain (much lower than roll/pitch)
            .d         = AC_ATC_MULTI_RATE_YAW_D,     ///< Derivative gain (typically zero)
            .ff        = 0.0f,                        ///< Feedforward (unused)
            .imax      = AC_ATC_MULTI_RATE_YAW_IMAX,  ///< Integrator limit
            .filt_T_hz = AC_ATC_MULTI_RATE_RPY_FILT_HZ, ///< Target filter frequency
            .filt_E_hz = AC_ATC_MULTI_RATE_YAW_FILT_HZ, ///< Error filter (lower frequency)
            .filt_D_hz = AC_ATC_MULTI_RATE_RPY_FILT_HZ, ///< Derivative filter frequency
            .srmax     = 0,                           ///< Slew rate limit (disabled)
            .srtau     = 1.0                          ///< Slew rate time constant
        }
    };

    /// @} // End of Core System References and Controllers

    /**
     * @name Throttle Mixing Parameters
     * @brief Configurable parameters for throttle vs attitude control prioritization
     * 
     * These parameters control how the attitude control system balances pilot/autopilot
     * throttle commands against attitude control requirements. The mixing system is
     * essential for maintaining attitude control authority at low throttle settings
     * where motor response is limited.
     * 
     * Mixing Ratio Meaning:
     * - 0.0: Full throttle priority - attitude control disabled at low throttle
     * - 0.5: Balanced mixing - compromise between throttle and attitude
     * - 1.0: Full attitude priority - throttle command ignored at low throttle
     * 
     * @warning Incorrect mixing values can cause loss of attitude control during
     *          critical flight phases like landing or aggressive maneuvers
     * @{
     */

    /**
     * @brief Manual flight mode throttle mixing ratio
     * 
     * Controls throttle vs attitude prioritization when pilot has direct manual
     * control of throttle (Stabilize, Alt Hold, Loiter modes). Lower values
     * give pilot more direct throttle control but reduce attitude control
     * authority at low throttle settings.
     * 
     * Typical Values:
     * - 0.1: Maximum pilot throttle authority (default)
     * - 0.3: Balanced control for intermediate pilots  
     * - 0.5: Strong attitude control for precise hovering
     * 
     * @note Higher values improve attitude precision but reduce pilot's ability
     *       to control descent rate and landing force
     */
    AP_Float              _thr_mix_man;

    /**
     * @brief Minimum throttle mixing ratio for landing operations
     * 
     * Sets the lowest allowable mixing ratio, typically used during landing
     * phases where pilot throttle control takes priority over attitude precision.
     * This ensures the pilot can control descent rate and landing force.
     * 
     * Safety Considerations:
     * - Must allow pilot to reduce throttle for landing
     * - Prevents excessive attitude control during touchdown
     * - Maintains sufficient attitude authority to prevent crashes
     * 
     * @warning Values too high can prevent pilot from controlling landing
     *          Values too low can cause attitude control loss during landing
     */
    AP_Float              _thr_mix_min;

    /**
     * @brief Maximum throttle mixing ratio for autonomous flight
     * 
     * Controls mixing during autonomous flight modes where precise attitude
     * control is prioritized over throttle response. Higher values improve
     * waypoint tracking and autonomous mission precision.
     * 
     * Autonomous Flight Benefits:
     * - Improved waypoint tracking accuracy
     * - Better wind disturbance rejection
     * - Consistent attitude control regardless of throttle
     * - Precise position holding in windy conditions
     * 
     * @note Auto modes can use higher mixing ratios since pilot doesn't
     *       directly control throttle in these modes
     */
    AP_Float              _thr_mix_max;

    /// @} // End of Throttle Mixing Parameters

    /**
     * @brief Angle controller gain boost multiplier during throttle transients
     * 
     * Multiplier applied to angle controller gains when rapid throttle changes
     * are detected. This compensates for reduced attitude control authority
     * during throttle transients and improves attitude tracking during
     * aggressive maneuvers.
     * 
     * Boost Algorithm:
     * - Monitors throttle rate of change
     * - Applies boost when rate exceeds threshold
     * - Gradually decays boost back to normal
     * - Prevents attitude errors during rapid climbs/descents
     * 
     * Typical Values:
     * - 1.0: No boost (disabled)
     * - 1.5: Moderate boost for improved response
     * - 2.0: Aggressive boost for racing/aerobatic flight
     * 
     * @warning Excessive boost values can cause oscillations or instability
     *          during throttle transients. Conservative tuning is recommended.
     * 
     * @note This feature is most beneficial for high-performance flight where
     *       rapid throttle changes are common
     */
    AP_Float              _throttle_gain_boost;
};
};
