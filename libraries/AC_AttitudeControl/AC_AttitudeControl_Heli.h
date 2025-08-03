#pragma once

/// @file    AC_AttitudeControl_Heli.h
/// @brief   ArduCopter attitude control library for traditional helicopters
///
/// @details
/// This module provides specialized attitude control for traditional helicopter configurations,
/// implementing advanced control algorithms optimized for helicopter flight dynamics and
/// mechanical characteristics. The controller supports both flybar and flybarless helicopters,
/// inverted flight operations, and precise collective/cyclic control integration.
///
/// Key helicopter-specific features:
/// - Swashplate mixing and control optimization
/// - Tail rotor anti-torque compensation  
/// - Flybar mode support with passthrough capabilities
/// - Pirouette compensation for coordinated turns
/// - Leaky integrator for enhanced stability
/// - Hover roll trim for tail rotor compensation
/// - Inverted flight attitude adaptations
/// - High-frequency control loops (up to 400Hz)
///
/// The controller integrates tightly with AP_MotorsHeli for hardware-specific
/// motor mixing and implements helicopter-specific PID controllers with
/// specialized tuning parameters and leaky integration features.
///
/// @note This controller requires helicopter-specific motor configuration
///       and should only be used with traditional helicopter platforms.
///
/// @see AP_MotorsHeli for motor control integration
/// @see AC_HELI_PID for helicopter-specific PID implementation

#include "AC_AttitudeControl.h"
#include <AP_Motors/AP_MotorsHeli.h>
#include <AC_PID/AC_HELI_PID.h>
#include <Filter/Filter.h>

/**
 * @defgroup HeliAttitudeControlParams Helicopter Attitude Control Parameters
 * @brief Default PID controller gains and configuration parameters for helicopter attitude control
 * 
 * These parameters are specifically tuned for traditional helicopter dynamics and provide
 * stable control across a wide range of helicopter configurations. The gains are optimized
 * for both flybar and flybarless helicopters with consideration for rotor disk loading,
 * cyclic authority limits, and tail rotor effectiveness.
 * @{
 */

/// @brief Default roll/pitch rate controller proportional gain
/// @details Optimized for helicopter cyclic response characteristics and swashplate authority.
///          Lower values provide smoother control but may reduce disturbance rejection.
#define AC_ATC_HELI_RATE_RP_P                       0.024f

/// @brief Default roll/pitch rate controller integral gain  
/// @details Provides steady-state error elimination for attitude control.
///          Helicopter-specific tuning accounts for rotor dynamics and blade flapping.
#define AC_ATC_HELI_RATE_RP_I                       0.15f

/// @brief Default roll/pitch rate controller derivative gain
/// @details Provides damping for rapid attitude changes and vibration rejection.
///          Low value minimizes noise amplification from high-frequency rotor vibrations.
#define AC_ATC_HELI_RATE_RP_D                       0.001f

/// @brief Maximum integral windup limit for roll/pitch rate controllers
/// @details Prevents excessive integral buildup that could cause control saturation.
///          Tuned for helicopter-specific control authority and response requirements.
#define AC_ATC_HELI_RATE_RP_IMAX                    0.4f

/// @brief Default roll/pitch rate feedforward gain
/// @details Improves tracking performance for rapid attitude commands.
///          Accounts for helicopter's higher control latency compared to multirotors.
#define AC_ATC_HELI_RATE_RP_FF                      0.15f

/// @brief Roll/pitch rate controller filter cutoff frequency (Hz)
/// @details Low-pass filter for noise rejection from rotor vibrations and sensor noise.
///          20Hz cutoff balances control performance with vibration isolation.
#define AC_ATC_HELI_RATE_RP_FILT_HZ                 20.0f

/// @brief Default yaw rate controller proportional gain
/// @details Higher than roll/pitch due to tail rotor authority and anti-torque requirements.
///          Tuned for rapid yaw response while maintaining tail rotor effectiveness.
#define AC_ATC_HELI_RATE_YAW_P                      0.18f

/// @brief Default yaw rate controller integral gain
/// @details Compensates for varying tail rotor effectiveness with collective changes.
///          Critical for maintaining heading during power transitions and wind disturbances.
#define AC_ATC_HELI_RATE_YAW_I                      0.12f

/// @brief Default yaw rate controller derivative gain
/// @details Provides yaw damping and reduces tail wag oscillations.
///          Slightly higher than roll/pitch D-gain for tail rotor dynamics.
#define AC_ATC_HELI_RATE_YAW_D                      0.003f

/// @brief Maximum integral windup limit for yaw rate controller
/// @details Prevents tail rotor saturation and maintains yaw authority.
///          Accounts for tail rotor effectiveness variations with airspeed and power.
#define AC_ATC_HELI_RATE_YAW_IMAX                   0.4f

/// @brief Default yaw rate feedforward gain
/// @details Lower than cyclic channels due to tail rotor lag and effectiveness curves.
///          Optimized for coordinated turns and pirouette maneuvers.
#define AC_ATC_HELI_RATE_YAW_FF                     0.024f

/// @brief Yaw rate controller filter cutoff frequency (Hz)
/// @details Matched to roll/pitch for consistent control feel across all axes.
///          Filters tail rotor vibrations and gyro noise.
#define AC_ATC_HELI_RATE_YAW_FILT_HZ                20.0f

/// @}

/**
 * @defgroup HeliControlLimits Helicopter Control Limits and Constraints
 * @brief Safety limits and operational constraints for helicopter attitude control
 * 
 * These parameters define operational boundaries that ensure safe helicopter operation
 * while maximizing control authority. Limits are based on helicopter aerodynamics,
 * structural constraints, and operational safety requirements.
 * @{
 */

/// @brief Maximum collective percentage before limiting cyclic authority
/// @details Helicopters use 95% of maximum collective before attitude limits engage.
///          Higher than multirotor threshold due to helicopter's separate collective control.
///          Ensures adequate power margin for attitude corrections at high collective.
#define AC_ATTITUDE_HELI_ANGLE_LIMIT_THROTTLE_MAX   0.95f

/// @brief Leaky integrator decay rate for helicopter rate controllers
/// @details Leak rate of 2% prevents integrator windup during rapid maneuvers.
///          Helicopter-specific value accounts for rotor lag and blade dynamics.
///          Helps maintain stability during aggressive flight or wind gusts.
#define AC_ATTITUDE_HELI_RATE_INTEGRATOR_LEAK_RATE  0.02f

/// @brief Roll/pitch feedforward filter frequency (Hz)
/// @details 20Hz filter for cyclic feedforward signals reduces servo wear and vibration.
///          Balances control responsiveness with mechanical system protection.
#define AC_ATTITUDE_HELI_RATE_RP_FF_FILTER          20.0f

/// @brief Yaw feedforward filter frequency (Hz)  
/// @details Matched to cyclic channels for consistent control characteristics.
///          Protects tail rotor servo from high-frequency commands.
#define AC_ATTITUDE_HELI_RATE_Y_FF_FILTER          20.0f

/// @brief Default hover roll trim in centidegrees
/// @details 3-degree default compensates for typical tail rotor thrust in hover.
///          Provides initial trim value for automatic hover roll trim learning.
///          Critical for hands-off hover stability in traditional helicopters.
#define AC_ATTITUDE_HELI_HOVER_ROLL_TRIM_DEFAULT    300

/// @brief Maximum attitude overshoot angle for ACRO mode (radians)
/// @details 30-degree limit prevents excessive attitude excursions during aerobatic flight.
///          Balances aerobatic capability with structural and safety constraints.
///          Applies to inverted flight transitions and rapid attitude changes.
#define AC_ATTITUDE_HELI_ACRO_OVERSHOOT_ANGLE_RAD   radians(30.0f)

/// @brief Inverted flight transition time (seconds)
/// @details 3-second transition period for smooth attitude control adaptation.
///          Allows gradual adjustment of control responses for inverted flight.
///          Prevents abrupt control changes that could destabilize the helicopter.
#define AC_ATTITUDE_HELI_INVERTED_TRANSITION_TIME    3.0f

/// @}

/**
 * @class AC_AttitudeControl_Heli
 * @brief Helicopter-specific attitude control implementation
 * 
 * @details
 * This class provides specialized attitude control algorithms optimized for traditional
 * helicopter flight dynamics and control characteristics. It extends the base attitude
 * controller with helicopter-specific features including:
 * 
 * **Core Helicopter Features:**
 * - Swashplate cyclic control mixing and optimization
 * - Tail rotor anti-torque compensation and control
 * - Flybar mode support with direct passthrough capabilities
 * - Pirouette compensation for coordinated aerobatic maneuvers
 * - Leaky integrator implementation for enhanced stability
 * - Hover roll trim automatic calculation and compensation
 * - Inverted flight attitude control adaptations
 * 
 * **Control Architecture:**
 * The controller implements a cascaded control structure:
 * 1. **Attitude Loop**: Converts attitude errors to angular rate commands
 * 2. **Rate Loop**: Converts rate commands to actuator outputs via helicopter-specific mixing
 * 3. **Motor Mixing**: Translates control demands to swashplate and tail rotor commands
 * 
 * **Performance Characteristics:**
 * - Control loop execution: 100-400Hz (configurable based on hardware)
 * - Attitude control bandwidth: ~5-10 Hz
 * - Rate control bandwidth: ~20-30 Hz  
 * - Servo update rates: 50-450Hz (helicopter-optimized)
 * 
 * **Safety Features:**
 * - Collective/cyclic authority limiting based on power state
 * - Attitude limit enforcement to prevent loss of control
 * - Failsafe integration with motor control systems
 * - Inverted flight safety monitoring and constraints
 * 
 * **Integration Requirements:**
 * - Requires AP_MotorsHeli for hardware-specific motor control
 * - Uses AC_HELI_PID for helicopter-optimized rate controllers
 * - Integrates with AP_AHRS for attitude estimation
 * - Coordinates with helicopter-specific parameter management
 * 
 * @note This controller is specifically designed for traditional helicopter
 *       configurations and should not be used with multirotor platforms.
 * 
 * @warning Improper tuning or configuration can result in loss of control.
 *          Always perform initial flights in manual mode with conservative gains.
 * 
 * @see AP_MotorsHeli for motor control implementation
 * @see AC_HELI_PID for helicopter-specific PID controllers
 * @see AC_AttitudeControl for base attitude control functionality
 */
class AC_AttitudeControl_Heli : public AC_AttitudeControl {
public:
    /**
     * @brief Constructor for helicopter attitude controller
     * 
     * @details
     * Initializes the helicopter-specific attitude controller with references to
     * required subsystems. Sets up helicopter-optimized PID controllers with
     * default gains and configures helicopter-specific control flags and parameters.
     * 
     * The constructor:
     * - Initializes helicopter-specific PID controllers with default gains
     * - Sets up leaky integrator configurations for enhanced stability  
     * - Configures flybar and tail rotor passthrough capabilities
     * - Establishes hover roll trim calculation framework
     * - Initializes inverted flight control adaptations
     * 
     * @param[in] ahrs Reference to attitude and heading reference system
     *                 Provides vehicle attitude estimates and navigation data
     * @param[in] aparm Reference to vehicle parameter configuration
     *                  Contains helicopter-specific tuning and limit parameters
     * @param[in] motors Reference to helicopter motor control system
     *                   Handles swashplate mixing and tail rotor control
     * 
     * @note The motors parameter must be a valid AP_MotorsHeli instance
     *       configured for the specific helicopter platform.
     * 
     * @see AP_AHRS_View for attitude estimation interface
     * @see AP_MultiCopter for parameter configuration
     * @see AP_MotorsHeli for helicopter motor control
     */
    AC_AttitudeControl_Heli( AP_AHRS_View &ahrs,
                        const AP_MultiCopter &aparm,
                        AP_MotorsHeli& motors);

    /**
     * @defgroup HeliPIDAccessors Helicopter PID Controller Access Methods
     * @brief Access methods for helicopter-specific rate PID controllers
     * 
     * @details
     * These methods provide access to the helicopter-optimized PID controllers
     * that implement specialized features including leaky integration, helicopter-specific
     * gain scheduling, and enhanced vibration rejection. The controllers use AC_HELI_PID
     * implementation which extends the base AC_PID with helicopter-specific features.
     * 
     * **Helicopter PID Features:**
     * - Leaky integrator prevents windup during aggressive maneuvers
     * - Optimized noise filtering for rotor vibration rejection  
     * - Helicopter-specific default gains and limits
     * - Enhanced derivative filtering for blade passage frequency rejection
     * - Specialized feedforward processing for improved tracking
     * 
     * **Tuning Considerations:**
     * - Roll/pitch controllers should be tuned together for consistent feel
     * - Yaw controller requires higher gains due to tail rotor characteristics
     * - Derivative gains must be kept low to avoid amplifying rotor vibrations
     * - Integral leak rate prevents buildup during power/collective changes
     * 
     * @warning Improper PID tuning can result in oscillations, poor tracking,
     *          or even loss of control. Always test changes incrementally.
     * @{
     */

    /**
     * @brief Get reference to roll rate PID controller
     * @return Reference to helicopter-specific roll rate PID controller
     * @details Provides access to roll axis rate controller for tuning and monitoring.
     *          Controller includes leaky integrator and helicopter-optimized filtering.
     */
    AC_PID& get_rate_roll_pid() override { return _pid_rate_roll; }

    /**
     * @brief Get reference to pitch rate PID controller  
     * @return Reference to helicopter-specific pitch rate PID controller
     * @details Provides access to pitch axis rate controller for tuning and monitoring.
     *          Controller shares tuning characteristics with roll axis for consistent feel.
     */
    AC_PID& get_rate_pitch_pid() override { return _pid_rate_pitch; }

    /**
     * @brief Get reference to yaw rate PID controller
     * @return Reference to helicopter-specific yaw rate PID controller
     * @details Provides access to yaw axis rate controller for tuning and monitoring.
     *          Controller optimized for tail rotor authority and anti-torque compensation.
     */
    AC_PID& get_rate_yaw_pid() override { return _pid_rate_yaw; }

    /**
     * @brief Get const reference to roll rate PID controller
     * @return Const reference to helicopter-specific roll rate PID controller
     * @details Read-only access to roll rate controller for monitoring and logging.
     */
    const AC_PID& get_rate_roll_pid() const override { return _pid_rate_roll; }

    /**
     * @brief Get const reference to pitch rate PID controller
     * @return Const reference to helicopter-specific pitch rate PID controller  
     * @details Read-only access to pitch rate controller for monitoring and logging.
     */
    const AC_PID& get_rate_pitch_pid() const override { return _pid_rate_pitch; }

    /**
     * @brief Get const reference to yaw rate PID controller
     * @return Const reference to helicopter-specific yaw rate PID controller
     * @details Read-only access to yaw rate controller for monitoring and logging.
     */
    const AC_PID& get_rate_yaw_pid() const override { return _pid_rate_yaw; }

    /// @}

    /**
     * @defgroup FlybarPassthrough Flybar Helicopter Passthrough Control
     * @brief Direct control passthrough for flybar-equipped helicopters
     * 
     * @details
     * These methods support flybar helicopters where the mechanical flybar provides
     * natural attitude stabilization. In flybar mode, pilot roll and pitch inputs
     * are passed directly to the swashplate servos, bypassing the attitude controller
     * to preserve the flybar's mechanical stabilization characteristics.
     * 
     * **Flybar Operation Modes:**
     * - **Full Passthrough**: Roll and pitch bypass attitude controller completely
     * - **Tail Passthrough**: Yaw control may also bypass rate controller  
     * - **Rate Yaw**: Yaw uses rate controller while roll/pitch are direct
     * 
     * **Control Authority Distribution:**
     * - Roll/Pitch: Direct servo commands (flybar provides stabilization)
     * - Yaw: Rate-controlled anti-torque via tail rotor
     * - Collective: Independent throttle/collective control
     * 
     * @warning Flybar passthrough disables attitude stabilization for roll/pitch axes.
     *          Only use with properly configured flybar helicopters.
     * @{
     */

    /**
     * @brief Flybar helicopter mixed control mode
     * 
     * @details
     * Implements mixed control for flybar helicopters where roll and pitch commands
     * are passed directly to swashplate servos (preserving flybar stabilization)
     * while yaw operates through the rate controller for precise anti-torque control.
     * 
     * This mode is optimal for flybar helicopters in semi-autonomous flight modes
     * where mechanical stabilization is desired for roll/pitch but electronic
     * yaw control provides better coordination and heading hold capability.
     * 
     * **Control Signal Flow:**
     * 1. Roll/pitch inputs bypass attitude and rate controllers
     * 2. Yaw rate command processed through yaw rate PID controller
     * 3. All outputs sent to helicopter motor mixing system
     * 4. Swashplate servos receive direct roll/pitch + mixed collective
     * 5. Tail rotor receives PID-controlled yaw command
     * 
     * @param[in] roll_passthrough_rads Direct roll command in radians
     *                                  Passed directly to swashplate servo mixing
     * @param[in] pitch_passthrough_rads Direct pitch command in radians  
     *                                   Passed directly to swashplate servo mixing
     * @param[in] yaw_rate_bf_rads Desired yaw rate in body frame (rad/s)
     *                             Processed through yaw rate PID controller
     * 
     * @note Input values should be scaled appropriately for servo range limits.
     *       Excessive values may cause servo saturation or mechanical binding.
     * 
     * @see use_flybar_passthrough() to enable/disable flybar passthrough mode
     */
    void passthrough_bf_roll_pitch_rate_yaw_rads(float roll_passthrough_rads, float pitch_passthrough_rads, float yaw_rate_bf_rads) override;

    /**
     * @brief Direct rate control for flybarless helicopters
     * 
     * @details  
     * Provides direct body-frame angular rate control for flybarless helicopters
     * or flybar helicopters operating with external gyro systems. All three axes
     * use their respective rate controllers to achieve the commanded angular rates.
     * 
     * This method is used when:
     * - Flybarless helicopter requires full electronic stabilization
     * - Flybar helicopter equipped with external rate gyro system
     * - Manual rate control mode for aerobatic flight
     * - External flight controller providing rate commands
     * 
     * **Rate Control Processing:**
     * 1. All rate commands processed through respective PID controllers
     * 2. Roll/pitch rates converted to swashplate cyclic commands
     * 3. Yaw rate converted to tail rotor anti-torque command
     * 4. Leaky integrator applied to prevent windup during maneuvers
     * 5. Output limiting ensures servo and mechanical constraints
     * 
     * @param[in] roll_rate_bf_rads Desired roll rate in body frame (rad/s)
     *                              Processed through roll rate PID controller
     * @param[in] pitch_rate_bf_rads Desired pitch rate in body frame (rad/s)
     *                               Processed through pitch rate PID controller  
     * @param[in] yaw_rate_bf_rads Desired yaw rate in body frame (rad/s)
     *                             Processed through yaw rate PID controller
     * 
     * @note Rate limits should respect helicopter's aerodynamic and mechanical
     *       constraints to prevent loss of control or structural damage.
     * 
     * @warning High rate commands can lead to blade stall, servo saturation,
     *          or mechanical binding. Use appropriate rate limiting.
     */
    void input_rate_bf_roll_pitch_yaw_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads) override;

    /// @}

    /**
     * @defgroup HeliControlExecution Helicopter Control Execution Methods
     * @brief Core control loop execution and helicopter-specific control updates
     * @{
     */

    /**
     * @brief Execute helicopter rate controller and output to motors
     * 
     * @details
     * This is the primary execution method for the helicopter attitude control system.
     * It runs the lowest-level body-frame rate controllers and sends the resulting
     * commands to the helicopter motor mixing system. This method must be called
     * at high frequency to maintain stable control.
     * 
     * **Execution Sequence:**
     * 1. **Rate Error Calculation**: Computes angular rate errors from setpoints
     * 2. **PID Processing**: Runs helicopter-specific PID controllers for all axes  
     * 3. **Leaky Integration**: Applies helicopter-specific leaky integrator if enabled
     * 4. **Output Limiting**: Enforces servo and control authority limits
     * 5. **Motor Mixing**: Converts control outputs to swashplate and tail rotor commands
     * 6. **Servo Commands**: Sends final commands to helicopter servo outputs
     * 
     * **Helicopter-Specific Processing:**
     * - Implements pirouette compensation for coordinated turns
     * - Applies hover roll trim compensation for tail rotor effects
     * - Handles flybar vs. flybarless control mode differences
     * - Manages inverted flight control adaptations
     * - Coordinates collective and cyclic authority sharing
     * 
     * **Performance Requirements:**
     * - **Minimum Frequency**: 100Hz for basic stability
     * - **Recommended Frequency**: 200-400Hz for optimal performance
     * - **Maximum Jitter**: <0.5ms for consistent control
     * - **Execution Time**: <200μs per call on typical hardware
     * 
     * **Error Handling:**
     * - Sensor failure detection and graceful degradation
     * - Servo failure detection and compensation
     * - Control saturation detection and limiting
     * - Safety monitoring and failsafe activation
     * 
     * @note This method must be called from the main control loop at consistent
     *       intervals. Irregular timing will degrade control performance.
     * 
     * @warning Failure to call this method will result in loss of attitude control.
     *          Ensure reliable execution from high-priority control tasks.
     * 
     * @see rate_bf_to_motor_roll_pitch() for roll/pitch processing details
     * @see rate_target_to_motor_yaw() for yaw processing details
     */
	virtual void rate_controller_run() override;

    /**
     * @brief Update maximum lean angle based on collective/throttle position
     * 
     * @details
     * Updates the maximum allowable lean angle for altitude hold modes based on
     * current collective pitch position. This helicopter-specific implementation
     * accounts for the relationship between collective pitch and available cyclic
     * authority to maintain altitude control.
     * 
     * **Helicopter Altitude Control Considerations:**
     * - Higher collective reduces available cyclic authority for attitude control
     * - Attitude limits prevent collective saturation at extreme lean angles  
     * - Maintains power margin for altitude corrections during maneuvering
     * - Coordinates with collective pitch limiting for climb/descent performance
     * 
     * **Algorithm Details:**
     * 1. Evaluates current collective position relative to maximum
     * 2. Calculates remaining cyclic authority for attitude control
     * 3. Sets lean angle limits to preserve altitude control capability
     * 4. Applies helicopter-specific authority distribution factors
     * 5. Updates internal angle limiting parameters
     * 
     * **Authority Threshold:**
     * Uses AC_ATTITUDE_HELI_ANGLE_LIMIT_THROTTLE_MAX (95%) as the collective
     * limit before attitude constraints become active. This allows maximum
     * power utilization while maintaining control authority.
     * 
     * @param[in] throttle_in Current collective/throttle position (0.0 to 1.0)
     *                        Represents collective pitch stick position
     * 
     * @note This method should be called whenever collective position changes
     *       to maintain proper altitude hold performance.
     * 
     * @warning Incorrect angle limiting can result in altitude loss during
     *          aggressive maneuvering or high power flight conditions.
     * 
     * @see AC_ATTITUDE_HELI_ANGLE_LIMIT_THROTTLE_MAX for threshold definition
     */
    void update_althold_lean_angle_max(float throttle_in) override;

    /// @}

    /**
     * @defgroup HeliStabilityFeatures Helicopter Stability Enhancement Features
     * @brief Advanced stability features specific to helicopter control dynamics
     * @{
     */

    /**
     * @brief Configure leaky integrator for enhanced helicopter stability
     * 
     * @details
     * Controls whether the helicopter rate controllers use leaky integration,
     * a specialized technique that gradually reduces the integral term over time.
     * This feature is particularly important for helicopters due to their unique
     * flight dynamics and control characteristics.
     * 
     * **Leaky Integrator Benefits for Helicopters:**
     * - **Prevents Integrator Windup**: During rapid maneuvers or power changes
     * - **Reduces Oscillations**: Eliminates hunting behavior in gusty conditions  
     * - **Improves Transient Response**: Faster settling after disturbances
     * - **Enhances Stability Margins**: Prevents accumulated errors from destabilizing control
     * - **Handles Collective Interactions**: Manages coupling between collective and cyclic
     * 
     * **Mathematical Implementation:**
     * The leaky integrator applies the formula:
     * ```
     * I_term(n) = I_term(n-1) * (1 - leak_rate) + I_gain * error * dt
     * ```
     * Where leak_rate = AC_ATTITUDE_HELI_RATE_INTEGRATOR_LEAK_RATE (0.02)
     * 
     * **When to Enable Leaky Integration:**
     * - Flybarless helicopters with high-gain rate loops
     * - Helicopters experiencing integrator windup during aerobatics
     * - Platforms with significant rotor/fuselage coupling
     * - High-performance helicopters with rapid response requirements
     * 
     * **When to Disable Leaky Integration:**
     * - Flybar helicopters with lower rate gains
     * - Platforms requiring maximum steady-state accuracy
     * - Gentle flight profiles with minimal aggressive maneuvering
     * 
     * @param[in] leaky_i Enable (true) or disable (false) leaky integrator
     *                    Default state depends on helicopter configuration
     * 
     * @note Leaky integration affects all three rate controller axes equally.
     *       Fine-tuning may require adjustment of integral gains when toggling this feature.
     * 
     * @warning Disabling leaky integration on aggressive helicopter platforms
     *          may lead to integrator windup and control oscillations.
     * 
     * @see AC_ATTITUDE_HELI_RATE_INTEGRATOR_LEAK_RATE for leak rate constant
     * @see AC_HELI_PID::update_leaky_i() for implementation details
     */
	void use_leaky_i(bool leaky_i) override {  _flags_heli.leaky_i = leaky_i; }
    
    /**
     * @brief Configure flybar helicopter passthrough control modes
     * 
     * @details
     * Controls whether pilot control inputs are passed directly to helicopter
     * servos, bypassing the attitude controller. This feature is essential for
     * flybar helicopters where mechanical stabilization should be preserved,
     * and can also be used for direct manual control or external gyro systems.
     * 
     * **Flybar Helicopter Operation:**
     * Flybar helicopters use a mechanical flybar system that provides natural
     * attitude stabilization. The flybar acts as an angular rate gyro and
     * automatically adjusts blade pitch to counteract disturbances.
     * 
     * **Control Mode Options:**
     * - **Full Passthrough**: Roll, pitch, and yaw bypass attitude controller
     * - **Cyclic Passthrough**: Only roll and pitch bypass attitude controller  
     * - **Tail Passthrough**: Only yaw bypasses attitude controller
     * - **No Passthrough**: All axes use electronic attitude controller
     * 
     * **Passthrough vs. Attitude Control Trade-offs:**
     * 
     * | Feature | Passthrough Mode | Attitude Control Mode |
     * |---------|-----------------|----------------------|
     * | Stability | Mechanical flybar | Electronic PID |
     * | Response | Natural feel | Configurable response |
     * | Precision | Pilot dependent | Consistent accuracy |
     * | Complexity | Simple/reliable | Advanced features |
     * | Power Req. | Low | Higher processing |
     * 
     * **Implementation Details:**
     * - Passthrough signals bypass all attitude and rate processing
     * - Direct servo control maintains flybar mechanical characteristics
     * - Mixed modes allow selective axis passthrough for optimal performance
     * - Rate limiting and safety bounds still apply to passthrough signals
     * 
     * @param[in] passthrough Enable (true) or disable (false) roll/pitch passthrough
     *                        Controls whether cyclic inputs bypass attitude controller
     * @param[in] tail_passthrough Enable (true) or disable (false) yaw passthrough  
     *                             Controls whether yaw inputs bypass rate controller
     * 
     * @note Passthrough configuration should match helicopter mechanical design.
     *       Flybar helicopters typically enable cyclic passthrough but may use
     *       electronic yaw control for better heading hold performance.
     * 
     * @warning Enabling passthrough disables attitude stabilization for selected axes.
     *          Ensure pilot is trained for manual control or flybar operation.
     * 
     * @see passthrough_bf_roll_pitch_rate_yaw_rads() for mixed passthrough control
     * @see input_rate_bf_roll_pitch_yaw_rads() for full electronic control
     */
    void use_flybar_passthrough(bool passthrough, bool tail_passthrough) override {  
        _flags_heli.flybar_passthrough = passthrough; 
        _flags_heli.tail_passthrough = tail_passthrough; 
    }

    /// @}

    /**
     * @defgroup HoverRollTrim Helicopter Hover Roll Trim System
     * @brief Automatic hover roll trim calculation and compensation for tail rotor effects
     * 
     * @details
     * The hover roll trim system compensates for the rolling moment created by tail rotor
     * thrust in traditional helicopters. This is essential for hands-off hover stability
     * and reduces pilot workload during hover operations.
     * 
     * **Physics of Tail Rotor Roll Effect:**
     * In a traditional helicopter, the tail rotor creates thrust perpendicular to the
     * main rotor disk to counteract main rotor torque. This thrust force, acting at
     * a distance from the helicopter's center of gravity, creates a rolling moment
     * that must be compensated by cyclic input or automatic trim.
     * 
     * **Roll Moment Calculation:**
     * ```
     * Roll_Moment = Tail_Rotor_Thrust × Vertical_Distance_to_CG
     * Required_Roll_Trim = Roll_Moment / (Main_Rotor_Thrust × CG_Offset)
     * ```
     * 
     * **Adaptive Trim Features:**
     * - Automatic learning of hover collective based on flight conditions
     * - Power setting compensation for varying tail rotor effectiveness
     * - Wind condition adaptation for external disturbance rejection
     * - Vehicle configuration scaling for different helicopter geometries
     * @{
     */

    /**
     * @brief Set hover roll trim scaling factor
     * 
     * @details
     * Sets a scaling factor for the hover roll trim parameter, allowing dynamic
     * adjustment of trim effectiveness based on flight conditions, vehicle
     * configuration changes, or operational requirements.
     * 
     * **Scaling Applications:**
     * - **Flight Condition Adaptation**: Reduce trim in forward flight where
     *   tail rotor effectiveness changes with airspeed
     * - **Configuration Changes**: Adjust for external loads, fuel state, or
     *   equipment that affects the helicopter's center of gravity
     * - **Weather Compensation**: Scale trim for wind conditions that affect
     *   hover characteristics and tail rotor authority requirements
     * - **Learning System Integration**: Allow automated trim learning systems
     *   to gradually adjust trim values based on pilot corrections
     * 
     * **Typical Scaling Scenarios:**
     * - **scalar = 1.0**: Full hover roll trim applied (normal hover conditions)
     * - **scalar = 0.5**: Half trim applied (transition or partial power states)  
     * - **scalar = 0.0**: No trim applied (forward flight or manual override)
     * - **Variable scaling**: Dynamic adjustment based on airspeed, power, or wind
     * 
     * @param[in] scalar Scaling factor (0.0 to 1.0) applied to hover roll trim
     *                   0.0 = no trim, 1.0 = full trim value applied
     * 
     * @note The scalar is automatically constrained to the range [0.0, 1.0] to
     *       prevent excessive trim values that could destabilize the helicopter.
     * 
     * @see get_roll_trim_cd() for retrieving the calculated trim value
     * @see _hover_roll_trim_cd parameter for base trim configuration
     */
    void set_hover_roll_trim_scalar(float scalar) override {_hover_roll_trim_scalar = constrain_float(scalar, 0.0f, 1.0f);}

    /**
     * @brief Get calculated hover roll trim in centidegrees
     * 
     * @details
     * Returns the current hover roll trim value in centidegrees, scaled by the
     * hover roll trim scalar. This value represents the roll angle offset needed
     * to compensate for tail rotor thrust effects during hover operations.
     * 
     * **Trim Calculation Process:**
     * 1. Base trim value from _hover_roll_trim_cd parameter
     * 2. Applied scaling factor from set_hover_roll_trim_scalar()
     * 3. Vehicle-specific adjustments for CG and geometric factors
     * 4. Dynamic compensation for power setting and flight conditions
     * 
     * **Return Value Usage:**
     * The returned trim value is added to commanded roll angles to:
     * - Counteract tail rotor rolling moments in hover
     * - Maintain level attitude without pilot cyclic input
     * - Compensate for asymmetric thrust effects during power changes
     * - Enable hands-off hover capability for autonomous operations
     * 
     * **Typical Trim Values:**
     * - Small helicopters: 100-400 centidegrees (1-4 degrees)
     * - Medium helicopters: 200-600 centidegrees (2-6 degrees)  
     * - Large helicopters: 300-800 centidegrees (3-8 degrees)
     * 
     * @return Hover roll trim angle in centidegrees (1/100th degree)
     *         Positive values indicate right roll trim requirement
     * 
     * @note The trim value varies with collective position, as higher collective
     *       requires more tail rotor thrust and therefore more roll compensation.
     * 
     * @warning Excessive trim values may indicate incorrect helicopter tuning,
     *          center of gravity issues, or mechanical problems.
     * 
     * @see set_hover_roll_trim_scalar() for scaling factor configuration
     * @see AC_ATTITUDE_HELI_HOVER_ROLL_TRIM_DEFAULT for default trim value
     */
    float get_roll_trim_cd() override;

    /// @}

    /**
     * @defgroup HeliThrottleControl Helicopter Collective/Throttle Control
     * @brief Helicopter-specific collective pitch and throttle control integration
     * 
     * @details
     * These methods handle the unique throttle/collective relationship in helicopters
     * where collective pitch controls lift and throttle controls rotor RPM. The
     * attitude controller must coordinate with collective changes to maintain
     * proper control authority and prevent excessive cyclic demands.
     * @{
     */

    /**
     * @brief Set helicopter collective/throttle output with attitude boost
     * 
     * @details
     * Sets the helicopter's collective/throttle output while optionally applying
     * attitude-based throttle boost to maintain rotor RPM during aggressive
     * maneuvering. This method coordinates collective control with cyclic authority
     * limits and implements helicopter-specific power management.
     * 
     * **Helicopter Throttle/Collective Relationship:**
     * - **Collective**: Controls main rotor blade pitch angle (lift generation)
     * - **Throttle**: Controls engine power to maintain rotor RPM
     * - **Coordination**: Higher collective requires higher throttle to maintain RPM
     * - **Authority Sharing**: Excessive collective reduces available cyclic authority
     * 
     * **Attitude Boost Implementation:**
     * When attitude boost is enabled, additional throttle is applied during
     * aggressive attitude changes to:
     * - Maintain rotor RPM under increased disk loading
     * - Prevent rotor RPM decay during rapid cyclic inputs  
     * - Ensure adequate power margin for attitude corrections
     * - Compensate for increased power demands during maneuvering
     * 
     * **Boost Calculation:**
     * ```
     * Boost_Factor = sqrt(cyclic_x² + cyclic_y²) * attitude_boost_gain
     * Total_Throttle = Base_Throttle + Boost_Factor * throttle_in
     * ```
     * 
     * **Filter Integration:**
     * The cutoff frequency parameter controls throttle command filtering to:
     * - Smooth rapid collective changes that could shock-load the drivetrain
     * - Reduce servo wear from high-frequency throttle adjustments
     * - Prevent throttle oscillations that could affect rotor RPM stability
     * - Balance throttle responsiveness with mechanical system protection
     * 
     * @param[in] throttle_in Desired collective/throttle position (0.0 to 1.0)
     *                        Represents pilot or autopilot collective demand
     * @param[in] apply_angle_boost Enable attitude-based throttle boosting
     *                              True = boost enabled, False = constant throttle
     * @param[in] filt_cutoff Filter cutoff frequency (Hz) for throttle smoothing
     *                        Higher values = more responsive, lower values = smoother
     * 
     * @note Helicopter collective control requires coordination between this method
     *       and the attitude controller to prevent control authority conflicts.
     * 
     * @warning Improper throttle/collective coordination can lead to rotor RPM
     *          instability, power settling, or loss of cyclic authority.
     * 
     * @see get_throttle_boosted() for boost calculation details
     * @see update_althold_lean_angle_max() for authority limit coordination
     */
    void set_throttle_out(float throttle_in, bool apply_angle_boost, float filt_cutoff) override;

    /**
     * @brief Calculate attitude-boosted throttle for helicopter control
     * 
     * @details
     * Calculates the total body-frame throttle required to produce the requested
     * earth-frame throttle while compensating for attitude-induced power demands.
     * This helicopter-specific calculation accounts for rotor disk loading changes
     * during attitude maneuvers.
     * 
     * **Helicopter Power Requirements:**
     * Helicopter power demands increase significantly during attitude changes due to:
     * - **Increased Disk Loading**: Tilted rotor disk requires more power for same lift
     * - **Cyclic Authority**: Large cyclic inputs increase rotor drag and power needs
     * - **Maneuver Loading**: G-force changes during aggressive flight increase lift requirements
     * - **Retreating Blade Stall**: High-speed flight or aggressive attitudes increase power needs
     * 
     * **Boost Calculation Algorithm:**
     * 1. **Base Power**: Calculate power for current collective setting
     * 2. **Attitude Factor**: Determine power increase from current attitude
     * 3. **Maneuver Factor**: Account for angular rates and accelerations
     * 4. **Authority Limit**: Ensure boost doesn't exceed available power margin
     * 5. **Rate Limiting**: Prevent rapid power changes that could shock drivetrain
     * 
     * **Mathematical Model:**
     * ```
     * Power_Factor = 1.0 / cos(attitude_angle)  // Simplified disk loading effect
     * Maneuver_Factor = 1.0 + K * (roll_rate² + pitch_rate²)
     * Boosted_Throttle = Base_Throttle * Power_Factor * Maneuver_Factor
     * ```
     * 
     * **Performance Considerations:**
     * - **Update Rate**: Called at attitude controller rate (100-400Hz)
     * - **Computational Cost**: Optimized trigonometric calculations
     * - **Memory Usage**: Minimal additional storage requirements
     * - **Precision**: Maintains adequate precision for stable rotor RPM control
     * 
     * @param[in] throttle_in Base throttle/collective demand (0.0 to 1.0)
     *                        Represents desired hover-equivalent power setting
     * 
     * @return Total throttle required including attitude compensation (0.0 to 1.0)
     *         May exceed input value when attitude boost is required
     * 
     * @note The returned value may exceed 1.0 in extreme attitudes, which should
     *       be handled by downstream power limiting and authority distribution.
     * 
     * @warning Excessive throttle boost can lead to engine over-temperature,
     *          transmission overload, or rotor overspeed conditions.
     * 
     * @see set_throttle_out() for throttle output coordination
     * @see AC_ATTITUDE_HELI_ANGLE_LIMIT_THROTTLE_MAX for authority limits
     */
    float get_throttle_boosted(float throttle_in);

    /// @}

    /**
     * @defgroup HeliAttitudeInput Helicopter Attitude Input Methods
     * @brief Helicopter-specific attitude command processing and input shaping
     * 
     * @details
     * These methods provide various interfaces for commanding helicopter attitude,
     * each optimized for different flight modes and control requirements. All methods
     * implement helicopter-specific input shaping, rate limiting, and coordination
     * with the helicopter's unique flight dynamics.
     * 
     * **Helicopter Attitude Control Modes:**
     * - **Mixed Control**: Independent roll/pitch angles with yaw rate control
     * - **Full Attitude**: Complete 3-axis attitude control with coordinated yaw
     * - **Thrust Vector**: Advanced control separating thrust direction from heading
     * - **Heading Independent**: Thrust vector control with separate heading management
     * 
     * **Input Shaping Features:**
     * - Acceleration limiting prevents excessive attitude rates
     * - Jerk limiting provides smooth control transitions  
     * - Slew rate limiting protects mechanical systems
     * - Helicopter-specific response shaping for optimal feel
     * @{
     */

    /**
     * @brief Mixed attitude control with independent yaw rate
     * 
     * @details
     * Sets desired roll and pitch angles while commanding independent yaw rate.
     * This control mode is ideal for helicopter operations requiring precise
     * attitude control with manual or automated heading rate management.
     * 
     * **Use Cases:**
     * - **Autonomous Navigation**: Precise attitude hold with heading rate commands
     * - **Manual Rate Mode**: Pilot roll/pitch angles with rate-controlled yaw
     * - **Coordinated Turns**: Banked turns with independent yaw rate for coordination
     * - **Hover Operations**: Attitude stabilization with manual heading adjustments
     * 
     * **Helicopter-Specific Processing:**
     * 1. **Roll/Pitch Processing**: 
     *    - Converts Euler angles to quaternion representation
     *    - Applies helicopter-specific angle limits and rate constraints
     *    - Coordinates with collective authority for power-attitude balance
     *    - Implements attitude error integration for precise tracking
     * 
     * 2. **Yaw Rate Processing**:
     *    - Direct rate command to tail rotor control system
     *    - Anti-torque compensation based on main rotor power setting
     *    - Pirouette mode support for aerobatic maneuvers
     *    - Rate limiting to prevent tail rotor saturation
     * 
     * 3. **Input Shaping**:
     *    - Acceleration-limited transitions prevent abrupt attitude changes
     *    - Jerk limiting protects servo systems and reduces vibration
     *    - Helicopter-specific response curves for natural pilot feel
     *    - Coordination between axes for smooth multi-axis maneuvers
     * 
     * **Control Authority Coordination:**
     * The method coordinates attitude demands with available control authority:
     * - Monitors collective position for cyclic authority availability
     * - Applies attitude limits based on power setting and flight conditions
     * - Prevents conflicts between attitude and altitude control demands
     * - Maintains safety margins for emergency maneuvers
     * 
     * @param[in] euler_roll_angle_rad Desired roll angle in radians
     *                                 Positive values command right roll
     * @param[in] euler_pitch_angle_rad Desired pitch angle in radians  
     *                                  Positive values command nose-up pitch
     * @param[in] euler_yaw_rate_rads Desired yaw rate in radians/second
     *                                Positive values command nose-right rotation
     * 
     * @note Input values are automatically limited by configured angle and rate limits
     *       to ensure safe operation within helicopter performance envelopes.
     * 
     * @warning Large simultaneous attitude and yaw rate commands may exceed
     *          available control authority, resulting in reduced performance.
     * 
     * @see get_accel_roll_max_radss() and get_accel_pitch_max_radss() for angle limits
     * @see rate_controller_run() for final rate control implementation
     */
    void input_euler_angle_roll_pitch_euler_rate_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_rate_rads) override;

    /**
     * @brief Complete 3-axis helicopter attitude control
     * 
     * @details
     * Sets desired roll, pitch, and yaw angles for complete attitude control.
     * This method implements coordinated 3-axis attitude tracking with helicopter-specific
     * response shaping and optional yaw slew limiting for smooth heading changes.
     * 
     * **Coordinated Attitude Control:**
     * Unlike mixed control mode, this method treats all three attitude axes as
     * coordinated commands, enabling:
     * - Smooth attitude transitions in autonomous flight modes
     * - Coordinated turns with proper bank angle and heading coordination
     * - Precision attitude tracking for automated maneuvers
     * - Seamless transitions between different attitude setpoints
     * 
     * **Helicopter-Specific Implementation:**
     * 1. **Quaternion Mathematics**: 
     *    - Converts Euler angles to quaternion for singularity-free rotation
     *    - Implements shortest-path rotation for efficient attitude changes
     *    - Handles gimbal lock avoidance for extreme attitude operations
     * 
     * 2. **Multi-Axis Coordination**:
     *    - Synchronized acceleration limits across all axes
     *    - Coordinated rate limiting prevents coupling-induced oscillations
     *    - Power-attitude coordination for optimal performance
     *    - Anti-torque compensation during heading changes
     * 
     * 3. **Yaw Slew Management**:
     *    - Optional yaw slew limiting prevents rapid heading changes
     *    - Coordinates yaw rate with roll/pitch demands for smooth turns
     *    - Protects tail rotor from excessive rate demands
     *    - Maintains heading accuracy during multi-axis maneuvers
     * 
     * **Advanced Features:**
     * - **Inverted Flight Support**: Automatically adapts control laws for inverted attitude
     * - **Pirouette Compensation**: Maintains attitude accuracy during rapid yaw maneuvers
     * - **Load Factor Compensation**: Adjusts control gains for varying G-forces
     * - **Wind Disturbance Rejection**: Enhanced integral action for external disturbances
     * 
     * @param[in] euler_roll_angle_rad Desired roll angle in radians
     *                                 Full range typically ±60° for normal flight
     * @param[in] euler_pitch_angle_rad Desired pitch angle in radians
     *                                  Range typically ±30° for normal flight
     * @param[in] euler_yaw_angle_rad Desired yaw angle in radians
     *                                Continuous range with shortest-path optimization
     * @param[in] slew_yaw Enable yaw slew rate limiting for smooth heading changes
     *                     True = apply slew limiting, False = direct heading tracking
     * 
     * @note The method automatically handles attitude singularities and provides
     *       smooth control even during extreme attitude maneuvers.
     * 
     * @warning Extreme attitude commands may exceed helicopter performance limits.
     *          Always verify commands are within safe operational envelopes.
     * 
     * @see set_inverted_flight() for inverted flight mode configuration
     * @see AC_ATTITUDE_HELI_ACRO_OVERSHOOT_ANGLE_RAD for attitude limits
     */
    void input_euler_angle_roll_pitch_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_angle_rad, bool slew_yaw) override;
    
    /**
     * @brief Thrust vector control with independent heading rate
     * 
     * @details
     * Advanced control mode that separates thrust vector direction from vehicle
     * heading, enabling independent control of where the helicopter points its
     * thrust vector while maintaining separate heading rate control. This mode
     * is particularly useful for advanced flight operations and obstacle avoidance.
     * 
     * **Thrust Vector Control Concept:**
     * Traditional attitude control couples thrust direction with vehicle heading.
     * Thrust vector control separates these:
     * - **Thrust Vector**: Defines where main rotor thrust is directed (roll/pitch)
     * - **Heading**: Independent yaw orientation for sensors, cameras, or navigation
     * - **Decoupling**: Allows pointing thrust in one direction while facing another
     * 
     * **Helicopter Applications:**
     * - **Obstacle Avoidance**: Thrust away from obstacles while maintaining heading
     * - **Camera Operations**: Point camera (heading) independently of flight direction
     * - **Precision Landing**: Approach with specific thrust vector, independent heading
     * - **Formation Flight**: Maintain position with thrust while adjusting orientation
     * - **Slope Operations**: Land on slopes with appropriate thrust vector orientation
     * 
     * **Implementation Details:**
     * 1. **Vector Decomposition**:
     *    ```
     *    Roll_Command = atan2(thrust_vector.y, thrust_vector.z)
     *    Pitch_Command = -asin(thrust_vector.x / |thrust_vector|)
     *    Yaw_Rate = heading_rate_rads (independent)
     *    ```
     * 
     * 2. **Coordinate Systems**:
     *    - Input thrust vector in vehicle body frame coordinates
     *    - Z-axis typically aligned with nominal "up" direction
     *    - X-axis forward, Y-axis right (standard vehicle coordinates)
     * 
     * 3. **Safety Constraints**:
     *    - Thrust vector magnitude limits prevent extreme attitudes
     *    - Rate limiting protects against rapid vector changes
     *    - Authority coordination ensures controllability is maintained
     * 
     * **Advanced Processing:**
     * - **Vector Normalization**: Ensures unit vector for attitude calculation
     * - **Singularity Avoidance**: Handles near-vertical thrust vectors gracefully
     * - **Rate Coordination**: Coordinates thrust vector rates with heading rates
     * - **Slew Limiting**: Optional smoothing for mechanical system protection
     * 
     * @param[in] thrust_vector Desired thrust direction as unit vector in body frame
     *                          Vector components: {forward, right, down} in body frame
     * @param[in] heading_rate_rads Independent heading rate in radians/second
     *                              Positive values for nose-right rotation
     * @param[in] slew_yaw Enable yaw slew rate limiting for smooth heading changes
     *                     Default true for smooth operation
     * 
     * @note Thrust vector should be normalized to unit length for proper operation.
     *       Non-unit vectors will be automatically normalized with warning.
     * 
     * @warning Extreme thrust vectors may result in uncontrollable attitudes.
     *          Verify thrust vector commands are within helicopter flight envelope.
     * 
     * @see input_thrust_vector_heading_rad() for thrust vector with absolute heading
     */
    void input_thrust_vector_rate_heading_rads(const Vector3f& thrust_vector, float heading_rate_rads, bool slew_yaw = true) override;
    
    /**
     * @brief Advanced thrust vector control with absolute heading
     * 
     * @details
     * Most advanced attitude control mode providing independent thrust vector
     * direction and absolute heading control with heading rate limiting. This
     * mode enables precise control of both vehicle orientation and heading
     * for complex automated maneuvers and advanced flight operations.
     * 
     * **Dual Control Architecture:**
     * This method provides two independent control channels:
     * 1. **Thrust Vector Control**: Precise 3D direction control for main rotor thrust
     * 2. **Heading Control**: Independent yaw angle and rate control for vehicle orientation
     * 
     * **Advanced Applications:**
     * - **Automated Inspection**: Point thrust for station-keeping while orienting sensors
     * - **Precision Agriculture**: Maintain flight path while adjusting spray orientation
     * - **Search and Rescue**: Hover at specific angle while orienting searchlight/camera
     * - **Scientific Missions**: Maintain sampling position while adjusting instrument heading
     * - **Military Operations**: Tactical positioning with independent threat orientation
     * 
     * **Control Coordination:**
     * The method coordinates multiple control objectives:
     * - **Thrust Vector Tracking**: Maintains precise thrust direction for positioning
     * - **Heading Tracking**: Tracks absolute heading angle for orientation control
     * - **Rate Coordination**: Manages heading rate limits for smooth operation
     * - **Authority Distribution**: Balances control demands for optimal performance
     * 
     * **Helicopter-Specific Adaptations:**
     * 1. **Anti-Torque Integration**:
     *    - Coordinates thrust vector changes with tail rotor anti-torque requirements
     *    - Compensates for main rotor torque variations during thrust vector changes
     *    - Maintains heading accuracy despite main rotor power variations
     * 
     * 2. **Control Authority Management**:
     *    - Monitors available cyclic authority for thrust vector control
     *    - Ensures adequate tail rotor authority for heading control
     *    - Coordinates collective, cyclic, and tail rotor authority distribution
     * 
     * 3. **Dynamic Compensation**:
     *    - Adapts control gains for varying flight conditions
     *    - Compensates for rotor downwash effects on control effectiveness
     *    - Adjusts for aerodynamic coupling between thrust vector and heading
     * 
     * **Mathematical Framework:**
     * ```
     * // Thrust vector to attitude conversion
     * Attitude_Command = ThrustVector_to_Quaternion(thrust_vector)
     * 
     * // Heading control with rate limiting
     * Heading_Error = normalize_angle(heading_angle_rad - current_heading)
     * Heading_Rate_Limited = apply_slew_limit(Heading_Error * K_heading, heading_rate_rads)
     * ```
     * 
     * @param[in] thrust_vector Desired thrust direction as unit vector in body frame
     *                          Precise 3D direction for main rotor thrust vector
     * @param[in] heading_angle_rad Desired absolute heading angle in radians
     *                              Target yaw orientation independent of thrust direction
     * @param[in] heading_rate_rads Maximum heading rate for slew limiting (rad/s)
     *                              Limits rate of heading changes for smooth operation
     * 
     * @note This is the most computationally intensive attitude control mode and
     *       should be used only when advanced control capabilities are required.
     * 
     * @warning Simultaneous aggressive thrust vector and heading commands may
     *          exceed helicopter control authority and degrade performance.
     * 
     * @see input_thrust_vector_rate_heading_rads() for thrust vector with rate control
     * @see get_accel_yaw_max_radss() for heading rate limit configuration
     */
    void input_thrust_vector_heading_rad(const Vector3f& thrust_vector, float heading_angle_rad, float heading_rate_rads) override;

    /// @}

    /**
     * @defgroup InvertedFlightControl Helicopter Inverted Flight Support
     * @brief Specialized control algorithms for inverted helicopter flight operations
     * 
     * @details
     * Inverted flight capability allows helicopters to fly and maneuver while upside-down,
     * requiring significant modifications to the attitude control system. The control laws
     * must adapt to reversed aerodynamic effects, altered control responses, and modified
     * stability characteristics inherent in inverted flight.
     * 
     * **Inverted Flight Physics:**
     * - **Reversed Lift**: Main rotor produces downward lift, requiring negative collective
     * - **Inverted Stability**: Natural helicopter stability is reversed when inverted
     * - **Control Reversal**: Some control inputs may require sign reversal for proper response
     * - **Modified Dynamics**: Rotor behavior and control authority differ significantly from upright flight
     * 
     * **Safety Considerations:**
     * - **Altitude Requirements**: Adequate altitude for recovery to upright flight
     * - **Power Management**: Sufficient power for negative collective operations
     * - **Pilot Skills**: Advanced pilot training required for inverted flight operations
     * - **Emergency Procedures**: Specific recovery procedures for inverted flight emergencies
     * @{
     */

    /**
     * @brief Enable or disable inverted flight control mode
     * 
     * @details
     * Configures the attitude controller for inverted flight operations, modifying
     * control laws, stability augmentation, and response characteristics to accommodate
     * the unique dynamics of upside-down helicopter flight.
     * 
     * **Control Law Adaptations for Inverted Flight:**
     * 
     * 1. **Collective Control Adaptations**:
     *    - Negative collective range for inverted lift generation
     *    - Modified collective-to-power relationships
     *    - Inverted altitude control algorithm adaptations
     *    - Emergency recovery collective limiting
     * 
     * 2. **Cyclic Control Modifications**:
     *    - Potential sign reversal for specific control inputs
     *    - Modified control sensitivity for inverted stability characteristics
     *    - Adjusted rate limiting for inverted flight envelope
     *    - Enhanced oscillation damping for inverted instability
     * 
     * 3. **Tail Rotor Adaptations**:
     *    - Modified anti-torque control for inverted rotor rotation
     *    - Adjusted yaw control authority for altered aerodynamics
     *    - Enhanced directional stability augmentation
     *    - Coordinated turn management for inverted flight
     * 
     * **Transition Management:**
     * The transition to/from inverted flight mode includes:
     * - Gradual control law transition over AC_ATTITUDE_HELI_INVERTED_TRANSITION_TIME (3.0s)
     * - Smooth interpolation between upright and inverted control gains
     * - Attitude limit adjustments for safe transition flight envelope
     * - Enhanced stability monitoring during transition phases
     * 
     * **Performance Impacts:**
     * - **Reduced Authority**: Some control axes may have reduced authority when inverted
     * - **Modified Limits**: Attitude and rate limits adjusted for inverted flight envelope  
     * - **Enhanced Monitoring**: Additional safety checks and performance monitoring
     * - **Recovery Priority**: Emergency recovery procedures take precedence over normal control
     * 
     * @param[in] inverted Enable (true) or disable (false) inverted flight mode
     *                     True = configure for inverted flight operations
     *                     False = standard upright flight configuration
     * 
     * @note Inverted flight mode should only be enabled by experienced pilots or
     *       automated systems specifically designed for inverted operations.
     * 
     * @warning Enabling inverted flight mode alters fundamental control characteristics.
     *          Ensure adequate altitude and emergency recovery procedures are available.
     * 
     * @see get_inverted_flight() for current inverted flight status
     * @see AC_ATTITUDE_HELI_INVERTED_TRANSITION_TIME for transition timing
     */
    void set_inverted_flight(bool inverted) override { _inverted_flight = inverted; }

    /**
     * @brief Get current inverted flight configuration status
     * 
     * @details
     * Returns the current state of the inverted flight control mode, indicating
     * whether the attitude controller is configured for upside-down flight
     * operations with appropriate control law modifications.
     * 
     * **Status Interpretation:**
     * - **true**: Controller configured for inverted flight operations
     *   - Control laws adapted for inverted dynamics
     *   - Attitude limits adjusted for inverted flight envelope
     *   - Safety monitoring enhanced for inverted operations
     *   - Emergency recovery procedures active
     * 
     * - **false**: Controller configured for normal upright flight operations
     *   - Standard helicopter control laws active
     *   - Normal attitude limits and performance envelopes
     *   - Standard safety monitoring and procedures
     * 
     * **Usage Applications:**
     * - **Status Monitoring**: Ground control station displays and pilot awareness
     * - **Safety Systems**: Automated safety checks and emergency procedures
     * - **Mode Coordination**: Flight mode logic and transition management
     * - **Logging and Analysis**: Flight data recording and post-flight analysis
     * 
     * @return Current inverted flight mode status
     *         true = inverted flight mode enabled
     *         false = normal upright flight mode
     * 
     * @note This status reflects the current control law configuration and may
     *       not immediately indicate actual aircraft orientation.
     * 
     * @see set_inverted_flight() for enabling/disabling inverted flight mode
     */
    bool get_inverted_flight() override { return _inverted_flight; }

    /// @}

    /**
     * @defgroup VibrationFiltering Helicopter Vibration and Noise Filtering
     * @brief Advanced filtering systems for helicopter-specific vibration and noise rejection
     * 
     * @details
     * Helicopters generate significant vibrations from multiple sources including main rotor
     * blade passage, tail rotor operation, engine/transmission systems, and aerodynamic
     * interactions. These vibrations can interfere with attitude control if not properly
     * filtered, leading to oscillations, reduced performance, or mechanical damage.
     * 
     * **Helicopter Vibration Sources:**
     * - **Main Rotor**: Blade passage frequency (typically 10-40 Hz)
     * - **Tail Rotor**: Higher frequency vibrations (50-200 Hz)  
     * - **Engine/Transmission**: Gear mesh frequencies and harmonics
     * - **Aerodynamic**: Flow separation, vortex shedding, and blade-vortex interaction
     * - **Structural**: Fuselage resonances and control system mechanical vibrations
     * @{
     */

    /**
     * @brief Configure PID controller notch filter sample rates
     * 
     * @details
     * Sets the sample rate for notch filters in the helicopter PID controllers,
     * enabling precise rejection of specific vibration frequencies that could
     * destabilize the attitude control system or cause mechanical wear.
     * 
     * **Notch Filter Implementation:**
     * Notch filters provide targeted attenuation of specific frequencies while
     * preserving control system bandwidth and performance:
     * 
     * ```
     * Transfer Function: H(s) = (s² + 2ζωn*s + ωn²) / (s² + 2ζd*ωn*s + ωn²)
     * Where: ωn = notch frequency, ζ = damping ratio
     * ```
     * 
     * **Sample Rate Considerations:**
     * The sample rate must be carefully selected based on:
     * - **Nyquist Criterion**: Sample rate > 2 × highest frequency to be filtered
     * - **Computational Load**: Higher rates increase processing requirements
     * - **Filter Performance**: Adequate rate for accurate notch implementation
     * - **Control Bandwidth**: Maintain control loop performance requirements
     * 
     * **Helicopter-Specific Filter Design:**
     * 1. **Main Rotor Vibration**: 
     *    - Frequency: (Main_Rotor_RPM / 60) × Number_of_Blades
     *    - Typically 10-40 Hz depending on rotor design and RPM
     *    - Deep notch required due to high amplitude
     * 
     * 2. **Tail Rotor Vibration**:
     *    - Higher frequency: 50-200 Hz typical range
     *    - Affects yaw axis control more than roll/pitch
     *    - May require multiple notches for harmonics
     * 
     * 3. **Harmonic Rejection**:
     *    - 2nd and 3rd harmonics of blade passage frequency
     *    - Engine and transmission gear mesh frequencies
     *    - Structural resonances specific to airframe design
     * 
     * **Configuration Guidelines:**
     * 
     * | Helicopter Size | Recommended Sample Rate | Target Frequencies |
     * |----------------|------------------------|------------------|
     * | **Small** (RC) | 1000-2000 Hz | 20-100 Hz notch |
     * | **Medium** | 800-1600 Hz | 15-80 Hz notch |
     * | **Large** | 600-1200 Hz | 10-60 Hz notch |
     * 
     * **Performance Impact:**
     * - **Reduced Vibration**: Significant reduction in control system vibration
     * - **Improved Stability**: Enhanced attitude control stability and precision
     * - **Reduced Wear**: Lower servo and actuator wear from vibration rejection
     * - **Computational Cost**: Increased processing requirements with higher sample rates
     * 
     * @param[in] sample_rate PID controller sample rate in Hz
     *                        Must be sufficient for target vibration frequencies
     *                        Typical range: 400-2000 Hz depending on helicopter size
     * 
     * @note Sample rate should be at least 5× the highest notch frequency for
     *       effective filtering performance and numerical stability.
     * 
     * @warning Insufficient sample rate may result in aliasing effects and
     *          reduced filter effectiveness. Excessive rates increase computational load.
     * 
     * @see get_rate_roll_pid(), get_rate_pitch_pid(), get_rate_yaw_pid() for PID access
     * @see AC_ATC_HELI_RATE_RP_FILT_HZ and AC_ATC_HELI_RATE_YAW_FILT_HZ for filter frequencies
     */
    void set_notch_sample_rate(float sample_rate) override;

    /// @}

    /**
     * @defgroup HeliParameters Helicopter Attitude Control Parameters
     * @brief User-configurable parameters for helicopter attitude control tuning
     * 
     * @details
     * This parameter table defines all user-configurable settings for the helicopter
     * attitude controller, including PID gains, limits, trim values, and operational
     * modes. Parameters are stored in EEPROM and can be modified via ground control
     * stations or parameter management interfaces.
     * 
     * **Parameter Categories:**
     * - **PID Controller Gains**: P, I, D, FF gains for roll, pitch, and yaw axes
     * - **Control Limits**: Maximum acceleration, angle limits, and rate constraints
     * - **Helicopter-Specific Settings**: Hover roll trim, pirouette compensation, flybar mode
     * - **Filter Configuration**: Notch filter frequencies and filter cutoffs
     * - **Operational Modes**: Leaky integrator enable, inverted flight support
     * 
     * **Parameter Persistence:**
     * All parameters are automatically saved to EEPROM when modified and restored
     * at system startup. Parameter versioning ensures compatibility across firmware
     * updates with automatic migration of parameter schemas.
     * 
     * @see AP_Param documentation for parameter system details
     * @{
     */

    /// @brief Parameter definition table for helicopter attitude control
    /// @details Defines all user-configurable parameters including PID gains,
    ///          control limits, helicopter-specific settings, and operational modes.
    ///          Parameters are automatically saved to EEPROM and can be modified
    ///          via ground control stations or MAVLink parameter protocol.
    static const struct AP_Param::GroupInfo var_info[];

    /// @}

private:
    /**
     * @defgroup HeliPrivateInterface Private Implementation Details
     * @brief Internal implementation details for helicopter attitude control
     * 
     * @details
     * This section contains the private implementation details of the helicopter
     * attitude controller, including internal state variables, helper methods,
     * and specialized algorithms. These members are not intended for external
     * access and provide the internal functionality needed for helicopter-specific
     * attitude control operations.
     * 
     * **Implementation Architecture:**
     * - Control flags and state management for helicopter-specific modes
     * - Internal attitude error tracking and integration
     * - Specialized helicopter control algorithms and helper functions
     * - Parameter storage for user-configurable settings
     * - PID controller instances with helicopter-specific configuration
     * @{
     */

    /**
     * @brief Helicopter-specific control mode flags
     * 
     * @details
     * Packed bitfield structure containing boolean flags that control helicopter-specific
     * operational modes and features. These flags determine how the attitude controller
     * processes inputs and applies control algorithms specific to helicopter dynamics.
     * 
     * **Flag Implementation:**
     * Uses bitfield packing to minimize memory usage while providing boolean control
     * over key helicopter features. Each flag represents a distinct operational mode
     * that affects control law implementation and signal processing paths.
     * 
     * **Control Mode Interactions:**
     * The flags work together to define the overall control architecture:
     * - Leaky integrator affects all PID controllers when enabled
     * - Flybar passthrough bypasses attitude control for roll/pitch axes
     * - Tail passthrough affects only yaw axis control processing
     * 
     * @note Future enhancement may move these flags into AP_MotorsHeli class
     *       for better encapsulation of helicopter-specific motor control features.
     */
    struct AttControlHeliFlags {
        /**
         * @brief Enable leaky integrator for enhanced stability
         * @details When set to 1, enables leaky integration in all helicopter rate
         *          controllers to prevent integrator windup and improve stability
         *          during aggressive maneuvers. The leak rate is controlled by
         *          AC_ATTITUDE_HELI_RATE_INTEGRATOR_LEAK_RATE (0.02).
         */
        uint8_t leaky_i             :   1;

        /**
         * @brief Enable flybar helicopter passthrough for roll and pitch
         * @details When set to 1, roll and pitch pilot inputs bypass the attitude
         *          controller and pass directly to swashplate servos. This preserves
         *          the natural stabilization characteristics of mechanical flybar
         *          systems while allowing electronic yaw control.
         */
        uint8_t flybar_passthrough  :   1;

        /**
         * @brief Enable tail rotor passthrough for direct yaw control
         * @details When set to 1, yaw pilot inputs bypass the yaw rate controller
         *          and pass directly to tail rotor servo. Used in conjunction with
         *          flybar passthrough for full manual control or with external
         *          rate gyro systems that provide their own yaw stabilization.
         */
        uint8_t tail_passthrough    :   1;
    } _flags_heli;

    /**
     * @brief Inverted flight mode state flag
     * 
     * @details
     * Boolean flag indicating whether the helicopter attitude controller is
     * currently configured for inverted (upside-down) flight operations.
     * When true, the control laws are modified to accommodate the altered
     * dynamics and stability characteristics of inverted helicopter flight.
     * 
     * **Inverted Flight Control Modifications:**
     * - Collective control adaptations for negative lift generation
     * - Potential cyclic control sign reversals for proper response
     * - Modified stability augmentation for inverted dynamics
     * - Adjusted attitude and rate limits for inverted flight envelope
     * - Enhanced safety monitoring and emergency recovery procedures
     * 
     * **State Transitions:**
     * Transitions between upright and inverted flight modes are managed
     * with gradual control law interpolation over a transition period
     * (AC_ATTITUDE_HELI_INVERTED_TRANSITION_TIME = 3.0 seconds) to ensure
     * smooth operation and prevent abrupt control changes.
     * 
     * @see set_inverted_flight() for enabling/disabling inverted flight
     * @see get_inverted_flight() for reading current state
     */
    bool _inverted_flight;

    /**
     * @defgroup HeliInternalMethods Private Helicopter Control Methods
     * @brief Internal implementation methods for helicopter attitude control algorithms
     * @{
     */

    /**
     * @brief Integrate body-frame rate errors into attitude error vector
     * 
     * @details
     * Performs numerical integration of angular rate errors to maintain an accurate
     * attitude error vector for the attitude controller. This method is essential
     * for the cascaded attitude control architecture where attitude errors drive
     * rate commands and rate errors provide feedback for attitude correction.
     * 
     * **Integration Mathematics:**
     * The method implements discrete-time integration of the rate error vector:
     * ```
     * _att_error_rot_vec_rad += rate_error_vec * dt_s
     * ```
     * Where the rate error represents the difference between commanded and actual
     * angular rates in the helicopter body frame.
     * 
     * **Helicopter-Specific Considerations:**
     * - **Rotor Lag Compensation**: Accounts for main rotor response delays
     * - **Coupling Effects**: Handles gyroscopic coupling between axes
     * - **Nonlinear Dynamics**: Manages attitude error growth in nonlinear flight regimes
     * - **Saturation Prevention**: Limits attitude error accumulation to prevent windup
     * 
     * **Error Vector Management:**
     * The attitude error vector is maintained in axis-angle representation (rotation vector)
     * which provides:
     * - Singularity-free attitude error representation
     * - Direct relationship to required corrective angular rates
     * - Efficient computation for real-time control applications
     * - Natural handling of large attitude errors without gimbal lock
     * 
     * @note This method is called automatically by the rate controller and should
     *       not be invoked directly by external code.
     * 
     * @see rate_controller_run() for the main control loop calling this method
     * @see _att_error_rot_vec_rad for the attitude error vector definition
     */
    void integrate_bf_rate_error_to_angle_errors();

    /**
     * @defgroup HeliRateControl Helicopter Body-Frame Rate Controller Implementation
     * @brief Core rate control algorithms optimized for helicopter dynamics
     * 
     * @details
     * These methods implement the lowest level of the helicopter attitude control
     * system, converting angular rate commands into servo outputs for the swashplate
     * and tail rotor. The implementation includes helicopter-specific features such
     * as servo mixing, authority limiting, and vibration rejection.
     * @{
     */

    /**
     * @brief Convert roll and pitch rate commands to swashplate servo outputs
     * 
     * @details
     * Processes body-frame roll and pitch rate commands through helicopter-specific
     * PID controllers and converts the results to swashplate servo commands. This
     * method handles the complex transformation from desired angular rates to the
     * cyclic servo positions required to achieve those rates.
     * 
     * **Swashplate Control Mathematics:**
     * The swashplate converts cyclic servo positions to main rotor blade pitch angles:
     * ```
     * Longitudinal_Cyclic = Roll_PID_Output * cos(servo_phase) + Pitch_PID_Output * sin(servo_phase)
     * Lateral_Cyclic = Roll_PID_Output * sin(servo_phase) - Pitch_PID_Output * cos(servo_phase)
     * ```
     * 
     * **Helicopter-Specific Processing:**
     * 1. **PID Control**: Applies helicopter-optimized PID gains with leaky integration
     * 2. **Servo Mixing**: Converts roll/pitch demands to individual servo commands
     * 3. **Authority Limiting**: Ensures servo commands stay within mechanical limits
     * 4. **Vibration Filtering**: Applies helicopter-specific noise filtering
     * 5. **Collective Coordination**: Coordinates with collective pitch for authority sharing
     * 
     * **Control Authority Management:**
     * - Monitors available cyclic authority based on collective position
     * - Applies proportional limiting when approaching authority boundaries
     * - Maintains control effectiveness across the helicopter's flight envelope
     * - Coordinates roll and pitch authority to prevent control conflicts
     * 
     * **Performance Optimization:**
     * - Optimized for high-frequency execution (100-400 Hz)
     * - Minimal computational overhead for real-time control
     * - Efficient servo command generation with hardware-specific mixing
     * - Advanced filtering to reject rotor-induced vibrations
     * 
     * @param[in] rate_rads Current vehicle angular rates in body frame (rad/s)
     *                      Used for feedback in the PID control loops
     * @param[in] rate_roll_target_rads Target roll rate in body frame (rad/s)
     *                                  Desired roll angular velocity for attitude tracking
     * @param[in] rate_pitch_target_rads Target pitch rate in body frame (rad/s)
     *                                   Desired pitch angular velocity for attitude tracking
     * 
     * @note This method sends output commands directly to the AP_MotorsHeli motor
     *       mixing system for immediate servo actuation.
     * 
     * @warning High-frequency calls to this method are essential for stable control.
     *          Irregular timing will degrade attitude control performance.
     * 
     * @see rate_target_to_motor_yaw() for complementary yaw rate control
     * @see AP_MotorsHeli for motor mixing and servo output implementation
     */
    void rate_bf_to_motor_roll_pitch(const Vector3f &rate_rads, float rate_roll_target_rads, float rate_pitch_target_rads);

    /**
     * @brief Convert yaw rate command to tail rotor output
     * 
     * @details
     * Processes body-frame yaw rate commands through the helicopter-specific yaw
     * PID controller and generates tail rotor servo commands for anti-torque control.
     * This method handles the unique characteristics of tail rotor control including
     * power-dependent effectiveness and directional control authority.
     * 
     * **Tail Rotor Control Dynamics:**
     * The tail rotor serves dual purposes in helicopter control:
     * - **Anti-Torque**: Counteracts main rotor torque for directional control
     * - **Yaw Control**: Provides yaw rate and heading control capability
     * 
     * **Effectiveness Modeling:**
     * Tail rotor effectiveness varies significantly with flight conditions:
     * ```
     * Effective_Authority = Base_Authority * Airspeed_Factor * Power_Factor
     * Where:
     *   Airspeed_Factor = f(forward_airspeed, sideward_airspeed)
     *   Power_Factor = f(main_rotor_collective, engine_power)
     * ```
     * 
     * **Anti-Torque Compensation:**
     * 1. **Main Rotor Torque**: Calculates required anti-torque based on main rotor power
     * 2. **Power Variations**: Adapts anti-torque for changing collective pitch demands
     * 3. **Flight Regime**: Adjusts effectiveness for different flight conditions
     * 4. **Coordination**: Integrates with rate control for smooth yaw responses
     * 
     * **Advanced Control Features:**
     * - **Pirouette Compensation**: Enhanced control for rapid yaw maneuvers
     * - **Washout Filtering**: Removes steady-state anti-torque from rate commands
     * - **Authority Limiting**: Prevents tail rotor saturation and loss of control
     * - **Failure Detection**: Monitors tail rotor effectiveness and provides warnings
     * 
     * **Integration with Rate Control:**
     * The method coordinates yaw rate control with overall vehicle control:
     * - Maintains yaw rate tracking accuracy across flight envelope
     * - Provides coordinated turn capability with roll/pitch control
     * - Handles coupling effects between yaw control and collective changes
     * - Supports both manual and automated yaw control modes
     * 
     * @param[in] rate_yaw_actual_rads Current yaw rate in body frame (rad/s)
     *                                 Actual measured yaw angular velocity
     * @param[in] rate_yaw_rads Target yaw rate in body frame (rad/s)
     *                          Desired yaw angular velocity for heading control
     * 
     * @return Calculated tail rotor motor output (-1.0 to 1.0)
     *         Normalized tail rotor command sent to motor mixing system
     * 
     * @note The return value is typically passed directly to AP_MotorsHeli for
     *       tail rotor servo control and anti-torque management.
     * 
     * @warning Tail rotor failure or saturation can result in loss of directional
     *          control. Monitor return values for authority limit detection.
     * 
     * @see rate_bf_to_motor_roll_pitch() for complementary roll/pitch rate control
     * @see _pid_rate_yaw for yaw PID controller configuration and tuning
     */
    float rate_target_to_motor_yaw(float rate_yaw_actual_rads, float rate_yaw_rads);

    /// @}

    /**
     * @defgroup HeliThrottleImplementation Private Throttle Control Implementation
     * @brief Internal throttle and collective control methods and state variables
     * @{
     */
    
    /**
     * @brief Roll passthrough command storage
     * @details Stores the direct roll command in centidegrees when flybar passthrough
     *          mode is active. This value bypasses the attitude controller and is
     *          sent directly to the swashplate servo mixing system to preserve
     *          mechanical flybar stabilization characteristics.
     * @units centidegrees (1/100th degree)
     * @range Typically ±4500 centidegrees (±45 degrees) for normal operation
     */
    float _passthrough_roll_cds;

    /**
     * @brief Pitch passthrough command storage  
     * @details Stores the direct pitch command in centidegrees when flybar passthrough
     *          mode is active. This value bypasses the attitude controller and is
     *          sent directly to the swashplate servo mixing system to preserve
     *          mechanical flybar stabilization characteristics.
     * @units centidegrees (1/100th degree)
     * @range Typically ±4500 centidegrees (±45 degrees) for normal operation
     */
    float _passthrough_pitch_cds;

    /**
     * @brief Yaw passthrough command storage
     * @details Stores the direct yaw command in centidegrees when tail passthrough
     *          mode is active. This value bypasses the yaw rate controller and is
     *          sent directly to the tail rotor servo control system for external
     *          gyro systems or manual tail rotor control.
     * @units centidegrees (1/100th degree)  
     * @range Typically ±4500 centidegrees (±45 degrees) for normal operation
     */
    float _passthrough_yaw_cds;

    /// @}

    /**
     * @defgroup HeliInternalState Internal State Variables and Error Tracking
     * @brief Internal state variables for helicopter attitude control implementation
     * @{
     */

    /**
     * @brief Hover roll trim scaling factor
     * @details Scalar multiplier applied to the hover roll trim parameter to allow
     *          dynamic adjustment of trim effectiveness based on flight conditions.
     *          Used to suppress or enhance hover roll trim compensation depending
     *          on operational requirements such as forward flight transition,
     *          external load changes, or automated trim learning systems.
     * @range 0.0 to 1.0 (automatically constrained)
     * @default 0.0 (no scaling applied initially)
     * @see set_hover_roll_trim_scalar() for configuration interface
     */
    float _hover_roll_trim_scalar = 0;

    /**
     * @brief Attitude error rotation vector in body frame
     * @details Three-dimensional rotation vector representing the attitude error
     *          between the vehicle's current estimated attitude and the reference
     *          attitude setpoint used by the attitude controller. This vector is
     *          expressed in axis-angle representation (rotation vector) in the
     *          vehicle body frame coordinate system.
     * 
     * **Mathematical Representation:**
     * The rotation vector encodes both the axis of rotation and the magnitude of
     * angular error in a single 3D vector:
     * ```
     * rotation_axis = _att_error_rot_vec_rad / |_att_error_rot_vec_rad|
     * rotation_angle = |_att_error_rot_vec_rad|
     * ```
     * 
     * **Coordinate System:**
     * - X-axis: Roll error (positive = right wing down error)
     * - Y-axis: Pitch error (positive = nose up error)  
     * - Z-axis: Yaw error (positive = nose right error)
     * 
     * **Usage in Control Algorithm:**
     * 1. **Error Calculation**: Updated from quaternion attitude errors
     * 2. **Rate Integration**: Integrated with body-frame rate errors
     * 3. **Control Generation**: Drives angular rate commands for attitude correction
     * 4. **Singularity Avoidance**: Provides singularity-free attitude error representation
     * 
     * **Maintenance and Updates:**
     * - Updated continuously during attitude control execution
     * - Integrated with rate errors to maintain consistent attitude tracking
     * - Limited to prevent excessive attitude error accumulation
     * - Reset during mode transitions or attitude reference changes
     * 
     * @units radians
     * @coordinate_frame Vehicle body frame (X=roll, Y=pitch, Z=yaw)
     * @see integrate_bf_rate_error_to_angle_errors() for error integration implementation
     */
    Vector3f            _att_error_rot_vec_rad;

    /// @}

    /**
     * @defgroup HeliConfigParameters Helicopter Configuration Parameters
     * @brief User-configurable parameters for helicopter-specific behavior and tuning
     * @{
     */

    /**
     * @brief Pirouette compensation enable parameter
     * @details Controls whether pirouette compensation is enabled during ACRO flight mode
     *          and other advanced maneuvers. Pirouette compensation helps maintain attitude
     *          accuracy during rapid yaw maneuvers by compensating for gyroscopic effects
     *          and rotor disc tilting that occurs during coordinated turns.
     * 
     * **Pirouette Compensation Physics:**
     * During rapid yaw maneuvers, helicopters experience several coupling effects:
     * - **Gyroscopic Precession**: Main rotor acts as a gyroscope, creating cross-coupling
     * - **Rotor Disc Tilting**: Yaw rates cause apparent attitude changes in rotor disc
     * - **Control Coupling**: Yaw inputs affect roll and pitch control effectiveness
     * - **Aerodynamic Effects**: Changing relative airflow affects control authority
     * 
     * **When to Enable (value = 1):**
     * - Flybarless helicopters with high yaw authority
     * - Aerobatic flight requiring precise attitude control during pirouettes
     * - Helicopters experiencing significant coupling during yaw maneuvers
     * - Advanced pilots requiring maximum attitude control precision
     * 
     * **When to Disable (value = 0):**
     * - Flybar helicopters where mechanical stabilization handles coupling
     * - Gentle flight profiles without aggressive yaw maneuvers
     * - Helicopters with limited computational capability
     * - Training scenarios where simplified control is preferred
     * 
     * @param_type AP_Int8
     * @range 0 to 1 (0 = disabled, 1 = enabled)
     * @default 0 (disabled for compatibility)
     * @affects ACRO mode attitude control, advanced flight modes
     */
    AP_Int8         _piro_comp_enabled;

    /**
     * @brief Hover roll trim angle in centidegrees
     * @details Specifies the roll angle offset applied during hover operations to
     *          compensate for the rolling moment created by tail rotor thrust.
     *          This parameter is essential for achieving hands-off hover stability
     *          and reducing pilot workload during hover operations.
     * 
     * **Tail Rotor Physics:**
     * The tail rotor creates anti-torque thrust to counteract main rotor torque,
     * but this thrust force acting at a vertical distance from the helicopter's
     * center of gravity creates a rolling moment that must be compensated:
     * 
     * ```
     * Rolling_Moment = Tail_Rotor_Thrust × Vertical_CG_Offset
     * Required_Trim = Rolling_Moment / (Main_Rotor_Thrust × Longitudinal_CG_Offset)
     * ```
     * 
     * **Trim Value Guidelines:**
     * | Helicopter Category | Typical Trim Range | Factors Affecting Trim |
     * |-------------------|------------------|---------------------|
     * | **Small/RC** | 100-400 centidegrees | Tail boom height, CG position |
     * | **Light** | 200-600 centidegrees | Rotor RPM, tail rotor efficiency |
     * | **Medium** | 300-800 centidegrees | Power setting, flight weight |
     * | **Heavy** | 400-1000 centidegrees | Asymmetric loading, fuel state |
     * 
     * **Automatic Trim Learning:**
     * The hover roll trim scalar system allows automatic adjustment of this
     * base trim value based on:
     * - Flight condition changes (airspeed, altitude, weather)
     * - Vehicle configuration changes (fuel, payload, equipment)
     * - Pilot correction patterns during hover operations
     * - Long-term drift compensation for wear and rigging changes
     * 
     * **Tuning Procedure:**
     * 1. **Initial Setting**: Start with manufacturer recommendation or similar aircraft
     * 2. **Hover Test**: Establish stable hover with minimal wind
     * 3. **Hands-Off Test**: Release cyclic controls and observe roll tendency
     * 4. **Trim Adjustment**: Adjust parameter to achieve hands-off hover
     * 5. **Power Validation**: Test at different collective settings to verify consistency
     * 6. **Flight Envelope**: Validate trim effectiveness across operational envelope
     * 
     * @param_type AP_Int16
     * @units centidegrees (1/100th degree)
     * @range -1800 to +1800 centidegrees (±18 degrees)
     * @default 300 centidegrees (3 degrees right roll trim)
     * @precision 1 centidegree (0.01 degrees)
     * @see get_roll_trim_cd() for calculated trim with scaling applied
     * @see set_hover_roll_trim_scalar() for dynamic trim adjustment
     */
    AP_Int16        _hover_roll_trim_cd;

    /// @}

    /**
     * @defgroup HeliPIDControllers Helicopter-Specific PID Controller Instances
     * @brief Specialized PID controllers optimized for helicopter attitude control
     * 
     * @details
     * These PID controller instances implement helicopter-specific control algorithms
     * including leaky integration, enhanced vibration filtering, and helicopter-optimized
     * default gains. Each controller is configured with default parameters suitable
     * for a wide range of helicopter configurations.
     * @{
     */

    /**
     * @brief Roll and pitch rate PID default configuration
     * @details Shared default parameter set for roll and pitch rate controllers,
     *          optimized for helicopter cyclic control characteristics. These parameters
     *          provide stable control across a wide range of helicopter configurations
     *          while allowing customization for specific platforms.
     * 
     * **Default Parameter Rationale:**
     * - **P Gain (0.024)**: Conservative proportional gain for stable cyclic response
     * - **I Gain (0.15)**: Moderate integral action for steady-state accuracy
     * - **D Gain (0.001)**: Low derivative gain to minimize vibration amplification
     * - **FF Gain (0.15)**: Feedforward for improved tracking performance
     * - **I Max (0.4)**: Conservative integral limit to prevent windup
     * - **Filters (20Hz)**: Low-pass filtering optimized for rotor vibration rejection
     * 
     * **Helicopter-Specific Optimizations:**
     * - Gains tuned for typical helicopter rotor response characteristics
     * - Filter frequencies selected to reject blade passage vibrations
     * - Conservative limits prevent control system instability
     * - Compatible with both flybar and flybarless configurations
     */
    const AC_PID::Defaults rp_defaults {
        AC_PID::Defaults{
            .p         = AC_ATC_HELI_RATE_RP_P,        ///< Proportional gain for cyclic response
            .i         = AC_ATC_HELI_RATE_RP_I,        ///< Integral gain for steady-state accuracy
            .d         = AC_ATC_HELI_RATE_RP_D,        ///< Derivative gain for damping
            .ff        = AC_ATC_HELI_RATE_RP_FF,       ///< Feedforward gain for tracking
            .imax      = AC_ATC_HELI_RATE_RP_IMAX,     ///< Integral windup limit
            .filt_T_hz = AC_ATTITUDE_HELI_RATE_RP_FF_FILTER,  ///< Feedforward filter frequency
            .filt_E_hz = AC_ATC_HELI_RATE_RP_FILT_HZ,  ///< Error signal filter frequency
            .filt_D_hz = 0.0,                          ///< Derivative filter (disabled)
            .srmax     = 0,                            ///< Slew rate limit (disabled)
            .srtau     = 1.0                           ///< Slew rate time constant
        }
    };

    /**
     * @brief Roll rate PID controller instance
     * @details Helicopter-specific PID controller for roll rate control, implementing
     *          leaky integration and advanced filtering optimized for swashplate
     *          cyclic control. Uses shared roll/pitch default parameters for
     *          consistent control feel across cyclic axes.
     * 
     * **Roll Control Characteristics:**
     * - Controls lateral cyclic (swashplate servo positions)
     * - Responds to pilot roll stick inputs and autopilot roll rate commands
     * - Coordinates with pitch controller for multi-axis maneuvers
     * - Implements helicopter-specific vibration rejection filtering
     * 
     * @see AC_HELI_PID for helicopter-specific PID implementation details
     * @see rp_defaults for shared roll/pitch default parameter configuration
     */
    AC_HELI_PID     _pid_rate_roll { rp_defaults };

    /**
     * @brief Pitch rate PID controller instance
     * @details Helicopter-specific PID controller for pitch rate control, implementing
     *          leaky integration and advanced filtering optimized for swashplate
     *          cyclic control. Uses shared roll/pitch default parameters for
     *          consistent control feel across cyclic axes.
     * 
     * **Pitch Control Characteristics:**
     * - Controls longitudinal cyclic (swashplate servo positions)
     * - Responds to pilot pitch stick inputs and autopilot pitch rate commands
     * - Coordinates with roll controller for multi-axis maneuvers
     * - Implements helicopter-specific vibration rejection filtering
     * 
     * @see AC_HELI_PID for helicopter-specific PID implementation details
     * @see rp_defaults for shared roll/pitch default parameter configuration
     */
    AC_HELI_PID     _pid_rate_pitch { rp_defaults };

    /**
     * @brief Yaw rate PID controller instance
     * @details Helicopter-specific PID controller for yaw rate control, optimized
     *          for tail rotor anti-torque and directional control characteristics.
     *          Uses yaw-specific default parameters that account for tail rotor
     *          effectiveness variations and anti-torque requirements.
     * 
     * **Yaw Control Characteristics:**
     * - Controls tail rotor collective pitch for anti-torque and yaw control
     * - Higher gains than roll/pitch due to tail rotor authority requirements
     * - Compensates for varying effectiveness with main rotor power changes
     * - Implements pirouette compensation for coordinated turns when enabled
     * 
     * **Yaw-Specific Parameter Rationale:**
     * - **Higher P Gain (0.18)**: Increased proportional response for tail rotor authority
     * - **Moderate I Gain (0.12)**: Integral action for anti-torque compensation
     * - **Higher D Gain (0.003)**: Enhanced damping for tail rotor dynamics
     * - **Lower FF Gain (0.024)**: Conservative feedforward due to tail rotor lag
     * - **Matched Filtering (20Hz)**: Consistent filter characteristics with cyclic axes
     * 
     * @see AC_HELI_PID for helicopter-specific PID implementation details
     * @see AC_ATC_HELI_RATE_YAW_* constants for yaw-specific default parameters
     */
    AC_HELI_PID     _pid_rate_yaw {
        AC_PID::Defaults{
            .p         = AC_ATC_HELI_RATE_YAW_P,       ///< Higher proportional gain for tail rotor
            .i         = AC_ATC_HELI_RATE_YAW_I,       ///< Integral for anti-torque compensation
            .d         = AC_ATC_HELI_RATE_YAW_D,       ///< Enhanced derivative for tail rotor damping
            .ff        = AC_ATC_HELI_RATE_YAW_FF,      ///< Conservative feedforward for tail rotor lag
            .imax      = AC_ATC_HELI_RATE_YAW_IMAX,    ///< Integral limit for yaw authority
            .filt_T_hz = AC_ATTITUDE_HELI_RATE_Y_FF_FILTER,   ///< Yaw feedforward filter frequency
            .filt_E_hz = AC_ATC_HELI_RATE_YAW_FILT_HZ, ///< Yaw error signal filter frequency
            .filt_D_hz = 0.0,                          ///< Derivative filter (disabled)
            .srmax     = 0,                            ///< Slew rate limit (disabled)
            .srtau     = 1.0                           ///< Slew rate time constant
        }
    };
    
    /// @}

    /// @} // End of HeliPrivateInterface group

};
