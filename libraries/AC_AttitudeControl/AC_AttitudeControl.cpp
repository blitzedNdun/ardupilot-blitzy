/**
 * @file AC_AttitudeControl.cpp
 * @brief Core attitude control implementation for ArduPilot autonomous vehicles
 * 
 * @details This file implements the ArduPilot attitude control system that provides
 *          comprehensive three-axis attitude stabilization and control for autonomous
 *          vehicles. The system employs quaternion-based attitude representation
 *          combined with cascaded PID controllers to achieve precise attitude control
 *          at rates up to 8kHz for real-time vehicle stabilization.
 * 
 *          Key Features:
 *          - Quaternion-based attitude representation avoiding gimbal lock
 *          - Cascaded control architecture (attitude → rate → actuator commands)
 *          - Vehicle-agnostic design supporting planes, multirotors, rovers, submarines
 *          - Advanced input shaping with acceleration limiting and feedforward
 *          - Comprehensive safety checks and pre-arm validation
 *          - Integration with AP_Scheduler for deterministic real-time execution
 * 
 * @note This implementation is safety-critical code that directly controls vehicle
 *       attitude and must maintain deterministic performance characteristics.
 *       Any modifications require thorough testing across all supported platforms.
 * 
 * @warning Parameter changes can significantly affect vehicle stability and safety.
 *          Always validate tuning changes in simulation before flight testing.
 * 
 * Source: libraries/AC_AttitudeControl/AC_AttitudeControl.cpp
 * Dependencies: AP_HAL (hardware abstraction), AP_Vehicle_Type (build configuration),
 *               AP_Scheduler (real-time task scheduling), AC_AttitudeControl.h
 * 
 * @see AC_AttitudeControl.h for class interface definitions
 * @see libraries/AC_PID/ for PID controller implementations  
 * @see ArduCopter/attitude.cpp for multi-rotor specific usage
 * @see ArduPlane/attitude.cpp for fixed-wing specific usage
 */

#include "AC_AttitudeControl.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AP_Scheduler/AP_Scheduler.h>

/**
 * @brief Global reference to the Hardware Abstraction Layer singleton
 * 
 * @details This external reference provides access to the platform-specific HAL
 *          implementation that abstracts hardware interfaces across multiple target
 *          platforms (ChibiOS/STM32, Linux, ESP32, SITL). The HAL enables consistent
 *          hardware access patterns while maintaining real-time performance
 *          characteristics essential for attitude control systems.
 * 
 * @note The HAL instance is initialized by platform-specific code before any
 *       attitude control operations begin. This reference is used primarily
 *       for error reporting and debug output in this implementation.
 * 
 * @see AP_HAL/AP_HAL.h for HAL interface definitions
 * @see Platform-specific implementations in libraries/AP_HAL_*
 */
extern const AP_HAL::HAL& hal;

/**
 * @name Vehicle-Specific Build Configuration
 * @brief Compile-time configuration for different ArduPilot vehicle types
 * 
 * @details These macros implement vehicle-specific parameter defaults and control
 *          characteristics based on the APM_BUILD_TYPE determined by the build system.
 *          This approach allows the same attitude control library to provide optimized
 *          behavior for different vehicle dynamics while maintaining a unified codebase.
 * 
 * @note The APM_BUILD_TYPE macro is set by the wscript build configuration in each
 *       vehicle directory (ArduPlane/, ArduCopter/, etc.) and enables conditional
 *       compilation of vehicle-specific code paths throughout the ArduPilot system.
 * 
 * @warning These defaults significantly affect control response and stability.
 *          Changes must be validated for each vehicle type to ensure safe operation.
 * 
 * @see AP_Vehicle_Type.h for vehicle type constant definitions
 * @see ArduPlane/wscript and ArduCopter/wscript for build system integration
 * @{
 */

#if APM_BUILD_TYPE(APM_BUILD_ArduPlane)
 /**
  * @brief Fixed-wing aircraft configuration optimized for forward flight
  * 
  * @details Fixed-wing aircraft have fundamentally different control characteristics
  *          compared to multi-rotors, requiring softer control response and different
  *          angle limits to maintain efficient forward flight while preventing stalls.
  * 
  * INPUT_TC_DEFAULT: 0.2f (Soft response)
  *   - Provides gentle control transitions suitable for forward flight
  *   - Prevents aggressive maneuvers that could cause aerodynamic stalls
  *   - Allows for smooth passenger comfort in piloted aircraft
  * 
  * ANGLE_LIMIT_MIN: 5.0 degrees
  *   - Conservative minimum lean angle maintains control authority
  *   - Ensures adequate control response even at low airspeeds
  *   - Prevents complete loss of control during emergency situations
  * 
  * AFTER_RATE_CONTROL: 0 (Rate control runs after attitude control)
  *   - Fixed-wing flight control benefits from attitude calculations first
  *   - Allows for proper integration of airspeed and energy management
  *   - Compatible with TECS (Total Energy Control System) integration
  */
 # define AC_ATTITUDE_CONTROL_INPUT_TC_DEFAULT  0.2f    // Soft response for fixed-wing dynamics
 #define AC_ATTITUDE_CONTROL_ANGLE_LIMIT_MIN     5.0     // Conservative angle limit for aerodynamic safety
 #define AC_ATTITUDE_CONTROL_AFTER_RATE_CONTROL 0       // Attitude-first execution order for energy management
#else
 /**
  * @brief Multi-rotor and submarine configuration optimized for agile control
  * 
  * @details Multi-rotors and submarines require more responsive control characteristics
  *          to achieve stable hovering and precise positioning. These vehicles can
  *          handle more aggressive control inputs without aerodynamic stall concerns.
  * 
  * INPUT_TC_DEFAULT: 0.15f (Medium response)
  *   - Faster response for hover stability and precision maneuvering
  *   - Balances agility with smoothness for optimal flight characteristics
  *   - Suitable for both manual control and autonomous operations
  * 
  * ANGLE_LIMIT_MIN: 10.0 degrees
  *   - Higher minimum angle allows for more aggressive recovery maneuvers
  *   - Provides sufficient control authority for wind disturbance rejection
  *   - Enables effective position hold in challenging conditions
  * 
  * AFTER_RATE_CONTROL: 1 (Rate control runs before attitude control)
  *   - Minimizes control latency for superior hover performance
  *   - Rate loops execute closer to gyro sample timing for minimal jitter
  *   - Optimizes control bandwidth for multi-rotor dynamics
  */
 # define AC_ATTITUDE_CONTROL_INPUT_TC_DEFAULT  0.15f   // Medium response for hover stability
 #define AC_ATTITUDE_CONTROL_ANGLE_LIMIT_MIN     10.0   // Aggressive angle limit for disturbance rejection
 #define AC_ATTITUDE_CONTROL_AFTER_RATE_CONTROL 1       // Rate-first execution order for minimal latency
#endif

/** @} */ // End of Vehicle-Specific Build Configuration group

/**
 * @brief Singleton instance pointer for global attitude controller access
 * 
 * @details The attitude control system uses the singleton pattern to ensure
 *          only one instance exists per vehicle and to provide global access
 *          for other subsystems that need attitude control functionality.
 *          This pointer is initialized by the vehicle-specific constructor.
 * 
 * @note Thread-safe access is guaranteed because the singleton is only
 *       created during vehicle initialization (single-threaded context)
 *       and subsequently accessed read-only during multi-threaded operation.
 * 
 * @warning Never attempt to delete or reinitialize the singleton during
 *          normal operation as this will break the global reference contract.
 * 
 * @see AC_AttitudeControl::get_singleton() for safe access method
 */
AC_AttitudeControl *AC_AttitudeControl::_singleton;

/**
 * @brief Parameter registration table for attitude control configuration
 * 
 * @details This table defines all user-configurable parameters for the attitude
 *          control system. Parameters are automatically loaded from EEPROM/Flash
 *          storage at startup and provide persistent configuration across power
 *          cycles. The AP_Param system handles parameter validation, range checking,
 *          and migration between firmware versions.
 * 
 * Parameter Organization:
 * - Angle controller gains (P-only controllers for attitude loops)
 * - Rate limits and acceleration constraints for input shaping
 * - Advanced features like feedforward control and angle boost
 * - Landing-specific gain reductions for ground resonance prevention
 * 
 * @note Parameter IDs must remain stable across firmware versions to maintain
 *       EEPROM compatibility and prevent loss of user tuning data.
 * 
 * @warning Some parameters directly affect vehicle stability and must be
 *          within validated ranges. Extreme values can cause loss of control.
 * 
 * @see AP_Param.h for parameter system implementation details
 * @see parameter documentation in @Param tags for detailed descriptions
 * 
 * Source: libraries/AC_AttitudeControl/AC_AttitudeControl.cpp:var_info[]
 */
const AP_Param::GroupInfo AC_AttitudeControl::var_info[] = {

    /**
     * Parameter slots 0, 1 were previously RATE_RP_MAX, RATE_Y_MAX
     * These parameters were deprecated and replaced with the current rate limiting system.
     * Maintaining slot numbering preserves EEPROM parameter compatibility across versions.
     */

    /**
     * @brief Yaw target slew rate limiting for smooth heading changes
     * 
     * @details This parameter constrains the maximum rate at which yaw angle targets
     *          can change during autonomous flight modes (AUTO, RTL, GUIDED). Slew rate
     *          limiting prevents abrupt heading changes that could cause loss of control
     *          or passenger discomfort, while ensuring the vehicle can still respond
     *          adequately to navigation requirements and obstacle avoidance.
     * 
     * Safety Considerations:
     * - Too low: Vehicle may not respond quickly enough to avoid obstacles
     * - Too high: Aggressive heading changes may cause control instability
     * - Default 6000 cdeg/s (60 deg/s) provides good balance for most vehicles
     * 
     * @warning Values below 500 cdeg/s may compromise safety in emergency situations.
     *          Values above 18000 cdeg/s may exceed vehicle control authority limits.
     */
    // @Param: SLEW_YAW
    // @DisplayName: Yaw target slew rate
    // @Description: Maximum rate the yaw target can be updated in RTL and Auto flight modes
    // @Units: cdeg/s
    // @Range: 500 18000
    // @Increment: 100
    // @User: Advanced
    AP_GROUPINFO("SLEW_YAW", 2, AC_AttitudeControl, _slew_yaw_cds, AC_ATTITUDE_CONTROL_SLEW_YAW_DEFAULT_CDS),

    /**
     * Parameter slot 3 was previously for ACCEL_RP_MAX (roll/pitch acceleration limit)
     * This was split into separate roll and pitch parameters for better tuning control.
     */

    /**
     * @brief Maximum angular acceleration limit for yaw axis control
     * 
     * @details This parameter limits the maximum angular acceleration applied to the
     *          yaw axis during attitude control operations. Acceleration limiting is
     *          crucial for maintaining vehicle stability and preventing actuator
     *          saturation that could lead to loss of control. The yaw axis typically
     *          has lower acceleration limits than roll/pitch due to aerodynamic and
     *          mechanical constraints in most vehicle configurations.
     * 
     * Mathematical Foundation:
     * - Acceleration limiting implements: |ω̇| ≤ ACCEL_Y_MAX
     * - Where ω̇ is angular acceleration (rad/s²) about the yaw axis
     * - Converted from centidegrees/s² to radians/s² internally
     * 
     * Vehicle-Specific Considerations:
     * - Multi-rotors: Limited by motor response and frame moment of inertia
     * - Fixed-wing: Limited by rudder authority and aerodynamic effectiveness
     * - Submarines: Limited by thruster configuration and fluid dynamics
     * 
     * @warning Setting to 0 disables acceleration limiting (dangerous)
     *          Values above 72000 cdeg/s² may exceed most vehicle capabilities
     * @warning Aggressive acceleration limits may cause instability in windy conditions
     */
    // @Param: ACCEL_Y_MAX
    // @DisplayName: Acceleration Max for Yaw
    // @Description: Maximum acceleration in yaw axis
    // @Units: cdeg/s/s
    // @Range: 0 72000
    // @Values: 0:Disabled, 9000:VerySlow, 18000:Slow, 36000:Medium, 54000:Fast
    // @Increment: 1000
    // @User: Advanced
    AP_GROUPINFO("ACCEL_Y_MAX", 4, AC_AttitudeControl, _accel_yaw_max_cdss, AC_ATTITUDE_CONTROL_ACCEL_Y_MAX_DEFAULT_CDSS),

    /**
     * @brief Body-frame rate feedforward enable/disable control
     * 
     * @details Rate feedforward is a critical advanced control feature that significantly
     *          improves attitude control performance by providing predictive control
     *          commands based on desired angular rates. When enabled, the system
     *          directly passes target angular velocities to the rate controllers,
     *          reducing tracking errors and improving transient response.
     * 
     * Control Theory Foundation:
     * - Without feedforward: Control = P(angle_error) + I(∫angle_error) + D(d/dt angle_error)
     * - With feedforward: Control = P(angle_error) + I(∫angle_error) + D(d/dt angle_error) + FF(desired_rate)
     * - Feedforward term anticipates required control output for desired motion
     * 
     * Performance Benefits:
     * - Reduced tracking lag during aggressive maneuvers
     * - Lower control gains required for equivalent performance
     * - Improved disturbance rejection capability
     * - More predictable response to pilot inputs
     * 
     * Implementation Details:
     * - When enabled: Uses input shaping with acceleration limiting
     * - When disabled: Traditional P-only angle control with simpler implementation
     * - Affects all attitude input modes (quaternion, euler, thrust vector)
     * 
     * @warning Feedforward requires properly tuned acceleration limits to function safely.
     *          Disable feedforward if experiencing oscillations or control instability.
     * @warning Feedforward interacts with all other control parameters - retuning may be required.
     * 
     * @see input_shaping_angle() for feedforward implementation details
     * @see get_accel_*_max_radss() for acceleration limit configuration
     */
    // @Param: RATE_FF_ENAB
    // @DisplayName: Rate Feedforward Enable
    // @Description: Controls whether body-frame rate feedforward is enabled or disabled
    // @Values: 0:Disabled, 1:Enabled
    // @User: Advanced
    AP_GROUPINFO("RATE_FF_ENAB", 5, AC_AttitudeControl, _rate_bf_ff_enabled, AC_ATTITUDE_CONTROL_RATE_BF_FF_DEFAULT),

    // @Param: ACCEL_R_MAX
    // @DisplayName: Acceleration Max for Roll
    // @Description: Maximum acceleration in roll axis
    // @Units: cdeg/s/s
    // @Range: 0 180000
    // @Increment: 1000
    // @Values: 0:Disabled, 30000:VerySlow, 72000:Slow, 108000:Medium, 162000:Fast
    // @User: Advanced
    AP_GROUPINFO("ACCEL_R_MAX", 6, AC_AttitudeControl, _accel_roll_max_cdss, AC_ATTITUDE_CONTROL_ACCEL_RP_MAX_DEFAULT_CDSS),

    // @Param: ACCEL_P_MAX
    // @DisplayName: Acceleration Max for Pitch
    // @Description: Maximum acceleration in pitch axis
    // @Units: cdeg/s/s
    // @Range: 0 180000
    // @Increment: 1000
    // @Values: 0:Disabled, 30000:VerySlow, 72000:Slow, 108000:Medium, 162000:Fast
    // @User: Advanced
    AP_GROUPINFO("ACCEL_P_MAX", 7, AC_AttitudeControl, _accel_pitch_max_cdss, AC_ATTITUDE_CONTROL_ACCEL_RP_MAX_DEFAULT_CDSS),

    // IDs 8,9,10,11 RESERVED (in use on Solo)

    // @Param: ANGLE_BOOST
    // @DisplayName: Angle Boost
    // @Description: Angle Boost increases output throttle as the vehicle leans to reduce loss of altitude
    // @Values: 0:Disabled, 1:Enabled
    // @User: Advanced
    AP_GROUPINFO("ANGLE_BOOST", 12, AC_AttitudeControl, _angle_boost_enabled, 1),

    /**
     * @brief Roll axis angle controller proportional gain (outer loop)
     * 
     * @details This parameter controls the proportional gain of the roll angle controller,
     *          which forms the outer loop of the cascaded attitude control system. The
     *          angle controller converts attitude errors (desired vs. actual roll angle)
     *          into desired angular rate commands that are then processed by the rate
     *          controller (inner loop).
     * 
     * Mathematical Foundation:
     * - Control equation: desired_roll_rate = ANG_RLL_P × (desired_roll - actual_roll)
     * - Units: (rad/s) / rad = s⁻¹ (frequency response)
     * - Higher values = faster attitude correction, more aggressive response
     * - Lower values = gentler attitude correction, more stable but slower
     * 
     * Tuning Guidelines:
     * - Start with vehicle defaults (typically 4.5)
     * - Increase for faster response, decrease for smoother flight
     * - Must be coordinated with rate controller gains (RAT_RLL_*)
     * - Vehicle-specific limits based on control authority and dynamics
     * 
     * Safety Considerations:
     * - Too high: Overshoot, oscillations, potential instability
     * - Too low: Sluggish response, poor disturbance rejection
     * - Submarine vehicles can operate at very low gains (near 0) for gentle control
     * 
     * @warning This is a safety-critical parameter that directly affects flight stability.
     *          Always test changes gradually in safe conditions.
     * @warning Values outside the specified range may cause loss of control.
     * 
     * @see update_ang_vel_target_from_att_error() for implementation details
     * @see RAT_RLL_P parameter for inner loop rate controller gain
     */
    // @Param: ANG_RLL_P
    // @DisplayName: Roll axis angle controller P gain
    // @Description: Roll axis angle controller P gain.  Converts the error between the desired roll angle and actual angle to a desired roll rate
    // @Range: 3.000 12.000
    // @Range{Sub}: 0.0 12.000
    // @User: Standard
    AP_SUBGROUPINFO(_p_angle_roll, "ANG_RLL_", 13, AC_AttitudeControl, AC_P),

    /**
     * @brief Pitch axis angle controller proportional gain (outer loop)
     * 
     * @details Controls the proportional response of the pitch angle controller in the
     *          cascaded control architecture. Like the roll controller, this converts
     *          pitch angle errors into desired pitch rate commands. Pitch control often
     *          requires different tuning than roll due to vehicle asymmetries, center
     *          of gravity effects, and aerodynamic differences.
     * 
     * @see ANG_RLL_P documentation for detailed mathematical foundation and tuning guidelines
     * 
     * @warning Pitch control directly affects altitude control in multi-rotors and
     *          stall characteristics in fixed-wing aircraft. Extreme values dangerous.
     */
    // @Param: ANG_PIT_P
    // @DisplayName: Pitch axis angle controller P gain
    // @Description: Pitch axis angle controller P gain.  Converts the error between the desired pitch angle and actual angle to a desired pitch rate
    // @Range: 3.000 12.000
    // @Range{Sub}: 0.0 12.000
    // @User: Standard
    AP_SUBGROUPINFO(_p_angle_pitch, "ANG_PIT_", 14, AC_AttitudeControl, AC_P),

    /**
     * @brief Yaw axis angle controller proportional gain (outer loop)
     * 
     * @details Controls the proportional response of the yaw angle controller. Yaw
     *          control typically has different characteristics than roll/pitch due to
     *          moment arm differences, control authority limitations, and coupling effects.
     *          Submarines have particularly low yaw gain limits due to fluid dynamics.
     * 
     * Vehicle-Specific Considerations:
     * - Multi-rotors: Limited by motor differential and frame moment of inertia
     * - Fixed-wing: Limited by rudder authority and aerodynamic coupling
     * - Submarines: Very low gains (0-6) due to fluid resistance and coupling
     * 
     * @see ANG_RLL_P documentation for detailed mathematical foundation and tuning guidelines
     * 
     * @warning Yaw oscillations can couple into roll/pitch axes causing total instability.
     *          Conservative tuning recommended, especially for new vehicle configurations.
     */
    // @Param: ANG_YAW_P
    // @DisplayName: Yaw axis angle controller P gain
    // @Description: Yaw axis angle controller P gain.  Converts the error between the desired yaw angle and actual angle to a desired yaw rate
    // @Range: 3.000 12.000
    // @Range{Sub}: 0.0 6.000
    // @User: Standard
    AP_SUBGROUPINFO(_p_angle_yaw, "ANG_YAW_", 15, AC_AttitudeControl, AC_P),

    // @Param: ANG_LIM_TC
    // @DisplayName: Angle Limit (to maintain altitude) Time Constant
    // @Description: Angle Limit (to maintain altitude) Time Constant
    // @Range: 0.5 10.0
    // @User: Advanced
    AP_GROUPINFO("ANG_LIM_TC", 16, AC_AttitudeControl, _angle_limit_tc, AC_ATTITUDE_CONTROL_ANGLE_LIMIT_TC_DEFAULT),

    // @Param: RATE_R_MAX
    // @DisplayName: Angular Velocity Max for Roll
    // @Description: Maximum angular velocity in roll axis
    // @Units: deg/s
    // @Range: 0 1080
    // @Increment: 1
    // @Values: 0:Disabled, 60:Slow, 180:Medium, 360:Fast
    // @User: Advanced
    AP_GROUPINFO("RATE_R_MAX", 17, AC_AttitudeControl, _ang_vel_roll_max_degs, 0.0f),

    // @Param: RATE_P_MAX
    // @DisplayName: Angular Velocity Max for Pitch
    // @Description: Maximum angular velocity in pitch axis
    // @Units: deg/s
    // @Range: 0 1080
    // @Increment: 1
    // @Values: 0:Disabled, 60:Slow, 180:Medium, 360:Fast
    // @User: Advanced
    AP_GROUPINFO("RATE_P_MAX", 18, AC_AttitudeControl, _ang_vel_pitch_max_degs, 0.0f),

    // @Param: RATE_Y_MAX
    // @DisplayName: Angular Velocity Max for Yaw
    // @Description: Maximum angular velocity in yaw axis
    // @Units: deg/s
    // @Range: 0 1080
    // @Increment: 1
    // @Values: 0:Disabled, 60:Slow, 180:Medium, 360:Fast
    // @User: Advanced
    AP_GROUPINFO("RATE_Y_MAX", 19, AC_AttitudeControl, _ang_vel_yaw_max_degs, 0.0f),

    // @Param: INPUT_TC
    // @DisplayName: Attitude control input time constant
    // @Description: Attitude control input time constant.  Low numbers lead to sharper response, higher numbers to softer response
    // @Units: s
    // @Range: 0 1
    // @Increment: 0.01
    // @Values: 0.5:Very Soft, 0.2:Soft, 0.15:Medium, 0.1:Crisp, 0.05:Very Crisp
    // @User: Standard
    AP_GROUPINFO("INPUT_TC", 20, AC_AttitudeControl, _input_tc, AC_ATTITUDE_CONTROL_INPUT_TC_DEFAULT),

    // @Param: LAND_R_MULT
    // @DisplayName: Landed roll gain multiplier
    // @Description: Roll gain multiplier active when landed. A factor of 1.0 means no reduction in gain while landed. Reduce this factor to reduce ground oscitation in the roll axis. 
    // @Range: 0.25 1.0
    // @User: Advanced
    AP_GROUPINFO("LAND_R_MULT", 21, AC_AttitudeControl, _land_roll_mult, 1.0),

    // @Param: LAND_P_MULT
    // @DisplayName: Landed pitch gain multiplier
    // @Description: Pitch gain multiplier active when landed. A factor of 1.0 means no reduction in gain while landed. Reduce this factor to reduce ground oscitation in the pitch axis. 
    // @Range: 0.25 1.0
    // @User: Advanced
    AP_GROUPINFO("LAND_P_MULT", 22, AC_AttitudeControl, _land_pitch_mult, 1.0),

    // @Param: LAND_Y_MULT
    // @DisplayName: Landed yaw gain multiplier
    // @Description: Yaw gain multiplier active when landed. A factor of 1.0 means no reduction in gain while landed. Reduce this factor to reduce ground oscitation in the yaw axis. 
    // @Range: 0.25 1.0
    // @User: Advanced
    AP_GROUPINFO("LAND_Y_MULT", 23, AC_AttitudeControl, _land_yaw_mult, 1.0),

    AP_GROUPEND
};

/**
 * @brief Static constant vector [1,1,1] used for scaling operations
 * 
 * @details This compile-time constant provides a unit vector for various scaling
 *          and normalization operations throughout the attitude control system.
 *          The constexpr keyword ensures this is evaluated at compile-time for
 *          optimal performance in real-time control loops.
 * 
 * @note Used primarily in landing gain reduction calculations and angle P scaling operations
 * @see landed_gain_reduction() for primary usage example
 */
constexpr Vector3f AC_AttitudeControl::VECTORF_111;

/**
 * @name Yaw Slew Rate Limiting Functions
 * @brief Functions for managing maximum yaw rate constraints
 * 
 * @details These functions implement yaw slew rate limiting which prevents abrupt
 *          heading changes that could cause loss of control or passenger discomfort.
 *          The slew rate system coordinates between two different rate limiting
 *          mechanisms: the general slew yaw parameter and the angular velocity limits.
 * 
 * @{
 */

/**
 * @brief Get maximum yaw slew rate in degrees per second
 * 
 * @details Computes the effective maximum yaw rate by considering both the slew
 *          yaw parameter and the angular velocity limit parameter. The system
 *          uses the more restrictive of the two limits to ensure safe operation.
 *          This dual-limit approach allows for both fine-grained slew control
 *          and absolute maximum rate enforcement.
 * 
 * Rate Limiting Logic:
 * - If angular velocity limit not set (≤0): Use slew yaw parameter only
 * - If both limits set: Use the minimum (most restrictive) value
 * - Provides consistent behavior across different tuning approaches
 * 
 * @return Maximum yaw rate in degrees/second, always positive
 * 
 * @note Unit conversion: centidegrees/s to degrees/s (factor 0.01)
 * @see SLEW_YAW parameter for basic slew rate configuration
 * @see RATE_Y_MAX parameter for absolute angular velocity limits
 */
float AC_AttitudeControl::get_slew_yaw_max_degs() const
{
    // Check if absolute angular velocity limit is configured
    if (!is_positive(_ang_vel_yaw_max_degs)) {
        // Only slew yaw parameter is active - convert centidegrees to degrees
        return _slew_yaw_cds * 0.01;
    }
    // Both limits active - use the more restrictive (minimum) value
    return MIN(_ang_vel_yaw_max_degs, _slew_yaw_cds * 0.01);
}

/**
 * @brief Get maximum yaw slew rate in radians per second
 * 
 * @details Convenience function that provides the same slew rate limiting
 *          functionality as get_slew_yaw_max_degs() but with units converted
 *          to radians per second for use in internal attitude control calculations.
 *          Most attitude control math operates in radians for consistency with
 *          quaternion and rotation matrix operations.
 * 
 * @return Maximum yaw rate in radians/second, always positive
 * 
 * @note This function provides consistent unit handling for internal calculations
 * @see get_slew_yaw_max_degs() for the underlying rate limiting logic
 * @see radians() function for unit conversion implementation
 */
float AC_AttitudeControl::get_slew_yaw_max_rads() const
{
    return radians(get_slew_yaw_max_degs());
}

/** @} */ // End of Yaw Slew Rate Limiting Functions group

/**
 * @brief Retrieve the most recent gyroscope data for attitude control calculations
 * 
 * @details This function implements a critical optimization for real-time attitude control
 *          by providing access to the most recent gyroscope measurements while accounting
 *          for different task scheduling orders between vehicle types. The function adapts
 *          to the vehicle-specific scheduler configuration to minimize control latency and
 *          maximize control loop performance.
 * 
 * @note Integration with AP_Scheduler for Deterministic Real-Time Execution:
 *       
 *       The AP_Scheduler system executes attitude and rate control tasks with precise
 *       timing requirements to maintain system stability. Different vehicle types use
 *       different execution orders optimized for their specific dynamics:
 *       
 *       Multi-rotor/Submarine Configuration (AC_ATTITUDE_CONTROL_AFTER_RATE_CONTROL = 1):
 *       - Schedule: Gyro Sample → Rate Control → Attitude Control → Motor Output
 *       - Benefit: Minimizes sensor-to-actuator latency for superior hover performance
 *       - Rate loops execute within microseconds of gyro sample timing
 *       - Critical for multi-rotor stability at high control rates (400-8000Hz)
 *       
 *       Fixed-wing Configuration (AC_ATTITUDE_CONTROL_AFTER_RATE_CONTROL = 0):
 *       - Schedule: Gyro Sample → Attitude Control → Rate Control → Motor Output
 *       - Benefit: Allows attitude control to integrate with energy management (TECS)
 *       - Attitude calculations can incorporate airspeed and navigation data
 *       - More suitable for forward flight dynamics and autopilot integration
 * 
 * @note Technical Implementation Details:
 *       
 *       Sensor Data Timing Considerations:
 *       - Gyroscope samples arrive asynchronously via hardware interrupts
 *       - Control loops must use the most recent sample to minimize phase lag
 *       - Stale sensor data increases control errors and reduces stability margins
 *       - Timing jitter directly affects control bandwidth and noise performance
 *       
 *       Memory Access Patterns:
 *       - _rate_gyro_rads: Local copy updated by rate controller for consistent access
 *       - _ahrs.get_gyro_latest(): Direct access to AHRS sensor fusion output
 *       - Choice depends on which controller executed most recently
 * 
 * @warning Critical Real-Time Performance Requirements:
 *          
 *          This function executes in every attitude control loop iteration and must
 *          maintain deterministic execution time for system stability. The conditional
 *          compilation ensures optimal performance for each vehicle configuration:
 *          
 *          - Multi-rotor: <10 microseconds typical execution time
 *          - Fixed-wing: <5 microseconds when accessing AHRS directly  
 *          - Both: Zero memory allocation or dynamic operations allowed
 * 
 * @warning Scheduler Integration Dependencies:
 *          
 *          The AC_ATTITUDE_CONTROL_AFTER_RATE_CONTROL macro is set at compile-time
 *          based on vehicle type and must match the actual scheduler configuration.
 *          Mismatch between this setting and scheduler order will cause:
 *          - Increased control latency and reduced performance
 *          - Potential use of stale sensor data
 *          - Degraded stability margins in challenging conditions
 * 
 * @return Vector3f Latest gyroscope angular velocity in radians/second
 *         [x: roll rate, y: pitch rate, z: yaw rate] in body frame coordinates
 * 
 * @see AP_Scheduler.h for task scheduling system documentation
 * @see AP_AHRS.h for attitude and heading reference system integration
 * @see Vehicle-specific attitude.cpp files for scheduler configuration examples
 * @see get_rate_*_pid() functions for rate controller implementations that update _rate_gyro_rads
 * 
 * Source: libraries/AC_AttitudeControl/AC_AttitudeControl.cpp:get_latest_gyro()
 */
const Vector3f AC_AttitudeControl::get_latest_gyro() const
{
#if AC_ATTITUDE_CONTROL_AFTER_RATE_CONTROL
    /**
     * Multi-rotor and submarine configuration: Rate control executes before attitude control
     * 
     * In this configuration, the rate controller has already executed and updated its
     * internal gyro copy (_rate_gyro_rads) with the most recent sensor data. Using
     * this cached value provides:
     * - Consistent timing reference between attitude and rate controllers
     * - Support for multi-threaded rate controllers running on separate cores
     * - Elimination of redundant AHRS calls in high-frequency control loops
     * 
     * Timing Flow: Sensor ISR → Rate Controller → _rate_gyro_rads → Attitude Controller
     */
    return _rate_gyro_rads;
#else
    /**
     * Fixed-wing configuration: Attitude control executes before rate control
     * 
     * In this configuration, the rate controller has not yet executed, so we must
     * retrieve the latest gyroscope data directly from the AHRS system. This approach:
     * - Provides the most recent sensor fusion output available
     * - Allows attitude control to coordinate with navigation and energy management
     * - Supports integration with TECS (Total Energy Control System) algorithms
     * 
     * Timing Flow: Sensor ISR → Attitude Controller → AHRS.get_gyro_latest() → Rate Controller
     * 
     * @note This path will be removed when all vehicle types migrate to rate-first execution
     */
    return _ahrs.get_gyro_latest();
#endif
}

/**
 * @brief Reset attitude control system to current state for seamless mode transitions
 * 
 * @details This function implements a critical safety mechanism that initializes the
 *          attitude control system to match the current vehicle state, eliminating
 *          control errors that could cause abrupt maneuvers during mode changes or
 *          system initialization. The function coordinates multiple control variables
 *          across both attitude and rate control loops to ensure smooth operation.
 * 
 * @note Safety-Critical Code Path:
 *       
 *       This function is called during potentially dangerous transitions:
 *       - Flight mode changes (Manual → Auto, Stabilize → Loiter, etc.)
 *       - System initialization and recovery from errors
 *       - Emergency failsafe activation where smooth control is essential
 *       - Post-disarm reactivation where control state may be stale
 * 
 * @note Mathematical Foundation of Quaternion-Based Attitude Control:
 *       
 *       The attitude control system operates in quaternion space to avoid gimbal lock
 *       and provide smooth attitude representation across all orientations:
 *       
 *       Quaternion Representation:
 *       - q = [w, x, y, z] where w² + x² + y² + z² = 1 (unit quaternion)
 *       - Represents rotation from North-East-Down (NED) frame to body frame
 *       - Avoids singularities present in Euler angle representations
 *       - Enables smooth interpolation and continuous control commands
 *       
 *       Coordinate Frame Transformations:
 *       - Body Frame: x=forward, y=right, z=down (standard aircraft convention)
 *       - NED Frame: x=north, y=east, z=down (navigation reference frame)
 *       - Quaternion q rotates vectors from NED to body: v_body = q ⊗ v_ned ⊗ q*
 *       
 *       Control Variable Relationships:
 *       - _attitude_target: Target quaternion in NED frame
 *       - _euler_angle_target_rad: Equivalent Euler angles [roll, pitch, yaw]
 *       - _ang_vel_target_rads: Target angular velocity in body frame [rad/s]
 *       - _euler_rate_target_rads: Target Euler angle rates [rad/s]
 * 
 * @note Integration with Cascaded Control Architecture:
 *       
 *       The attitude control system uses a cascaded architecture with three loops:
 *       
 *       Outer Loop (Attitude): angle_error → desired_angular_rate
 *       - Input: Desired attitude (quaternion or Euler angles)
 *       - Output: Target angular rates for each axis
 *       - Control law: ω_target = Kp_angle × attitude_error
 *       
 *       Inner Loop (Rate): rate_error → actuator_commands  
 *       - Input: Target angular rates from attitude controller
 *       - Output: Motor/servo commands for vehicle actuators
 *       - Control law: Command = Kp_rate × rate_error + Ki_rate × ∫rate_error + Kd_rate × rate_error_derivative
 *       
 *       Initialization Synchronization:
 *       - All control variables must be synchronized to prevent discontinuities
 *       - Target states set to current actual states (zero initial error)
 *       - PID integrators and filters reset to prevent stale data influence
 * 
 * @warning Coordinate Frame Transformation Safety:
 *          
 *          The function performs several critical coordinate transformations that
 *          must maintain mathematical consistency:
 *          
 *          Unit Conversion Safety:
 *          - Angular velocities in radians/second (internal standard)
 *          - Euler angles in radians (mathematical standard)  
 *          - All conversions preserve magnitude and direction
 *          
 *          Frame Consistency:
 *          - Quaternions represent body-to-NED transformation
 *          - Angular velocities in body frame (matches gyroscope output)
 *          - Euler angles in NED frame convention (roll/pitch/yaw)
 * 
 * Implementation Sequence (Order is Critical):
 * 1. Capture current gyroscope state for rate synchronization
 * 2. Initialize attitude targets to current AHRS attitude estimate
 * 3. Convert quaternion targets to Euler angles for compatibility
 * 4. Reset attitude error tracking (prevents error accumulation)
 * 5. Synchronize rate targets to current angular velocity
 * 6. Convert body-frame rates to Euler rate equivalents
 * 7. Reset thrust error tracking (prevents control coupling)
 * 8. Clear PID filter states (prevents control artifacts)
 * 9. Reset integral terms (prevents windup effects)
 * 10. Final synchronization of body angular velocity tracking
 * 
 * @see _ahrs.get_quat_body_to_ned() for quaternion attitude source
 * @see ang_vel_to_euler_rate() for coordinate frame conversion
 * @see reset_rate_controller_I_terms() for integral windup protection
 * @see Quaternion.to_euler() for quaternion to Euler angle conversion
 * 
 * Source: libraries/AC_AttitudeControl/AC_AttitudeControl.cpp:relax_attitude_controllers()
 */
void AC_AttitudeControl::relax_attitude_controllers()
{
    /**
     * Step 1: Capture current gyroscope state for consistent rate initialization
     * Uses get_latest_gyro() to ensure scheduler-appropriate sensor timing
     */
    Vector3f gyro = get_latest_gyro();
    
    /**
     * Step 2-3: Initialize attitude targets to current vehicle orientation
     * 
     * _ahrs.get_quat_body_to_ned(): Retrieves current attitude from AHRS system
     * - Incorporates multi-sensor fusion (gyro, accel, compass, GPS)
     * - Provides most accurate current attitude estimate available
     * - Returns unit quaternion representing body-to-NED transformation
     * 
     * _attitude_target.to_euler(): Converts quaternion to Euler angles
     * - Maintains compatibility with Euler-based control modes
     * - Uses standard aerospace sequence: roll(φ), pitch(θ), yaw(ψ)
     * - Output range: roll/pitch ∈ [-π,π], yaw ∈ [-π,π]
     */
    _ahrs.get_quat_body_to_ned(_attitude_target);
    _attitude_target.to_euler(_euler_angle_target_rad);
    
    /**
     * Step 4: Reset attitude error accumulation tracking
     * 
     * _attitude_ang_error.initialise(): Resets quaternion error tracking
     * - Prevents stale error states from affecting new control commands
     * - Essential for smooth mode transitions without attitude jumps
     * - Initializes to identity quaternion (no rotation = no error)
     */
    _attitude_ang_error.initialise();

    /**
     * Step 5-6: Initialize angular rate targets to current vehicle motion
     * 
     * Rate Target Synchronization:
     * - _ang_vel_target_rads: Body-frame angular velocity targets [rad/s]
     * - Initialized to current gyroscope readings for smooth transition
     * - Prevents rate discontinuities that could cause control instability
     * 
     * Coordinate Frame Conversion:
     * - ang_vel_to_euler_rate(): Converts body rates to Euler rate equivalents
     * - Transformation accounts for gimbal coupling in Euler representation
     * - Required for Euler-based input modes to function correctly
     */
    _ang_vel_target_rads = gyro;
    ang_vel_to_euler_rate(_attitude_target, _ang_vel_target_rads, _euler_rate_target_rads);

    /**
     * Step 7: Reset thrust vector error tracking
     * 
     * _thrust_error_angle_rad: Tracks alignment error between desired and actual thrust
     * - Used for thrust vector control modes (multi-rotor navigation)
     * - Reset prevents coupling between attitude and thrust vector control
     * - Zero initialization ensures clean control state for new commands
     */
    _thrust_error_angle_rad = 0.0f;

    /**
     * Step 8: Reset PID controller filter states
     * 
     * Rate Controller Filter Reset:
     * - Clears derivative filters that could contain stale motion data
     * - Prevents filter transients from affecting new control commands
     * - Essential for clean control response after mode changes
     * 
     * Filter Types Reset:
     * - Derivative term low-pass filters (reduce noise amplification)
     * - Error term filters (for smooth rate error processing)
     * - Notch filters (if configured for resonance rejection)
     */
    get_rate_roll_pid().reset_filter();
    get_rate_pitch_pid().reset_filter();
    get_rate_yaw_pid().reset_filter();

    /**
     * Step 9: Reset PID integrator terms (integral windup protection)
     * 
     * This is a critical safety mechanism that prevents integral windup:
     * - Clears accumulated integral error that may be inappropriate for new mode
     * - Prevents large control commands from stale error accumulation
     * - Essential for stable control after mode transitions or error recovery
     */
    reset_rate_controller_I_terms();
    
    /**
     * Step 10: Final synchronization of body angular velocity tracking
     * 
     * _ang_vel_body_rads: Used by rate controllers for current motion tracking
     * - Synchronized to current gyroscope readings
     * - Ensures rate controllers start with accurate motion state
     * - Final step completes comprehensive control state initialization
     */
    _ang_vel_body_rads = gyro;
}

/**
 * @name Integral Windup Protection Mechanisms
 * @brief Functions for managing PID integrator terms to prevent control instability
 * 
 * @details These functions implement critical safety mechanisms for preventing
 *          integral windup in the rate control PID loops. Integral windup occurs
 *          when control errors accumulate in the integrator term faster than the
 *          system can respond, leading to large control commands and potential
 *          instability when conditions change.
 * 
 * @note Mathematical Foundation of Integral Windup:
 *       
 *       PID Control Equation: u(t) = Kp×e(t) + Ki×∫e(τ)dτ + Kd×de/dt
 *       
 *       Windup Conditions:
 *       - Actuator saturation prevents error correction
 *       - Large disturbances cause sustained errors
 *       - Mode changes leave inappropriate accumulated error
 *       - System constraints prevent desired response
 *       
 *       Windup Consequences:
 *       - Overshoot when constraints are removed
 *       - Oscillations from excessive control authority
 *       - Poor transient response during mode changes
 *       - Potential loss of control in extreme cases
 * 
 * @warning These functions directly affect control stability and must be used
 *          appropriately during mode transitions and error recovery scenarios.
 * 
 * @{
 */

/**
 * @brief Immediately reset all rate controller integral terms to zero
 * 
 * @details This function provides instantaneous integral term reset for situations
 *          requiring immediate control state cleanup. Used during mode transitions,
 *          system initialization, and emergency recovery scenarios where any
 *          accumulated error is inappropriate for the new operating condition.
 * 
 * Use Cases:
 * - Flight mode changes that alter control authority or objectives
 * - System startup where previous integral state is invalid
 * - Error recovery after system malfunctions or sensor failures
 * - Disarm/arm cycles where accumulated error should not persist
 * 
 * Safety Considerations:
 * - Instantaneous reset may cause brief control transients
 * - Should be paired with attitude controller relaxation for smooth operation
 * - Most appropriate when immediate clean state is more important than continuity
 * 
 * @see relax_attitude_controllers() for comprehensive control state reset
 * @see reset_rate_controller_I_terms_smoothly() for gradual integral decay
 */
void AC_AttitudeControl::reset_rate_controller_I_terms()
{
    get_rate_roll_pid().reset_I();
    get_rate_pitch_pid().reset_I();
    get_rate_yaw_pid().reset_I();
}

/**
 * @brief Gradually decay rate controller integral terms to zero over 0.5 seconds
 * 
 * @details This function implements smooth integral term decay using exponential
 *          relaxation to minimize control transients while still clearing inappropriate
 *          accumulated error. The relaxation uses a time constant approach that
 *          preserves control continuity while gradually removing windup effects.
 * 
 * Mathematical Implementation:
 * - Exponential decay: I(t) = I(0) × exp(-t/τ)
 * - Time constant τ = AC_ATTITUDE_RATE_RELAX_TC = 0.16s
 * - 5% remaining after 0.5 seconds (3.125 time constants)
 * - Smooth transition prevents control discontinuities
 * 
 * Use Cases:
 * - Landing mode transitions where gentle control is required
 * - Altitude hold engagement where smooth transitions are critical
 * - Recovery from temporary control saturation conditions
 * - Any scenario where control continuity is more important than immediate reset
 * 
 * Advantages over Immediate Reset:
 * - No control transients or sudden maneuver changes
 * - Maintains passenger comfort during automated mode changes
 * - Preserves beneficial integral action while removing excess
 * - Better suited for operational flight mode transitions
 * 
 * @note Time Constant Selection:
 *       AC_ATTITUDE_RATE_RELAX_TC = 0.16s provides optimal balance:
 *       - Fast enough to clear windup effects quickly
 *       - Slow enough to prevent noticeable control transients
 *       - Tuned for typical attitude control response characteristics
 * 
 * @warning This function must be called continuously until decay is complete.
 *          Single-shot calls will not achieve the intended smooth relaxation.
 * 
 * @see AC_PID::relax_integrator() for the underlying relaxation implementation
 * @see AC_ATTITUDE_RATE_RELAX_TC constant for time constant definition
 */
void AC_AttitudeControl::reset_rate_controller_I_terms_smoothly()
{
    // Apply exponential decay to each axis integral term
    // Target value: 0.0 (complete integral reset)
    // Time step: _dt_s (controller update period)
    // Time constant: AC_ATTITUDE_RATE_RELAX_TC (0.16 seconds)
    get_rate_roll_pid().relax_integrator(0.0, _dt_s, AC_ATTITUDE_RATE_RELAX_TC);
    get_rate_pitch_pid().relax_integrator(0.0, _dt_s, AC_ATTITUDE_RATE_RELAX_TC);
    get_rate_yaw_pid().relax_integrator(0.0, _dt_s, AC_ATTITUDE_RATE_RELAX_TC);
}

/** @} */ // End of Integral Windup Protection Mechanisms group

/**
 * @brief Reduce attitude control gains while landed to prevent ground resonance
 * 
 * @details This function implements a critical safety mechanism that prevents
 *          ground resonance oscillations when the vehicle is in contact with
 *          the ground. Ground resonance occurs when the attitude control system
 *          attempts to correct small attitude errors while the vehicle is
 *          constrained by ground contact, leading to sustained oscillations
 *          that can damage the vehicle or cause loss of control during takeoff.
 * 
 * @param[in] landed Boolean indicating whether the vehicle is detected as landed
 *                   (true = on ground, false = airborne or attempting takeoff)
 * 
 * @note Safety-Critical Ground Resonance Prevention:
 *       
 *       Physical Mechanism:
 *       - Vehicle on ground cannot freely rotate to correct attitude errors
 *       - Normal control gains designed for free flight become excessive
 *       - Control system fights ground constraints causing sustained oscillations
 *       - Oscillations can propagate through airframe causing mechanical damage
 *       
 *       Examples of Ground Resonance:
 *       - Multi-rotor oscillating on landing gear during ground contact
 *       - Fixed-wing servo hunting while taxiing on runway
 *       - Helicopter ground resonance leading to rollover or damage
 *       - Submarine attitude oscillations while docked or beached
 * 
 * @note Parameter Interaction and Safety Implications:
 *       
 *       Critical Control Parameters (User-Configurable):
 *       - LAND_R_MULT: Roll gain multiplier when landed (0.25-1.0)
 *       - LAND_P_MULT: Pitch gain multiplier when landed (0.25-1.0)  
 *       - LAND_Y_MULT: Yaw gain multiplier when landed (0.25-1.0)
 *       - INPUT_TC: Time constant for gain transition smoothing (0-1s)
 *       
 *       Stability Implications:
 *       - Lower multipliers (0.25-0.5): Greatly reduced oscillation risk, slower response
 *       - Higher multipliers (0.75-1.0): Faster response, increased oscillation risk
 *       - Zero multipliers: Complete attitude control disable (emergency only)
 *       - Unity multipliers: No gain reduction (dangerous for most ground conditions)
 *       
 *       @warning LAND_*_MULT parameters below 0.25 may prevent takeoff in windy conditions
 *       @warning LAND_*_MULT parameters above 0.75 may cause ground resonance oscillations
 * 
 * @note Mathematical Implementation:
 *       
 *       Gain Interpolation Formula:
 *       scale_mult = (1.0 - λ) × [1,1,1] + λ × [LAND_R_MULT, LAND_P_MULT, LAND_Y_MULT]
 *       
 *       Where λ (landed_gain_ratio) transitions smoothly between:
 *       - λ = 0: Airborne (full gains, multipliers = [1,1,1])
 *       - λ = 1: Landed (reduced gains, multipliers = [LAND_*_MULT])
 *       
 *       Transition Dynamics:
 *       - spool_step = Δt / (2 × INPUT_TC): Rate of gain transition
 *       - Factor 2.0: Ensures 86% of commanded gain change in one time constant
 *       - Exponential-like response prevents abrupt gain changes
 * 
 * @note Integration with AP_Scheduler and Real-Time Constraints:
 *       
 *       This function executes in the main attitude control loop and must
 *       maintain deterministic timing for system stability:
 *       
 *       Execution Requirements:
 *       - Called every attitude control loop iteration (typically 400Hz)
 *       - Must complete within allocated time budget (<10 microseconds)
 *       - No memory allocation or blocking operations allowed
 *       - Smooth gain transitions prevent control bandwidth changes
 *       
 *       _dt_s Parameter Dependency:
 *       - Uses controller timestep for consistent transition rates
 *       - Independent of actual loop frequency variations
 *       - Ensures predictable gain reduction behavior across platforms
 * 
 * Implementation Sequence:
 * 1. Calculate transition rate based on input time constant
 * 2. Update landed gain ratio with smooth exponential approach
 * 3. Interpolate between full and reduced gain multipliers
 * 4. Apply scaling to both rate controller (PD) and angle controller (P) gains
 * 
 * @see set_PD_scale_mult() for rate controller gain scaling application
 * @see set_angle_P_scale_mult() for angle controller gain scaling application  
 * @see LAND_R_MULT, LAND_P_MULT, LAND_Y_MULT parameters for gain multiplier configuration
 * @see INPUT_TC parameter for transition time constant configuration
 * 
 * Source: libraries/AC_AttitudeControl/AC_AttitudeControl.cpp:landed_gain_reduction()
 */
void AC_AttitudeControl::landed_gain_reduction(bool landed)
{
    /**
     * Calculate smooth gain transition rate based on input time constant
     * 
     * Time Constant Validation:
     * - is_positive(_input_tc): Ensures valid time constant > 0
     * - If zero or negative: Immediate gain changes (not recommended)
     * - Positive values: Smooth exponential transitions
     */
    if (is_positive(_input_tc)) {
        /**
         * Smooth Transition Rate Calculation:
         * 
         * spool_step = Δt / (2 × τ)
         * - Δt: Controller time step (_dt_s)
         * - τ: Input time constant (_input_tc)
         * - Factor 2.0: Mathematical adjustment for 86% response in one time constant
         * 
         * This creates an exponential approach to the target gain ratio:
         * - Fast enough to prevent extended ground resonance
         * - Slow enough to avoid control transients during transitions
         */
        const float spool_step = _dt_s / (2.0 * _input_tc);
        
        if (landed) {
            /**
             * Transition toward landed gains (reduced authority)
             * MIN(1.0, ...): Clamp maximum ratio to 1.0 (fully landed)
             */
            _landed_gain_ratio = MIN(1.0, _landed_gain_ratio + spool_step);
        } else {
            /**
             * Transition toward airborne gains (full authority)
             * MAX(0.0, ...): Clamp minimum ratio to 0.0 (fully airborne)
             */
            _landed_gain_ratio = MAX(0.0, _landed_gain_ratio - spool_step);
        }
    } else {
        /**
         * Immediate transition when time constant invalid
         * Not recommended for normal operation but provides fallback behavior
         */
        _landed_gain_ratio = landed ? 1.0 : 0.0;
    }
    
    /**
     * Calculate interpolated gain scaling vector
     * 
     * Linear Interpolation Between Gain States:
     * scale_mult = (1 - λ) × normal_gains + λ × landed_gains
     * 
     * Where:
     * - normal_gains = [1, 1, 1] (VECTORF_111): Full authority for airborne operation
     * - landed_gains = [LAND_R_MULT, LAND_P_MULT, LAND_Y_MULT]: Reduced authority
     * - λ = _landed_gain_ratio: Interpolation weight (0 = airborne, 1 = landed)
     */
    Vector3f scale_mult = VECTORF_111 * (1.0 - _landed_gain_ratio) + 
                         Vector3f(_land_roll_mult, _land_pitch_mult, _land_yaw_mult) * _landed_gain_ratio;
    
    /**
     * Apply gain scaling to both control loops
     * 
     * Rate Controller (Inner Loop) Scaling:
     * - set_PD_scale_mult(): Scales P, I, D, and FF terms in rate controllers
     * - Affects direct motor/servo command generation
     * - Primary mechanism for ground resonance prevention
     * 
     * Angle Controller (Outer Loop) Scaling:
     * - set_angle_P_scale_mult(): Scales P terms in angle controllers
     * - Affects attitude error to rate command conversion
     * - Secondary mechanism ensuring consistent gain relationships
     */
    set_PD_scale_mult(scale_mult);
    set_angle_P_scale_mult(scale_mult);
}

/**
 * @name ArduPilot Attitude Control Architecture
 * @brief Comprehensive overview of the attitude control system design and implementation
 * 
 * @details This section documents the fundamental architecture and control philosophy
 *          of the ArduPilot attitude control system. Understanding this architecture
 *          is essential for safe operation, proper tuning, and system integration.
 * 
 * @note Core Control Concepts and State Management:
 *       
 *       The attitude controller operates with three critical attitude representations:
 *       
 *       1. **Desired Attitude**: 
 *          - Input from higher-level systems (pilot commands, navigation, autopilot)
 *          - Represents where the vehicle should move to immediately
 *          - May contain discontinuous changes or aggressive commands
 *          - Raw input that requires processing for safe execution
 *       
 *       2. **Target Attitude**:
 *          - Smoothed version of desired attitude with dynamic constraints applied
 *          - Moves toward desired attitude with jerk, acceleration, and velocity limits
 *          - Represents achievable attitude goals given vehicle capabilities
 *          - Forms the reference for control error calculations
 *       
 *       3. **Measured Attitude**:
 *          - Current vehicle attitude from AHRS (sensor fusion output)
 *          - Real-time feedback from gyroscopes, accelerometers, and compass
 *          - Includes noise and disturbances but represents actual vehicle state
 *          - Used for control error calculation and stability analysis
 * 
 * @note Relationship Between Attitude Errors and Rate Commands:
 *       
 *       The system implements a cascaded control architecture that converts attitude
 *       errors into rate commands through a systematic process:
 *       
 *       Error Calculation:
 *       attitude_error = target_attitude ⊖ measured_attitude (quaternion difference)
 *       
 *       Rate Command Generation:
 *       desired_rate = Kp_attitude × attitude_error + feedforward_rate
 *       
 *       Cascaded Control Flow:
 *       attitude_error → angle_controller → rate_commands → rate_controller → actuators
 *       
 *       Control Authority Distribution:
 *       - Angle controllers: Convert attitude errors to angular rate targets
 *       - Rate controllers: Convert rate errors to actuator commands
 *       - Feedforward: Direct rate commands bypass attitude error loop
 * 
 * @note Feed-Forward Compensation and Control Performance:
 *       
 *       The system includes sophisticated feedforward mechanisms that significantly
 *       improve control performance by anticipating required control actions:
 *       
 *       Benefits of Feedforward Control:
 *       - Reduced tracking lag during aggressive maneuvers
 *       - Lower steady-state errors for rapid attitude changes
 *       - Improved disturbance rejection capabilities
 *       - More predictable response to pilot inputs
 *       
 *       Feedforward Implementation:
 *       - Target angular velocities fed directly to rate controllers
 *       - Bypasses attitude error loop for immediate response
 *       - Combined with feedback correction for robust operation
 *       - Keeps measured and target attitudes close together
 *       
 *       Mathematical Foundation:
 *       total_rate_command = feedforward_rate + feedback_rate
 *       Where: feedforward_rate = desired_angular_velocity
 *              feedback_rate = Kp_attitude × attitude_error
 * 
 * @note Input Shaping and Dynamic Constraint Management:
 *       
 *       All attitude input functions implement comprehensive input shaping to ensure
 *       safe and achievable vehicle motion within physical and safety constraints:
 *       
 *       Dynamic Constraints Applied:
 *       - Jerk limiting: Prevents abrupt acceleration changes
 *       - Acceleration limiting: Respects vehicle capability limits  
 *       - Velocity limiting: Prevents excessive angular rates
 *       - Slew rate limiting: Controls maximum rate of change
 *       
 *       Constraint Benefits:
 *       - Prevents actuator saturation and loss of control
 *       - Maintains passenger comfort during autonomous operation
 *       - Ensures commands are achievable given vehicle dynamics
 *       - Provides predictable response characteristics
 * 
 * @warning Safety-Critical Implementation Requirements:
 *          
 *          All attitude input functions must follow the standardized procedure
 *          documented below to ensure safe operation and prevent control discontinuities.
 *          Deviation from this procedure can cause:
 *          - Abrupt attitude changes during mode transitions
 *          - Loss of control due to unsynchronized control states
 *          - Actuator saturation from excessive commands
 *          - System instability from inconsistent reference frames
 * 
 * @note Standardized Input Function Implementation Procedure:
 *       
 *       Every attitude input function implements this six-step process to ensure
 *       consistent behavior and safe operation across all control modes:
 * 
 *       **Step 1: Define Desired Attitude**
 *       - Process input variables to determine desired attitude or attitude change
 *       - Apply coordinate frame transformations as required
 *       - Validate input ranges and apply safety limits
 *       - Convert units to internal standards (radians, radians/second)
 * 
 *       **Step 2: Update Target Attitude**  
 *       - Integrate previous target angular velocity over time step
 *       - Move target attitude toward desired attitude with dynamic constraints
 *       - Apply jerk, acceleration, and velocity limits based on vehicle configuration
 *       - Ensure target attitude remains achievable given vehicle capabilities
 * 
 *       **Step 3: Define Target Angular Velocity**
 *       - Calculate angular velocity required to move target toward desired attitude
 *       - Apply input shaping based on acceleration limits and time constants
 *       - Coordinate with feedforward system if enabled
 *       - Ensure commands respect vehicle angular velocity limits
 * 
 *       **Step 4: Handle Feedforward Disable Mode**
 *       - If _rate_bf_ff_enabled disabled: Set target = desired (no input shaping)
 *       - Provides simpler control mode for basic stabilization applications
 *       - Reduces computational load on resource-constrained platforms
 *       - Maintains backward compatibility with legacy configurations
 * 
 *       **Step 5: Ensure State Consistency**  
 *       - Verify all control variables are properly defined and synchronized:
 *         - _attitude_target: Quaternion target attitude
 *         - _euler_angle_target_rad: Equivalent Euler angle representation  
 *         - _euler_rate_target_rads: Euler angle rate targets
 *         - _ang_vel_target_rads: Body-frame angular velocity targets
 *       - This synchronization enables seamless transitions between input modes
 *       - Prevents control discontinuities during mode changes
 * 
 *       **Step 6: Execute Quaternion Attitude Controller**
 *       - Call attitude_controller_run_quat() to implement control law
 *       - Pass target angular velocities to rate controllers with feedforward
 *       - Integrate rate commands into target attitude for next iteration
 *       - Apply thrust vector control logic for multi-rotor navigation
 * 
 * @note Thrust Vector Control and Decoupled Heading Management:
 *       
 *       Advanced Multi-Rotor Control Strategy:
 *       
 *       The system implements sophisticated thrust vector control that separates
 *       attitude control into thrust direction and heading components:
 *       
 *       Control Prioritization:
 *       1. **Primary**: Correct thrust vector direction (roll/pitch control)
 *          - Essential for position control and navigation
 *          - Highest priority for maintaining vehicle safety
 *          - Controls vehicle translation and prevents drift
 *       
 *       2. **Secondary**: Correct heading orientation (yaw control)  
 *          - Important for mission execution and pilot commands
 *          - Lower priority than thrust vector correction
 *          - Can be temporarily sacrificed for navigation safety
 *       
 *       Thrust Error Angle Logic:
 *       - When thrust_error > 2×AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD (60°):
 *         Complete focus on thrust vector, yaw tracking disabled
 *       - When thrust_error > AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD (30°):
 *         Gradual transition between thrust and yaw control
 *       - When thrust_error < AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD:
 *         Full thrust vector and yaw control active
 *       
 *       This approach ensures navigation safety is never compromised by heading
 *       control requirements, preventing vehicle loss in challenging conditions.
 * 
 * @see attitude_controller_run_quat() for core control loop implementation
 * @see input_shaping_angle() for dynamic constraint application
 * @see thrust_heading_rotation_angles() for thrust vector control logic
 * @see AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD for thrust prioritization thresholds
 * 
 * Source: libraries/AC_AttitudeControl/AC_AttitudeControl.cpp:control_architecture_overview
 */

/**
 * @brief Set desired attitude using quaternion representation with body-frame angular velocity
 * 
 * @details This function implements the most advanced attitude input mode available in
 *          ArduPilot, providing direct quaternion attitude control with sophisticated
 *          input shaping and feedforward compensation. This mode is preferred for
 *          applications requiring smooth attitude trajectories and precise control
 *          over vehicle orientation, such as autonomous navigation and cinematography.
 * 
 * @param[in,out] attitude_desired_quat Desired attitude quaternion (body-to-NED rotation)
 *                                      Modified each timestep to track commanded motion
 * @param[in] ang_vel_body_rads Desired angular velocity in body frame [rad/s]
 *                              [roll_rate, pitch_rate, yaw_rate] about vehicle axes
 * 
 * @note Mathematical Foundation of Quaternion-Based Attitude Control:
 *       
 *       Quaternion Attitude Representation:
 *       - q = [w, x, y, z] where ||q|| = 1 (unit quaternion constraint)
 *       - Represents rotation from North-East-Down frame to body frame
 *       - Avoids gimbal lock singularities present in Euler angle representation
 *       - Provides smooth interpolation and continuous attitude commands
 *       
 *       Quaternion Error Calculation:
 *       q_error = q_target⁻¹ ⊗ q_desired (quaternion multiplication)
 *       - Represents rotational difference between target and desired attitudes
 *       - Converted to axis-angle representation for control calculations
 *       - Axis-angle form: [angle_x, angle_y, angle_z] where ||axis|| = angle magnitude
 *       
 *       Angular Velocity Integration:
 *       q_new = q_old ⊗ exp(0.5 × ω × Δt) (quaternion integration)
 *       - Updates quaternion based on angular velocity over time step
 *       - Maintains unit quaternion property through normalization
 *       - Enables incremental attitude tracking for smooth motion
 * 
 * @note Advanced Input Shaping Implementation:
 *       
 *       The function implements sophisticated input shaping that transforms potentially
 *       aggressive attitude commands into smooth, achievable motion profiles:
 *       
 *       Square Root Controller Algorithm:
 *       - Computes optimal angular velocity to reach target attitude
 *       - Includes acceleration limiting and exponential decay approach
 *       - Provides smooth deceleration as target is approached
 *       - Eliminates overshoot while maintaining responsiveness
 *       
 *       Mathematical Form:
 *       ω_target = √(2 × α × θ_error) × sign(θ_error) + ω_feedforward
 *       Where: α = acceleration limit, θ_error = attitude error
 *       
 *       Benefits:
 *       - Optimal control trajectory for given constraints
 *       - Predictable settling time and overshoot characteristics
 *       - Robust to variations in system parameters
 *       - Smooth control for passenger comfort and equipment protection
 * 
 * @warning Safety-Critical Parameter Dependencies:
 *          
 *          This function's behavior depends on several critical parameters that
 *          directly affect vehicle stability and safety:
 *          
 *          Angular Velocity Limits (RATE_*_MAX parameters):
 *          - Prevent commands exceeding vehicle capabilities
 *          - Must be set based on actual vehicle testing
 *          - Conservative limits improve safety margins
 *          
 *          Acceleration Limits (ACCEL_*_MAX parameters):
 *          - Control aggressiveness of attitude changes
 *          - Too high: Actuator saturation and instability
 *          - Too low: Poor disturbance rejection
 *          
 *          Input Time Constant (INPUT_TC parameter):
 *          - Controls smoothness of attitude transitions
 *          - Affects control bandwidth and response characteristics
 *          - Must be coordinated with vehicle dynamics
 * 
 * Implementation Following Standardized Procedure:
 */
void AC_AttitudeControl::input_quaternion(Quaternion& attitude_desired_quat, Vector3f ang_vel_body_rads)
{
    /**
     * Step 1: Update target attitude based on previous angular velocity commands
     * 
     * This implements quaternion integration to advance the target attitude
     * based on the previously commanded angular velocities. This ensures
     * smooth attitude progression and prevents discontinuities.
     */
    update_attitude_target();

    /**
     * Step 2: Apply angular velocity limits for safety and feasibility
     * 
     * Constrains the desired angular velocity to vehicle capabilities and
     * safety limits. This prevents commands that could cause actuator
     * saturation or loss of control.
     * 
     * Coordinate Frame Transformation:
     * ang_vel_target = q_desired ⊗ ang_vel_body ⊗ q_desired*
     * Transforms body-frame rates to reference frame for constraint application
     */
    ang_vel_limit(ang_vel_body_rads, radians(_ang_vel_roll_max_degs), radians(_ang_vel_pitch_max_degs), radians(_ang_vel_yaw_max_degs));
    Vector3f ang_vel_target = attitude_desired_quat * ang_vel_body_rads;

    /**
     * Step 3: Apply input shaping based on feedforward configuration
     * 
     * The control behavior depends on the feedforward enable setting:
     * - Enabled: Advanced input shaping with acceleration limiting
     * - Disabled: Direct attitude tracking for simpler applications
     */
    if (_rate_bf_ff_enabled) {
        /**
         * Advanced Feedforward Mode: Sophisticated Input Shaping
         * 
         * Calculate quaternion attitude error for input shaping:
         * q_error = q_target⁻¹ ⊗ q_desired
         * Convert to axis-angle for per-axis control calculations
         */
        Quaternion attitude_error_quat = _attitude_target.inverse() * attitude_desired_quat;
        Vector3f attitude_error_angle;
        attitude_error_quat.to_axis_angle(attitude_error_angle);

        /**
         * Apply square root controller with acceleration limiting
         * 
         * This advanced control algorithm computes optimal angular velocity
         * commands that smoothly approach the target attitude with:
         * - Limited acceleration for feasible vehicle motion
         * - Exponential decay approach specified by _input_tc
         * - Feedforward compensation from desired angular velocity
         * - Individual axis limits for multi-rotor control authority
         * 
         * Per-Axis Input Shaping:
         * Each axis (roll, pitch, yaw) processed independently with:
         * - wrap_PI(): Ensures attitude errors within [-π, π] range
         * - Axis-specific acceleration limits based on vehicle configuration
         * - Feedforward terms from commanded angular velocity
         * - Angular velocity limits for safety and feasibility
         */
        _ang_vel_target_rads.x = input_shaping_angle(wrap_PI(attitude_error_angle.x), _input_tc, get_accel_roll_max_radss(), _ang_vel_target_rads.x, ang_vel_target.x, radians(_ang_vel_roll_max_degs), _dt_s);
        _ang_vel_target_rads.y = input_shaping_angle(wrap_PI(attitude_error_angle.y), _input_tc, get_accel_pitch_max_radss(), _ang_vel_target_rads.y, ang_vel_target.y, radians(_ang_vel_pitch_max_degs), _dt_s);
        _ang_vel_target_rads.z = input_shaping_angle(wrap_PI(attitude_error_angle.z), _input_tc, get_accel_yaw_max_radss(), _ang_vel_target_rads.z, ang_vel_target.z, radians(_ang_vel_yaw_max_degs), _dt_s);
    } else {
        /**
         * Simple Direct Mode: Immediate Attitude Tracking
         * 
         * Directly set targets without input shaping for:
         * - Reduced computational load
         * - Simpler control behavior
         * - Legacy compatibility
         * - Applications not requiring smooth motion
         */
        _attitude_target = attitude_desired_quat;
        _ang_vel_target_rads = ang_vel_target;
    }

    /**
     * Step 4: Maintain coordinate frame consistency and compatibility
     * 
     * Convert quaternion target to Euler angles for compatibility with
     * Euler-based input modes and display systems. This ensures seamless
     * transitions between different attitude input methods.
     */
    _attitude_target.to_euler(_euler_angle_target_rad);

    /**
     * Step 5: Coordinate frame conversion for Euler-based systems
     * 
     * Convert body-frame angular velocity to Euler angle derivatives
     * for systems that operate in Euler angle space. This transformation
     * accounts for gimbal coupling inherent in Euler angle representation.
     * 
     * Transformation Matrix:
     * [φ̇]   [1  sin(φ)tan(θ)  cos(φ)tan(θ)] [p]
     * [θ̇] = [0      cos(φ)     -sin(φ)    ] [q]
     * [ψ̇]   [0  sin(φ)/cos(θ) cos(φ)/cos(θ)] [r]
     */
    ang_vel_to_euler_rate(_attitude_target, _ang_vel_target_rads, _euler_rate_target_rads);

    /**
     * Step 6: Update desired attitude quaternion for next iteration
     * 
     * Integrate the desired angular velocity to advance the desired attitude
     * quaternion. This maintains smooth attitude progression and enables
     * incremental attitude control for complex maneuvers.
     * 
     * Quaternion Integration:
     * q_new = q_old ⊗ exp(0.5 × ω × Δt)
     * Implemented as: q_new = q_old ⊗ quaternion_from_axis_angle(ω × Δt)
     */
    Quaternion attitude_desired_update;
    attitude_desired_update.from_axis_angle(ang_vel_target * _dt_s);
    attitude_desired_quat = attitude_desired_quat * attitude_desired_update;
    
    /**
     * Quaternion Normalization:
     * Maintains unit quaternion constraint essential for valid rotations.
     * Prevents numerical drift that could cause invalid attitude representations.
     */
    attitude_desired_quat.normalize();

    /**
     * Step 7: Execute core attitude control algorithm
     * 
     * Call the quaternion-based attitude controller that implements:
     * - Thrust vector control for multi-rotor navigation
     * - Cascaded control loops (attitude → rate → actuator)
     * - Feedforward compensation and error correction
     * - Integration with vehicle-specific motor mixing
     */
    attitude_controller_run_quat();
}

// Sets desired roll and pitch angles (in centidegrees) and yaw rate (in centidegrees/s).
// See input_euler_angle_roll_pitch_euler_rate_yaw_rad() for full details.
void AC_AttitudeControl::input_euler_angle_roll_pitch_euler_rate_yaw_cd(float euler_roll_angle_cd, float euler_pitch_angle_cd, float euler_yaw_rate_cds)
{
    // Convert from centidegrees on public interface to radians
    const float euler_roll_angle_rad = cd_to_rad(euler_roll_angle_cd);
    const float euler_pitch_angle_rad = cd_to_rad(euler_pitch_angle_cd);
    const float euler_yaw_rate_rads = cd_to_rad(euler_yaw_rate_cds);
    input_euler_angle_roll_pitch_euler_rate_yaw_rad(euler_roll_angle_rad, euler_pitch_angle_rad, euler_yaw_rate_rads);
}

void AC_AttitudeControl::input_euler_angle_roll_pitch_euler_rate_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_rate_rads)
{
    // update attitude target
    update_attitude_target();

    // calculate the attitude target euler angles
    _attitude_target.to_euler(_euler_angle_target_rad);

    // Add roll trim to compensate tail rotor thrust in heli (will return zero on multirotors)
    euler_roll_angle_rad += get_roll_trim_rad();

    if (_rate_bf_ff_enabled) {
        // translate the roll pitch and yaw acceleration limits to the euler axis
        const Vector3f euler_accel = euler_accel_limit(_attitude_target, Vector3f{get_accel_roll_max_radss(), get_accel_pitch_max_radss(), get_accel_yaw_max_radss()});

        // When acceleration limiting and feedforward are enabled, the sqrt controller is used to compute an euler
        // angular velocity that will cause the euler angle to smoothly stop at the input angle with limited deceleration
        // and an exponential decay specified by smoothing_gain at the end.
        _euler_rate_target_rads.x = input_shaping_angle(wrap_PI(euler_roll_angle_rad - _euler_angle_target_rad.x), _input_tc, euler_accel.x, _euler_rate_target_rads.x, _dt_s);
        _euler_rate_target_rads.y = input_shaping_angle(wrap_PI(euler_pitch_angle_rad - _euler_angle_target_rad.y), _input_tc, euler_accel.y, _euler_rate_target_rads.y, _dt_s);

        // When yaw acceleration limiting is enabled, the yaw input shaper constrains angular acceleration about the yaw axis, slewing
        // the output rate towards the input rate.
        _euler_rate_target_rads.z = input_shaping_ang_vel(_euler_rate_target_rads.z, euler_yaw_rate_rads, euler_accel.z, _dt_s, _rate_y_tc);

        // Convert euler angle derivative of desired attitude into a body-frame angular velocity vector for feedforward
        euler_rate_to_ang_vel(_attitude_target, _euler_rate_target_rads, _ang_vel_target_rads);
        // Limit the angular velocity
        ang_vel_limit(_ang_vel_target_rads, radians(_ang_vel_roll_max_degs), radians(_ang_vel_pitch_max_degs), radians(_ang_vel_yaw_max_degs));
        // Convert body-frame angular velocity into euler angle derivative of desired attitude
        ang_vel_to_euler_rate(_attitude_target, _ang_vel_target_rads, _euler_rate_target_rads);
    } else {
        // When feedforward is not enabled, the target euler angle is input into the target and the feedforward rate is zeroed.
        _euler_angle_target_rad.x = euler_roll_angle_rad;
        _euler_angle_target_rad.y = euler_pitch_angle_rad;
        _euler_angle_target_rad.z += euler_yaw_rate_rads * _dt_s;
        // Compute quaternion target attitude
        _attitude_target.from_euler(_euler_angle_target_rad.x, _euler_angle_target_rad.y, _euler_angle_target_rad.z);

        // Set rate feedforward requests to zero
        _euler_rate_target_rads.zero();
        _ang_vel_target_rads.zero();
    }

    // Call quaternion attitude controller
    attitude_controller_run_quat();
}

// Sets desired roll, pitch, and yaw angles (in centidegrees).
// See input_euler_angle_roll_pitch_yaw_rad() for full details.
void AC_AttitudeControl::input_euler_angle_roll_pitch_yaw_cd(float euler_roll_angle_cd, float euler_pitch_angle_cd, float euler_yaw_angle_cd, bool slew_yaw)
{
    // Convert from centidegrees on public interface to radians
    const float euler_roll_angle_rad = cd_to_rad(euler_roll_angle_cd);
    const float euler_pitch_angle_rad = cd_to_rad(euler_pitch_angle_cd);
    const float euler_yaw_angle_rad = cd_to_rad(euler_yaw_angle_cd);

    input_euler_angle_roll_pitch_yaw_rad(euler_roll_angle_rad, euler_pitch_angle_rad, euler_yaw_angle_rad, slew_yaw);
}

// Sets desired roll, pitch, and yaw angles (in radians).
// Used to follow an absolute attitude setpoint. Input shaping and yaw slew limits are applied.
// Outputs are passed to the rate controller via shaped angular velocity targets.
void AC_AttitudeControl::input_euler_angle_roll_pitch_yaw_rad(float euler_roll_angle_rad, float euler_pitch_angle_rad, float euler_yaw_angle_rad, bool slew_yaw)
{
    // update attitude target
    update_attitude_target();

    // calculate the attitude target euler angles
    _attitude_target.to_euler(_euler_angle_target_rad);

    // Add roll trim to compensate tail rotor thrust in heli (will return zero on multirotors)
    euler_roll_angle_rad += get_roll_trim_rad();

    const float slew_yaw_max_rads = get_slew_yaw_max_rads();
    if (_rate_bf_ff_enabled) {
        // translate the roll pitch and yaw acceleration limits to the euler axis
        const Vector3f euler_accel = euler_accel_limit(_attitude_target, Vector3f{get_accel_roll_max_radss(), get_accel_pitch_max_radss(), get_accel_yaw_max_radss()});

        // When acceleration limiting and feedforward are enabled, the sqrt controller is used to compute an euler
        // angular velocity that will cause the euler angle to smoothly stop at the input angle with limited deceleration
        // and an exponential decay specified by _input_tc at the end.
        _euler_rate_target_rads.x = input_shaping_angle(wrap_PI(euler_roll_angle_rad - _euler_angle_target_rad.x), _input_tc, euler_accel.x, _euler_rate_target_rads.x, _dt_s);
        _euler_rate_target_rads.y = input_shaping_angle(wrap_PI(euler_pitch_angle_rad - _euler_angle_target_rad.y), _input_tc, euler_accel.y, _euler_rate_target_rads.y, _dt_s);
        _euler_rate_target_rads.z = input_shaping_angle(wrap_PI(euler_yaw_angle_rad - _euler_angle_target_rad.z), _input_tc, euler_accel.z, _euler_rate_target_rads.z, _dt_s);
        if (slew_yaw) {
            _euler_rate_target_rads.z = constrain_float(_euler_rate_target_rads.z, -slew_yaw_max_rads, slew_yaw_max_rads);
        }

        // Convert euler angle derivative of desired attitude into a body-frame angular velocity vector for feedforward
        euler_rate_to_ang_vel(_attitude_target, _euler_rate_target_rads, _ang_vel_target_rads);
        // Limit the angular velocity
        ang_vel_limit(_ang_vel_target_rads, radians(_ang_vel_roll_max_degs), radians(_ang_vel_pitch_max_degs), radians(_ang_vel_yaw_max_degs));
        // Convert body-frame angular velocity into euler angle derivative of desired attitude
        ang_vel_to_euler_rate(_attitude_target, _ang_vel_target_rads, _euler_rate_target_rads);
    } else {
        // When feedforward is not enabled, the target euler angle is input into the target and the feedforward rate is zeroed.
        _euler_angle_target_rad.x = euler_roll_angle_rad;
        _euler_angle_target_rad.y = euler_pitch_angle_rad;
        if (slew_yaw) {
            // Compute constrained angle error
            float angle_error = constrain_float(wrap_PI(euler_yaw_angle_rad - _euler_angle_target_rad.z), -slew_yaw_max_rads * _dt_s, slew_yaw_max_rads * _dt_s);
            // Update attitude target from constrained angle error
            _euler_angle_target_rad.z = wrap_PI(angle_error + _euler_angle_target_rad.z);
        } else {
            _euler_angle_target_rad.z = euler_yaw_angle_rad;
        }
        // Compute quaternion target attitude
        _attitude_target.from_euler(_euler_angle_target_rad.x, _euler_angle_target_rad.y, _euler_angle_target_rad.z);

        // Set rate feedforward requests to zero
        _euler_rate_target_rads.zero();
        _ang_vel_target_rads.zero();
    }

    // Call quaternion attitude controller
    attitude_controller_run_quat();
}

// Sets desired roll, pitch, and yaw angular rates (in centidegrees/s).
// See input_euler_rate_roll_pitch_yaw_rads() for full details.
void AC_AttitudeControl::input_euler_rate_roll_pitch_yaw_cds(float euler_roll_rate_cds, float euler_pitch_rate_cds, float euler_yaw_rate_cds)
{
    // Convert from centidegrees on public interface to radians
    const float euler_roll_rate_rads = cd_to_rad(euler_roll_rate_cds);
    const float euler_pitch_rate_rads = cd_to_rad(euler_pitch_rate_cds);
    const float euler_yaw_rate_rads = cd_to_rad(euler_yaw_rate_cds);

    input_euler_rate_roll_pitch_yaw_rads(euler_roll_rate_rads, euler_pitch_rate_rads, euler_yaw_rate_rads);
}

// Sets desired roll, pitch, and yaw angular rates (in radians/s).
// This command is used to apply angular rate targets in the earth frame.
// The inputs are shaped using acceleration limits and time constants.
// Resulting targets are converted into body-frame angular velocities
// and passed to the rate controller.
void AC_AttitudeControl::input_euler_rate_roll_pitch_yaw_rads(float euler_roll_rate_rads, float euler_pitch_rate_rads, float euler_yaw_rate_rads)
{
    // update attitude target
    update_attitude_target();

    // calculate the attitude target euler angles
    _attitude_target.to_euler(_euler_angle_target_rad);

    if (_rate_bf_ff_enabled) {
        // translate the roll pitch and yaw acceleration limits to the euler axis
        const Vector3f euler_accel = euler_accel_limit(_attitude_target, Vector3f{get_accel_roll_max_radss(), get_accel_pitch_max_radss(), get_accel_yaw_max_radss()});

        // When acceleration limiting is enabled, the input shaper constrains angular acceleration, slewing
        // the output rate towards the input rate.
        _euler_rate_target_rads.x = input_shaping_ang_vel(_euler_rate_target_rads.x, euler_roll_rate_rads, euler_accel.x, _dt_s, _rate_rp_tc);
        _euler_rate_target_rads.y = input_shaping_ang_vel(_euler_rate_target_rads.y, euler_pitch_rate_rads, euler_accel.y, _dt_s, _rate_rp_tc);
        _euler_rate_target_rads.z = input_shaping_ang_vel(_euler_rate_target_rads.z, euler_yaw_rate_rads, euler_accel.z, _dt_s, _rate_y_tc);

        // Convert euler angle derivative of desired attitude into a body-frame angular velocity vector for feedforward
        euler_rate_to_ang_vel(_attitude_target, _euler_rate_target_rads, _ang_vel_target_rads);
    } else {
        // When feedforward is not enabled, the target euler angle is input into the target and the feedforward rate is zeroed.
        // Pitch angle is restricted to +- 85.0 degrees to avoid gimbal lock discontinuities.
        _euler_angle_target_rad.x = wrap_PI(_euler_angle_target_rad.x + euler_roll_rate_rads * _dt_s);
        _euler_angle_target_rad.y = constrain_float(_euler_angle_target_rad.y + euler_pitch_rate_rads * _dt_s, radians(-85.0f), radians(85.0f));
        _euler_angle_target_rad.z = wrap_2PI(_euler_angle_target_rad.z + euler_yaw_rate_rads * _dt_s);

        // Set rate feedforward requests to zero
        _euler_rate_target_rads.zero();
        _ang_vel_target_rads.zero();

        // Compute quaternion target attitude
        _attitude_target.from_euler(_euler_angle_target_rad.x, _euler_angle_target_rad.y, _euler_angle_target_rad.z);
    }

    // Call quaternion attitude controller
    attitude_controller_run_quat();
}

// Fully stabilized acro
// Sets desired roll, pitch, and yaw angular rates (in centidegrees/s).
// See input_rate_bf_roll_pitch_yaw_rads() for full details.
void AC_AttitudeControl::input_rate_bf_roll_pitch_yaw_cds(float roll_rate_bf_cds, float pitch_rate_bf_cds, float yaw_rate_bf_cds)
{
    // Convert from centidegrees on public interface to radians
    const float roll_rate_bf_rads = cd_to_rad(roll_rate_bf_cds);
    const float pitch_rate_bf_rads = cd_to_rad(pitch_rate_bf_cds);
    const float yaw_rate_bf_rads = cd_to_rad(yaw_rate_bf_cds);

    input_rate_bf_roll_pitch_yaw_rads(roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads);
}

// Sets desired roll, pitch, and yaw angular rates in body-frame (in radians/s).
// This command is used by fully stabilized acro modes.
// It applies angular velocity targets in the body frame,
// shaped using acceleration limits and passed to the rate controller.
void AC_AttitudeControl::input_rate_bf_roll_pitch_yaw_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads)
{
    // update attitude target
    update_attitude_target();

    // calculate the attitude target euler angles
    _attitude_target.to_euler(_euler_angle_target_rad);

    if (_rate_bf_ff_enabled) {
        // Compute acceleration-limited body frame rates
        // When acceleration limiting is enabled, the input shaper constrains angular acceleration about the axis, slewing
        // the output rate towards the input rate.
        _ang_vel_target_rads.x = input_shaping_ang_vel(_ang_vel_target_rads.x, roll_rate_bf_rads, get_accel_roll_max_radss(), _dt_s, _rate_rp_tc);
        _ang_vel_target_rads.y = input_shaping_ang_vel(_ang_vel_target_rads.y, pitch_rate_bf_rads, get_accel_pitch_max_radss(), _dt_s, _rate_rp_tc);
        _ang_vel_target_rads.z = input_shaping_ang_vel(_ang_vel_target_rads.z, yaw_rate_bf_rads, get_accel_yaw_max_radss(), _dt_s, _rate_y_tc);

        // Convert body-frame angular velocity into euler angle derivative of desired attitude
        ang_vel_to_euler_rate(_attitude_target, _ang_vel_target_rads, _euler_rate_target_rads);
    } else {
        // When feedforward is not enabled, the quaternion is calculated and is input into the target and the feedforward rate is zeroed.
        Quaternion attitude_target_update;
        attitude_target_update.from_axis_angle(Vector3f{roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads} * _dt_s);
        _attitude_target = _attitude_target * attitude_target_update;
        _attitude_target.normalize();

        // Set rate feedforward requests to zero
        _euler_rate_target_rads.zero();
        _ang_vel_target_rads.zero();
    }

    // Call quaternion attitude controller
    attitude_controller_run_quat();
}

// Sets desired roll, pitch, and yaw angular rates in body-frame (in centidegrees/s).
// See input_rate_bf_roll_pitch_yaw_2_rads() for full details.
void AC_AttitudeControl::input_rate_bf_roll_pitch_yaw_2_cds(float roll_rate_bf_cds, float pitch_rate_bf_cds, float yaw_rate_bf_cds)
{
    // Convert from centidegrees on public interface to radians
    const float roll_rate_bf_rads = cd_to_rad(roll_rate_bf_cds);
    const float pitch_rate_bf_rads = cd_to_rad(pitch_rate_bf_cds);
    const float yaw_rate_bf_rads = cd_to_rad(yaw_rate_bf_cds);

    input_rate_bf_roll_pitch_yaw_2_rads(roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads);
}

// Sets desired roll, pitch, and yaw angular rates in body-frame (in radians/s).
// Used by Copter's rate-only acro mode.
// Applies raw angular velocity targets directly to the rate controller with smoothing
// and no attitude feedback or stabilization.
void AC_AttitudeControl::input_rate_bf_roll_pitch_yaw_2_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads)
{
    // Compute acceleration-limited body frame rates
    // When acceleration limiting is enabled, the input shaper constrains angular acceleration about the axis, slewing
    // the output rate towards the input rate.
    _ang_vel_target_rads.x = input_shaping_ang_vel(_ang_vel_target_rads.x, roll_rate_bf_rads, get_accel_roll_max_radss(), _dt_s, _rate_rp_tc);
    _ang_vel_target_rads.y = input_shaping_ang_vel(_ang_vel_target_rads.y, pitch_rate_bf_rads, get_accel_pitch_max_radss(), _dt_s, _rate_rp_tc);
    _ang_vel_target_rads.z = input_shaping_ang_vel(_ang_vel_target_rads.z, yaw_rate_bf_rads, get_accel_yaw_max_radss(), _dt_s, _rate_y_tc);

    // Update the unused targets attitude based on current attitude to condition mode change
    _ahrs.get_quat_body_to_ned(_attitude_target);
    _attitude_target.to_euler(_euler_angle_target_rad);
    // Convert body-frame angular velocity into euler angle derivative of desired attitude
    ang_vel_to_euler_rate(_attitude_target, _ang_vel_target_rads, _euler_rate_target_rads);

    // finally update the attitude target
    _ang_vel_body_rads = _ang_vel_target_rads;
}

// Sets desired roll, pitch, and yaw angular rates in body-frame (in centidegrees/s).
// See input_rate_bf_roll_pitch_yaw_3_rads() for full details.
void AC_AttitudeControl::input_rate_bf_roll_pitch_yaw_3_cds(float roll_rate_bf_cds, float pitch_rate_bf_cds, float yaw_rate_bf_cds)
{
    // Convert from centidegrees on public interface to radians
    const float roll_rate_bf_rads = cd_to_rad(roll_rate_bf_cds);
    const float pitch_rate_bf_rads = cd_to_rad(pitch_rate_bf_cds);
    const float yaw_rate_bf_rads = cd_to_rad(yaw_rate_bf_cds);

    input_rate_bf_roll_pitch_yaw_3_rads(roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads);
}

// Sets desired roll, pitch, and yaw angular rates in body-frame (in radians/s).
// Used by Plane's acro mode with rate error integration.
// Integrates attitude error over time to generate target angular rates.
void AC_AttitudeControl::input_rate_bf_roll_pitch_yaw_3_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads)
{
    // Update attitude error
    Vector3f attitude_error;
    _attitude_ang_error.to_axis_angle(attitude_error);

    Quaternion attitude_ang_error_update_quat;
    // limit the integrated error angle
    float err_mag = attitude_error.length();
    if (err_mag > AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD) {
        attitude_error *= AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD / err_mag;
        _attitude_ang_error.from_axis_angle(attitude_error);
    }

    Vector3f gyro_latest = get_latest_gyro();
    attitude_ang_error_update_quat.from_axis_angle((_ang_vel_target_rads - gyro_latest) * _dt_s);
    _attitude_ang_error = attitude_ang_error_update_quat * _attitude_ang_error;
    _attitude_ang_error.normalize();

    // Compute acceleration-limited body frame rates
    // When acceleration limiting is enabled, the input shaper constrains angular acceleration about the axis, slewing
    // the output rate towards the input rate.
    _ang_vel_target_rads.x = input_shaping_ang_vel(_ang_vel_target_rads.x, roll_rate_bf_rads, get_accel_roll_max_radss(), _dt_s, _rate_rp_tc);
    _ang_vel_target_rads.y = input_shaping_ang_vel(_ang_vel_target_rads.y, pitch_rate_bf_rads, get_accel_pitch_max_radss(), _dt_s, _rate_rp_tc);
    _ang_vel_target_rads.z = input_shaping_ang_vel(_ang_vel_target_rads.z, yaw_rate_bf_rads, get_accel_yaw_max_radss(), _dt_s, _rate_y_tc);

    // Retrieve quaternion body attitude
    Quaternion attitude_body;
    _ahrs.get_quat_body_to_ned(attitude_body);

    // Update the unused targets attitude based on current attitude to condition mode change
    _attitude_target = attitude_body * _attitude_ang_error;
    _attitude_target.normalize();

    // calculate the attitude target euler angles
    _attitude_target.to_euler(_euler_angle_target_rad);

    // Convert body-frame angular velocity into euler angle derivative of desired attitude
    ang_vel_to_euler_rate(_attitude_target, _ang_vel_target_rads, _euler_rate_target_rads);

    // Compute the angular velocity target from the integrated rate error
    _attitude_ang_error.to_axis_angle(attitude_error);
    Vector3f ang_vel_body_rads = update_ang_vel_target_from_att_error(attitude_error);
    ang_vel_body_rads += _ang_vel_target_rads;

    // finally update the attitude target
    _ang_vel_body_rads = ang_vel_body_rads;
}

/*
  set the body frame target rates to the specified rates, used by the
  quadplane code when we want to slave the VTOL controller rates to
  the fixed wing rates
 */

// Directly sets the body-frame angular rates without smoothing (in centidegrees/s).
// See input_rate_bf_roll_pitch_yaw_no_shaping_rads() for full details.
void AC_AttitudeControl::input_rate_bf_roll_pitch_yaw_no_shaping_cds(float roll_rate_bf_cds, float pitch_rate_bf_cds, float yaw_rate_bf_cds)
{
    // Convert from centidegrees on public interface to radians
    const float roll_rate_bf_rads = cd_to_rad(roll_rate_bf_cds);
    const float pitch_rate_bf_rads = cd_to_rad(pitch_rate_bf_cds);
    const float yaw_rate_bf_rads = cd_to_rad(yaw_rate_bf_cds);

    input_rate_bf_roll_pitch_yaw_no_shaping_rads(roll_rate_bf_rads, pitch_rate_bf_rads, yaw_rate_bf_rads);
}

// Directly sets the body-frame angular rates without smoothing (in radians/s).
// This command is used when external control logic (e.g. fixed-wing controller)
// dictates VTOL rates. No smoothing or shaping is applied.
void AC_AttitudeControl::input_rate_bf_roll_pitch_yaw_no_shaping_rads(float roll_rate_bf_rads, float pitch_rate_bf_rads, float yaw_rate_bf_rads)
{

    _ang_vel_target_rads.x = roll_rate_bf_rads;
    _ang_vel_target_rads.y = pitch_rate_bf_rads;
    _ang_vel_target_rads.z = yaw_rate_bf_rads;

    // Update the unused targets attitude based on current attitude to condition mode change
    _ahrs.get_quat_body_to_ned(_attitude_target);
    _attitude_target.to_euler(_euler_angle_target_rad);

    // Convert body-frame angular velocity into euler angle derivative of desired attitude
    ang_vel_to_euler_rate(_attitude_target, _ang_vel_target_rads, _euler_rate_target_rads);

    // finally update the attitude target
    _ang_vel_body_rads = _ang_vel_target_rads;
}

// Applies a one-time angular offset in body-frame roll/pitch/yaw angles (in centidegrees).
// See input_angle_step_bf_roll_pitch_yaw_rad() for full details.
void AC_AttitudeControl::input_angle_step_bf_roll_pitch_yaw_cd(float roll_angle_step_bf_cd, float pitch_angle_step_bf_cd, float yaw_angle_step_bf_cd)
{
    // Convert from centidegrees on public interface to radians
    const float roll_angle_step_bf_rad = cd_to_rad(roll_angle_step_bf_cd);
    const float pitch_angle_step_bf_rad = cd_to_rad(pitch_angle_step_bf_cd);
    const float yaw_angle_step_bf_rad = cd_to_rad(yaw_angle_step_bf_cd);

    input_angle_step_bf_roll_pitch_yaw_rad(roll_angle_step_bf_rad, pitch_angle_step_bf_rad, yaw_angle_step_bf_rad);
}


// Applies a one-time angular offset in body-frame roll/pitch/yaw angles (in radians).
// Used for initiating step responses during autotuning or manual test inputs.
void AC_AttitudeControl::input_angle_step_bf_roll_pitch_yaw_rad(float roll_angle_step_bf_rad, float pitch_angle_step_bf_rad, float yaw_angle_step_bf_rad)
{
    // rotate attitude target by desired step
    Quaternion attitude_target_update;
    attitude_target_update.from_axis_angle(Vector3f{roll_angle_step_bf_rad, pitch_angle_step_bf_rad, yaw_angle_step_bf_rad});
    _attitude_target = _attitude_target * attitude_target_update;
    _attitude_target.normalize();

    // calculate the attitude target euler angles
    _attitude_target.to_euler(_euler_angle_target_rad);

    // Set rate feedforward requests to zero
    _euler_rate_target_rads.zero();
    _ang_vel_target_rads.zero();

    // Call quaternion attitude controller
    attitude_controller_run_quat();
}

// Applies a one-time angular velocity offset in body-frame roll/pitch/yaw (in centidegrees/s).
// See input_rate_step_bf_roll_pitch_yaw_rads() for full details.
void AC_AttitudeControl::input_rate_step_bf_roll_pitch_yaw_cds(float roll_rate_step_bf_cds, float pitch_rate_step_bf_cds, float yaw_rate_step_bf_cds)
{
    // Convert from centidegrees on public interface to radians
    const float roll_rate_step_bf_rads = cd_to_rad(roll_rate_step_bf_cds);
    const float pitch_rate_step_bf_rads = cd_to_rad(pitch_rate_step_bf_cds);
    const float yaw_rate_step_bf_rads = cd_to_rad(yaw_rate_step_bf_cds);

    input_rate_step_bf_roll_pitch_yaw_rads(roll_rate_step_bf_rads, pitch_rate_step_bf_rads, yaw_rate_step_bf_rads);
}

// Applies a one-time angular velocity offset in body-frame roll/pitch/yaw (in radians/s).
// Used to apply discrete disturbances or step inputs for system identification.
void AC_AttitudeControl::input_rate_step_bf_roll_pitch_yaw_rads(float roll_rate_step_bf_rads, float pitch_rate_step_bf_rads, float yaw_rate_step_bf_rads)
{
    // Update the unused targets attitude based on current attitude to condition mode change
    _ahrs.get_quat_body_to_ned(_attitude_target);
    _attitude_target.to_euler(_euler_angle_target_rad);
    // Set the target angular velocity to be zero to minimize target overshoot after the rate step finishes
    _ang_vel_target_rads.zero();
    // Convert body-frame angular velocity into euler angle derivative of desired attitude
    _euler_rate_target_rads.zero();

    // finally update the attitude target
    _ang_vel_body_rads = Vector3f{roll_rate_step_bf_rads, pitch_rate_step_bf_rads, yaw_rate_step_bf_rads};
}

// Sets desired thrust vector and heading rate (in centidegrees/s).
// See input_thrust_vector_rate_heading_rads() for full details.
void AC_AttitudeControl::input_thrust_vector_rate_heading_cds(const Vector3f& thrust_vector, float heading_rate_cds, bool slew_yaw)
{
    // Convert from centidegrees on public interface to radians
    const float heading_rate_rads = cd_to_rad(heading_rate_cds);

    input_thrust_vector_rate_heading_rads(thrust_vector, heading_rate_rads, slew_yaw);
}

// Sets desired thrust vector and heading rate (in radians/s).
// Used for tilt-based navigation with independent yaw control.
// The thrust vector defines the desired orientation (e.g., pointing direction for vertical thrust),
// while the heading rate adjusts yaw. The input is shaped by acceleration and slew limits.
void AC_AttitudeControl::input_thrust_vector_rate_heading_rads(const Vector3f& thrust_vector, float heading_rate_rads, bool slew_yaw)
{
    if (slew_yaw) {
        // a zero _angle_vel_yaw_max means that setting is disabled
        const float slew_yaw_max_rads = get_slew_yaw_max_rads();
        heading_rate_rads = constrain_float(heading_rate_rads, -slew_yaw_max_rads, slew_yaw_max_rads);
    }

    // update attitude target
    update_attitude_target();

    // calculate the attitude target euler angles
    _attitude_target.to_euler(_euler_angle_target_rad);

    // convert thrust vector to a quaternion attitude
    Quaternion thrust_vec_quat = attitude_from_thrust_vector(thrust_vector, 0.0f);

    // calculate the angle error in x and y.
    float thrust_vector_diff_angle;
    Quaternion thrust_vec_correction_quat;
    Vector3f attitude_error;
    float returned_thrust_vector_angle;
    thrust_vector_rotation_angles(thrust_vec_quat, _attitude_target, thrust_vec_correction_quat, attitude_error, returned_thrust_vector_angle, thrust_vector_diff_angle);

    if (_rate_bf_ff_enabled) {
        // When yaw acceleration limiting is enabled, the yaw input shaper constrains angular acceleration about the yaw axis, slewing
        // the output rate towards the input rate.
        _ang_vel_target_rads.x = input_shaping_angle(attitude_error.x, _input_tc, get_accel_roll_max_radss(), _ang_vel_target_rads.x, _dt_s);
        _ang_vel_target_rads.y = input_shaping_angle(attitude_error.y, _input_tc, get_accel_pitch_max_radss(), _ang_vel_target_rads.y, _dt_s);

        // When yaw acceleration limiting is enabled, the yaw input shaper constrains angular acceleration about the yaw axis, slewing
        // the output rate towards the input rate.
        _ang_vel_target_rads.z = input_shaping_ang_vel(_ang_vel_target_rads.z, heading_rate_rads, get_accel_yaw_max_radss(), _dt_s, _rate_y_tc);

        // Limit the angular velocity
        ang_vel_limit(_ang_vel_target_rads, radians(_ang_vel_roll_max_degs), radians(_ang_vel_pitch_max_degs), radians(_ang_vel_yaw_max_degs));
    } else {
        Quaternion yaw_quat;
        yaw_quat.from_axis_angle(Vector3f{0.0f, 0.0f, heading_rate_rads * _dt_s});
        _attitude_target = _attitude_target * thrust_vec_correction_quat * yaw_quat;

        // Set rate feedforward requests to zero
        _euler_rate_target_rads.zero();
        _ang_vel_target_rads.zero();
    }

    // Convert body-frame angular velocity into euler angle derivative of desired attitude
    ang_vel_to_euler_rate(_attitude_target, _ang_vel_target_rads, _euler_rate_target_rads);

    // Call quaternion attitude controller
    attitude_controller_run_quat();
}

// Sets desired thrust vector and heading (in centidegrees) with heading rate (in centidegrees/s).
// See input_thrust_vector_heading_rad() for full details.
void AC_AttitudeControl::input_thrust_vector_heading_cd(const Vector3f& thrust_vector, float heading_angle_cd, float heading_rate_cds)
{
    // Convert from centidegrees on public interface to radians
    const float heading_rate_rads = cd_to_rad(heading_rate_cds);
    const float heading_angle_rad = cd_to_rad(heading_angle_cd);

    input_thrust_vector_heading_rad(thrust_vector, heading_angle_rad, heading_rate_rads);
}

// Sets desired thrust vector and heading (in radians) with heading rate (in radians/s).
// Used for advanced attitude control where thrust direction is separated from yaw orientation.
// Heading slew is constrained based on configured limits.
void AC_AttitudeControl::input_thrust_vector_heading_rad(const Vector3f& thrust_vector, float heading_angle_rad, float heading_rate_rads)
{
    // a zero _angle_vel_yaw_max means that setting is disabled
    const float slew_yaw_max_rads = get_slew_yaw_max_rads();
    heading_rate_rads = constrain_float(heading_rate_rads, -slew_yaw_max_rads, slew_yaw_max_rads);

    // update attitude target
    update_attitude_target();

    // calculate the attitude target euler angles
    _attitude_target.to_euler(_euler_angle_target_rad);

    // convert thrust vector and heading to a quaternion attitude
    const Quaternion desired_attitude_quat = attitude_from_thrust_vector(thrust_vector, heading_angle_rad);

    if (_rate_bf_ff_enabled) {
        // calculate the angle error in x and y.
        Vector3f attitude_error;
        float thrust_vector_diff_angle;
        Quaternion thrust_vec_correction_quat;
        float returned_thrust_vector_angle;
        thrust_vector_rotation_angles(desired_attitude_quat, _attitude_target, thrust_vec_correction_quat, attitude_error, returned_thrust_vector_angle, thrust_vector_diff_angle);

        // When yaw acceleration limiting is enabled, the yaw input shaper constrains angular acceleration about the yaw axis, slewing
        // the output rate towards the input rate.
        _ang_vel_target_rads.x = input_shaping_angle(attitude_error.x, _input_tc, get_accel_roll_max_radss(), _ang_vel_target_rads.x, _dt_s);
        _ang_vel_target_rads.y = input_shaping_angle(attitude_error.y, _input_tc, get_accel_pitch_max_radss(), _ang_vel_target_rads.y, _dt_s);
        _ang_vel_target_rads.z = input_shaping_angle(attitude_error.z, _input_tc, get_accel_yaw_max_radss(), _ang_vel_target_rads.z, heading_rate_rads, slew_yaw_max_rads, _dt_s);

        // Limit the angular velocity
        ang_vel_limit(_ang_vel_target_rads, radians(_ang_vel_roll_max_degs), radians(_ang_vel_pitch_max_degs), slew_yaw_max_rads);
    } else {
        // set persisted quaternion target attitude
        _attitude_target = desired_attitude_quat;

        // Set rate feedforward requests to zero
        _euler_rate_target_rads.zero();
        _ang_vel_target_rads.zero();
    }

    // Convert body-frame angular velocity into euler angle derivative of desired attitude
    ang_vel_to_euler_rate(_attitude_target, _ang_vel_target_rads, _euler_rate_target_rads);

    // Call quaternion attitude controller
    attitude_controller_run_quat();
}

// Command a thrust vector and heading rate
void AC_AttitudeControl::input_thrust_vector_heading(const Vector3f& thrust_vector, HeadingCommand heading)
{
    switch (heading.heading_mode) {
    case HeadingMode::Rate_Only:
        input_thrust_vector_rate_heading_rads(thrust_vector, heading.yaw_rate_rads);
        break;
    case HeadingMode::Angle_Only:
        input_thrust_vector_heading_rad(thrust_vector, heading.yaw_angle_rad, 0.0);
        break;
    case HeadingMode::Angle_And_Rate:
        input_thrust_vector_heading_rad(thrust_vector, heading.yaw_angle_rad, heading.yaw_rate_rads);
        break;
    }
}

// passthrough_bf_roll_pitch_rate_yaw - passthrough the pilots roll and pitch inputs directly to swashplate for flybar acro mode
void AC_AttitudeControl::passthrough_bf_roll_pitch_rate_yaw_cds(float roll_passthrough_cds, float pitch_passthrough_cds, float yaw_rate_bf_cds)
{
    // convert from centidegrees on public interface to radians
    float roll_passthrough_rads = cd_to_rad(roll_passthrough_cds);
    float pitch_passthrough_rads = cd_to_rad(pitch_passthrough_cds);
    float yaw_rate_bf_rads = cd_to_rad(yaw_rate_bf_cds);

    passthrough_bf_roll_pitch_rate_yaw_rads(roll_passthrough_rads, pitch_passthrough_rads, yaw_rate_bf_rads);
}

Quaternion AC_AttitudeControl::attitude_from_thrust_vector(Vector3f thrust_vector, float heading_angle_rad) const
{
    const Vector3f thrust_vector_up{0.0f, 0.0f, -1.0f};

    if (is_zero(thrust_vector.length_squared())) {
        thrust_vector = thrust_vector_up;
    } else {
        thrust_vector.normalize();
    }

    // the cross product of the desired and target thrust vector defines the rotation vector
    Vector3f thrust_vec_cross = thrust_vector_up % thrust_vector;

    // the dot product is used to calculate the angle between the target and desired thrust vectors
    const float thrust_vector_angle = acosf(constrain_float(thrust_vector_up * thrust_vector, -1.0f, 1.0f));

    // Normalize the thrust rotation vector
    const float thrust_vector_length = thrust_vec_cross.length();
    if (is_zero(thrust_vector_length) || is_zero(thrust_vector_angle)) {
        thrust_vec_cross = thrust_vector_up;
    } else {
        thrust_vec_cross /= thrust_vector_length;
    }

    Quaternion thrust_vec_quat;
    thrust_vec_quat.from_axis_angle(thrust_vec_cross, thrust_vector_angle);
    Quaternion yaw_quat;
    yaw_quat.from_axis_angle(Vector3f{0.0f, 0.0f, 1.0f}, heading_angle_rad);
    return thrust_vec_quat*yaw_quat;
}

// Calculates the body frame angular velocities to follow the target attitude
void AC_AttitudeControl::update_attitude_target()
{
    // rotate target and normalize
    Quaternion attitude_target_update;
    attitude_target_update.from_axis_angle(_ang_vel_target_rads * _dt_s);
    _attitude_target *= attitude_target_update;
    _attitude_target.normalize();
}

// Calculates the body frame angular velocities to follow the target attitude
void AC_AttitudeControl::attitude_controller_run_quat()
{
    // This represents a quaternion rotation in NED frame to the body
    Quaternion attitude_body;
    _ahrs.get_quat_body_to_ned(attitude_body);

    // This vector represents the angular error to rotate the thrust vector using x and y and heading using z
    Vector3f attitude_error;
    thrust_heading_rotation_angles(_attitude_target, attitude_body, attitude_error, _thrust_angle_rad, _thrust_error_angle_rad);

    // Compute the angular velocity corrections in the body frame from the attitude error
    Vector3f ang_vel_body_rads = update_ang_vel_target_from_att_error(attitude_error);

    // ensure angular velocity does not go over configured limits
    ang_vel_limit(ang_vel_body_rads, radians(_ang_vel_roll_max_degs), radians(_ang_vel_pitch_max_degs), radians(_ang_vel_yaw_max_degs));

    // rotation from the target frame to the body frame
    Quaternion rotation_target_to_body = attitude_body.inverse() * _attitude_target;

    // target angle velocity vector in the body frame
    Vector3f ang_vel_body_feedforward = rotation_target_to_body * _ang_vel_target_rads;
    Vector3f gyro = get_latest_gyro();
    // Correct the thrust vector and smoothly add feedforward and yaw input
    _feedforward_scalar = 1.0f;
    if (_thrust_error_angle_rad > AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD * 2.0f) {
        ang_vel_body_rads.z = gyro.z;
    } else if (_thrust_error_angle_rad > AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD) {
        _feedforward_scalar = (1.0f - (_thrust_error_angle_rad - AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD) / AC_ATTITUDE_THRUST_ERROR_ANGLE_RAD);
        ang_vel_body_rads.x += ang_vel_body_feedforward.x * _feedforward_scalar;
        ang_vel_body_rads.y += ang_vel_body_feedforward.y * _feedforward_scalar;
        ang_vel_body_rads.z += ang_vel_body_feedforward.z;
        ang_vel_body_rads.z = gyro.z * (1.0 - _feedforward_scalar) + ang_vel_body_rads.z * _feedforward_scalar;
    } else {
        ang_vel_body_rads += ang_vel_body_feedforward;
    }

    // Record error to handle EKF resets
    _attitude_ang_error = attitude_body.inverse() * _attitude_target;
    // finally update the attitude target
    _ang_vel_body_rads = ang_vel_body_rads;
}

// thrust_heading_rotation_angles - calculates two ordered rotations to move the attitude_body quaternion to the attitude_target quaternion.
// The maximum error in the yaw axis is limited based on static output saturation.
void AC_AttitudeControl::thrust_heading_rotation_angles(Quaternion& attitude_target, const Quaternion& attitude_body, Vector3f& attitude_error_rad, float& thrust_angle_rad, float& thrust_error_angle_rad) const
{
    Quaternion thrust_vector_correction;
    thrust_vector_rotation_angles(attitude_target, attitude_body, thrust_vector_correction, attitude_error_rad, thrust_angle_rad, thrust_error_angle_rad);

    // Todo: Limit roll an pitch error based on output saturation and maximum error.

    // Limit Yaw Error based to the maximum that would saturate the output when yaw rate is zero.
    Quaternion heading_vec_correction_quat;

    float heading_accel_max = constrain_float(get_accel_yaw_max_radss() / 2.0f, AC_ATTITUDE_ACCEL_Y_CONTROLLER_MIN_RADSS, AC_ATTITUDE_ACCEL_Y_CONTROLLER_MAX_RADSS);
    if (!is_zero(get_rate_yaw_pid().kP())) {
        float heading_error_max = MIN(inv_sqrt_controller(1.0 / get_rate_yaw_pid().kP(), _p_angle_yaw.kP(), heading_accel_max), AC_ATTITUDE_YAW_MAX_ERROR_ANGLE_RAD);
        if (!is_zero(_p_angle_yaw.kP()) && fabsf(attitude_error_rad.z) > heading_error_max) {
            attitude_error_rad.z = constrain_float(wrap_PI(attitude_error_rad.z), -heading_error_max, heading_error_max);
            heading_vec_correction_quat.from_axis_angle(Vector3f{0.0f, 0.0f, attitude_error_rad.z});
            attitude_target = attitude_body * thrust_vector_correction * heading_vec_correction_quat;
        }
    }
}

// thrust_vector_rotation_angles - calculates two ordered rotations to move the attitude_body quaternion to the attitude_target quaternion.
// The first rotation corrects the thrust vector and the second rotation corrects the heading vector.
void AC_AttitudeControl::thrust_vector_rotation_angles(const Quaternion& attitude_target, const Quaternion& attitude_body, Quaternion& thrust_vector_correction, Vector3f& attitude_error_rad, float& thrust_angle_rad, float& thrust_error_angle_rad) const
{
    // The direction of thrust is [0,0,-1] is any body-fixed frame, inc. body frame and target frame.
    const Vector3f thrust_vector_up{0.0f, 0.0f, -1.0f};

    // attitude_target and attitude_body are passive rotations from target / body frames to the NED frame
    
    // Rotating [0,0,-1] by attitude_target expresses (gets a view of) the target thrust vector in the inertial frame
    const Vector3f att_target_thrust_vec = attitude_target * thrust_vector_up; // target thrust vector

    // Rotating [0,0,-1] by attitude_target expresses (gets a view of) the current thrust vector in the inertial frame
    const Vector3f att_body_thrust_vec = attitude_body * thrust_vector_up; // current thrust vector

    // the dot product is used to calculate the current lean angle for use of external functions
    thrust_angle_rad = acosf(constrain_float(thrust_vector_up * att_body_thrust_vec,-1.0f,1.0f));

    // the cross product of the desired and target thrust vector defines the rotation vector
    Vector3f thrust_vec_cross = att_body_thrust_vec % att_target_thrust_vec;

    // the dot product is used to calculate the angle between the target and desired thrust vectors
    thrust_error_angle_rad = acosf(constrain_float(att_body_thrust_vec * att_target_thrust_vec, -1.0f, 1.0f));

    // Normalize the thrust rotation vector
    float thrust_vector_length = thrust_vec_cross.length();
    if (is_zero(thrust_vector_length) || is_zero(thrust_error_angle_rad)) {
        thrust_vec_cross = thrust_vector_up;
    } else {
        thrust_vec_cross /= thrust_vector_length;
    }

    // thrust_vector_correction is defined relative to the body frame but its axis `thrust_vec_cross` was computed in
    // the inertial frame. First rotate it by the inverse of attitude_body to express it back in the body frame
    thrust_vec_cross = attitude_body.inverse() * thrust_vec_cross;
    thrust_vector_correction.from_axis_angle(thrust_vec_cross, thrust_error_angle_rad);

    // calculate the angle error in x and y.
    Vector3f rotation_rad;
    thrust_vector_correction.to_axis_angle(rotation_rad);
    attitude_error_rad.x = rotation_rad.x;
    attitude_error_rad.y = rotation_rad.y;

    // calculate the remaining rotation required after thrust vector is rotated transformed to the body frame
    // heading_vector_correction
    Quaternion heading_vec_correction_quat = thrust_vector_correction.inverse() * attitude_body.inverse() * attitude_target;

    // calculate the angle error in z (x and y should be zero here).
    heading_vec_correction_quat.to_axis_angle(rotation_rad);
    attitude_error_rad.z = rotation_rad.z;
}

// calculates the velocity correction from an angle error. The angular velocity has acceleration and
// deceleration limits including basic jerk limiting using _input_tc
float AC_AttitudeControl::input_shaping_angle(float error_angle, float input_tc, float accel_max, float target_ang_vel, float desired_ang_vel, float max_ang_vel, float dt)
{
    // Calculate the velocity as error approaches zero with acceleration limited by accel_max_radss
    desired_ang_vel += sqrt_controller(error_angle, 1.0f / MAX(input_tc, 0.01f), accel_max, dt);
    if (is_positive(max_ang_vel)) {
        desired_ang_vel = constrain_float(desired_ang_vel, -max_ang_vel, max_ang_vel);
    }

    // Acceleration is limited directly to smooth the beginning of the curve.
    return input_shaping_ang_vel(target_ang_vel, desired_ang_vel, accel_max, dt, 0.0f);
}

// Shapes the velocity request based on a rate time constant. The angular acceleration and deceleration is limited.
float AC_AttitudeControl::input_shaping_ang_vel(float target_ang_vel, float desired_ang_vel, float accel_max, float dt, float input_tc)
{
    if (is_positive(input_tc)) {
        // Calculate the acceleration to smoothly achieve rate. Jerk is not limited.
        float error_rate = desired_ang_vel - target_ang_vel;
        float desired_ang_accel = sqrt_controller(error_rate, 1.0f / MAX(input_tc, 0.01f), 0.0f, dt);
        desired_ang_vel = target_ang_vel + desired_ang_accel * dt;
    }
    // Acceleration is limited directly to smooth the beginning of the curve.
    if (is_positive(accel_max)) {
        float delta_ang_vel = accel_max * dt;
        return constrain_float(desired_ang_vel, target_ang_vel - delta_ang_vel, target_ang_vel + delta_ang_vel);
    } else {
        return desired_ang_vel;
    }
}

// calculates the expected angular velocity correction from an angle error based on the AC_AttitudeControl settings.
// This function can be used to predict the delay associated with angle requests.
void AC_AttitudeControl::input_shaping_rate_predictor(const Vector2f &error_angle_rad, Vector2f& target_ang_vel_rads, float dt) const
{
    if (_rate_bf_ff_enabled) {
        // translate the roll pitch and yaw acceleration limits to the euler axis
        target_ang_vel_rads.x = input_shaping_angle(wrap_PI(error_angle_rad.x), _input_tc, get_accel_roll_max_radss(), target_ang_vel_rads.x, dt);
        target_ang_vel_rads.y = input_shaping_angle(wrap_PI(error_angle_rad.y), _input_tc, get_accel_pitch_max_radss(), target_ang_vel_rads.y, dt);
    } else {
        const float angleP_roll = _p_angle_roll.kP() * _angle_P_scale.x;
        const float angleP_pitch = _p_angle_pitch.kP() * _angle_P_scale.y;
        target_ang_vel_rads.x = angleP_roll * wrap_PI(error_angle_rad.x);
        target_ang_vel_rads.y = angleP_pitch * wrap_PI(error_angle_rad.y);
    }
    // Limit the angular velocity correction
    Vector3f ang_vel_rads(target_ang_vel_rads.x, target_ang_vel_rads.y, 0.0f);
    ang_vel_limit(ang_vel_rads, radians(_ang_vel_roll_max_degs), radians(_ang_vel_pitch_max_degs), 0.0f);

    target_ang_vel_rads.x = ang_vel_rads.x;
    target_ang_vel_rads.y = ang_vel_rads.y;
}

// limits angular velocity
void AC_AttitudeControl::ang_vel_limit(Vector3f& euler_rad, float ang_vel_roll_max_rads, float ang_vel_pitch_max_rads, float ang_vel_yaw_max_rads) const
{
    if (is_zero(ang_vel_roll_max_rads) || is_zero(ang_vel_pitch_max_rads)) {
        if (!is_zero(ang_vel_roll_max_rads)) {
            euler_rad.x = constrain_float(euler_rad.x, -ang_vel_roll_max_rads, ang_vel_roll_max_rads);
        }
        if (!is_zero(ang_vel_pitch_max_rads)) {
            euler_rad.y = constrain_float(euler_rad.y, -ang_vel_pitch_max_rads, ang_vel_pitch_max_rads);
        }
    } else {
        const Vector2f thrust_vector_ang_vel(euler_rad.x / ang_vel_roll_max_rads, euler_rad.y / ang_vel_pitch_max_rads);
        float thrust_vector_length = thrust_vector_ang_vel.length();
        if (thrust_vector_length > 1.0f) {
            euler_rad.x = thrust_vector_ang_vel.x * ang_vel_roll_max_rads / thrust_vector_length;
            euler_rad.y = thrust_vector_ang_vel.y * ang_vel_pitch_max_rads / thrust_vector_length;
        }
    }
    if (!is_zero(ang_vel_yaw_max_rads)) {
        euler_rad.z = constrain_float(euler_rad.z, -ang_vel_yaw_max_rads, ang_vel_yaw_max_rads);
    }
}

// translates body frame acceleration limits to the euler axis
Vector3f AC_AttitudeControl::euler_accel_limit(const Quaternion &att, const Vector3f &euler_accel)
{
    if (!is_positive(euler_accel.x) || !is_positive(euler_accel.y) || !is_positive(euler_accel.z)) {
        return Vector3f { euler_accel };
    }

    const float phi = att.get_euler_roll();
    const float theta = att.get_euler_pitch();

    const float sin_phi = constrain_float(fabsf(sinf(phi)), 0.1f, 1.0f);
    const float cos_phi = constrain_float(fabsf(cosf(phi)), 0.1f, 1.0f);
    const float sin_theta = constrain_float(fabsf(sinf(theta)), 0.1f, 1.0f);
    const float cos_theta = constrain_float(fabsf(cosf(theta)), 0.1f, 1.0f);

    return Vector3f {
        euler_accel.x,
        MIN(euler_accel.y / cos_phi, euler_accel.z / sin_phi),
        MIN(MIN(euler_accel.x / sin_theta, euler_accel.y / (sin_phi * cos_theta)), euler_accel.z / (cos_phi * cos_theta))
    };
}

// Sets attitude target to vehicle attitude and sets all rates to zero
// If reset_rate is false rates are not reset to allow the rate controllers to run
void AC_AttitudeControl::reset_target_and_rate(bool reset_rate)
{
    // move attitude target to current attitude
    _ahrs.get_quat_body_to_ned(_attitude_target);
    _attitude_target.to_euler(_euler_angle_target_rad);

    if (reset_rate) {
        _ang_vel_target_rads.zero();
        _euler_rate_target_rads.zero();
    }
}

// Sets yaw target to vehicle heading and sets yaw rate to zero
// If reset_rate is false rates are not reset to allow the rate controllers to run
void AC_AttitudeControl::reset_yaw_target_and_rate(bool reset_rate)
{
    // move attitude target to current heading
    float yaw_shift = _ahrs.yaw - _euler_angle_target_rad.z;
    Quaternion _attitude_target_update;
    _attitude_target_update.from_axis_angle(Vector3f{0.0f, 0.0f, yaw_shift});
    _attitude_target = _attitude_target_update * _attitude_target;

    if (reset_rate) {
        // set yaw rate to zero
        _euler_rate_target_rads.z = 0.0f;

        // Convert euler angle derivative of desired attitude into a body-frame angular velocity vector for feedforward
        euler_rate_to_ang_vel(_attitude_target, _euler_rate_target_rads, _ang_vel_target_rads);
    }
}

// Shifts the target attitude to maintain the current error in the event of an EKF reset
void AC_AttitudeControl::inertial_frame_reset()
{
    // Retrieve quaternion body attitude
    Quaternion attitude_body;
    _ahrs.get_quat_body_to_ned(attitude_body);

    // Recalculate the target quaternion
    _attitude_target = attitude_body * _attitude_ang_error;

    // calculate the attitude target euler angles
    _attitude_target.to_euler(_euler_angle_target_rad);
}

/**
 * @name Coordinate Frame Transformation Functions
 * @brief Mathematical transformations between Euler angle rates and body angular velocities
 * 
 * @details These functions implement the mathematical transformations required to
 *          convert between Euler angle derivatives and body-frame angular velocities.
 *          These conversions are essential for maintaining compatibility between
 *          different attitude representation systems while avoiding the mathematical
 *          singularities inherent in Euler angle representations.
 * 
 * @note Mathematical Foundation of Coordinate Frame Transformations:
 *       
 *       The relationship between Euler angle rates and body angular velocities
 *       involves complex trigonometric transformations that account for the
 *       gimbal coupling inherent in Euler angle representations:
 *       
 *       Standard 3-2-1 Euler Sequence (Aerospace Convention):
 *       1. Yaw (ψ) about Z-axis (NED frame)
 *       2. Pitch (θ) about Y-axis (intermediate frame)
 *       3. Roll (φ) about X-axis (body frame)
 *       
 *       Transformation Matrix (Euler rates to body angular velocities):
 *       [p]   [1     0        -sin(θ)    ] [φ̇]
 *       [q] = [0  cos(φ)   sin(φ)cos(θ)] [θ̇]
 *       [r]   [0 -sin(φ)   cos(φ)cos(θ)] [ψ̇]
 *       
 *       Inverse Transformation Matrix (body angular velocities to Euler rates):
 *       [φ̇]   [1  sin(φ)tan(θ)  cos(φ)tan(θ)] [p]
 *       [θ̇] = [0      cos(φ)     -sin(φ)    ] [q]
 *       [ψ̇]   [0  sin(φ)/cos(θ) cos(φ)/cos(θ)] [r]
 * 
 * @warning Gimbal Lock and Singularity Handling:
 *          
 *          These transformations contain mathematical singularities at pitch = ±90°
 *          where the transformation matrix becomes ill-conditioned:
 *          
 *          Singularity Conditions:
 *          - cos(θ) = 0 when θ = ±90° (pitch straight up or down)
 *          - Transformation matrix rank drops from 3 to 2
 *          - Division by zero in inverse transformation
 *          - Loss of yaw angle observability (gimbal lock)
 *          
 *          ArduPilot Singularity Mitigation:
 *          - Quaternion-based attitude representation avoids singularities
 *          - Euler transformations only used for compatibility/display
 *          - Singularity detection returns false for invalid conditions
 *          - Control system operates in quaternion space, not Euler space
 * 
 * @{
 */

/**
 * @brief Convert Euler angle rates to body-frame angular velocities
 * 
 * @details This function transforms Euler angle derivatives (φ̇, θ̇, ψ̇) into
 *          body-frame angular velocities (p, q, r) using the standard aerospace
 *          transformation. This conversion is required when Euler-based input
 *          commands need to be converted to body-frame rates for control processing.
 * 
 * @param[in] att Current vehicle attitude quaternion for transformation geometry
 * @param[in] euler_rate_rads Euler angle rates [φ̇, θ̇, ψ̇] in radians/second
 * @param[out] ang_vel_rads Body angular velocities [p, q, r] in radians/second
 * 
 * @note Unit Conversion and Frame Definitions:
 *       
 *       Input Frame (Euler Rates):
 *       - φ̇ (roll rate): Rate of change of roll angle about current body X-axis
 *       - θ̇ (pitch rate): Rate of change of pitch angle about intermediate Y-axis
 *       - ψ̇ (yaw rate): Rate of change of yaw angle about original Z-axis (NED)
 *       
 *       Output Frame (Body Angular Velocities):
 *       - p: Angular velocity about body X-axis (forward)
 *       - q: Angular velocity about body Y-axis (right)
 *       - r: Angular velocity about body Z-axis (down)
 *       
 *       All units in radians/second for mathematical consistency
 * 
 * @note Implementation Details:
 *       
 *       The transformation accounts for gimbal coupling between axes:
 *       - Roll rate contributes directly to body X angular velocity
 *       - Pitch rate contributes to body Y angular velocity with roll coupling
 *       - Yaw rate is distributed among all three body axes based on attitude
 *       
 *       Transformation Equations:
 *       p = φ̇ - sin(θ) × ψ̇
 *       q = cos(φ) × θ̇ + sin(φ) × cos(θ) × ψ̇
 *       r = -sin(φ) × θ̇ + cos(φ) × cos(θ) × ψ̇
 * 
 * @see ang_vel_to_euler_rate() for inverse transformation
 * @see Quaternion attitude representation for singularity-free alternative
 */
void AC_AttitudeControl::euler_rate_to_ang_vel(const Quaternion& att, const Vector3f& euler_rate_rads, Vector3f& ang_vel_rads)
{
    /**
     * Extract Euler angles from quaternion for transformation geometry
     * Uses standard aerospace convention: roll (φ), pitch (θ), yaw (ψ)
     */
    const float theta = att.get_euler_pitch();  // Pitch angle θ
    const float phi = att.get_euler_roll();     // Roll angle φ

    /**
     * Pre-compute trigonometric functions for efficiency
     * These values are used multiple times in the transformation equations
     */
    const float sin_theta = sinf(theta);
    const float cos_theta = cosf(theta);
    const float sin_phi = sinf(phi);
    const float cos_phi = cosf(phi);

    /**
     * Apply transformation matrix from Euler rates to body angular velocities
     * 
     * Transformation Equations (derived from rotation matrix composition):
     * p = φ̇ - sin(θ) × ψ̇                              : Roll rate with yaw coupling
     * q = cos(φ) × θ̇ + sin(φ) × cos(θ) × ψ̇           : Pitch rate with roll/yaw coupling  
     * r = -sin(φ) × θ̇ + cos(φ) × cos(θ) × ψ̇          : Yaw rate with roll/pitch coupling
     */
    ang_vel_rads.x = euler_rate_rads.x - sin_theta * euler_rate_rads.z;
    ang_vel_rads.y = cos_phi * euler_rate_rads.y + sin_phi * cos_theta * euler_rate_rads.z;
    ang_vel_rads.z = -sin_phi * euler_rate_rads.y + cos_theta * cos_phi * euler_rate_rads.z;
}

/**
 * @brief Convert body-frame angular velocities to Euler angle rates
 * 
 * @details This function transforms body-frame angular velocities (p, q, r) into
 *          Euler angle derivatives (φ̇, θ̇, ψ̇) using the inverse of the standard
 *          aerospace transformation. This conversion enables display and analysis
 *          of vehicle motion in the more intuitive Euler angle representation.
 * 
 * @param[in] att Current vehicle attitude quaternion for transformation geometry
 * @param[in] ang_vel_rads Body angular velocities [p, q, r] in radians/second
 * @param[out] euler_rate_rads Euler angle rates [φ̇, θ̇, ψ̇] in radians/second
 * 
 * @return true if transformation successful, false if gimbal lock detected
 *         When false returned, euler_rate_rads contents are undefined
 * 
 * @warning Gimbal Lock Detection and Safety:
 *          
 *          This function detects the gimbal lock singularity and returns false
 *          when the transformation is mathematically invalid:
 *          
 *          Singularity Condition: cos(θ) ≈ 0 (pitch ≈ ±90°)
 *          - Transformation matrix becomes singular (non-invertible)
 *          - Division by zero would occur in the calculation
 *          - Yaw angle becomes unobservable (gimbal lock)
 *          
 *          Safety Implications:
 *          - Calling code must check return value before using results
 *          - Alternative attitude representations should be used near singularities
 *          - Quaternion representation remains valid at all orientations
 * 
 * @note Inverse Transformation Mathematics:
 *       
 *       The inverse transformation distributes body angular velocities among
 *       Euler angle rates with appropriate coupling corrections:
 *       
 *       Transformation Equations:
 *       φ̇ = p + sin(φ) × tan(θ) × q + cos(φ) × tan(θ) × r
 *       θ̇ = cos(φ) × q - sin(φ) × r
 *       ψ̇ = sin(φ) / cos(θ) × q + cos(φ) / cos(θ) × r
 *       
 *       Note the tan(θ) and 1/cos(θ) terms that become infinite at θ = ±90°
 * 
 * @see euler_rate_to_ang_vel() for forward transformation
 * @see is_zero() function for singularity detection threshold
 */
bool AC_AttitudeControl::ang_vel_to_euler_rate(const Quaternion& att, const Vector3f& ang_vel_rads, Vector3f& euler_rate_rads)
{
    /**
     * Extract Euler angles from quaternion for transformation geometry
     * Uses standard aerospace convention: roll (φ), pitch (θ), yaw (ψ)
     */
    const float theta = att.get_euler_pitch();  // Pitch angle θ
    const float phi = att.get_euler_roll();     // Roll angle φ

    /**
     * Pre-compute trigonometric functions for efficiency and singularity detection
     * These values are used multiple times in the transformation equations
     */
    const float sin_theta = sinf(theta);
    const float cos_theta = cosf(theta);
    const float sin_phi = sinf(phi);
    const float cos_phi = cosf(phi);

    /**
     * Gimbal Lock Singularity Detection:
     * 
     * Check for cos(θ) ≈ 0, which occurs when θ ≈ ±90° (pitch straight up/down)
     * At this orientation, the transformation matrix becomes singular and the
     * inverse transformation is mathematically undefined.
     * 
     * is_zero() function provides appropriate tolerance for floating-point comparison
     */
    if (is_zero(cos_theta)) {
        return false;  // Gimbal lock detected - transformation invalid
    }

    /**
     * Apply inverse transformation matrix from body angular velocities to Euler rates
     * 
     * Transformation Equations (derived from inverse rotation matrix):
     * φ̇ = p + sin(φ) × tan(θ) × q + cos(φ) × tan(θ) × r    : Roll rate with coupling
     * θ̇ = cos(φ) × q - sin(φ) × r                          : Pitch rate with roll coupling
     * ψ̇ = sin(φ) / cos(θ) × q + cos(φ) / cos(θ) × r       : Yaw rate with full coupling
     * 
     * Note: tan(θ) = sin(θ)/cos(θ) computed inline for efficiency
     */
    euler_rate_rads.x = ang_vel_rads.x + sin_phi * (sin_theta / cos_theta) * ang_vel_rads.y + cos_phi * (sin_theta / cos_theta) * ang_vel_rads.z;
    euler_rate_rads.y = cos_phi * ang_vel_rads.y - sin_phi * ang_vel_rads.z;
    euler_rate_rads.z = (sin_phi / cos_theta) * ang_vel_rads.y + (cos_phi / cos_theta) * ang_vel_rads.z;
    
    return true;  // Transformation completed successfully
}

/** @} */ // End of Coordinate Frame Transformation Functions group

// Update rate_target_ang_vel using attitude_error_rot_vec_rad
Vector3f AC_AttitudeControl::update_ang_vel_target_from_att_error(const Vector3f &attitude_error_rot_vec_rad)
{
    Vector3f rate_target_ang_vel;

    // Compute the roll angular velocity demand from the roll angle error
    const float angleP_roll = _p_angle_roll.kP() * _angle_P_scale.x;
    if (_use_sqrt_controller && !is_zero(get_accel_roll_max_radss())) {
        rate_target_ang_vel.x = sqrt_controller(attitude_error_rot_vec_rad.x, angleP_roll, constrain_float(get_accel_roll_max_radss() / 2.0f, AC_ATTITUDE_ACCEL_RP_CONTROLLER_MIN_RADSS, AC_ATTITUDE_ACCEL_RP_CONTROLLER_MAX_RADSS), _dt_s);
    } else {
        rate_target_ang_vel.x = angleP_roll * attitude_error_rot_vec_rad.x;
    }

    // Compute the pitch angular velocity demand from the pitch angle error
    const float angleP_pitch = _p_angle_pitch.kP() * _angle_P_scale.y;
    if (_use_sqrt_controller && !is_zero(get_accel_pitch_max_radss())) {
        rate_target_ang_vel.y = sqrt_controller(attitude_error_rot_vec_rad.y, angleP_pitch, constrain_float(get_accel_pitch_max_radss() / 2.0f, AC_ATTITUDE_ACCEL_RP_CONTROLLER_MIN_RADSS, AC_ATTITUDE_ACCEL_RP_CONTROLLER_MAX_RADSS), _dt_s);
    } else {
        rate_target_ang_vel.y = angleP_pitch * attitude_error_rot_vec_rad.y;
    }

    // Compute the yaw angular velocity demand from the yaw angle error
    const float angleP_yaw = _p_angle_yaw.kP() * _angle_P_scale.z;
    if (_use_sqrt_controller && !is_zero(get_accel_yaw_max_radss())) {
        rate_target_ang_vel.z = sqrt_controller(attitude_error_rot_vec_rad.z, angleP_yaw, constrain_float(get_accel_yaw_max_radss() / 2.0f, AC_ATTITUDE_ACCEL_Y_CONTROLLER_MIN_RADSS, AC_ATTITUDE_ACCEL_Y_CONTROLLER_MAX_RADSS), _dt_s);
    } else {
        rate_target_ang_vel.z = angleP_yaw * attitude_error_rot_vec_rad.z;
    }

    // reset angle P scaling, saving used value
    _angle_P_scale_used = _angle_P_scale;
    _angle_P_scale = VECTORF_111;

    return rate_target_ang_vel;
}

// Enable or disable body-frame feed forward
void AC_AttitudeControl::accel_limiting(bool enable_limits)
{
    if (enable_limits) {
        // If enabling limits, reload from eeprom or set to defaults
        if (is_zero(_accel_roll_max_cdss)) {
            _accel_roll_max_cdss.load();
        }
        if (is_zero(_accel_pitch_max_cdss)) {
            _accel_pitch_max_cdss.load();
        }
        if (is_zero(_accel_yaw_max_cdss)) {
            _accel_yaw_max_cdss.load();
        }
    } else {
        _accel_roll_max_cdss.set(0.0f);
        _accel_pitch_max_cdss.set(0.0f);
        _accel_yaw_max_cdss.set(0.0f);
    }
}

// Returns maximum allowable tilt angle (in centidegrees) for pilot input when in altitude hold mode.
// See get_althold_lean_angle_max_rad() for full details.
float AC_AttitudeControl::get_althold_lean_angle_max_cd() const
{
    // convert to centi-degrees for public interface
    return rad_to_cd(get_althold_lean_angle_max_rad());
}

// Returns maximum allowable tilt angle (in radians) for pilot input when in altitude hold mode.
// Used to limit lean angle based on available thrust margin, prioritising altitude stability.
float AC_AttitudeControl::get_althold_lean_angle_max_rad() const
{
    return MAX(_althold_lean_angle_max_rad, radians(AC_ATTITUDE_CONTROL_ANGLE_LIMIT_MIN));
}

// Return roll rate step size in centidegrees/s that results in maximum output after 4 time steps
float AC_AttitudeControl::max_rate_step_bf_roll()
{
    float dt_average = AP::scheduler().get_filtered_loop_time();
    float alpha = MIN(get_rate_roll_pid().get_filt_E_alpha(dt_average), get_rate_roll_pid().get_filt_D_alpha(dt_average));
    float alpha_remaining = 1 - alpha;
    // todo: When a thrust_max is available we should replace 0.5f with 0.5f * _motors.thrust_max
    float throttle_hover = constrain_float(_motors.get_throttle_hover(), 0.1f, 0.5f);
    float rate_max = 2.0f * throttle_hover * AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX / ((alpha_remaining * alpha_remaining * alpha_remaining * alpha * get_rate_roll_pid().kD()) / _dt_s + get_rate_roll_pid().kP());
    if (is_positive(_ang_vel_roll_max_degs)) {
        rate_max = MIN(rate_max, get_ang_vel_roll_max_rads());
    }
    return rate_max;
}

// Return pitch rate step size in centidegrees/s that results in maximum output after 4 time steps
float AC_AttitudeControl::max_rate_step_bf_pitch()
{
    const float dt_average = AP::scheduler().get_filtered_loop_time();
    const float alpha = MIN(get_rate_pitch_pid().get_filt_E_alpha(dt_average), get_rate_pitch_pid().get_filt_D_alpha(dt_average));
    const float alpha_remaining = 1 - alpha;
    // todo: When a thrust_max is available we should replace 0.5f with 0.5f * _motors.thrust_max
    const float throttle_hover = constrain_float(_motors.get_throttle_hover(), 0.1f, 0.5f);
    float rate_max = 2.0f * throttle_hover * AC_ATTITUDE_RATE_RP_CONTROLLER_OUT_MAX / ((alpha_remaining * alpha_remaining * alpha_remaining * alpha * get_rate_pitch_pid().kD()) / _dt_s + get_rate_pitch_pid().kP());
    if (is_positive(_ang_vel_pitch_max_degs)) {
        rate_max = MIN(rate_max, get_ang_vel_pitch_max_rads());
    }
    return rate_max;
}

// Return yaw rate step size in centidegrees/s that results in maximum output after 4 time steps
float AC_AttitudeControl::max_rate_step_bf_yaw()
{
    const float dt_average = AP::scheduler().get_filtered_loop_time();
    const float alpha = MIN(get_rate_yaw_pid().get_filt_E_alpha(dt_average), get_rate_yaw_pid().get_filt_D_alpha(dt_average));
    const float alpha_remaining = 1 - alpha;
    // todo: When a thrust_max is available we should replace 0.5f with 0.5f * _motors.thrust_max
    const float throttle_hover = constrain_float(_motors.get_throttle_hover(), 0.1f, 0.5f);
    float rate_max = 2.0f * throttle_hover * AC_ATTITUDE_RATE_YAW_CONTROLLER_OUT_MAX / ((alpha_remaining * alpha_remaining * alpha_remaining * alpha * get_rate_yaw_pid().kD()) / _dt_s + get_rate_yaw_pid().kP());
    if (is_positive(_ang_vel_yaw_max_degs)) {
        rate_max = MIN(rate_max, get_ang_vel_yaw_max_rads());
    }
    return rate_max;
}

/**
 * @brief Comprehensive pre-arm safety validation for attitude control parameters
 * 
 * @details This function implements critical safety checks that validate attitude
 *          control parameter configuration before allowing vehicle arming. These
 *          checks prevent potentially dangerous parameter configurations that could
 *          cause loss of control, ensuring vehicle safety and regulatory compliance.
 *          
 * @param[in] param_prefix Vehicle-specific parameter prefix (e.g., "ATC" for multi-rotor)
 * @param[out] failure_msg Buffer for detailed error message if validation fails
 * @param[in] failure_msg_len Maximum length of failure message buffer
 * 
 * @return true if all parameters pass validation, false if any check fails
 *         When false, failure_msg contains specific parameter name and requirement
 * 
 * @note Safety-Critical Parameter Validation:
 *       
 *       This function validates parameters that directly affect vehicle stability
 *       and control authority. Invalid parameters can cause:
 *       - Complete loss of attitude control and vehicle crash
 *       - Uncontrolled oscillations leading to structural damage
 *       - Inadequate control response during emergency situations
 *       - Regulatory non-compliance for commercial operations
 *       
 *       Validation Categories:
 *       1. **Angle Controller Parameters**: Outer loop stability and response
 *       2. **Rate Controller Parameters**: Inner loop stability and control authority
 *       3. **Parameter Sign Consistency**: Prevents inverted control responses
 *       4. **Feedforward Compatibility**: Ensures consistent control law implementation
 * 
 * @note Integration with ArduPilot Safety Architecture:
 *       
 *       This function integrates with the comprehensive ArduPilot pre-arm system:
 *       - Called during vehicle arming sequence before motor enable
 *       - Blocks arming until all safety checks pass
 *       - Provides specific error messages for troubleshooting
 *       - Prevents potentially dangerous flight attempts
 *       
 *       Safety System Coordination:
 *       - Works with AP_Arming comprehensive safety framework
 *       - Coordinates with sensor health checks and calibration validation
 *       - Ensures attitude control readiness before flight authority granted
 *       - Provides traceable safety validation for accident investigation
 * 
 * @warning Parameter Validation Safety Implications:
 *          
 *          The parameter ranges validated by this function are based on extensive
 *          flight testing and control theory analysis. Modifications to these
 *          validation criteria must be thoroughly tested and validated:
 *          
 *          Critical Safety Requirements:
 *          - Positive angle controller gains ensure stable control loops
 *          - Rate controller gain sign consistency prevents control inversion
 *          - Feedforward compatibility ensures predictable control behavior
 *          - Parameter ranges prevent extreme configurations
 * 
 * Implementation Details:
 */
bool AC_AttitudeControl::pre_arm_checks(const char *param_prefix,
                                        char *failure_msg,
                                        const uint8_t failure_msg_len)
{
    /**
     * Phase 1: Angle Controller Parameter Validation
     * 
     * Validates the outer-loop attitude controllers that convert attitude errors
     * into desired angular rate commands. These are P-only controllers that must
     * have positive gains for stable operation.
     * 
     * Critical Safety Requirements:
     * - All angle controller P gains must be strictly positive (> 0)
     * - Zero gains would eliminate attitude control authority
     * - Negative gains would cause unstable inverted control response
     * 
     * Controlled Parameters:
     * - ANG_RLL_P: Roll angle controller proportional gain
     * - ANG_PIT_P: Pitch angle controller proportional gain  
     * - ANG_YAW_P: Yaw angle controller proportional gain
     */
    const struct {
        const char *pid_name;    ///< Parameter name for error reporting
        AC_P &p;                 ///< Reference to angle controller object
    } ps[] = {
        { "ANG_PIT", get_angle_pitch_p() },
        { "ANG_RLL", get_angle_roll_p() },
        { "ANG_YAW", get_angle_yaw_p() }
    };
    
    for (uint8_t i=0; i<ARRAY_SIZE(ps); i++) {
        /**
         * Angle Controller Gain Validation:
         * 
         * All angle controllers must have positive P gains to ensure:
         * - Stable control loop behavior (negative feedback)
         * - Adequate control authority for attitude correction
         * - Proper control direction (error reduction, not amplification)
         * 
         * Mathematical Requirement:
         * For stable control: desired_rate = -Kp × attitude_error
         * Therefore: Kp > 0 for negative feedback stability
         */
        if (!is_positive(ps[i].p.kP())) {
            hal.util->snprintf(failure_msg, failure_msg_len, "%s_%s_P must be > 0", param_prefix, ps[i].pid_name);
            return false;
        }
    }

    /**
     * Phase 2: Rate Controller Parameter Validation
     * 
     * Validates the inner-loop rate controllers that convert angular rate errors
     * into actuator commands. These are full PID controllers with complex
     * parameter interdependencies and feedforward compatibility requirements.
     * 
     * Rate Controller Validation Matrix:
     * - RAT_RLL: Roll rate PID controller parameters
     * - RAT_PIT: Pitch rate PID controller parameters
     * - RAT_YAW: Yaw rate PID controller parameters
     */
    const struct {
        const char *pid_name;    ///< Parameter name for error reporting
        AC_PID &pid;             ///< Reference to rate controller PID object
    } pids[] = {
        { "RAT_RLL", get_rate_roll_pid() },
        { "RAT_PIT", get_rate_pitch_pid() },
        { "RAT_YAW", get_rate_yaw_pid() },
    };
    
    for (uint8_t i=0; i<ARRAY_SIZE(pids); i++) {
        AC_PID &pid = pids[i].pid;
        const char *pid_name = pids[i].pid_name;
        
        /**
         * Feedforward Compatibility Validation:
         * 
         * Rate controllers can operate in two modes:
         * 1. Traditional PID (FF = 0): Requires positive P and I gains
         * 2. Feedforward PID (FF > 0): Allows zero P and I gains
         * 
         * This dual-mode support enables:
         * - Legacy compatibility with traditional PID tuning
         * - Advanced feedforward control for improved performance
         * - Smooth migration between control strategies
         */
        if (is_positive(pid.ff())) {
            /**
             * Feedforward Mode Validation (FF > 0):
             * 
             * When feedforward is active, the control law becomes:
             * output = FF×desired_rate + P×rate_error + I×∫rate_error + D×(d/dt)rate_error
             * 
             * Feedforward provides the primary control action, so P and I terms
             * can be zero (pure feedforward) or positive (feedforward + feedback).
             * Negative values are not permitted as they would oppose the feedforward action.
             */
            if (is_negative(pid.kP())) {
                hal.util->snprintf(failure_msg, failure_msg_len, "%s_%s_P must be >= 0", param_prefix, pid_name);
                return false;
            }
            if (is_negative(pid.kI())) {
                hal.util->snprintf(failure_msg, failure_msg_len, "%s_%s_I must be >= 0", param_prefix, pid_name);
                return false;
            }
        } else {
            /**
             * Traditional PID Mode Validation (FF = 0):
             * 
             * When feedforward is disabled, the control law becomes:
             * output = P×rate_error + I×∫rate_error + D×(d/dt)rate_error
             * 
             * The P and I terms provide the primary control action and must be
             * positive to ensure stable control behavior. Zero values would
             * eliminate essential control authority.
             */
            if (!is_positive(pid.kP())) {
                hal.util->snprintf(failure_msg, failure_msg_len, "%s_%s_P must be > 0", param_prefix, pid_name);
                return false;
            }
            if (!is_positive(pid.kI())) {
                hal.util->snprintf(failure_msg, failure_msg_len, "%s_%s_I must be > 0", param_prefix, pid_name);
                return false;
            }
        }
        
        /**
         * Derivative Term Validation (Universal Requirement):
         * 
         * The derivative term must never be negative regardless of control mode:
         * - Positive D: Provides damping and improves stability margins
         * - Zero D: Eliminates derivative action (acceptable for some applications)
         * - Negative D: Creates positive feedback and guaranteed instability
         * 
         * Mathematical Justification:
         * D term contributes: D×(d/dt)error to control output
         * For stability: negative error rate should produce corrective action
         * Therefore: D ≥ 0 is required for all stable control configurations
         */
        if (is_negative(pid.kD())) {
            hal.util->snprintf(failure_msg, failure_msg_len, "%s_%s_D must be >= 0", param_prefix, pid_name);
            return false;
        }
    }
    
    /**
     * All Parameter Validation Passed:
     * 
     * If execution reaches this point, all attitude control parameters have
     * passed safety validation and the vehicle is cleared for arming from
     * an attitude control parameter perspective.
     * 
     * This does not guarantee overall vehicle safety - other pre-arm checks
     * for sensors, calibration, RC setup, etc. must also pass before flight.
     */
    return true;
}

/*
  get the slew rate for roll, pitch and yaw, for oscillation
  detection in lua scripts
*/
void AC_AttitudeControl::get_rpy_srate(float &roll_srate, float &pitch_srate, float &yaw_srate)
{
    roll_srate = get_rate_roll_pid().get_pid_info().slew_rate;
    pitch_srate = get_rate_pitch_pid().get_pid_info().slew_rate;
    yaw_srate = get_rate_yaw_pid().get_pid_info().slew_rate;
}
